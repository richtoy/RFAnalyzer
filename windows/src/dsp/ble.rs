//! Bluetooth Low Energy advertising receiver, for IQ at 20 MS/s (HackRF).
//!
//! BLE advertises on three 2 MHz channels: 37 (2402 MHz), 38 (2426 MHz) and 39 (2480 MHz).
//! They are too far apart for one 20 MHz capture, so one channel is received at a time.
//! The hardware is tuned 5 MHz *below* the advertising channel so the HackRF's DC spike stays
//! out of the way; the signal then sits at +5 MHz = fs/4, where mixing it down is just a
//! sign/swap pattern (1, −j, −1, +j).
//!
//! Chain: fs/4 mix → 31-tap low-pass FIR decimating by 5 → 4 MS/s (4 samples per bit) →
//! FM discriminator → for each of the 4 sample phases, integrate-and-dump bit decisions →
//! search for the 8-bit preamble + advertising access address 0x8E89BED6 → re-slice with the
//! DC offset (frequency error) estimated from those 40 known bits → dewhiten → PDU + CRC-24.
//!
//! [`parse_adv`] reads the advertising PDU: advertiser address, name, manufacturer, services.

use super::C32;

/// Advertising channel index → centre frequency.
pub fn adv_freq(ch: u8) -> u64 {
    match ch {
        37 => 2_402_000_000,
        38 => 2_426_000_000,
        _ => 2_480_000_000,
    }
}
/// The hardware is tuned this far below the channel.
pub const TUNE_OFFSET: u64 = 5_000_000;
/// Output rate of the decimator: 4 samples per bit.
const SPS: usize = 4;
const RATE: f64 = 4e6;
/// Advertising access address, as sent (LSB first), preceded by the 0xAA preamble.
const ACCESS_ADDRESS: u32 = 0x8E89_BED6;
const SYNC_BITS: u64 = 0xAA | ((ACCESS_ADDRESS as u64) << 8);
/// Longest PDU payload accepted on an advertising channel (legacy is 37, extended headers
/// on the primary channels are short).
const MAX_PAYLOAD: usize = 60;
/// Samples (4 MS/s) needed after the access address for the longest packet.
const MAX_TAIL: usize = (2 + MAX_PAYLOAD + 3) * 8 * SPS + 8;
const FIR_TAPS: usize = 31;

#[derive(Clone, Debug)]
pub struct BlePacket {
    /// sample index (20 MS/s) of the access address end, counted from the receiver's creation
    pub t: u64,
    pub channel: u8,
    /// PDU header byte 0: type (bits 0–3), ChSel, TxAdd (bit 6), RxAdd (bit 7)
    pub header: u8,
    pub payload: Vec<u8>,
    pub crc_ok: bool,
    /// mean power over the packet, dBFS
    pub rssi_db: f32,
    /// frequency error of the transmitter (plus the HackRF's), Hz
    pub cfo_hz: f32,
}

impl BlePacket {
    pub fn pdu_type(&self) -> u8 {
        self.header & 0x0F
    }
    pub fn tx_random(&self) -> bool {
        self.header & 0x40 != 0
    }
}

pub struct BleReceiver {
    pub channel: u8,
    taps: [f32; FIR_TAPS],
    hist: [C32; FIR_TAPS],
    hpos: usize,
    mix: u8,
    dec: u8,
    prev: C32,
    /// discriminator output and power at 4 MS/s, from index `base` on
    d: Vec<f32>,
    p: Vec<f32>,
    base: u64,
    /// next index in `d` to examine
    next: usize,
    regs: [u64; SPS],
    /// packets with a sync but a bad CRC
    pub crc_errors: u64,
    /// input samples (20 MS/s) processed so far
    pub t: u64,
}

impl BleReceiver {
    pub fn new(channel: u8) -> Self {
        // windowed-sinc low-pass, cut-off 1 MHz at 20 MS/s
        let mut taps = [0f32; FIR_TAPS];
        let fc = 1.0e6 / 20e6;
        let m = (FIR_TAPS - 1) as f64 / 2.0;
        for (i, t) in taps.iter_mut().enumerate() {
            let x = i as f64 - m;
            let sinc = if x == 0.0 {
                2.0 * fc
            } else {
                (std::f64::consts::TAU * fc * x).sin() / (std::f64::consts::PI * x)
            };
            let w = 0.54 - 0.46 * (std::f64::consts::TAU * i as f64 / (FIR_TAPS - 1) as f64).cos();
            *t = (sinc * w) as f32;
        }
        let g: f32 = taps.iter().sum();
        for t in taps.iter_mut() {
            *t /= g;
        }
        Self {
            channel,
            taps,
            hist: [C32::new(0.0, 0.0); FIR_TAPS],
            hpos: 0,
            mix: 0,
            dec: 0,
            prev: C32::new(0.0, 0.0),
            d: Vec::with_capacity(1 << 17),
            p: Vec::with_capacity(1 << 17),
            base: 0,
            next: 3,
            regs: [0; SPS],
            crc_errors: 0,
            t: 0,
        }
    }

    /// Processes a block of 20 MS/s samples (hardware tuned [`TUNE_OFFSET`] below the channel).
    pub fn process(&mut self, x: &[C32], out: &mut Vec<BlePacket>) {
        self.t += x.len() as u64;
        for &s in x {
            // mix down by fs/4: multiply by e^(-jπn/2) = 1, -j, -1, +j
            let m = match self.mix {
                0 => s,
                1 => C32::new(s.im, -s.re),
                2 => -s,
                _ => C32::new(-s.im, s.re),
            };
            self.mix = (self.mix + 1) & 3;
            self.hist[self.hpos] = m;
            self.hpos = (self.hpos + 1) % FIR_TAPS;
            self.dec += 1;
            if self.dec < 5 {
                continue;
            }
            self.dec = 0;
            let mut z = C32::new(0.0, 0.0);
            for k in 0..FIR_TAPS {
                z += self.hist[(self.hpos + k) % FIR_TAPS] * self.taps[k];
            }
            let q = z * self.prev.conj();
            self.prev = z;
            self.d.push(q.im.atan2(q.re));
            self.p.push(z.norm_sqr());
        }
        self.search(out);
    }

    fn search(&mut self, out: &mut Vec<BlePacket>) {
        let len = self.d.len();
        while self.next + MAX_TAIL < len {
            let n = self.next;
            let s = self.d[n - 3] + self.d[n - 2] + self.d[n - 1] + self.d[n];
            let k = ((self.base + n as u64) % SPS as u64) as usize;
            let r = (self.regs[k] >> 1) | (((s > 0.0) as u64) << 39);
            self.regs[k] = r;
            let aa_err = ((r >> 8) as u32 ^ ACCESS_ADDRESS).count_ones();
            let pre_err = ((r & 0xFF) as u8 ^ 0xAA).count_ones();
            if aa_err <= 1 && pre_err <= 2 {
                // the same packet also lines up at the neighbouring sample phases: try the
                // clearest eye first, the others only if its CRC fails, and report it once
                let mut cands: Vec<(usize, f32, f32)> = (0..SPS)
                    .filter_map(|j| {
                        let m = n + j;
                        self.fit(m).map(|(a, c)| (m, a, c))
                    })
                    .filter(|&(m, _, _)| m >= n.saturating_sub(1))
                    .collect();
                if n >= 1 {
                    if let Some((a, c)) = self.fit(n - 1) {
                        cands.push((n - 1, a, c));
                    }
                }
                cands.sort_by(|x, y| y.1.total_cmp(&x.1));
                let mut first: Option<BlePacket> = None;
                let mut good: Option<BlePacket> = None;
                for &(m, a, c) in cands.iter().take(3) {
                    if let Some(pkt) = self.decode(m, a, c) {
                        if pkt.crc_ok {
                            good = Some(pkt);
                            break;
                        }
                        first.get_or_insert(pkt);
                    }
                }
                if let Some(pkt) = good.or(first) {
                    let end = n + (2 + pkt.payload.len() + 3) * 8 * SPS;
                    if !pkt.crc_ok {
                        self.crc_errors += 1;
                    }
                    out.push(pkt);
                    self.next = end;
                    self.regs = [0; SPS];
                    continue;
                }
            }
            self.next += 1;
        }
        // keep enough history for the 40 sync symbols before `next`
        let keep_from = self.next.saturating_sub(48 * SPS);
        if keep_from > 0 {
            self.d.drain(..keep_from);
            self.p.drain(..keep_from);
            self.base += keep_from as u64;
            self.next -= keep_from;
        }
    }

    /// Least-squares fit of the 40 known sync bits ending at sample `n`: v = a·b + c, where
    /// `a` is the eye opening and `c` the frequency offset. None if there is no eye.
    fn fit(&self, n: usize) -> Option<(f32, f32)> {
        if n < 39 * SPS + 3 || n + MAX_TAIL >= self.d.len() + 8 {
            return None;
        }
        let sym = |end: usize| self.d[end - 3] + self.d[end - 2] + self.d[end - 1] + self.d[end];
        let (mut sb, mut sv, mut svb) = (0f32, 0f32, 0f32);
        for j in 0..40 {
            let b = if (SYNC_BITS >> j) & 1 == 1 { 1.0 } else { -1.0 };
            let v = sym(n - SPS * (39 - j));
            sb += b;
            sv += v;
            svb += v * b;
        }
        let nn = 40.0;
        let a = (svb - sb * sv / nn) / (nn - sb * sb / nn);
        let c = (sv - a * sb) / nn;
        (a > 0.05).then_some((a, c))
    }

    /// `n` is the index of the last sample of the access address's last bit.
    fn decode(&self, n: usize, _a: f32, c: f32) -> Option<BlePacket> {
        let sym = |end: usize| self.d[end - 3] + self.d[end - 2] + self.d[end - 1] + self.d[end];
        if n + MAX_TAIL > self.d.len() + 4 {
            return None;
        }
        let bit = |q: usize| -> u8 { (sym(n + SPS * (q + 1)) - c > 0.0) as u8 };
        let byte = |i: usize| -> u8 { (0..8).fold(0u8, |v, k| v | (bit(8 * i + k) << k)) };
        let mut w = Whitener::new(self.channel);
        let h0 = w.byte(byte(0));
        let h1 = w.byte(byte(1));
        let plen = h1 as usize;
        if plen > MAX_PAYLOAD {
            return None;
        }
        let mut pdu = vec![h0, h1];
        for i in 0..plen {
            pdu.push(w.byte(byte(2 + i)));
        }
        let crc_rx = [
            w.byte(byte(2 + plen)),
            w.byte(byte(3 + plen)),
            w.byte(byte(4 + plen)),
        ];
        let crc_ok = crc24(&pdu) == crc_rx;
        let end = n + (5 + plen) * 8 * SPS;
        let pw: f32 = self.p[n - 39 * SPS..end].iter().sum::<f32>() / (end - (n - 39 * SPS)) as f32;
        let cfo_hz = (c / SPS as f32) * RATE as f32 / std::f32::consts::TAU;
        Some(BlePacket {
            t: (self.base + n as u64) * 5,
            channel: self.channel,
            header: h0,
            payload: pdu[2..].to_vec(),
            crc_ok,
            rssi_db: 10.0 * pw.max(1e-20).log10(),
            cfo_hz,
        })
    }
}

/// Data whitening: 7-bit LFSR x^7 + x^4 + 1, seeded from the channel index (spec form:
/// position 0 = 1, positions 1–6 = channel index, MSB first; output from position 6).
pub struct Whitener([u8; 7]);
impl Whitener {
    pub fn new(ch: u8) -> Self {
        let mut r = [0u8; 7];
        r[0] = 1;
        for i in 0..6 {
            r[1 + i] = (ch >> (5 - i)) & 1;
        }
        Self(r)
    }
    pub fn bit(&mut self, b: u8) -> u8 {
        let r = self.0;
        let out = b ^ r[6];
        self.0 = [r[6], r[0], r[1], r[2], r[3] ^ r[6], r[4], r[5]];
        out
    }
    /// LSB first
    pub fn byte(&mut self, v: u8) -> u8 {
        (0..8).fold(0u8, |o, k| o | (self.bit((v >> k) & 1) << k))
    }
}

/// CRC-24 (x^24+x^10+x^9+x^6+x^4+x^3+x+1, advertising init 0x555555), as the three bytes
/// that follow the PDU on air.
pub fn crc24(data: &[u8]) -> [u8; 3] {
    // reflected form: data LSB first, init reversed (0xAAAAAA), polynomial reversed (0xDA6000)
    let mut lfsr: u32 = 0xAA_AAAA;
    for &byte in data {
        for k in 0..8 {
            let b = ((byte >> k) & 1) as u32;
            lfsr = if (lfsr ^ b) & 1 != 0 {
                (lfsr >> 1) ^ 0xDA_6000
            } else {
                lfsr >> 1
            };
        }
    }
    [
        (lfsr & 0xFF) as u8,
        ((lfsr >> 8) & 0xFF) as u8,
        ((lfsr >> 16) & 0xFF) as u8,
    ]
}

pub fn pdu_name(t: u8) -> &'static str {
    match t {
        0 => "ADV_IND",
        1 => "ADV_DIRECT_IND",
        2 => "ADV_NONCONN_IND",
        3 => "SCAN_REQ",
        4 => "SCAN_RSP",
        5 => "CONNECT_IND",
        6 => "ADV_SCAN_IND",
        7 => "ADV_EXT_IND",
        _ => "reserved",
    }
}

/// What an advertising PDU says.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AdvInfo {
    /// the advertiser (or, for SCAN_REQ/CONNECT_IND, the device addressed), display order
    pub adv_addr: Option<[u8; 6]>,
    /// scanner / initiator address (SCAN_REQ, CONNECT_IND), display order
    pub peer_addr: Option<[u8; 6]>,
    pub name: Option<String>,
    pub company: Option<u16>,
    pub tx_power: Option<i8>,
    pub uuids16: Vec<u16>,
    pub flags: Option<u8>,
}

fn addr_at(b: &[u8], at: usize) -> Option<[u8; 6]> {
    let s = b.get(at..at + 6)?;
    Some([s[5], s[4], s[3], s[2], s[1], s[0]])
}

pub fn parse_adv(p: &BlePacket) -> AdvInfo {
    let b = &p.payload;
    let mut a = AdvInfo::default();
    let data_at = match p.pdu_type() {
        0 | 2 | 4 | 6 => {
            a.adv_addr = addr_at(b, 0);
            Some(6)
        }
        1 => {
            a.adv_addr = addr_at(b, 0);
            a.peer_addr = addr_at(b, 6);
            None
        }
        3 | 5 => {
            a.peer_addr = addr_at(b, 0);
            a.adv_addr = addr_at(b, 6);
            None
        }
        _ => None,
    };
    if let Some(mut i) = data_at {
        while i < b.len() {
            let len = b[i] as usize;
            if len == 0 || i + 1 + len > b.len() {
                break;
            }
            let t = b[i + 1];
            let v = &b[i + 2..i + 1 + len];
            match t {
                0x01 if !v.is_empty() => a.flags = Some(v[0]),
                0x02 | 0x03 => a
                    .uuids16
                    .extend(v.chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]]))),
                0x08 | 0x09 => {
                    let s = String::from_utf8_lossy(v)
                        .trim_end_matches('\0')
                        .to_string();
                    if t == 0x09 || a.name.is_none() {
                        a.name = Some(s);
                    }
                }
                0x0A if !v.is_empty() => a.tx_power = Some(v[0] as i8),
                0x16 if v.len() >= 2 => a.uuids16.push(u16::from_le_bytes([v[0], v[1]])),
                0xFF if v.len() >= 2 => a.company = Some(u16::from_le_bytes([v[0], v[1]])),
                _ => {}
            }
            i += 1 + len;
        }
    }
    a
}

/// A few common Bluetooth SIG company identifiers.
pub fn company_name(id: u16) -> Option<&'static str> {
    Some(match id {
        0x0006 => "Microsoft",
        0x000F => "Broadcom",
        0x004C => "Apple",
        0x0059 => "Nordic",
        0x0075 => "Samsung",
        0x0087 => "Garmin",
        0x00E0 => "Google",
        0x0131 => "Huawei",
        0x0157 => "Huami",
        0x0171 => "Amazon",
        0x01DA => "Logitech",
        0x02E5 => "Espressif",
        0x038F => "Xiaomi",
        0x0499 => "Ruuvi",
        0x05A7 => "Sonos",
        0x0822 => "Shenzhen",
        _ => return None,
    })
}

/// Names for common 16-bit service UUIDs.
pub fn service_name(u: u16) -> Option<&'static str> {
    Some(match u {
        0x180A => "Device info",
        0x180D => "Heart rate",
        0x180F => "Battery",
        0x1812 => "HID",
        0x181A => "Environment",
        0xFD6F => "Exposure notification",
        0xFE9F => "Google",
        0xFEAA => "Eddystone",
        0xFD5A => "Samsung",
        0xFE2C => "Google Fast Pair",
        0xFCF1 => "Google",
        _ => return None,
    })
}

pub fn fmt_addr(a: &[u8; 6]) -> String {
    format!(
        "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
        a[0], a[1], a[2], a[3], a[4], a[5]
    )
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// Nordic's published byte-wise whitening, for cross-checking [`Whitener`].
    fn nordic_whiten(data: &mut [u8], ch: u8) {
        let mut coeff = ch.reverse_bits() | 2;
        for b in data.iter_mut() {
            let mut m = 1u8;
            while m != 0 {
                if coeff & 0x80 != 0 {
                    coeff ^= 0x11;
                    *b ^= m;
                }
                coeff <<= 1;
                m = m.wrapping_shl(1);
            }
        }
    }

    /// Nordic's byte-wise CRC (MSB-first register), for cross-checking [`crc24`].
    fn nordic_crc(data: &[u8]) -> [u8; 3] {
        let mut dst = [0x55u8; 3];
        for &byte in data {
            let mut d = byte;
            for _ in 0..8 {
                let t = dst[0] >> 7;
                dst[0] <<= 1;
                if dst[1] & 0x80 != 0 {
                    dst[0] |= 1;
                }
                dst[1] <<= 1;
                if dst[2] & 0x80 != 0 {
                    dst[1] |= 1;
                }
                dst[2] <<= 1;
                if t != (d & 1) {
                    dst[2] ^= 0x5B;
                    dst[1] ^= 0x06;
                }
                d >>= 1;
            }
        }
        [
            dst[0].reverse_bits(),
            dst[1].reverse_bits(),
            dst[2].reverse_bits(),
        ]
    }

    #[test]
    fn whitening_matches_nordic() {
        for ch in [37u8, 38, 39, 0, 12] {
            let data: Vec<u8> = (0..40).map(|i| (i * 37 + 11) as u8).collect();
            let mut a = data.clone();
            nordic_whiten(&mut a, ch);
            let mut w = Whitener::new(ch);
            let b: Vec<u8> = data.iter().map(|&v| w.byte(v)).collect();
            assert_eq!(a, b, "channel {ch}");
        }
    }

    #[test]
    fn crc_matches_nordic() {
        for len in [0usize, 1, 8, 39] {
            let data: Vec<u8> = (0..len).map(|i| (i * 91 + 7) as u8).collect();
            assert_eq!(crc24(&data), nordic_crc(&data), "len {len}");
        }
    }

    pub fn adv_pdu(addr: [u8; 6], name: &str) -> Vec<u8> {
        let mut payload: Vec<u8> = addr.iter().rev().copied().collect();
        payload.extend_from_slice(&[2, 0x01, 0x06]);
        payload.push(name.len() as u8 + 1);
        payload.push(0x09);
        payload.extend_from_slice(name.as_bytes());
        payload.extend_from_slice(&[5, 0xFF, 0xE5, 0x02, 0x01, 0x02]); // Espressif
        let mut pdu = vec![0x40, payload.len() as u8]; // ADV_IND, TxAdd random
        pdu.extend(payload);
        pdu
    }

    /// GFSK (BT 0.5, h 0.5) packet at 20 MS/s, placed at +5 MHz (hardware tuned 5 MHz low).
    pub fn ble_signal(pdu: &[u8], ch: u8, cfo_hz: f64, snr_db: f64, seed: u64) -> Vec<C32> {
        let mut bits: Vec<u8> = (0..8).map(|k| (0xAAu8 >> k) & 1).collect();
        bits.extend((0..32).map(|k| ((ACCESS_ADDRESS >> k) & 1) as u8));
        let mut w = Whitener::new(ch);
        let crc = crc24(pdu);
        for &b in pdu.iter().chain(crc.iter()) {
            let wb = w.byte(b);
            bits.extend((0..8).map(|k| (wb >> k) & 1));
        }
        let sps = 20usize;
        let lead = 4000;
        let n = lead + bits.len() * sps + 4000;
        // NRZ
        let mut nrz = vec![0f64; n];
        for (i, &b) in bits.iter().enumerate() {
            for k in 0..sps {
                nrz[lead + i * sps + k] = if b == 1 { 1.0 } else { -1.0 };
            }
        }
        // Gaussian filter BT = 0.5
        let bt = 0.5;
        let sigma = (2f64.ln()).sqrt() / (std::f64::consts::TAU * bt) * sps as f64;
        let half = (3.0 * sigma) as i64;
        let g: Vec<f64> = (-half..=half)
            .map(|k| (-(k as f64).powi(2) / (2.0 * sigma * sigma)).exp())
            .collect();
        let gs: f64 = g.iter().sum();
        let mut ph = 0.0f64;
        let mut rng = seed;
        let mut noise = || {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let u1 = ((rng >> 11) as f64 / (1u64 << 53) as f64).max(1e-12);
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let u2 = (rng >> 11) as f64 / (1u64 << 53) as f64;
            let r = (-2.0 * u1.ln()).sqrt();
            (
                r * (std::f64::consts::TAU * u2).cos(),
                r * (std::f64::consts::TAU * u2).sin(),
            )
        };
        let amp = 0.3;
        let sig = amp * 10f64.powf(-snr_db / 20.0) / std::f64::consts::SQRT_2;
        let mut out = Vec::with_capacity(n);
        for t in 0..n {
            let mut f = 0.0;
            for (j, gk) in g.iter().enumerate() {
                let idx = t as i64 + j as i64 - half;
                if idx >= 0 && (idx as usize) < n {
                    f += nrz[idx as usize] * gk;
                }
            }
            f /= gs;
            let on = t >= lead && t < lead + bits.len() * sps;
            ph += std::f64::consts::TAU * (250_000.0 * f + 5e6 + cfo_hz) / 20e6;
            let mut v = if on {
                C32::new((amp * ph.cos()) as f32, (amp * ph.sin()) as f32)
            } else {
                C32::new(0.0, 0.0)
            };
            let (a, b) = noise();
            v += C32::new((a * sig) as f32, (b * sig) as f32);
            out.push(v);
        }
        out
    }

    fn run(x: &[C32], ch: u8) -> Vec<BlePacket> {
        let mut rx = BleReceiver::new(ch);
        let mut out = Vec::new();
        for blk in x.chunks(131_072) {
            rx.process(blk, &mut out);
        }
        // flush: a quiet tail so the last packet is searched
        rx.process(&vec![C32::new(0.0, 0.0); 40_000], &mut out);
        out
    }

    #[test]
    fn decodes_advertisement() {
        let pdu = adv_pdu([0xC0, 0x01, 0x02, 0x03, 0x04, 0x05], "ADF Lab");
        let x = ble_signal(&pdu, 37, 30_000.0, 20.0, 3);
        let pk = run(&x, 37);
        let good: Vec<_> = pk.iter().filter(|p| p.crc_ok).collect();
        assert_eq!(good.len(), 1, "{pk:?}");
        let p = good[0];
        assert_eq!(p.pdu_type(), 0);
        assert!(p.tx_random());
        let a = parse_adv(p);
        assert_eq!(a.adv_addr, Some([0xC0, 1, 2, 3, 4, 5]));
        assert_eq!(a.name.as_deref(), Some("ADF Lab"));
        assert_eq!(a.company, Some(0x02E5));
        assert_eq!(a.flags, Some(6));
        assert!((p.cfo_hz - 30_000.0).abs() < 15_000.0, "cfo {}", p.cfo_hz);
    }

    #[test]
    fn decodes_on_each_channel_with_offset() {
        for (ch, cfo) in [(38u8, -60_000.0), (39, 45_000.0)] {
            let pdu = adv_pdu([0x11, 0x22, 0x33, 0x44, 0x55, 0x66], "Sensor");
            let x = ble_signal(&pdu, ch, cfo, 15.0, ch as u64);
            let pk = run(&x, ch);
            assert!(pk.iter().any(|p| p.crc_ok), "channel {ch}: {pk:?}");
        }
    }

    #[test]
    fn wrong_channel_fails_crc() {
        let pdu = adv_pdu([0x11, 0x22, 0x33, 0x44, 0x55, 0x66], "Sensor");
        let x = ble_signal(&pdu, 37, 0.0, 20.0, 9);
        let pk = run(&x, 38);
        assert!(pk.iter().all(|p| !p.crc_ok));
    }
}

#[cfg(test)]
mod bench {
    #[test]
    #[ignore]
    fn speed() {
        use super::super::C32;
        let mut s = 1u32;
        let x: Vec<C32> = (0..20_000_000)
            .map(|_| {
                s = s.wrapping_mul(1103515245).wrapping_add(12345);
                C32::new(
                    ((s >> 9) & 0xFF) as f32 / 1280.0 - 0.1,
                    ((s >> 17) & 0xFF) as f32 / 1280.0 - 0.1,
                )
            })
            .collect();
        let t = std::time::Instant::now();
        let mut rx = super::BleReceiver::new(37);
        let mut out = Vec::new();
        for b in x.chunks(131072) {
            rx.process(b, &mut out);
        }
        eprintln!("BLE: 1 s of signal in {:?}", t.elapsed());
        let t = std::time::Instant::now();
        let mut rx = super::super::wifi::WifiReceiver::new(8.0);
        let mut out = Vec::new();
        for b in x.chunks(131072) {
            rx.process(b, &mut out);
        }
        eprintln!("WiFi (noise): 1 s of signal in {:?}", t.elapsed());
        // busy channel: back-to-back packets
        let psdu = super::super::wifi::tests::beacon_psdu("x", [2, 0, 0, 0, 0, 1], 1);
        let one = super::super::wifi::tests::dsss_packet(&psdu, false, 0.0, 20.0, 0.0, 5);
        let mut y = Vec::new();
        while y.len() < 20_000_000 {
            y.extend_from_slice(&one);
        }
        let t = std::time::Instant::now();
        let mut rx = super::super::wifi::WifiReceiver::new(8.0);
        let mut out = Vec::new();
        for b in y.chunks(131072) {
            rx.process(b, &mut out);
        }
        eprintln!(
            "WiFi (busy): 1 s in {:?}, {} bursts",
            t.elapsed(),
            out.len()
        );
    }
}
