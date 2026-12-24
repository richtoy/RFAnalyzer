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
/// Preamble + access address.
const SYNC_LEN: usize = 40;
/// Longest PDU payload accepted on an advertising channel (legacy is 37, extended headers
/// on the primary channels are short).
const MAX_PAYLOAD: usize = 60;
/// Samples (4 MS/s) needed after the access address for the longest packet.
const MAX_TAIL: usize = (2 + MAX_PAYLOAD + 3 + 1) * 8 * SPS;
/// Samples kept before the next one to examine: the sync word and the packet filter's reach.
const HISTORY: usize = (SYNC_LEN + 8) * SPS;
const FIR_TAPS: usize = 64;
/// Sync word correlation, 0–1, above which a packet is tried. Noise alone passes 0.5 a few
/// times per second; a packet at the decoder's limit reaches about 0.6.
const SYNC_MIN: f32 = 0.52;
/// Bits compared at once when deciding one bit (the one in the middle).
const WINDOW: usize = 5;
/// Samples across that window, both edges included.
const WINDOW_LEN: usize = WINDOW * SPS + 1;
/// When the CRC fails, this many of the least certain bits are tried flipped, one or two at a
/// time. 21 tries against a 24-bit CRC let a wrong packet through about once in 800 000.
const WEAK_BITS: usize = 6;

#[derive(Clone, Debug)]
pub struct BlePacket {
    /// sample index (20 MS/s) of the access address end, counted from the receiver's creation
    pub t: u64,
    pub channel: u8,
    /// PDU header byte 0: type (bits 0–3), ChSel, TxAdd (bit 6), RxAdd (bit 7)
    pub header: u8,
    pub payload: Vec<u8>,
    pub crc_ok: bool,
    /// bits corrected to make the CRC match
    pub fixed: u8,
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
    /// filter history, real and imaginary parts, written twice so that the last [`FIR_TAPS`]
    /// samples are always one slice
    hist_re: [f32; 2 * FIR_TAPS],
    hist_im: [f32; 2 * FIR_TAPS],
    hpos: usize,
    mix: u8,
    dec: u8,
    /// baseband at 4 MS/s, from index `base` on
    z: Vec<C32>,
    /// Im(z[n]·z*[n−4]), positive for a 1: the discriminator over one bit
    v: Vec<f32>,
    base: u64,
    /// next index in `z` to examine
    next: usize,
    corr: Vec<f32>,
    /// ideal waveform of the sync word, bit edges included
    sync_ref: Vec<C32>,
    /// ideal waveforms of every bit pattern in the window
    patterns: Vec<[C32; WINDOW_LEN]>,
    noise: f32,
    /// input samples (20 MS/s) processed so far
    pub t: u64,
}

/// Ideal GFSK waveform (BT 0.5, modulation index 0.5) for a bit sequence, sampled from the first
/// bit's start to the last bit's end. The bits outside count as "no deviation".
fn waveform(bits: &[f32]) -> Vec<C32> {
    const OVER: usize = 8;
    let per_bit = SPS * OVER;
    // Gaussian filter's impulse response, in steps of 1/(SPS·OVER) bit
    let sigma = 2f32.ln().sqrt() / (std::f32::consts::TAU * 0.5) * per_bit as f32;
    let half = (3.0 * sigma) as i64;
    let g: Vec<f32> = (-half..=half)
        .map(|k| (-((k * k) as f32) / (2.0 * sigma * sigma)).exp())
        .collect();
    let norm: f32 = g.iter().sum();
    let n = bits.len() * per_bit;
    let mut phase = 0f32;
    let mut out = vec![C32::new(1.0, 0.0)];
    for i in 0..n {
        let f: f32 = g
            .iter()
            .enumerate()
            .map(|(j, gk)| {
                let at = i as i64 + j as i64 - half;
                if at >= 0 && (at as usize) < n {
                    bits[at as usize / per_bit] * gk
                } else {
                    0.0
                }
            })
            .sum::<f32>()
            / norm;
        phase += std::f32::consts::FRAC_PI_2 * f / per_bit as f32;
        if (i + 1) % OVER == 0 {
            out.push(C32::from_polar(1.0, phase));
        }
    }
    out
}

fn sign(word: u64, bit: usize) -> f32 {
    if (word >> bit) & 1 == 1 { 1.0 } else { -1.0 }
}

impl BleReceiver {
    pub fn new(channel: u8) -> Self {
        // Windowed-sinc low-pass at 20 MS/s. A packet is about 1 MHz wide; ±650 kHz leaves room
        // for transmitters up to 100 kHz off and keeps out the noise and Wi-Fi beside it.
        let mut taps = [0f32; FIR_TAPS];
        let fc = 0.65e6 / 20e6;
        let m = (FIR_TAPS - 1) as f64 / 2.0;
        for (i, t) in taps.iter_mut().enumerate() {
            let x = i as f64 - m; // never 0: the number of taps is even
            let sinc = (std::f64::consts::TAU * fc * x).sin() / (std::f64::consts::PI * x);
            let w = 0.54 - 0.46 * (std::f64::consts::TAU * i as f64 / (FIR_TAPS - 1) as f64).cos();
            *t = (sinc * w) as f32;
        }
        let g: f32 = taps.iter().sum();
        for t in taps.iter_mut() {
            *t /= g;
        }
        let sync: Vec<f32> = (0..SYNC_LEN).map(|j| sign(SYNC_BITS, j)).collect();
        let patterns = (0..1u64 << WINDOW)
            .map(|p| {
                let bits: Vec<f32> = (0..WINDOW).map(|j| sign(p, j)).collect();
                waveform(&bits).try_into().expect("window length")
            })
            .collect();
        Self {
            channel,
            taps,
            hist_re: [0.0; 2 * FIR_TAPS],
            hist_im: [0.0; 2 * FIR_TAPS],
            hpos: 0,
            mix: 0,
            dec: 0,
            z: vec![C32::new(0.0, 0.0); HISTORY],
            v: vec![0.0; HISTORY],
            base: 0,
            next: HISTORY,
            corr: Vec::new(),
            sync_ref: waveform(&sync),
            patterns,
            noise: 0.0,
            t: 0,
        }
    }

    /// Noise floor in the packet filter's 1.3 MHz, dBFS.
    pub fn noise_db(&self) -> f32 {
        10.0 * self.noise.max(1e-10).log10()
    }

    /// Processes a block of 20 MS/s samples (hardware tuned [`TUNE_OFFSET`] below the channel).
    pub fn process(&mut self, x: &[C32], out: &mut Vec<BlePacket>) {
        self.t += x.len() as u64;
        let first = self.z.len();
        for &s in x {
            // mix down by fs/4: multiply by e^(-jπn/2) = 1, -j, -1, +j
            let m = match self.mix {
                0 => s,
                1 => C32::new(s.im, -s.re),
                2 => -s,
                _ => C32::new(-s.im, s.re),
            };
            self.mix = (self.mix + 1) & 3;
            for at in [self.hpos, self.hpos + FIR_TAPS] {
                self.hist_re[at] = m.re;
                self.hist_im[at] = m.im;
            }
            self.hpos = (self.hpos + 1) % FIR_TAPS;
            self.dec += 1;
            if self.dec < 5 {
                continue;
            }
            self.dec = 0;
            let y = C32::new(
                dot(&self.taps, &self.hist_re[self.hpos..]),
                dot(&self.taps, &self.hist_im[self.hpos..]),
            );
            let q = y * self.z[self.z.len() - SPS].conj();
            self.z.push(y);
            self.v.push(q.im);
        }
        self.track_noise(first);
        self.search(out);
    }

    /// Noise floor: a low percentile of the power in 16 µs pieces, so packets don't count.
    fn track_noise(&mut self, first: usize) {
        let mut p: Vec<f32> = self.z[first..]
            .chunks_exact(64)
            .map(|c| c.iter().map(|z| z.norm_sqr()).sum::<f32>() / 64.0)
            .collect();
        if p.len() < 16 {
            return;
        }
        let k = p.len() / 4;
        let now = *p.select_nth_unstable_by(k, f32::total_cmp).1;
        self.noise = if self.noise == 0.0 {
            now
        } else {
            self.noise * 0.95 + now * 0.05
        };
    }

    /// Correlates the samples not examined yet with the sync word: `corr[i]` belongs to an access
    /// address ending at `next + i`. 1 is a perfect match.
    fn correlate(&mut self, end: usize) {
        let n0 = self.next;
        self.corr.clear();
        self.corr.resize(end - n0, 0.0);
        for j in 0..SYNC_LEN {
            let from = n0 - SPS * (SYNC_LEN - 1 - j);
            let v = &self.v[from..from + self.corr.len()];
            if sign(SYNC_BITS, j) > 0.0 {
                self.corr.iter_mut().zip(v).for_each(|(c, v)| *c += v);
            } else {
                self.corr.iter_mut().zip(v).for_each(|(c, v)| *c -= v);
            }
        }
        // the energy under the sync word, as a running sum (restarted with every block)
        let span = SYNC_LEN * SPS;
        let mut e: f64 = self.z[n0 - span..n0]
            .iter()
            .map(|z| z.norm_sqr() as f64)
            .sum();
        for (i, c) in self.corr.iter_mut().enumerate() {
            let n = n0 + i;
            e += self.z[n].norm_sqr() as f64 - self.z[n - span].norm_sqr() as f64;
            *c *= SPS as f32 / (e as f32).max(1e-12);
        }
    }

    fn search(&mut self, out: &mut Vec<BlePacket>) {
        let len = self.z.len();
        if len <= self.next + MAX_TAIL {
            return;
        }
        let end = len - MAX_TAIL;
        self.correlate(end);
        let n0 = self.next;
        let corr = std::mem::take(&mut self.corr);
        let mut n = n0;
        while n < end {
            if corr[n - n0] < SYNC_MIN {
                n += 1;
                continue;
            }
            // the best alignment is the highest of the next few
            let last = (n + SPS).min(end);
            let best = (n..last)
                .max_by(|&a, &b| corr[a - n0].total_cmp(&corr[b - n0]))
                .unwrap_or(n);
            let mut pkt = self.decode(best);
            if !pkt.as_ref().is_some_and(|p| p.crc_ok) {
                for m in [best - 1, best + 1] {
                    if let Some(p) = self.decode(m).filter(|p| p.crc_ok) {
                        pkt = Some(p);
                        break;
                    }
                }
            }
            n = best + SPS;
            if let Some(p) = pkt {
                if p.crc_ok {
                    n = best + (2 + p.payload.len() + 3) * 8 * SPS;
                    out.push(p);
                } else if self.sync_errors(best) <= 1 {
                    // certainly a packet; a stronger one may start inside it, so go on from here
                    out.push(p);
                }
            }
        }
        self.corr = corr;
        self.next = n;
        let keep_from = self.next.min(len) - HISTORY;
        self.z.drain(..keep_from);
        self.v.drain(..keep_from);
        self.base += keep_from as u64;
        self.next -= keep_from;
    }

    /// Wrong bits in the 40-bit sync word whose last bit ends at sample `n`.
    fn sync_errors(&self, n: usize) -> usize {
        (0..SYNC_LEN)
            .filter(|&j| self.v[n - SPS * (SYNC_LEN - 1 - j)] * sign(SYNC_BITS, j) <= 0.0)
            .count()
    }

    /// Phase advance per sample caused by the frequency error, from the known sync word that ends
    /// at sample `n`.
    fn frequency_error(&self, n: usize) -> f32 {
        let start = n - SYNC_LEN * SPS;
        let w: Vec<C32> = self
            .sync_ref
            .iter()
            .zip(&self.z[start..=n])
            .map(|(r, z)| z * r.conj())
            .collect();
        let turn = |lag: usize, step: f32| {
            let s: C32 = w[lag..]
                .iter()
                .zip(&w)
                .map(|(a, b)| a * b.conj())
                .sum::<C32>()
                * C32::from_polar(1.0, -step * lag as f32);
            s.arg() / lag as f32
        };
        // short lag: unambiguous up to ±500 kHz; long lag: precise
        let coarse = turn(4, 0.0);
        coarse + turn(32, coarse)
    }

    /// Decodes the packet whose access address ends at sample `n` (a bit edge).
    fn decode(&self, n: usize) -> Option<BlePacket> {
        let step = self.frequency_error(n);
        let mut bits = BitReader {
            rx: self,
            edge: n,
            step,
        };
        let mut soft: Vec<f32> = Vec::with_capacity(400);
        let mut air: Vec<u8> = Vec::with_capacity(48);
        let mut read = |count: usize, air: &mut Vec<u8>, soft: &mut Vec<f32>| {
            for _ in 0..count {
                let mut b = 0u8;
                for k in 0..8 {
                    let m = bits.bit(soft.len());
                    b |= ((m > 0.0) as u8) << k;
                    soft.push(m.abs());
                }
                air.push(b);
            }
        };
        read(2, &mut air, &mut soft);
        let len = {
            let mut w = Whitener::new(self.channel);
            w.byte(air[0]);
            w.byte(air[1]) as usize
        };
        if len > MAX_PAYLOAD {
            return None;
        }
        read(len + 3, &mut air, &mut soft);

        let unwhiten = |air: &[u8]| -> Vec<u8> {
            let mut w = Whitener::new(self.channel);
            air.iter().map(|&b| w.byte(b)).collect()
        };
        let good = |b: &[u8]| crc24(&b[..2 + len]) == b[2 + len..];
        let mut bytes = unwhiten(&air);
        let mut crc_ok = good(&bytes);
        let mut fixed = 0;
        if !crc_ok {
            // whitening is an XOR, so a bit flipped on air is the same bit flipped here. The
            // header is left alone: its length has been used already.
            let mut weak: Vec<usize> = (16..soft.len()).collect();
            weak.sort_by(|&a, &b| soft[a].total_cmp(&soft[b]));
            weak.truncate(WEAK_BITS);
            'tries: for (i, &a) in weak.iter().enumerate() {
                for &b in &weak[i..] {
                    let mut t = bytes.clone();
                    t[a / 8] ^= 1 << (a % 8);
                    if b != a {
                        t[b / 8] ^= 1 << (b % 8);
                    }
                    if good(&t) {
                        bytes = t;
                        crc_ok = true;
                        fixed = 1 + (b != a) as u8;
                        break 'tries;
                    }
                }
            }
        }
        let span = &self.z[n - SYNC_LEN * SPS..n + soft.len() * SPS];
        let power = span.iter().map(|z| z.norm_sqr()).sum::<f32>() / span.len() as f32;
        Some(BlePacket {
            t: (self.base + n as u64) * 5,
            channel: self.channel,
            header: bytes[0],
            payload: bytes[2..2 + len].to_vec(),
            crc_ok,
            fixed,
            rssi_db: 10.0 * power.max(1e-20).log10(),
            cfo_hz: step * RATE as f32 / std::f32::consts::TAU,
        })
    }
}

fn dot(a: &[f32; FIR_TAPS], b: &[f32]) -> f32 {
    let mut acc = [0f32; 8];
    for (a, b) in a.chunks_exact(8).zip(b.chunks_exact(8)) {
        for k in 0..8 {
            acc[k] += a[k] * b[k];
        }
    }
    acc.iter().sum()
}

/// Decides the bits after a sync word one by one. Each decision compares five bits' worth of
/// signal with the ideal waveform of all 32 patterns, without needing the carrier's phase, and
/// takes the middle bit of the best match. That is several dB better than looking at the frequency of
/// one bit at a time, because a bit's waveform is smeared over its neighbours.
struct BitReader<'a> {
    rx: &'a BleReceiver,
    edge: usize,
    step: f32,
}

impl BitReader<'_> {
    /// Bit `q` after the access address: positive for a 1, larger = more certain.
    fn bit(&mut self, q: usize) -> f32 {
        let from = self.edge + SPS * q - SPS * (WINDOW / 2);
        let mut x = [C32::new(0.0, 0.0); WINDOW_LEN];
        let turn = C32::from_polar(1.0, -self.step);
        let mut r = C32::new(1.0, 0.0);
        for (x, z) in x.iter_mut().zip(&self.rx.z[from..from + WINDOW_LEN]) {
            *x = z * r;
            r *= turn;
        }
        let mut best = [0f32; 2];
        for (p, w) in self.rx.patterns.iter().enumerate() {
            let s: C32 = x.iter().zip(w).map(|(x, w)| x * w.conj()).sum();
            let b = &mut best[(p >> (WINDOW / 2)) & 1];
            *b = b.max(s.norm());
        }
        best[1] - best[0]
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
    /// what kind of device or message this is, where the data tells
    pub what: Option<&'static str>,
    pub flags: Option<u8>,
    /// ADV_EXT_IND: where the actual advertisement is sent
    pub aux: Option<AuxPtr>,
}

/// Pointer from an ADV_EXT_IND to the packet with the data, on one of the 37 other channels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AuxPtr {
    pub channel: u8,
    /// "1M", "2M" or "coded"
    pub phy: &'static str,
}

/// Reads an extended advertising header (ADV_EXT_IND).
fn parse_extended(b: &[u8], a: &mut AdvInfo) {
    let Some(&first) = b.first() else { return };
    let Some(h) = b.get(1..1 + (first & 0x3F) as usize) else {
        return;
    };
    let Some(&flags) = h.first() else { return };
    let has = |bit: u8| flags & (1 << bit) != 0;
    let mut at = 1;
    if has(0) {
        a.adv_addr = addr_at(h, at);
        at += 6;
    }
    if has(1) {
        a.peer_addr = addr_at(h, at);
        at += 6;
    }
    // CTE info, advertising data info
    at += has(2) as usize + 2 * has(3) as usize;
    if has(4) {
        if let Some(p) = h.get(at..at + 3) {
            a.aux = Some(AuxPtr {
                channel: p[0] & 0x3F,
                phy: ["1M", "2M", "coded"]
                    .get((p[2] >> 5) as usize)
                    .unwrap_or(&"?"),
            });
        }
        at += 3;
    }
    at += 18 * has(5) as usize; // SyncInfo
    if has(6) {
        a.tx_power = h.get(at).map(|&v| v as i8);
    }
}

/// What manufacturer data says about its sender. The formats are the makers' own; the meanings
/// come from published analyses (Apple) and documentation (Microsoft MS-CDP, Swift Pair).
fn manufacturer_kind(company: u16, d: &[u8]) -> Option<&'static str> {
    match (company, *d.first()?) {
        (0x004C, 0x02) if d.get(1) == Some(&0x15) => Some("iBeacon"),
        (0x004C, 0x05) => Some("AirDrop"),
        (0x004C, 0x06) => Some("HomeKit accessory"),
        (0x004C, 0x07) => Some("AirPods / Beats"),
        (0x004C, 0x09) => Some("AirPlay receiver"),
        (0x004C, 0x0C | 0x0F | 0x10) => Some("iPhone / iPad / Mac / Watch"),
        (0x004C, 0x12) => Some("Find My tag or device"),
        (0x0006, 0x01) => Some(match d.get(1)? & 0x1F {
            1 => "Xbox",
            8 => "Android phone with Microsoft apps",
            9 => "Windows desktop",
            14 => "Surface Hub",
            15 => "Windows laptop",
            16 => "Windows tablet",
            _ => "Windows device",
        }),
        (0x0006, 0x03) => Some("Swift Pair accessory"),
        _ => None,
    }
}

/// What a service UUID says about its sender.
fn service_kind(uuid: u16) -> Option<&'static str> {
    Some(match uuid {
        0x180D => "Heart rate sensor",
        0x1812 => "Keyboard / mouse / remote",
        0x181A => "Environment sensor",
        0xFCB2 => "Tracker away from its owner",
        0xFCD2 => "BTHome sensor",
        0xFD5A => "Samsung SmartTag",
        0xFD6F => "Exposure notification",
        0xFE2C => "Fast Pair accessory",
        0xFEAA => "Eddystone beacon",
        0xFEED => "Tile tracker",
        0xFEF3 => "Android phone (Nearby)",
        0xFFF6 => "Matter device",
        _ => return None,
    })
}

/// What kind of address this is, as a letter for the table and in words.
pub fn addr_kind(addr: &[u8; 6], random: bool) -> (&'static str, &'static str) {
    if !random {
        return ("P", "Public address: fixed, its first half tells the maker");
    }
    match addr[0] >> 6 {
        3 => (
            "S",
            "Static random address: the same at least until the device restarts",
        ),
        1 => (
            "R",
            "Private address: changes every 15 minutes or so; only paired devices recognise it",
        ),
        0 => (
            "N",
            "Private address that nobody can recognise; changes regularly",
        ),
        _ => ("?", "Random address of an undefined kind"),
    }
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
        7 => {
            parse_extended(b, &mut a);
            None
        }
        _ => None,
    };
    let Some(mut i) = data_at else { return a };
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
            0xFF if v.len() >= 2 => {
                let c = u16::from_le_bytes([v[0], v[1]]);
                a.company = Some(c);
                a.what = manufacturer_kind(c, &v[2..]);
            }
            _ => {}
        }
        i += 1 + len;
    }
    a.what = a.what.or(a.uuids16.iter().find_map(|&u| service_kind(u)));
    a
}

/// Finds a number in one of the tables in `data/`.
fn lookup(table: &'static str, id: u16) -> Option<&'static str> {
    let key = format!("{id:04X}");
    table
        .lines()
        .find_map(|l| l.strip_prefix(key.as_str())?.strip_prefix('\t'))
}

/// Company behind a Bluetooth SIG company identifier.
pub fn company_name(id: u16) -> Option<&'static str> {
    lookup(include_str!("data/bt_companies.tsv"), id)
}

/// Name of a 16-bit service UUID; for a company's own service that is the company.
pub fn service_name(u: u16) -> Option<&'static str> {
    lookup(include_str!("data/bt_services.tsv"), u)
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
    fn says_what_a_device_is() {
        let adv = |kind: u8, payload: &[u8]| {
            parse_adv(&BlePacket {
                t: 0,
                channel: 37,
                header: kind,
                payload: payload.to_vec(),
                crc_ok: true,
                fixed: 0,
                rssi_db: 0.0,
                cfo_hz: 0.0,
            })
        };
        let a = adv(0, &[1, 2, 3, 4, 5, 6, 5, 0xFF, 0x4C, 0, 0x12, 0]);
        assert_eq!(a.what, Some("Find My tag or device"));
        assert_eq!(a.company.and_then(company_name), Some("Apple"));
        let a = adv(0, &[1, 2, 3, 4, 5, 6, 4, 0x16, 0x5A, 0xFD, 0]);
        assert_eq!(a.what, Some("Samsung SmartTag"));
        assert_eq!(service_name(0x180F), Some("Battery"));
        assert_eq!(company_name(0xFFFE), None);
        // extended: ADI and a pointer to channel 11 on the 2M PHY, then TX power −4 dBm
        let a = adv(7, &[7, 0x58, 0x34, 0x12, 11, 0x20, 0x20, 0xFC]);
        assert_eq!(
            a.aux,
            Some(AuxPtr {
                channel: 11,
                phy: "2M"
            })
        );
        assert_eq!((a.tx_power, a.adv_addr), (Some(-4), None));
        assert_eq!(adv(7, &[9, 0x10]), AdvInfo::default(), "cut short");
        assert_eq!(addr_kind(&[0xC1, 0, 0, 0, 0, 0], true).0, "S");
        assert_eq!(addr_kind(&[0x41, 0, 0, 0, 0, 0], true).0, "R");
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

    /// Share of packets decoded against signal strength. The SNR is in the full 20 MHz: in the
    /// 1 MHz a packet occupies it is 13 dB more.
    #[test]
    #[ignore]
    fn sensitivity() {
        let pdu = super::tests::adv_pdu([0xC0, 1, 2, 3, 4, 5], "Some device");
        for cfo in [0.0, 60e3] {
            for snr in [-10.0, -8.0, -7.0, -6.0, -5.0, -4.0, -3.0, -2.0, 0.0, 3.0] {
                let n = 200;
                let mut rx = super::BleReceiver::new(37);
                let mut out = Vec::new();
                for i in 0..n {
                    let x = super::tests::ble_signal(&pdu, 37, cfo, snr, 77 + 1000 * i);
                    rx.process(&x, &mut out);
                }
                rx.process(&vec![super::C32::new(0.0, 0.0); 40_000], &mut out);
                let ok = out.iter().filter(|p| p.crc_ok).count();
                eprintln!(
                    "cfo {:3.0} kHz  SNR {:5.1} dB (1 MHz: {:4.1})  {:5.1} %  bad {}",
                    cfo / 1e3,
                    snr,
                    snr + 13.0,
                    100.0 * ok as f64 / n as f64,
                    out.len() - ok
                );
            }
        }
    }
}
