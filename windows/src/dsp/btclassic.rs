//! Classic Bluetooth (BR/EDR) detector, for IQ at 20 MS/s (HackRF).
//!
//! Classic Bluetooth connections ("piconets") hop over 79 channels of 1 MHz, 1600 times a second.
//! That can't be followed with a HackRF, but every packet starts with an access code made from
//! the lower 24 address bits (LAP) of the piconet's master, sent in the clear. Watching 20 of the
//! 79 channels at once catches about a quarter of the packets: plenty to list the active piconets.
//!
//! Chain: 20-branch polyphase filter bank (1 MHz channels, 2 MS/s each) → power bursts per
//! channel → at the start of each burst, frequency discrimination and a search for a valid sync
//! word → LAP → 18-bit packet header (rate-1/3 code).
//!
//! The header is whitened with the master's clock and its checksum is seeded with 8 more address
//! bits (UAP). [`Piconet`] tries all 64 clock phases and looks for the one that gives the same UAP
//! for every packet; then the packet types can be read too. The rest of the address, the
//! device's name and the (encrypted) contents can't be had this way.

use super::C32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// Number of 1 MHz channels received at once.
pub const CHANNELS: usize = 20;
/// 20 MS/s in, one output sample per channel for every 10 in.
const HOP: usize = 10;
const TAPS: usize = 5 * CHANNELS;
/// Hops the filter bank handles together.
const BATCH: usize = 32;
/// Channel sample rate, per microsecond (and per bit).
const SPS: usize = 2;
/// Bits needed from a burst's start: preamble 4, sync word 64, trailer 4, header 54.
const NEED_BITS: usize = 126;
/// Bursts longer than the longest packet (5 slots) are cut off here, samples.
const MAX_BURST: usize = 3200 * SPS;
/// How far over the noise a burst must be (power ratio, 9 dB).
const BURST_RATIO: f32 = 8.0;
/// The sync word is looked for in this many bits after the detected start of a burst.
const START_SLACK: usize = 14;

/// LAP of the general inquiry ("which devices are there?").
pub const LAP_INQUIRY: u32 = 0x9E8B33;
/// LAP of the limited inquiry.
pub const LAP_INQUIRY_LIMITED: u32 = 0x9E8B00;

const PN: u64 = 0x8384_8D96_BBCC_54FC;
/// Generator of the (64,30) block code.
const GENERATOR: u64 = 0o260534236651;

/// Remainder of the 64-bit word divided by the code's generator: 0 for a code word.
fn syndrome(mut w: u64) -> u64 {
    for i in (34..64).rev() {
        if (w >> i) & 1 == 1 {
            w ^= GENERATOR << (i - 34);
        }
    }
    w
}

/// The 64-bit sync word of a LAP; bit 0 is sent first.
pub fn sync_word(lap: u32) -> u64 {
    let barker: u64 = if lap >> 23 & 1 == 1 {
        0b010011
    } else {
        0b101100
    };
    let info = (((lap as u64 & 0xFF_FFFF) | (barker << 24)) << 34) ^ (PN & !((1 << 34) - 1));
    (info | syndrome(info)) ^ PN
}

/// LAP of a received sync word with at most one wrong bit.
fn lap_of(word: u64) -> Option<(u32, u8)> {
    let barker_ok = |w: u64| {
        let lap_msb = (w >> 57) & 1;
        (w >> 58) == if lap_msb == 1 { 0b010011 } else { 0b101100 }
    };
    let s = syndrome(word ^ PN);
    let (w, errors) = if s == 0 {
        (word, 0)
    } else {
        let bit = (0..64).find(|&i| syndrome(1 << i) == s)?;
        (word ^ (1 << bit), 1)
    };
    barker_ok(w).then_some((((w >> 34) & 0xFF_FFFF) as u32, errors))
}

#[derive(Clone, Debug)]
pub struct ClassicPacket {
    /// start of the sync word, µs since the receiver's creation
    pub t_us: f64,
    /// channel in the receiver's band: 0–19, lowest frequency first
    pub channel: usize,
    pub lap: u32,
    /// the 18 header bits as sent (whitened), bit 0 first; None for an ID packet, which is an
    /// access code alone, or if the burst ended early
    pub header: Option<u32>,
    pub rssi_db: f32,
    pub dur_us: f32,
}

pub struct ClassicReceiver {
    taps: [f32; TAPS],
    fft: Arc<dyn Fft<f32>>,
    scratch: Vec<C32>,
    /// input not yet used by the filter bank
    x: Vec<C32>,
    /// hops done, for the filter bank's alternating sign and the time
    hops: u64,
    /// samples of each channel, from hop `base` on
    y: Vec<Vec<C32>>,
    base: [u64; CHANNELS],
    noise: [f32; CHANNELS],
    /// LAPs seen without errors: their sync words are accepted with more errors
    known: Vec<(u32, u64)>,
}

impl ClassicReceiver {
    pub fn new() -> Self {
        let mut taps = [0f32; TAPS];
        let fc = 0.55 / 20.0;
        let m = (TAPS - 1) as f64 / 2.0;
        for (i, t) in taps.iter_mut().enumerate() {
            let x = i as f64 - m;
            let w = 0.54 - 0.46 * (std::f64::consts::TAU * i as f64 / (TAPS - 1) as f64).cos();
            *t = ((std::f64::consts::TAU * fc * x).sin() / (std::f64::consts::PI * x) * w) as f32;
        }
        let g: f32 = taps.iter().sum();
        taps.iter_mut().for_each(|t| *t /= g);
        let fft = FftPlanner::new().plan_fft_forward(CHANNELS);
        Self {
            taps,
            scratch: vec![C32::new(0.0, 0.0); fft.get_inplace_scratch_len()],
            fft,
            x: Vec::new(),
            hops: 0,
            y: vec![Vec::new(); CHANNELS],
            base: [0; CHANNELS],
            noise: [0.0; CHANNELS],
            known: Vec::new(),
        }
    }

    /// Frequency of a channel relative to the hardware frequency, MHz (−10…+9).
    pub const fn offset_mhz(channel: usize) -> i32 {
        channel as i32 - (CHANNELS / 2) as i32
    }

    /// Splits 20 MS/s samples into the channels.
    fn filter_bank(&mut self, x: &[C32]) {
        self.x.extend_from_slice(x);
        let hops = (self.x.len() + HOP).saturating_sub(TAPS) / HOP;
        let at = hops * HOP;
        for y in &mut self.y {
            y.reserve(hops);
        }
        // Fold the windowed samples of each hop onto 20 points: the FFT of that is one sample per
        // channel. Some hops go through each step together: faster, and still inside the cache.
        let mut f = [C32::new(0.0, 0.0); BATCH * CHANNELS];
        for first in (0..hops).step_by(BATCH) {
            let n = BATCH.min(hops - first);
            for (hop, f) in f.chunks_exact_mut(CHANNELS).take(n).enumerate() {
                let w: &[C32; TAPS] = self.x[(first + hop) * HOP..][..TAPS].try_into().unwrap();
                for (i, f) in f.iter_mut().enumerate() {
                    let (mut re, mut im) = (0.0, 0.0);
                    for k in 0..TAPS / CHANNELS {
                        let h = self.taps[i + k * CHANNELS];
                        re += w[i + k * CHANNELS].re * h;
                        im += w[i + k * CHANNELS].im * h;
                    }
                    *f = C32::new(re, im);
                }
            }
            let f = &mut f[..n * CHANNELS];
            self.fft.process_with_scratch(f, &mut self.scratch);
            // each hop is half an FFT length: odd bins turn by 180° per hop
            for (hop, f) in f.chunks_exact_mut(CHANNELS).enumerate() {
                if (self.hops + (first + hop) as u64) & 1 == 1 {
                    f.iter_mut().skip(1).step_by(2).for_each(|v| *v = -*v);
                }
            }
            for k in 0..CHANNELS {
                self.y[(k + CHANNELS / 2) % CHANNELS]
                    .extend((0..n).map(|hop| f[hop * CHANNELS + k]));
            }
        }
        self.hops += hops as u64;
        self.x.drain(..at);
    }

    /// Processes 20 MS/s samples and appends the packets found.
    pub fn process(&mut self, x: &[C32], out: &mut Vec<ClassicPacket>) {
        self.filter_bank(x);
        let from = out.len();
        for ch in 0..CHANNELS {
            self.scan_channel(ch, out);
        }
        // a strong packet is also heard on the channels beside its own: keep the strongest
        let mut found = out.split_off(from);
        found.sort_by(|a, b| b.rssi_db.total_cmp(&a.rssi_db));
        for p in found {
            let copy = |q: &ClassicPacket| q.lap == p.lap && (q.t_us - p.t_us).abs() < 30.0;
            if !out[from..].iter().any(copy) {
                out.push(p);
            }
        }
        out[from..].sort_by(|a, b| a.t_us.total_cmp(&b.t_us));
    }

    fn scan_channel(&mut self, ch: usize, out: &mut Vec<ClassicPacket>) {
        const AVG: usize = 8;
        let y = std::mem::take(&mut self.y[ch]);
        // power in 4 µs steps
        let p: Vec<f32> = y
            .chunks_exact(AVG)
            .map(|c| c.iter().map(|v| v.norm_sqr()).sum::<f32>() / AVG as f32)
            .collect();
        if p.len() >= 40 {
            let mut s = p.clone();
            let k = s.len() / 4;
            let now = *s.select_nth_unstable_by(k, f32::total_cmp).1;
            self.noise[ch] = if self.noise[ch] == 0.0 {
                now
            } else {
                self.noise[ch] * 0.9 + now * 0.1
            };
        }
        let limit = self.noise[ch].max(1e-12) * BURST_RATIO;
        let mut i = 1;
        let mut keep = p.len().saturating_sub(1);
        while i < p.len() {
            if p[i] < limit || p[i - 1] >= limit {
                i += 1;
                continue;
            }
            let mut e = i;
            while e < p.len() && p[e] >= limit && (e - i) * AVG < MAX_BURST {
                e += 1;
            }
            if e == p.len() {
                // goes on in the next block
                keep = i - 1;
                break;
            }
            if let Some(pkt) = self.burst(ch, &y, (i - 1) * AVG, e * AVG) {
                out.push(pkt);
            }
            i = e.max(i + 1);
        }
        let mut y = y;
        y.drain(..keep * AVG);
        self.base[ch] += (keep * AVG) as u64;
        self.y[ch] = y;
    }

    /// Looks for an access code at the start of the burst `y[from..to]`.
    fn burst(&mut self, ch: usize, y: &[C32], from: usize, to: usize) -> Option<ClassicPacket> {
        // an access code alone lasts 68 µs
        if to - from < 60 * SPS {
            return None;
        }
        let end = (from + (START_SLACK + NEED_BITS + 2) * SPS).min(y.len());
        // twice the rate by averaging neighbours, for finer bit timing
        const FINE: usize = 2 * SPS;
        let mut z = Vec::with_capacity(2 * (end - from));
        for w in y[from..end].windows(2) {
            z.push(w[0]);
            z.push((w[0] + w[1]) * 0.5);
        }
        // phase advance over one bit
        let v: Vec<f32> = z
            .windows(FINE + 1)
            .map(|w| (w[FINE] * w[0].conj()).arg())
            .collect();
        let mut best: Option<(u32, usize, u32, f32)> = None; // errors, start, LAP, offset
        for s in 0..START_SLACK * FINE {
            if s + 64 * FINE > v.len() {
                break;
            }
            let at = |b: usize| v[s + b * FINE];
            // Sync words hold about as many ones as zeros, so their mean is the frequency error
            let c = (0..64).map(at).sum::<f32>() / 64.0;
            let word = (0..64).fold(0u64, |w, b| w | (((at(b) > c) as u64) << b));
            let hit = match lap_of(word) {
                Some((lap, e)) => Some((e as u32, lap)),
                None => self
                    .known
                    .iter()
                    .map(|&(lap, sync)| ((sync ^ word).count_ones(), lap))
                    .min()
                    .filter(|h| h.0 <= 7),
            };
            if let Some((e, lap)) = hit {
                if best.is_none_or(|b| e < b.0) {
                    best = Some((e, s, lap, c));
                }
            }
        }
        let (errors, s, lap, c) = best?;
        if errors == 0 && !self.known.iter().any(|k| k.0 == lap) {
            if self.known.len() >= 64 {
                self.known.remove(0);
            }
            self.known.push((lap, sync_word(lap)));
        }
        // header: each bit three times, after the 4 trailer bits
        let long_enough = to - from >= 100 * SPS && s + NEED_BITS * FINE - 4 * FINE <= v.len();
        let header = long_enough.then(|| {
            (0..18).fold(0u32, |h, b| {
                let m: f32 = (0..3).map(|r| v[s + (68 + 3 * b + r) * FINE] - c).sum();
                h | ((m > 0.0) as u32) << b
            })
        });
        let span = &y[from + AVG_SKIP..to - AVG_SKIP];
        let power = span.iter().map(|v| v.norm_sqr()).sum::<f32>() / span.len() as f32;
        Some(ClassicPacket {
            t_us: (self.base[ch] + from as u64) as f64 / SPS as f64 + s as f64 / FINE as f64,
            channel: ch,
            lap,
            header,
            rssi_db: 10.0 * power.max(1e-20).log10(),
            dur_us: (to - from) as f32 / SPS as f32,
        })
    }
}

/// Samples left out at both ends of a burst when measuring its power.
const AVG_SKIP: usize = 16;

/// Whitening sequence of a header sent at clock phase `clk` (CLK6–1), bit 0 first.
fn header_whitening(clk: u8) -> u32 {
    // x^7 + x^4 + 1; positions 0–5 = CLK1–CLK6, position 6 = 1
    let mut r = [0u8; 7];
    for (i, r) in r.iter_mut().enumerate().take(6) {
        *r = (clk >> i) & 1;
    }
    r[6] = 1;
    let mut out = 0;
    for b in 0..18 {
        let o = r[6];
        out |= (o as u32) << b;
        r = [o, r[0], r[1], r[2], r[3] ^ o, r[4], r[5]];
    }
    out
}

/// Header checksum of the 10 information bits, for a UAP. Bit 0 is sent first.
#[cfg(test)]
fn hec(data: u32, uap: u8) -> u8 {
    // g(D) = D^8 + D^7 + D^5 + D^2 + D + 1; the register's top bit is sent first
    let mut r = uap;
    for b in 0..10 {
        let fb = (r >> 7) ^ ((data >> b) & 1) as u8;
        r = (r << 1) ^ if fb & 1 == 1 { 0xA7 } else { 0 };
    }
    r.reverse_bits()
}

/// The UAP that gives this checksum: the header checksum's shift register run backwards.
fn uap_of(data: u32, check: u8) -> u8 {
    let mut r = check.reverse_bits();
    for b in (0..10).rev() {
        // bit 0 of the register is the feedback itself
        let fb = r & 1;
        if fb == 1 {
            r ^= 0xA7;
        }
        r = (r >> 1) | ((fb ^ ((data >> b) & 1) as u8) << 7);
    }
    r
}

/// Names of the packet types. Several share a code; the connection's kind decides which.
pub fn type_name(kind: u8) -> &'static str {
    [
        "NULL",
        "POLL",
        "FHS",
        "DM1",
        "DH1/2-DH1",
        "HV1",
        "HV2/2-EV3",
        "HV3/EV3/3-EV3",
        "DV/3-DH1",
        "AUX1",
        "DM3/2-DH3",
        "DH3/3-DH3",
        "EV4/2-EV5",
        "EV5/3-EV5",
        "DM5/2-DH5",
        "DH5/3-DH5",
    ][kind as usize & 15]
}

/// Packet type of a clear header.
fn packet_type(data: u32) -> u8 {
    ((data >> 3) & 15) as u8
}

/// Bursts shorter than this, as measured, are access code and header without payload (126 µs); the
/// shortest packet with a payload is 171 µs.
pub const BARE_US: f32 = 158.0;

/// Can a packet of this type last this long? NULL and POLL are access code and header alone,
/// 126 µs; the others have a payload of up to 1, 3 (types 10–13) or 5 slots.
fn plausible(kind: u8, dur_us: f32) -> bool {
    match kind {
        0 | 1 => dur_us < BARE_US,
        2 => (340.0..400.0).contains(&dur_us),
        3..=9 => (BARE_US..420.0).contains(&dur_us),
        10..=13 => (BARE_US..1700.0).contains(&dur_us),
        _ => dur_us >= BARE_US,
    }
}

/// One possible clock phase of a piconet.
#[derive(Clone, Copy, Debug)]
struct Phase {
    /// CLK6–1 at the reference packet
    clk: u8,
    uap: u8,
    /// packets whose checksum gave the same UAP
    hits: u32,
    /// of these, packets whose type goes with their length
    fits: u32,
}

/// What is known about one piconet, from its packets.
#[derive(Clone, Debug)]
pub struct Piconet {
    pub packets: u64,
    phases: Vec<Phase>,
    /// time of the reference packet, µs; kept near the latest one so clock drift doesn't add up
    ref_us: f64,
    /// packets in a row that the best phase did not fit
    misses: u32,
    found: Option<u8>,
}

impl Piconet {
    pub fn new() -> Self {
        Self {
            packets: 0,
            phases: Vec::new(),
            ref_us: 0.0,
            misses: 0,
            found: None,
        }
    }

    /// Adds a packet. Returns its type (see [`type_name`]) once the clock phase is known.
    pub fn add(&mut self, p: &ClassicPacket) -> Option<u8> {
        self.packets += 1;
        let h = p.header?;
        let read = |clk: u8| {
            let h = h ^ header_whitening(clk);
            (h & 0x3FF, (h >> 10) as u8)
        };
        // slots of 625 µs since the reference packet
        let slots = ((p.t_us - self.ref_us) / 625.0).round();
        // after a long silence, or when nothing fits, start again
        if self.phases.is_empty() || p.t_us - self.ref_us > 5e6 {
            self.phases = (0..64)
                .map(|clk| {
                    let (data, check) = read(clk);
                    Phase {
                        clk,
                        uap: uap_of(data, check),
                        hits: 1,
                        fits: 0,
                    }
                })
                .collect();
            self.ref_us = p.t_us;
            self.misses = 0;
            return None;
        }
        let step = (slots as i64).rem_euclid(64) as u8;
        for f in &mut self.phases {
            f.clk = (f.clk + step) & 63;
            let (data, check) = read(f.clk);
            if uap_of(data, check) == f.uap {
                f.hits += 1;
                f.fits += plausible(packet_type(data), p.dur_us) as u32;
            }
        }
        self.ref_us = p.t_us;
        self.phases
            .sort_by_key(|f| std::cmp::Reverse((f.fits, f.hits)));
        // Several misses in a row: the first header was damaged, so every phase started from a wrong
        // UAP, or samples were lost and the slots no longer add up. Start again.
        let (data, check) = read(self.phases[0].clk);
        if uap_of(data, check) == self.phases[0].uap {
            self.misses = 0;
        } else {
            self.misses += 1;
            if self.misses >= 6 {
                self.phases.clear();
                self.misses = 0;
            }
            return None;
        }
        if !self.locked() {
            return None;
        }
        self.found = Some(self.phases[0].uap);
        Some(packet_type(data))
    }

    /// Address bits 24–31, once known.
    pub fn uap(&self) -> Option<u8> {
        self.found
    }

    /// Does one clock phase stand out?
    ///
    /// The checksum alone can't tell: checksum and whitening are both linear, so the phase 32 slots
    /// away from the right one always passes too, and on an idle link, polled in the same slot of
    /// the cycle every time, all phases do. Each gives other packet types, though (POLL and DM1 swap
    /// places, for example), and those have to go with the packets' lengths.
    /// A link that never leaves its slot can stay undecided even so.
    fn locked(&self) -> bool {
        let Some([a, b]) = self.phases.first_chunk::<2>() else {
            return false;
        };
        a.fits >= 6 && a.fits >= b.fits + 4
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;

    #[test]
    fn sync_word_is_a_code_word() {
        // the code word libbtbb starts from (LAP 0)
        assert_eq!(sync_word(0), 0xB000_0002_C782_0E7E);
        for lap in [0u32, LAP_INQUIRY, 0x123456, 0xFFFFFF] {
            let w = sync_word(lap);
            assert_eq!(lap_of(w), Some((lap, 0)));
            assert_eq!(lap_of(w ^ (1 << 40)), Some((lap, 1)));
            assert_eq!(lap_of(w ^ 3), None);
        }
    }

    #[test]
    fn header_checksum() {
        // sample data of the Bluetooth core specification (volume 2, part G)
        for (uap, data, want) in [
            (0x00, 0x123, 0xE1),
            (0x47, 0x123, 0x06),
            (0x00, 0x124, 0x32),
        ] {
            assert_eq!(hec(data, uap), want, "UAP {uap:02X} data {data:03X}");
            assert_eq!(uap_of(data, want), uap);
        }
    }

    /// Packets of one piconet on random channels at 20 MS/s: access code, header, random payload.
    pub fn piconet_signal(lap: u32, uap: u8, clk0: u8, packets: usize, snr_db: f32) -> Vec<C32> {
        let mut seed = 12345u64;
        let mut rnd = move || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 33) as u32
        };
        // 625 µs; an odd number of slots apart, as master and slave take turns
        let slot = 12_500;
        let mut x = vec![C32::new(0.0, 0.0); slot * 3 * (packets + 1)];
        for i in 0..packets {
            let clk = (clk0 as usize + 3 * i) as u8 & 63;
            let sync = sync_word(lap);
            let mut bits: Vec<u8> = Vec::new();
            let first = (sync & 1) as u8;
            bits.extend([first, first ^ 1, first, first ^ 1]);
            bits.extend((0..64).map(|b| ((sync >> b) & 1) as u8));
            let last = (sync >> 63) as u8;
            bits.extend([last ^ 1, last, last ^ 1, last]);
            // LT_ADDR 1; DH1, and every third packet a POLL (header only)
            let poll = i % 3 == 0;
            let data = 1 | (if poll { 1 } else { 4 } << 3) | ((i as u32 & 1) << 8);
            let head = (data | (hec(data, uap) as u32) << 10) ^ header_whitening(clk);
            for b in 0..18 {
                bits.extend([((head >> b) & 1) as u8; 3]);
            }
            bits.extend((0..if poll { 0 } else { 200 }).map(|_| (rnd() & 1) as u8));
            let ch = 2 + rnd() % 16;
            let f0 = (ClassicReceiver::offset_mhz(ch as usize) as f32 + 0.02) / 20.0;
            let (mut ph, mut dev) = (0f32, 0f32);
            for (k, o) in x[slot * 3 * i + 2000..]
                .iter_mut()
                .take(bits.len() * 20)
                .enumerate()
            {
                let b = if bits[k / 20] == 1 { 1.0 } else { -1.0 };
                dev += (b - dev) * 0.15; // roughly the Gaussian filter
                ph += std::f32::consts::TAU * (f0 + dev * 0.16 / 20.0);
                *o = C32::from_polar(0.2, ph % std::f32::consts::TAU);
            }
        }
        let sigma = 0.2 * 10f32.powf(-snr_db / 20.0) / 2f32.sqrt();
        let mut g = || {
            (0..12)
                .map(|_| (rnd() & 0xFFFF) as f32 / 65536.0)
                .sum::<f32>()
                - 6.0
        };
        for v in &mut x {
            *v += C32::new(g() * sigma, g() * sigma);
        }
        x
    }

    #[test]
    fn finds_a_piconet_and_its_uap() {
        let x = piconet_signal(0x3A5C71, 0x5E, 23, 40, 5.0);
        let mut rx = ClassicReceiver::new();
        let mut out = Vec::new();
        for b in x.chunks(131_072) {
            rx.process(b, &mut out);
        }
        assert!(out.len() >= 38, "{} packets", out.len());
        assert!(out.iter().all(|p| p.lap == 0x3A5C71));
        let mut net = Piconet::new();
        let heads: Vec<_> = out.iter().filter_map(|p| net.add(p)).collect();
        assert_eq!(net.uap(), Some(0x5E));
        assert!(heads.len() > 15, "{} headers", heads.len());
        assert!(heads.iter().all(|&kind| kind == 1 || kind == 4));
    }

    #[test]
    fn finds_the_clock_again_after_lost_samples() {
        let mut x = piconet_signal(0x3A5C71, 0x5E, 23, 60, 8.0);
        x.drain(12_500 * 60..12_500 * 60 + 12_500 * 7);
        let mut out = Vec::new();
        ClassicReceiver::new().process(&x, &mut out);
        let mut net = Piconet::new();
        let kinds: Vec<_> = out.iter().map(|p| net.add(p)).collect();
        assert_eq!(net.uap(), Some(0x5E));
        assert!(
            kinds.iter().flatten().all(|&k| k == 1 || k == 4),
            "{kinds:?}"
        );
        assert!(kinds[45..].iter().flatten().count() >= 8, "{kinds:?}");
    }

    #[test]
    fn noise_and_ble_give_nothing() {
        let pdu = crate::dsp::ble::tests::adv_pdu([1, 2, 3, 4, 5, 6], "Not classic");
        let x = crate::dsp::ble::tests::ble_signal(&pdu, 37, 0.0, 15.0, 4);
        let mut rx = ClassicReceiver::new();
        let mut out = Vec::new();
        for _ in 0..20 {
            rx.process(&x, &mut out);
        }
        assert!(out.is_empty(), "{out:?}");
    }

    /// cargo test --release classic_speed -- --ignored --nocapture
    #[test]
    #[ignore]
    fn classic_speed() {
        let x = piconet_signal(0x3A5C71, 0x5E, 23, 530, 8.0);
        let secs = x.len() as f64 / 20e6;
        let mut rx = ClassicReceiver::new();
        let mut out = Vec::new();
        let t0 = std::time::Instant::now();
        for b in x.chunks(131_072) {
            rx.process(b, &mut out);
        }
        let took = t0.elapsed().as_secs_f64();
        eprintln!("load {:.0} %, {} packets", 100.0 * took / secs, out.len());
    }

    /// An idle link: the master polls in the same slot of the 64-slot cycle every time, the slave
    /// answers in the next one. The checksum fits every clock phase then; the types don't.
    #[test]
    fn idle_connection() {
        let (lap, uap) = (0x3A5C71, 0x5E);
        let mut net = Piconet::new();
        let mut kinds = Vec::new();
        for i in 0..40 {
            for (clk, kind) in [(20u8, 1u32), (21, 0)] {
                let data = 1 | kind << 3;
                let slot = i * 64 + clk as i64;
                kinds.extend(net.add(&ClassicPacket {
                    t_us: slot as f64 * 625.0,
                    channel: 3,
                    lap,
                    header: Some((data | (hec(data, uap) as u32) << 10) ^ header_whitening(clk)),
                    rssi_db: -40.0,
                    dur_us: 128.0,
                }));
            }
        }
        // four clock phases fit such a link perfectly, so nothing may be claimed
        assert_eq!(net.uap(), None);
        assert!(kinds.is_empty());
        // polls in other slots settle it
        for i in 0..12 {
            let clk = (20 + 5 * i) as u8 & 63;
            let data = 1 | 1 << 3;
            net.add(&ClassicPacket {
                t_us: (40 * 64 + 20 + 5 * i) as f64 * 625.0,
                channel: 3,
                lap,
                header: Some((data | (hec(data, uap) as u32) << 10) ^ header_whitening(clk)),
                rssi_db: -40.0,
                dur_us: 128.0,
            });
        }
        assert_eq!(net.uap(), Some(uap));
    }

    /// Diagnosis: why are long bursts not recognised? Shows their power at the start and where the
    /// sync word of the busiest piconet is, if anywhere. No addresses.
    #[test]
    #[ignore]
    fn classic_long_bursts() {
        let Ok(path) = std::env::var("RFA_BLE") else {
            return;
        };
        let raw = std::fs::read(path).unwrap();
        let raw = &raw[..raw.len().min(80_000_000)]; // 2 s
        let x: Vec<C32> = raw
            .chunks_exact(2)
            .map(|c| C32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
            .collect();
        let mut out = Vec::new();
        let mut rx = ClassicReceiver::new();
        for b in x.chunks(131_072) {
            rx.process(b, &mut out);
        }
        let mut count = std::collections::HashMap::<u32, u32>::new();
        out.iter()
            .for_each(|p| *count.entry(p.lap).or_default() += 1);
        let lap = *count.iter().max_by_key(|c| c.1).expect("a piconet").0;
        let sync = sync_word(lap);
        // the channels' samples, without the scan
        let mut rx = ClassicReceiver::new();
        rx.noise = [1e9; CHANNELS];
        let mut chans = vec![Vec::new(); CHANNELS];
        for b in x.chunks(131_072) {
            rx.filter_bank(b);
            for (c, y) in chans.iter_mut().zip(&mut rx.y) {
                c.append(y);
            }
        }
        let db = |p: f32| 10.0 * p.max(1e-12).log10();
        let mut shown = 0;
        let mut dist = std::collections::BTreeMap::<u32, u32>::new();
        for (ch, y) in chans.iter().enumerate() {
            let p: Vec<f32> = y
                .chunks_exact(8)
                .map(|c| c.iter().map(|v| v.norm_sqr()).sum::<f32>() / 8.0)
                .collect();
            let mut s = p.clone();
            s.sort_by(f32::total_cmp);
            let (floor, top) = (s[s.len() / 4], s[s.len() * 997 / 1000]);
            let limit = top / 30.0;
            let mut i = 20;
            let mut n_ch = 0;
            while i + 800 < p.len() {
                if p[i] < limit || p[i - 1] >= limit {
                    i += 1;
                    continue;
                }
                let mut e = i;
                // bridge dips of up to 12 µs
                while e + 4 < p.len() && p[e..e + 4].iter().any(|&v| v >= limit) {
                    e += 1;
                }
                if (e - i) * 4 > 1500 {
                    // best match of the sync word around the start, at half-bit steps
                    let from = i * 8 - 120;
                    let v: Vec<f32> = y[from..from + 700]
                        .windows(3)
                        .map(|w| (w[2] * w[0].conj()).arg())
                        .collect();
                    let best = (0..v.len() - 128)
                        .map(|s| {
                            let c = (0..64).map(|b| v[s + 2 * b]).sum::<f32>() / 64.0;
                            let w =
                                (0..64).fold(0u64, |w, b| w | (((v[s + 2 * b] > c) as u64) << b));
                            ((w ^ sync).count_ones(), s as i32 - 120, c)
                        })
                        .min_by_key(|b| b.0)
                        .unwrap();
                    *dist.entry(best.0).or_default() += 1;
                    if n_ch < 1 && shown < 14 {
                        n_ch += 1;
                        shown += 1;
                        let prof: Vec<String> = p[i - 12..i + 45]
                            .iter()
                            .map(|&v| format!("{:.0}", db(v)))
                            .collect();
                        eprintln!(
                            "ch {ch} len {} us floor {:.0} dB; sync errors {} at {:.1} us, offset {:.2} rad/bit\n   {}",
                            (e - i) * 4,
                            db(floor),
                            best.0,
                            best.1 as f32 / 2.0,
                            best.2,
                            prof.join(" ")
                        );
                    }
                }
                i = e.max(i + 1);
            }
        }
        eprintln!("long bursts by errors in the best sync match: {dist:?}");
        let mut lens = std::collections::BTreeMap::<u32, u32>::new();
        out.iter()
            .filter(|p| p.lap == lap)
            .for_each(|p| *lens.entry(p.dur_us as u32 / 20 * 20).or_default() += 1);
        eprintln!("recognised packets by length (us): {lens:?}");
    }

    /// RFA_BLE=recording.cs8 cargo test --release classic_recording -- --ignored --nocapture
    /// Prints a shortened, anonymous summary.
    #[test]
    #[ignore]
    fn classic_recording() {
        let Ok(path) = std::env::var("RFA_BLE") else {
            return;
        };
        let raw = std::fs::read(path).unwrap();
        let mut rx = ClassicReceiver::new();
        let mut out = Vec::new();
        let t0 = std::time::Instant::now();
        for b in raw.chunks(262_144) {
            let x: Vec<C32> = b
                .chunks_exact(2)
                .map(|c| C32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
                .collect();
            rx.process(&x, &mut out);
        }
        let secs = raw.len() as f64 / 40e6;
        eprintln!(
            "{secs:.1} s of signal in {:.2} s, {} access codes",
            t0.elapsed().as_secs_f64(),
            out.len()
        );
        let mut nets: std::collections::BTreeMap<u32, Vec<&ClassicPacket>> = Default::default();
        for p in &out {
            nets.entry(p.lap).or_default().push(p);
        }
        let mut nets: Vec<_> = nets.into_iter().collect();
        nets.sort_by_key(|n| std::cmp::Reverse(n.1.len()));
        eprintln!(
            "{} LAPs, {} heard once",
            nets.len(),
            nets.iter().filter(|n| n.1.len() == 1).count()
        );
        for (i, (lap, pk)) in nets.iter().filter(|n| n.1.len() > 1).enumerate() {
            let mut net = Piconet::new();
            let mut kinds: std::collections::BTreeMap<&str, u32> = Default::default();
            for p in pk {
                if let Some(kind) = net.add(p) {
                    *kinds.entry(type_name(kind)).or_default() += 1;
                }
            }
            let mean = pk.iter().map(|p| p.rssi_db).sum::<f32>() / pk.len() as f32;
            let channels: std::collections::BTreeSet<_> = pk.iter().map(|p| p.channel).collect();
            eprintln!(
                "piconet {}{}: {} packets, {:.1} dBFS, {} channels, headers {}, UAP {}, best phases {:?}, {kinds:?}",
                i + 1,
                match *lap {
                    LAP_INQUIRY | LAP_INQUIRY_LIMITED => " (inquiry)",
                    _ => "",
                },
                pk.len(),
                mean,
                channels.len(),
                pk.iter().filter(|p| p.header.is_some()).count(),
                if net.uap().is_some() {
                    "found"
                } else {
                    "not found"
                },
                net.phases
                    .iter()
                    .take(3)
                    .map(|f| f.hits)
                    .collect::<Vec<_>>(),
            );
        }
    }
}
