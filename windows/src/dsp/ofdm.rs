//! 802.11 OFDM receiver for one 20 MHz channel at 20 MS/s (the HackRF's native rate).
//!
//! Every OFDM Wi-Fi packet (802.11a/g/n/ac/ax, 2.4 and 5 GHz) starts with the same legacy
//! preamble and L-SIG field, so all of them can be timed and measured here:
//!
//! ```text
//!  | STF 8 µs | LTF 8 µs | L-SIG 4 µs | data symbols, 4 µs each (80 samples: 16 CP + 64) ...
//!    10 × 0.8 µs   GI2 + 2 × 3.2 µs   BPSK, rate 1/2, 24 bits: rate, length, parity, tail
//! ```
//!
//! Chain: coarse frequency offset from the STF (lag-16 autocorrelation) → LTF timing by
//! cross-correlation → fine frequency offset from the two LTF symbols → channel estimate →
//! per symbol: 64-point FFT, equalise, common phase from the four pilots, soft demapping
//! (BPSK…64-QAM, weighted by channel gain) → de-interleave → de-puncture → Viterbi (K = 7,
//! 133/171) → descramble (seed from the SERVICE field) → PSDU → FCS.
//!
//! Only legacy (802.11a/g, "non-HT") packets are decoded completely: that covers beacons on
//! 5 GHz and OFDM-only routers, ACKs, RTS/CTS and Block Acks. For 802.11n/ac/ax packets the
//! L-SIG gives the duration, and the next symbols tell which generation they are (HT-SIG and
//! VHT-SIG-A are rotated by 90°, HE repeats the L-SIG).

use super::C32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// Packets longer than this are decoded only as far as their MAC header: Viterbi decoding is
/// the expensive step, and the payload of long (data) packets is encrypted anyway.
pub const FULL_DECODE_MAX: u16 = 800;
pub const HEADER_BYTES: usize = 64;

/// Which generation an OFDM packet belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OfdmKind {
    /// 802.11a/g
    Legacy,
    /// 802.11n
    Ht,
    /// 802.11ac
    Vht,
    /// 802.11ax
    He,
}

#[derive(Clone, Debug, PartialEq)]
pub struct OfdmFrame {
    pub kind: OfdmKind,
    /// L-SIG rate, Mbit/s (6 for 802.11n/ac/ax, whose real rate is in their own SIG fields)
    pub rate_mbps: u8,
    /// L-SIG length, bytes
    pub length: u16,
    /// PSDU including FCS (legacy packets only); for long packets only the first
    /// [`HEADER_BYTES`] bytes (see `partial`)
    pub psdu: Vec<u8>,
    pub fcs_ok: bool,
    /// only the start was decoded (long packet): the MAC header is there, the FCS is not checked
    pub partial: bool,
    /// the payload was decoded at all (false when skipped because the decoder is behind)
    pub payload_read: bool,
    /// frequency error, Hz
    pub cfo_hz: f32,
    /// SNR estimated from the two LTF symbols, dB
    pub snr_db: f32,
}

impl OfdmFrame {
    /// Duration on the air, in samples: 20 µs of preamble and L-SIG, then 4 µs per symbol. (For
    /// 802.11n/ac/ax the L-SIG's length is chosen to give the right duration as well.)
    pub fn samples(&self) -> u64 {
        // data bits per 4 µs symbol = 4 × the rate in Mbit/s
        let symbols = (16 + 8 * self.length as u64 + 6).div_ceil(4 * self.rate_mbps.max(1) as u64);
        400 + 80 * symbols
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum OfdmResult {
    /// no LTF found
    NoSync,
    /// L-SIG parity, rate or tail wrong
    BadSignal,
    Frame(OfdmFrame),
}

// ------------------------------------------------------------------ constants

/// LTF, subcarriers -26..26.
const LTF: [i8; 53] = [
    1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0, 1, -1,
    -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1,
];
const PILOT_K: [i32; 4] = [-21, -7, 7, 21];
const PILOT_V: [f32; 4] = [1.0, 1.0, 1.0, -1.0];

fn bin(k: i32) -> usize {
    ((k + 64) % 64) as usize
}

/// Data subcarrier d (0..48) → subcarrier index k.
fn data_k(d: usize) -> i32 {
    match d {
        0..=4 => d as i32 - 26,
        5..=17 => d as i32 - 25,
        18..=23 => d as i32 - 24,
        24..=29 => d as i32 - 23,
        30..=42 => d as i32 - 22,
        _ => d as i32 - 21,
    }
}

/// Pilot polarity p_n: the scrambler sequence from the all-ones state, 1 → -1, 0 → +1.
fn pilot_polarity() -> [f32; 127] {
    let mut p = [0f32; 127];
    let mut s: u8 = 0x7F;
    for v in p.iter_mut() {
        let b = ((s >> 6) ^ (s >> 3)) & 1;
        s = ((s << 1) | b) & 0x7F;
        *v = if b == 1 { -1.0 } else { 1.0 };
    }
    p
}

/// (rate Mbit/s, bits per subcarrier, coded bits per symbol, data bits per symbol, puncturing)
#[derive(Clone, Copy, Debug)]
struct Rate {
    mbps: u8,
    bpsc: usize,
    cbps: usize,
    dbps: usize,
    /// 0 = 1/2, 2 = 2/3, 3 = 3/4
    punct: u8,
}

/// From the 4 RATE bits (R1 first, as received).
fn rate_from_bits(r: [u8; 4]) -> Option<Rate> {
    let code = (r[0] << 3) | (r[1] << 2) | (r[2] << 1) | r[3];
    let (mbps, bpsc, punct) = match code {
        0b1101 => (6, 1, 0),
        0b1111 => (9, 1, 3),
        0b0101 => (12, 2, 0),
        0b0111 => (18, 2, 3),
        0b1001 => (24, 4, 0),
        0b1011 => (36, 4, 3),
        0b0001 => (48, 6, 2),
        0b0011 => (54, 6, 3),
        _ => return None,
    };
    let cbps = 48 * bpsc;
    let dbps = match punct {
        0 => cbps / 2,
        2 => cbps * 2 / 3,
        _ => cbps * 3 / 4,
    };
    Some(Rate {
        mbps,
        bpsc,
        cbps,
        dbps,
        punct,
    })
}

/// Interleaver: coded bit k of a symbol is sent at position j = perm[k].
fn interleaver(cbps: usize, bpsc: usize) -> Vec<usize> {
    let s = (bpsc / 2).max(1);
    (0..cbps)
        .map(|k| {
            let i = (cbps / 16) * (k % 16) + k / 16;
            s * (i / s) + (i + cbps - (16 * i / cbps)) % s
        })
        .collect()
}

// ------------------------------------------------------------------ coding

/// Convolutional encoder K = 7, generators 133/171 (newest bit at bit 0).
#[cfg(test)]
pub fn conv_encode(bits: &[u8]) -> Vec<u8> {
    let mut st = 0u32;
    let mut out = Vec::with_capacity(bits.len() * 2);
    for &b in bits {
        st = ((st << 1) & 0x7E) | b as u32;
        out.push(((st & 0o155).count_ones() & 1) as u8);
        out.push(((st & 0o117).count_ones() & 1) as u8);
    }
    out
}

/// Branch signs for every next state: for predecessor 0 and 1, the expected A and B outputs
/// as ±1.
struct Trellis {
    s0a: [f32; 64],
    s0b: [f32; 64],
    s1a: [f32; 64],
    s1b: [f32; 64],
}

fn trellis() -> &'static Trellis {
    static T: std::sync::OnceLock<Trellis> = std::sync::OnceLock::new();
    T.get_or_init(|| {
        let sign = |r: usize, g: u32| {
            if (r as u32 & g).count_ones() & 1 == 1 {
                1.0
            } else {
                -1.0
            }
        };
        let mut t = Trellis {
            s0a: [0.0; 64],
            s0b: [0.0; 64],
            s1a: [0.0; 64],
            s1b: [0.0; 64],
        };
        for ns in 0..64 {
            let r0 = ((ns >> 1) << 1) | (ns & 1);
            let r1 = (((ns >> 1) | 32) << 1) | (ns & 1);
            t.s0a[ns] = sign(r0, 0o155);
            t.s0b[ns] = sign(r0, 0o117);
            t.s1a[ns] = sign(r1, 0o155);
            t.s1b[ns] = sign(r1, 0o117);
        }
        t
    })
}

/// Soft Viterbi decoder for the K = 7, 133/171 code (newest bit at bit 0 of the register).
/// `llr`: positive = 1, pairs (A, B) per bit.
pub fn viterbi(llr: &[f32], nbits: usize) -> Vec<u8> {
    const NS: usize = 64;
    let tr = trellis();
    let mut pm = [-1e30f32; NS];
    pm[0] = 0.0;
    let mut np = [0f32; NS];
    let mut dec = vec![0u64; nbits]; // bit ns set: the survivor came from predecessor 1
    for t in 0..nbits {
        let a = llr.get(2 * t).copied().unwrap_or(0.0);
        let b = llr.get(2 * t + 1).copied().unwrap_or(0.0);
        let mut d = 0u64;
        for ns in 0..NS {
            let p0 = ns >> 1;
            let m0 = pm[p0] + tr.s0a[ns] * a + tr.s0b[ns] * b;
            let m1 = pm[p0 | 32] + tr.s1a[ns] * a + tr.s1b[ns] * b;
            let take1 = m1 > m0;
            np[ns] = if take1 { m1 } else { m0 };
            d |= (take1 as u64) << ns;
        }
        // keep the metrics small
        let top = np[0];
        for ns in 0..NS {
            pm[ns] = np[ns] - top;
        }
        dec[t] = d;
    }
    let mut s = (0..NS).max_by(|&x, &y| pm[x].total_cmp(&pm[y])).unwrap();
    let mut bits = vec![0u8; nbits];
    for t in (0..nbits).rev() {
        bits[t] = (s & 1) as u8;
        let hi = ((dec[t] >> s) & 1) as usize;
        s = (s >> 1) | (hi << 5);
    }
    bits
}

/// Puts zeros back where the encoder's output was punctured.
fn depuncture(llr: &[f32], punct: u8) -> Vec<f32> {
    match punct {
        2 => {
            // per 2 input bits: A0 B0 A1 (B1 dropped)
            let mut o = Vec::with_capacity(llr.len() * 4 / 3 + 4);
            for c in llr.chunks(3) {
                o.extend_from_slice(&[
                    c[0],
                    *c.get(1).unwrap_or(&0.0),
                    *c.get(2).unwrap_or(&0.0),
                    0.0,
                ]);
            }
            o
        }
        3 => {
            // per 3 input bits: A0 B0 A1 B2 (B1, A2 dropped)
            let mut o = Vec::with_capacity(llr.len() * 3 / 2 + 6);
            for c in llr.chunks(4) {
                let g = |i: usize| *c.get(i).unwrap_or(&0.0);
                o.extend_from_slice(&[g(0), g(1), g(2), 0.0, 0.0, g(3)]);
            }
            o
        }
        _ => llr.to_vec(),
    }
}

/// Soft bits for one subcarrier (positive = 1), Gray mapping of 802.11.
fn demap(y: C32, bpsc: usize, w: f32, out: &mut Vec<f32>) {
    match bpsc {
        1 => out.push(y.re * w),
        2 => {
            let k = std::f32::consts::SQRT_2;
            out.push(y.re * k * w);
            out.push(y.im * k * w);
        }
        4 => {
            let k = 10f32.sqrt();
            for x in [y.re * k, y.im * k] {
                out.push(x * w);
                out.push((2.0 - x.abs()) * w);
            }
        }
        _ => {
            let k = 42f32.sqrt();
            for x in [y.re * k, y.im * k] {
                out.push(x * w);
                out.push((4.0 - x.abs()) * w);
                out.push((2.0 - (x.abs() - 4.0).abs()) * w);
            }
        }
    }
}

// ------------------------------------------------------------------ receiver

thread_local! {
    static FFT64: Arc<dyn Fft<f32>> = FftPlanner::new().plan_fft_forward(64);
}

fn fft64(x: &[C32]) -> [C32; 64] {
    let mut b = [C32::new(0.0, 0.0); 64];
    b.copy_from_slice(&x[..64]);
    FFT64.with(|f| f.process(&mut b));
    b
}

/// The LTF in the time domain (one 64-sample symbol), for timing.
fn ltf_time() -> [C32; 64] {
    let mut f = [C32::new(0.0, 0.0); 64];
    for (i, &v) in LTF.iter().enumerate() {
        f[bin(i as i32 - 26)] = C32::new(v as f32, 0.0);
    }
    // inverse FFT by conjugation
    for v in f.iter_mut() {
        *v = v.conj();
    }
    FFT64.with(|p| p.process(&mut f));
    for v in f.iter_mut() {
        *v = v.conj() / 64.0;
    }
    f
}

/// FFT windows start this many samples early, inside the cyclic prefix (safety margin for
/// timing error; the channel estimate absorbs the resulting phase slope).
const EARLY: usize = 3;
/// Least share of the energy at the training symbol's place that must correlate with the known
/// symbol. Real packets give 0.3–0.8 (echoes cost the most), noise at most about 0.2 and
/// narrow-band signals (Bluetooth, carriers) a few hundredths.
const LTF_MIN: f32 = 0.2;

struct Sync {
    /// start of the first LTF symbol
    t1: usize,
    /// channel per bin
    h: [C32; 64],
    cfo_hz: f32,
    snr_db: f32,
    /// frequency offset, cycles per sample
    cps: f32,
}

/// Burst `x` at 20 MS/s, starting about 2 µs before the packet.
#[cfg(test)]
pub fn ofdm_demod(x: &[C32]) -> OfdmResult {
    ofdm_demod_opts(x, true)
}

/// As [`ofdm_demod`]; with `payload` false only the L-SIG and generation are read.
pub fn ofdm_demod_opts(x: &[C32], payload: bool) -> OfdmResult {
    // receivers with I and Q swapped see the spectrum mirrored. Use whichever orientation
    // worked last; try the other only now and then, so failures (collisions, weak packets)
    // do not cost a second decode every time.
    thread_local! {
        static MIRROR: std::cell::Cell<(bool, u32)> = const { std::cell::Cell::new((false, 0)) };
    }
    let (mirror, fails) = MIRROR.with(|m| m.get());
    let run = |m: bool| {
        if m {
            let xc: Vec<C32> = x.iter().map(|v| v.conj()).collect();
            demod_inner(&xc, payload)
        } else {
            demod_inner(x, payload)
        }
    };
    let r = run(mirror);
    if matches!(r, OfdmResult::Frame(_)) {
        MIRROR.with(|m| m.set((mirror, 0)));
        return r;
    }
    // (a mirrored training symbol does not match the known one, so NoSync counts too)
    if fails % 16 == 0 {
        let r2 = run(!mirror);
        if matches!(r2, OfdmResult::Frame(_)) {
            MIRROR.with(|m| m.set((!mirror, 0)));
            return r2;
        }
    }
    MIRROR.with(|m| m.set((mirror, fails.wrapping_add(1))));
    r
}

fn demod_inner(x: &[C32], payload: bool) -> OfdmResult {
    let Some((mut y, sync)) = synchronise(x) else {
        return OfdmResult::NoSync;
    };
    let pp = pilot_polarity();
    // ---- L-SIG
    let sig_at = sync.t1 + 128;
    let Some(sig_sym) = equalised(&y, sig_at, &sync.h, pp[0]) else {
        return OfdmResult::BadSignal;
    };
    let mut llr = Vec::with_capacity(48);
    for d in 0..48 {
        let (v, w) = sig_sym[d];
        demap(v, 1, w, &mut llr);
    }
    let perm = interleaver(48, 1);
    let deint: Vec<f32> = (0..48).map(|k| llr[perm[k]]).collect();
    let bits = viterbi(&deint, 24);
    let parity = bits[..17].iter().fold(0u8, |a, &b| a ^ b);
    if parity != bits[17] || bits[18..24].iter().any(|&b| b != 0) || bits[4] != 0 {
        return OfdmResult::BadSignal;
    }
    let Some(rate) = rate_from_bits([bits[0], bits[1], bits[2], bits[3]]) else {
        return OfdmResult::BadSignal;
    };
    let length = (0..12).fold(0u16, |v, i| v | ((bits[5 + i] as u16) << i));
    if length == 0 {
        return OfdmResult::BadSignal;
    }
    // ---- which generation: look at the next two symbols
    let mut kind = OfdmKind::Legacy;
    if rate.mbps == 6 {
        let s1 = equalised(&y, sig_at + 80, &sync.h, pp[1]);
        let s2 = equalised(&y, sig_at + 160, &sync.h, pp[2]);
        let rot = |s: &Option<Vec<(C32, f32)>>| -> f32 {
            s.as_ref()
                .map(|v| {
                    let (re, im) = v.iter().fold((0f32, 0f32), |a, (c, _)| {
                        (a.0 + c.re * c.re, a.1 + c.im * c.im)
                    });
                    im / re.max(1e-12)
                })
                .unwrap_or(0.0)
        };
        if rot(&s1) > 2.0 {
            kind = OfdmKind::Ht;
        } else if rot(&s2) > 2.0 {
            kind = OfdmKind::Vht;
        } else if let Some(v1) = &s1 {
            // HE repeats the L-SIG symbol (RL-SIG)
            let (mut c, mut e0, mut e1) = (0f32, 0f32, 0f32);
            for d in 0..48 {
                c += v1[d].0.re * sig_sym[d].0.re;
                e0 += sig_sym[d].0.re * sig_sym[d].0.re;
                e1 += v1[d].0.re * v1[d].0.re;
            }
            if c / (e0 * e1).sqrt().max(1e-12) > 0.85 {
                kind = OfdmKind::He;
            }
        }
    }
    let mut frame = OfdmFrame {
        kind,
        rate_mbps: rate.mbps,
        length,
        psdu: Vec::new(),
        fcs_ok: false,
        partial: false,
        payload_read: false,
        cfo_hz: sync.cfo_hz,
        snr_db: sync.snr_db,
    };
    if kind != OfdmKind::Legacy || !payload {
        return OfdmResult::Frame(frame);
    }
    // ---- DATA (legacy)
    let partial = length > FULL_DECODE_MAX;
    let keep = if partial {
        HEADER_BYTES
    } else {
        length as usize
    };
    // a partial decode runs on past the header so the Viterbi path has settled there
    let nbits = if partial {
        16 + 8 * HEADER_BYTES + 96
    } else {
        16 + 8 * length as usize + 6
    };
    let nsym = nbits.div_ceil(rate.dbps);
    let end = sig_at + 80 * (1 + nsym);
    if end > y.len() {
        let more = derotate(x, y.len(), end, sync.cps);
        y.extend(more);
    }
    let perm = interleaver(rate.cbps, rate.bpsc);
    let mut coded = Vec::with_capacity(nsym * rate.cbps);
    let mut sym_llr = Vec::with_capacity(rate.cbps);
    for i in 0..nsym {
        let Some(s) = equalised(&y, sig_at + 80 * (1 + i), &sync.h, pp[(1 + i) % 127]) else {
            return OfdmResult::Frame(frame);
        };
        sym_llr.clear();
        for (v, w) in &s {
            demap(*v, rate.bpsc, *w, &mut sym_llr);
        }
        for k in 0..rate.cbps {
            coded.push(sym_llr[perm[k]]);
        }
    }
    let full = depuncture(&coded, rate.punct);
    let data = viterbi(&full, nsym * rate.dbps);
    // descramble: the first 7 SERVICE bits are scrambled zeros, i.e. the sequence itself
    let mut s = vec![0u8; data.len()];
    s[..7].copy_from_slice(&data[..7]);
    for n in 7..data.len() {
        s[n] = s[n - 7] ^ s[n - 4];
    }
    let bits: Vec<u8> = data.iter().zip(&s).map(|(a, b)| a ^ b).collect();
    let mut psdu = Vec::with_capacity(keep);
    for i in 0..keep {
        psdu.push((0..8).fold(0u8, |v, k| v | (bits[16 + 8 * i + k] << k)));
    }
    frame.partial = partial;
    frame.payload_read = true;
    frame.fcs_ok = !partial && psdu.len() >= 5 && {
        let n = psdu.len() - 4;
        super::wifi::crc32(&psdu[..n])
            == u32::from_le_bytes([psdu[n], psdu[n + 1], psdu[n + 2], psdu[n + 3]])
    };
    frame.psdu = psdu;
    OfdmResult::Frame(frame)
}

/// x[from..to] multiplied by e^(-j2π f n) (f in cycles per sample, n the absolute index),
/// with a phasor recurrence instead of a sine and cosine per sample.
fn derotate(x: &[C32], from: usize, to: usize, f: f32) -> Vec<C32> {
    let to = to.min(x.len());
    let step = C32::from_polar(1.0, -std::f32::consts::TAU * f);
    let mut out = Vec::with_capacity(to.saturating_sub(from));
    let mut ph = C32::from_polar(1.0, -std::f32::consts::TAU * f * from as f32);
    for (i, v) in x[from..to].iter().enumerate() {
        out.push(v * ph);
        ph *= step;
        if i % 256 == 255 {
            ph /= ph.norm(); // keep |ph| = 1 despite rounding
        }
    }
    out
}

/// Frequency correction and LTF timing. Returns the corrected samples (as far as the L-SIG
/// and the two symbols after it) and the sync; the caller extends them with [`derotate`].
fn synchronise(x: &[C32]) -> Option<(Vec<C32>, Sync)> {
    const PRE: usize = 40;
    if x.len() < PRE + 400 {
        return None;
    }
    // coarse CFO from the STF (period 16), over 96 samples a little after the start
    let a = PRE + 16;
    let mut c = C32::new(0.0, 0.0);
    for i in a..a + 96 {
        c += x[i + 16] * x[i].conj();
    }
    let coarse = c.arg() / (std::f32::consts::TAU * 16.0); // cycles per sample
    let y = derotate(x, 0, PRE + 330 + 200 + 64, coarse);
    // LTF timing: cross-correlate with the known symbol
    let lt = ltf_time();
    let corr = |n: usize, y: &[C32]| -> f32 {
        let mut s = C32::new(0.0, 0.0);
        for m in 0..64 {
            s += y[n + m] * lt[m].conj();
        }
        s.norm()
    };
    // the LTF starts 160 samples after the STF; the detector fires 0–2 µs into the packet,
    // so search 100–230 samples after the detected start
    let lo = PRE + 100;
    let hi = (PRE + 230).min(y.len().saturating_sub(200));
    if hi <= lo {
        return None;
    }
    let (mut best, mut bp) = (0f32, 0usize);
    for n in lo..hi {
        let v = corr(n, &y);
        if v > best {
            best = v;
            bp = n;
        }
    }
    // the LTF has two identical symbols: the peak may be the second one
    let t1 = if bp >= 64 && corr(bp - 64, &y) > 0.6 * best {
        bp - 64
    } else {
        bp
    };
    if t1 + 128 + 80 > x.len() || t1 + 128 > y.len() {
        return None;
    }
    // check it is a real LTF: it must look like the known symbol, not just repeat itself (as
    // any narrow-band signal does)...
    let e: f32 = y[t1..t1 + 64].iter().map(|v| v.norm_sqr()).sum();
    let e_lt: f32 = lt.iter().map(|v| v.norm_sqr()).sum();
    if corr(t1, &y).powi(2) < LTF_MIN * e * e_lt {
        return None;
    }
    // ...and the two symbols must match
    let (mut c2, mut e1, mut e2) = (C32::new(0.0, 0.0), 0f32, 0f32);
    for m in 0..64 {
        c2 += y[t1 + 64 + m] * y[t1 + m].conj();
        e1 += y[t1 + m].norm_sqr();
        e2 += y[t1 + 64 + m].norm_sqr();
    }
    if c2.norm() < 0.5 * (e1 * e2).sqrt() {
        return None;
    }
    // fine CFO from the two LTF symbols
    let fine = c2.arg() / (std::f32::consts::TAU * 64.0);
    let total = coarse + fine;
    let y = derotate(x, 0, t1 + 128 + 80 * 3, total);
    let f1 = fft64(&y[t1 - EARLY..]);
    let f2 = fft64(&y[t1 + 64 - EARLY..]);
    let mut h = [C32::new(0.0, 0.0); 64];
    let (mut sig, mut noise) = (0f32, 0f32);
    for (i, &v) in LTF.iter().enumerate() {
        if v == 0 {
            continue;
        }
        let b = bin(i as i32 - 26);
        h[b] = (f1[b] + f2[b]) * (0.5 * v as f32);
        sig += h[b].norm_sqr();
        noise += (f1[b] - f2[b]).norm_sqr() / 2.0;
    }
    let snr_db = 10.0 * (sig / noise.max(1e-12)).log10();
    let cfo_hz = total * 20e6;
    Some((
        y,
        Sync {
            t1,
            h,
            cfo_hz,
            snr_db,
            cps: total,
        },
    ))
}

/// FFT of the symbol whose cyclic prefix starts at `at`, equalised and phase-corrected with
/// the pilots. Returns the 48 data subcarriers with their weights (|H|²).
fn equalised(y: &[C32], at: usize, h: &[C32; 64], polarity: f32) -> Option<Vec<(C32, f32)>> {
    let start = at + 16 - EARLY;
    if start + 64 > y.len() {
        return None;
    }
    let f = fft64(&y[start..]);
    // common phase error from the pilots
    let mut cpe = C32::new(0.0, 0.0);
    for (p, &k) in PILOT_K.iter().enumerate() {
        let b = bin(k);
        cpe += f[b] * (h[b] * (PILOT_V[p] * polarity)).conj();
    }
    let rot = C32::from_polar(1.0, -cpe.arg());
    Some(
        (0..48)
            .map(|d| {
                let b = bin(data_k(d));
                let hb = h[b];
                let w = hb.norm_sqr();
                let v = if w > 1e-12 {
                    f[b] * rot / hb
                } else {
                    C32::new(0.0, 0.0)
                };
                (v, w)
            })
            .collect(),
    )
}

// ------------------------------------------------------------------ test transmitter

#[cfg(test)]
pub mod tests {
    use super::*;

    fn map(bits: &[u8], bpsc: usize) -> C32 {
        let lvl = |b: &[u8]| -> f32 {
            match b.len() {
                1 => {
                    if b[0] == 1 {
                        1.0
                    } else {
                        -1.0
                    }
                }
                2 => match (b[0], b[1]) {
                    (0, 0) => -3.0,
                    (0, 1) => -1.0,
                    (1, 1) => 1.0,
                    _ => 3.0,
                },
                _ => match (b[0], b[1], b[2]) {
                    (0, 0, 0) => -7.0,
                    (0, 0, 1) => -5.0,
                    (0, 1, 1) => -3.0,
                    (0, 1, 0) => -1.0,
                    (1, 1, 0) => 1.0,
                    (1, 1, 1) => 3.0,
                    (1, 0, 1) => 5.0,
                    _ => 7.0,
                },
            }
        };
        match bpsc {
            1 => C32::new(lvl(&bits[..1]), 0.0),
            2 => C32::new(lvl(&bits[..1]), lvl(&bits[1..2])) / std::f32::consts::SQRT_2,
            4 => C32::new(lvl(&bits[..2]), lvl(&bits[2..4])) / 10f32.sqrt(),
            _ => C32::new(lvl(&bits[..3]), lvl(&bits[3..6])) / 42f32.sqrt(),
        }
    }

    fn ifft64(f: &[C32; 64]) -> [C32; 64] {
        let mut b = *f;
        for v in b.iter_mut() {
            *v = v.conj();
        }
        FFT64.with(|p| p.process(&mut b));
        for v in b.iter_mut() {
            *v = v.conj() / 8.0;
        }
        b
    }

    fn symbol(data: &[C32], polarity: f32, out: &mut Vec<C32>) {
        let mut f = [C32::new(0.0, 0.0); 64];
        for (d, &v) in data.iter().enumerate() {
            f[bin(data_k(d))] = v;
        }
        for (p, &k) in PILOT_K.iter().enumerate() {
            f[bin(k)] = C32::new(PILOT_V[p] * polarity, 0.0);
        }
        let t = ifft64(&f);
        out.extend_from_slice(&t[48..]);
        out.extend_from_slice(&t);
    }

    fn puncture(c: &[u8], punct: u8) -> Vec<u8> {
        match punct {
            2 => c.chunks(4).flat_map(|g| g[..3].to_vec()).collect(),
            3 => c
                .chunks(6)
                .flat_map(|g| vec![g[0], g[1], g[2], g[5]])
                .collect(),
            _ => c.to_vec(),
        }
    }

    /// A legacy OFDM packet (preamble, L-SIG, data) at 20 MS/s.
    pub fn ofdm_packet(psdu: &[u8], mbps: u8) -> Vec<C32> {
        let rate_bits = |m: u8| -> [u8; 4] {
            match m {
                6 => [1, 1, 0, 1],
                9 => [1, 1, 1, 1],
                12 => [0, 1, 0, 1],
                18 => [0, 1, 1, 1],
                24 => [1, 0, 0, 1],
                36 => [1, 0, 1, 1],
                48 => [0, 0, 0, 1],
                _ => [0, 0, 1, 1],
            }
        };
        let rb = rate_bits(mbps);
        let rate = rate_from_bits(rb).unwrap();
        let pp = pilot_polarity();
        let mut out = Vec::new();
        // STF
        let mut s = [C32::new(0.0, 0.0); 64];
        let stf_k = [
            (-24, 1.0),
            (-20, -1.0),
            (-16, 1.0),
            (-12, -1.0),
            (-8, -1.0),
            (-4, 1.0),
            (4, -1.0),
            (8, -1.0),
            (12, 1.0),
            (16, 1.0),
            (20, 1.0),
            (24, 1.0),
        ];
        for (k, v) in stf_k {
            s[bin(k)] = C32::new(v, v) * (13f32 / 6.0).sqrt();
        }
        let st = ifft64(&s);
        for n in 0..160 {
            out.push(st[n % 64]);
        }
        // LTF
        let mut l = [C32::new(0.0, 0.0); 64];
        for (i, &v) in LTF.iter().enumerate() {
            l[bin(i as i32 - 26)] = C32::new(v as f32, 0.0);
        }
        let lt = ifft64(&l);
        out.extend_from_slice(&lt[32..]);
        out.extend_from_slice(&lt);
        out.extend_from_slice(&lt);
        // L-SIG
        let mut sig = vec![rb[0], rb[1], rb[2], rb[3], 0];
        sig.extend((0..12).map(|i| ((psdu.len() >> i) & 1) as u8));
        let par = sig.iter().fold(0, |a, &b| a ^ b);
        sig.push(par);
        sig.extend([0u8; 6]);
        let coded = conv_encode(&sig);
        let perm = interleaver(48, 1);
        let mut tx = vec![0u8; 48];
        for k in 0..48 {
            tx[perm[k]] = coded[k];
        }
        let d: Vec<C32> = tx.iter().map(|&b| map(&[b], 1)).collect();
        symbol(&d, pp[0], &mut out);
        // DATA
        let mut bits = vec![0u8; 16];
        for &b in psdu {
            bits.extend((0..8).map(|k| (b >> k) & 1));
        }
        bits.extend([0u8; 6]);
        let nsym = bits.len().div_ceil(rate.dbps);
        bits.resize(nsym * rate.dbps, 0);
        let mut st: u8 = 0b101_1101;
        let tail_at = 16 + 8 * psdu.len();
        for (n, b) in bits.iter_mut().enumerate() {
            let fb = ((st >> 6) ^ (st >> 3)) & 1;
            st = ((st << 1) | fb) & 0x7F;
            *b ^= fb;
            if (tail_at..tail_at + 6).contains(&n) {
                *b = 0;
            }
        }
        let coded = puncture(&conv_encode(&bits), rate.punct);
        let perm = interleaver(rate.cbps, rate.bpsc);
        for i in 0..nsym {
            let c = &coded[i * rate.cbps..(i + 1) * rate.cbps];
            let mut tx = vec![0u8; rate.cbps];
            for k in 0..rate.cbps {
                tx[perm[k]] = c[k];
            }
            let d: Vec<C32> = tx.chunks(rate.bpsc).map(|b| map(b, rate.bpsc)).collect();
            symbol(&d, pp[(1 + i) % 127], &mut out);
        }
        out
    }

    /// With silence before/after, a frequency offset, a two-path channel and noise.
    pub fn channel(sig: &[C32], cfo_hz: f32, snr_db: f32, seed: u32) -> Vec<C32> {
        let mut x = vec![C32::new(0.0, 0.0); 1000];
        x.extend_from_slice(sig);
        x.extend(vec![C32::new(0.0, 0.0); 1000]);
        let echo: Vec<C32> = (0..x.len())
            .map(|n| {
                if n >= 3 {
                    x[n - 3] * C32::new(0.25, -0.15)
                } else {
                    C32::new(0.0, 0.0)
                }
            })
            .collect();
        let p: f32 = sig.iter().map(|v| v.norm_sqr()).sum::<f32>() / sig.len() as f32;
        let sigma = (p / 10f32.powf(snr_db / 10.0) / 2.0).sqrt();
        let mut s = seed;
        let mut g = || {
            s = s.wrapping_mul(1103515245).wrapping_add(12345);
            let u1 = ((s >> 8) as f32 / (1 << 24) as f32).max(1e-7);
            s = s.wrapping_mul(1103515245).wrapping_add(12345);
            let u2 = (s >> 8) as f32 / (1 << 24) as f32;
            (-2.0 * u1.ln()).sqrt() * (std::f32::consts::TAU * u2).cos()
        };
        x.iter()
            .zip(&echo)
            .enumerate()
            .map(|(n, (a, e))| {
                (a + e) * C32::from_polar(1.0, std::f32::consts::TAU * cfo_hz * n as f32 / 20e6)
                    + C32::new(g() * sigma, g() * sigma)
            })
            .collect()
    }

    #[test]
    fn viterbi_round_trip() {
        let bits: Vec<u8> = (0..200)
            .map(|i| ((i * 7 + i / 3) % 2) as u8)
            .chain([0u8; 6])
            .collect();
        let llr: Vec<f32> = conv_encode(&bits)
            .iter()
            .map(|&b| if b == 1 { 1.0 } else { -1.0 })
            .collect();
        assert_eq!(viterbi(&llr, bits.len()), bits);
    }

    #[test]
    fn pilot_polarity_start() {
        let p = pilot_polarity();
        assert_eq!(&p[..8], &[1.0, 1.0, 1.0, 1.0, -1.0, -1.0, -1.0, 1.0]);
    }

    #[test]
    fn decodes_every_rate() {
        let psdu = super::super::wifi::tests::beacon_psdu("OFDM-5G", [0x02, 1, 2, 3, 4, 5], 36);
        for (i, mbps) in [6u8, 9, 12, 18, 24, 36, 48, 54].into_iter().enumerate() {
            let snr = 8.0 + 3.5 * i as f32;
            let x = channel(&ofdm_packet(&psdu, mbps), 37_000.0, snr, i as u32 + 1);
            let r = ofdm_demod(&x[1000 - 40..]);
            let OfdmResult::Frame(f) = r else {
                panic!("{mbps} Mbit/s: {r:?}")
            };
            assert_eq!(f.rate_mbps, mbps);
            assert_eq!(f.kind, OfdmKind::Legacy);
            assert!(f.fcs_ok, "{mbps} Mbit/s FCS");
            assert_eq!(f.psdu, psdu);
            assert!((f.cfo_hz - 37_000.0).abs() < 5_000.0, "cfo {}", f.cfo_hz);
        }
    }

    #[test]
    fn mirrored_iq_is_handled() {
        let psdu = super::super::wifi::tests::beacon_psdu("mirror", [0x02, 9, 9, 9, 9, 9], 44);
        let x: Vec<C32> = channel(&ofdm_packet(&psdu, 6), -20_000.0, 20.0, 5)
            .iter()
            .map(|v| v.conj())
            .collect();
        let OfdmResult::Frame(f) = ofdm_demod(&x[960..]) else {
            panic!()
        };
        assert!(f.fcs_ok);
    }
}

#[cfg(test)]
mod bench {
    #[test]
    #[ignore]
    fn viterbi_speed() {
        let n = 12_000;
        let llr: Vec<f32> = (0..2 * n)
            .map(|i| if (i * 7919) % 3 == 0 { 1.0 } else { -1.0 })
            .collect();
        let t = std::time::Instant::now();
        for _ in 0..20 {
            std::hint::black_box(super::viterbi(&llr, n));
        }
        eprintln!("viterbi: {:?} per 12000 bits", t.elapsed() / 20);
    }
}

#[cfg(test)]
mod weak {
    use super::*;
    use crate::dsp::wifi;

    /// Looks for every OFDM preamble in a recording, whatever its level: correlates all samples
    /// with the known long training symbol (at three frequency offsets), then hands each hit to
    /// the decoder. Shows what is there to be found, independent of the burst detector.
    ///
    /// RFA_WIFI=file.cs8 cargo test --release preamble_search -- --ignored --nocapture
    #[test]
    #[ignore]
    fn preamble_search() {
        let Ok(p) = std::env::var("RFA_WIFI") else {
            return;
        };
        let min: f32 = std::env::var("RFA_MIN").map_or(0.2, |v| v.parse().unwrap());
        let raw = std::fs::read(p).unwrap();
        let mut x: Vec<C32> = raw
            .chunks_exact(2)
            .map(|c| C32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
            .collect();
        drop(raw);
        for b in x.chunks_mut(131_072) {
            let m = b.iter().fold(C32::new(0.0, 0.0), |a, v| a + v) / b.len() as f32;
            b.iter_mut().for_each(|v| *v -= m);
        }
        let lt = ltf_time();
        let e_lt: f32 = lt.iter().map(|v| v.norm_sqr()).sum();
        // conjugated templates, shifted by -100, 0, +100 kHz
        let tpl: Vec<Vec<C32>> = [-100e3f32, 0.0, 100e3]
            .iter()
            .map(|f| {
                (0..64)
                    .map(|m| {
                        (lt[m] * C32::from_polar(1.0, std::f32::consts::TAU * f / 20e6 * m as f32))
                            .conj()
                    })
                    .collect()
            })
            .collect();
        let n = x.len() - 30_000;
        let nt = 12;
        let step = n.div_ceil(nt);
        let x = &x;
        let tpl = &tpl;
        let mut hits: Vec<(usize, f32, f32)> = std::thread::scope(|s| {
            let hs: Vec<_> = (0..nt)
                .map(|k| {
                    s.spawn(move || {
                        let (a, b) = ((k * step).max(400), ((k + 1) * step).min(n));
                        let mut out: Vec<(usize, f32, f32)> = Vec::new();
                        let mut e: f64 = x[a..a + 128].iter().map(|v| v.norm_sqr() as f64).sum();
                        for i in a..b {
                            for t in tpl {
                                let c = |o: usize| {
                                    let (mut re, mut im) = ([0f32; 8], [0f32; 8]);
                                    for (v, w) in
                                        x[o..o + 64].chunks_exact(8).zip(t.chunks_exact(8))
                                    {
                                        for q in 0..8 {
                                            re[q] += v[q].re * w[q].re - v[q].im * w[q].im;
                                            im[q] += v[q].re * w[q].im + v[q].im * w[q].re;
                                        }
                                    }
                                    C32::new(re.iter().sum(), im.iter().sum())
                                };
                                let c1 = c(i);
                                if c1.norm_sqr() < 0.3 * min * e as f32 * e_lt {
                                    continue;
                                }
                                let c2 = c(i + 64);
                                // share of the 6.4 µs' energy that is the training field
                                let q = (c1.norm_sqr() + c2.norm_sqr()) / (e as f32 * e_lt);
                                if q > min {
                                    let f = (c2 * c1.conj()).arg() / (std::f32::consts::TAU * 64.0)
                                        * 20e6;
                                    match out.last_mut() {
                                        Some(l) if i - l.0 < 200 => {
                                            if q > l.1 {
                                                *l = (i, q, f);
                                            }
                                        }
                                        _ => out.push((i, q, f)),
                                    }
                                }
                            }
                            e += (x[i + 128].norm_sqr() - x[i].norm_sqr()) as f64;
                        }
                        out
                    })
                })
                .collect();
            hs.into_iter().flat_map(|h| h.join().unwrap()).collect()
        });
        hits.sort_by_key(|h| h.0);
        eprintln!("{} preambles with quality > {min}", hits.len());
        let (mut beacons, mut frames) = (0, 0);
        for &(t1, q, f) in &hits {
            let r = demod_inner(&x[t1 - 232..(t1 + 24_000).min(x.len())], true);
            let what = match &r {
                OfdmResult::Frame(fr) => {
                    frames += 1;
                    let m = (fr.fcs_ok || fr.partial)
                        .then(|| wifi::parse_mac_header(&fr.psdu))
                        .flatten();
                    beacons += (fr.fcs_ok && m.as_ref().is_some_and(|m| m.name == "Beacon")) as i32;
                    format!(
                        "{:?} {} Mb/s len {} fcs {} snr {:.1} {}",
                        fr.kind,
                        fr.rate_mbps,
                        fr.length,
                        fr.fcs_ok,
                        fr.snr_db,
                        m.map(|m| format!("{} {:?}", m.name, m.addr2.map(|a| a[5])))
                            .unwrap_or_default()
                    )
                }
                r => format!("{r:?}"),
            };
            if hits.len() < 400 {
                eprintln!(
                    "{:9.3} ms  phase {:7.3} ms  quality {q:.2} (SNR about {:5.1} dB)  {:+6.1} kHz  {what}",
                    t1 as f64 / 20e3,
                    (t1 as f64 / 20e3) % 102.4,
                    10.0 * (q / (1.0 - q).max(1e-3)).log10(),
                    f / 1e3
                );
            }
        }
        eprintln!("{frames} readable headers, {beacons} beacons with a good FCS");
    }

    /// Finds a periodic beacon far below single-packet level: the best correlation in every
    /// 20 µs slot is folded at the beacon period (102.4 ms, clock errors up to ±60 ppm).
    ///
    /// RFA_WIFI=file.cs8 cargo test --release beacon_fold -- --ignored --nocapture
    #[test]
    #[ignore]
    fn beacon_fold() {
        const SLOT: usize = 400;
        let Ok(p) = std::env::var("RFA_WIFI") else {
            return;
        };
        let raw = std::fs::read(p).unwrap();
        let mut x: Vec<C32> = raw
            .chunks_exact(2)
            .map(|c| C32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
            .collect();
        for b in x.chunks_mut(131_072) {
            let m = b.iter().fold(C32::new(0.0, 0.0), |a, v| a + v) / b.len() as f32;
            b.iter_mut().for_each(|v| *v -= m);
        }
        let lt = ltf_time();
        let e_lt: f32 = lt.iter().map(|v| v.norm_sqr()).sum();
        let tpl: Vec<Vec<C32>> = [-80e3f32, 0.0, 80e3]
            .iter()
            .map(|f| {
                (0..64)
                    .map(|m| {
                        (lt[m] * C32::from_polar(1.0, std::f32::consts::TAU * f / 20e6 * m as f32))
                            .conj()
                    })
                    .collect()
            })
            .collect();
        // optional synthetic beacons added at a known SNR, to calibrate the method itself
        if let Ok(v) = std::env::var("RFA_INJECT") {
            let snr: f32 = v.parse().unwrap();
            let noise = x.iter().map(|v| v.norm_sqr()).sum::<f32>() / x.len() as f32;
            let psdu = wifi::tests::beacon_psdu("inject", [2, 7, 7, 7, 7, 7], 120);
            let pk = tests::ofdm_packet(&psdu, 6);
            let on: Vec<C32> = pk.iter().copied().filter(|v| v.norm_sqr() > 0.0).collect();
            let pw = on.iter().map(|v| v.norm_sqr()).sum::<f32>() / on.len() as f32;
            let g = (noise * 10f32.powf(snr / 10.0) / pw).sqrt();
            let mut at = 700_000;
            while at + pk.len() < x.len() {
                for (k, v) in pk.iter().enumerate() {
                    x[at + k] += v * g * C32::from_polar(1.0, 0.012 * k as f32);
                }
                at += 2_048_000;
            }
        }
        let slots = (x.len() - 1000) / SLOT;
        let (nt, x, tpl) = (12, &x, &tpl);
        let step = slots.div_ceil(nt);
        let best: Vec<f32> = std::thread::scope(|s| {
            let hs: Vec<_> = (0..nt)
                .map(|k| {
                    s.spawn(move || {
                        let mut out = Vec::new();
                        for sl in k * step..((k + 1) * step).min(slots) {
                            let mut top = 0f32;
                            let a = sl * SLOT;
                            let mut e: f32 = x[a..a + 128].iter().map(|v| v.norm_sqr()).sum();
                            for i in a..a + SLOT {
                                for t in tpl {
                                    let c = |o: usize| {
                                        let (mut re, mut im) = ([0f32; 8], [0f32; 8]);
                                        for (v, w) in
                                            x[o..o + 64].chunks_exact(8).zip(t.chunks_exact(8))
                                        {
                                            for q in 0..8 {
                                                re[q] += v[q].re * w[q].re - v[q].im * w[q].im;
                                                im[q] += v[q].re * w[q].im + v[q].im * w[q].re;
                                            }
                                        }
                                        re.iter().sum::<f32>().powi(2)
                                            + im.iter().sum::<f32>().powi(2)
                                    };
                                    top = top.max((c(i) + c(i + 64)) / (e * e_lt));
                                }
                                e += x[i + 128].norm_sqr() - x[i].norm_sqr();
                            }
                            out.push(top);
                        }
                        out
                    })
                })
                .collect();
            hs.into_iter().flat_map(|h| h.join().unwrap()).collect()
        });
        let mean = best.iter().sum::<f32>() / best.len() as f32;
        let sd = (best.iter().map(|v| (v - mean).powi(2)).sum::<f32>() / best.len() as f32).sqrt();
        let period = 2_048_000 / SLOT;
        let mut res: Vec<(f32, usize, i32, f32)> = Vec::new();
        for ppm in (-60..=60).step_by(10) {
            let p = period as f64 * (1.0 + ppm as f64 * 1e-6);
            for ph in 0..period {
                let (mut sum, mut n) = (0f32, 0);
                let mut k = 0;
                loop {
                    let i = (ph as f64 + k as f64 * p) as usize;
                    if i + 1 >= best.len() {
                        break;
                    }
                    sum += best[i];
                    n += 1;
                    k += 1;
                }
                let m = sum / n as f32;
                res.push(((m - mean) / (sd / (n as f32).sqrt()), ph, ppm, m));
            }
        }
        res.sort_by(|a, b| b.0.total_cmp(&a.0));
        eprintln!(
            "slot best: mean {mean:.4} sd {sd:.4}; highest {:.3}",
            best.iter().cloned().fold(0.0, f32::max)
        );
        let mut shown: Vec<usize> = Vec::new();
        for (z, ph, ppm, m) in res {
            if shown.iter().any(|&s| s.abs_diff(ph) < 6) {
                continue;
            }
            eprintln!(
                "phase {:7.2} ms  {ppm:+3} ppm  mean quality {m:.4}  {z:.1} sigma",
                ph as f32 * 0.02
            );
            shown.push(ph);
            if shown.len() == 6 {
                break;
            }
        }
    }
}
