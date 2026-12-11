//! Blind single-carrier QAM receiver for one cable channel (DVB-C / EuroDOCSIS SC-QAM).
//!
//! Works on a capture (a slice of IQ at the HackRF rate, tuned to the channel centre), not on a
//! stream, so every stage can look at the whole signal before it starts:
//!
//! ```text
//!  IQ @ fs ─▶ remove DC ─▶ symbol rate from the |x|² cyclic line ─▶ root-raised-cosine matched
//!  filter (α = 0.15) ─▶ coarse carrier offset from the x⁴ line ─▶ Gardner timing recovery with
//!  cubic interpolation (2 samples/symbol) ─▶ T/2 fractionally spaced equaliser:
//!  CMA (blind, phase-free) to open the eye, then decision-directed LMS + 2nd-order phase loop
//!  ─▶ decisions, MER, constellation
//! ```
//!
//! The QAM order is found by running the decision-directed stage for 16, 64 and 256-QAM from
//! the same CMA start and keeping the one with the best MER (a wrong grid gives a poor MER).

use crate::dsp::C32;
use rustfft::FftPlanner;
use rustfft::num_complex::Complex;

/// DVB-C / J.83 Annex A roll-off.
pub const ROLLOFF: f64 = 0.15;

/// One symbol decision: odd grid coordinates (±1, ±3, … ±15), plus how sure it is.
#[derive(Clone, Copy, Debug, Default)]
pub struct Decision {
    pub x: i8,
    pub y: i8,
    /// reliability 0…255: the distance from the received point to the nearest decision
    /// boundary, in units of half the grid spacing (255 = on the grid point or outside the
    /// outer ring, 0 = on a boundary). Reed-Solomon uses it to pick erasures.
    pub q: u8,
}

/// Two decisions are equal when they name the same grid point (whatever their reliability).
impl PartialEq for Decision {
    fn eq(&self, o: &Self) -> bool {
        self.x == o.x && self.y == o.y
    }
}
impl Eq for Decision {}

/// The decision for a point `y` in grid units, with its reliability (see [`Decision::q`]).
#[inline]
fn decide(y: C32, levels: i32) -> Decision {
    let dx = slice_axis(y.re, levels);
    let dy = slice_axis(y.im, levels);
    let top = 2 * levels - 1;
    // margin on one axis: 1 − |error|, but an error pointing outward from an outer level can't
    // cross a boundary
    let margin = |v: f32, d: i32| -> f32 {
        let e = v - d as f32;
        if (d == top && e > 0.0) || (d == -top && e < 0.0) { 1.0 } else { 1.0 - e.abs() }
    };
    let m = margin(y.re, dx).min(margin(y.im, dy)).clamp(0.0, 1.0);
    Decision {
        x: dx as i8,
        y: dy as i8,
        q: (m * 255.0) as u8,
    }
}

/// What the receiver made of the capture.
#[derive(Clone, Debug, Default)]
pub struct QamResult {
    /// estimated symbol rate (Hz, in the HackRF's clock) and the strength of its cyclic line
    /// above the background (dB); below ~8 dB there is probably no single-carrier QAM here
    pub symbol_rate: f64,
    pub rate_line_db: f32,
    /// carrier offset from the tuned frequency, Hz
    pub freq_offset: f64,
    /// 16, 64 or 256; 0 = not locked
    pub order: u32,
    /// MER of the chosen order (dB) and of every order tried
    pub mer_db: f32,
    pub mer_by_order: Vec<(u32, f32)>,
    /// equalised symbols for the constellation plot (unit average power)
    pub points: Vec<C32>,
    /// decisions for everything after the equaliser converged
    pub decisions: Vec<Decision>,
    /// the equalised points behind `decisions` (grid / unit power, same index), kept for the
    /// data-aided second pass (see [`refine_phase`])
    pub symbols: Vec<C32>,
    /// timing loop: measured clock offset of the transmitter vs the HackRF, ppm
    pub clock_ppm: f64,
    /// channel power (dBFS) in the capture
    pub level_db: f32,
    /// steps, for the log
    pub notes: Vec<String>,
}

// ------------------------------------------------------------------ helpers

fn fft_inplace(buf: &mut [Complex<f32>]) {
    let mut planner = FftPlanner::<f32>::new();
    let fft = planner.plan_fft_forward(buf.len());
    fft.process(buf);
}

/// Root-raised-cosine taps, `sps` samples per symbol, ±`span` symbols, unit DC gain.
pub fn rrc_taps(sps: f64, alpha: f64, span: usize) -> Vec<f32> {
    let n = (span as f64 * sps).ceil() as i64;
    let mut h = Vec::with_capacity((2 * n + 1) as usize);
    for i in -n..=n {
        let t = i as f64 / sps; // time in symbols
        let v = if t.abs() < 1e-9 {
            1.0 - alpha + 4.0 * alpha / std::f64::consts::PI
        } else if (t.abs() - 1.0 / (4.0 * alpha)).abs() < 1e-9 {
            let pi = std::f64::consts::PI;
            alpha / 2f64.sqrt()
                * ((1.0 + 2.0 / pi) * (pi / (4.0 * alpha)).sin()
                    + (1.0 - 2.0 / pi) * (pi / (4.0 * alpha)).cos())
        } else {
            let pi = std::f64::consts::PI;
            ((pi * t * (1.0 - alpha)).sin() + 4.0 * alpha * t * (pi * t * (1.0 + alpha)).cos())
                / (pi * t * (1.0 - (4.0 * alpha * t).powi(2)))
        };
        h.push(v);
    }
    let s: f64 = h.iter().sum();
    h.iter().map(|v| (v / s) as f32).collect()
}

thread_local! {
    /// Set on threads that already run in parallel with others (the radio decoder runs one
    /// capture per core): their filters then stay on that one thread instead of fanning out
    /// over all cores again, which only adds switching and cache traffic.
    static SINGLE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Keep this thread's demodulation on this thread (see `SINGLE`).
pub fn single_threaded() {
    SINGLE.with(|s| s.set(true));
}

/// FIR filter (real taps, complex data), split over all CPU cores. Output has the input's
/// length; the group delay is removed so output[i] lines up with input[i].
pub fn fir_parallel(x: &[C32], taps: &[f32]) -> Vec<C32> {
    let n = x.len();
    let nt = taps.len();
    let half = nt / 2;
    let mut out = vec![C32::new(0.0, 0.0); n];
    let threads = if SINGLE.with(|s| s.get()) {
        1
    } else {
        std::thread::available_parallelism().map(|v| v.get()).unwrap_or(4).clamp(1, 16)
    };
    let chunk = n.div_ceil(threads).max(1);
    std::thread::scope(|s| {
        for (ci, o) in out.chunks_mut(chunk).enumerate() {
            let start = ci * chunk;
            s.spawn(move || {
                for (k, y) in o.iter_mut().enumerate() {
                    let i = start + k; // output index; uses x[i - half .. i + half]
                    let lo = i as isize - half as isize;
                    let mut acc_r = 0f32;
                    let mut acc_i = 0f32;
                    if lo >= 0 && (lo as usize + nt) <= n {
                        let xs = &x[lo as usize..lo as usize + nt];
                        for (h, v) in taps.iter().zip(xs) {
                            acc_r += h * v.re;
                            acc_i += h * v.im;
                        }
                    } else {
                        for (t, h) in taps.iter().enumerate() {
                            let j = lo + t as isize;
                            if j >= 0 && (j as usize) < n {
                                acc_r += h * x[j as usize].re;
                                acc_i += h * x[j as usize].im;
                            }
                        }
                    }
                    *y = C32::new(acc_r, acc_i);
                }
            });
        }
    });
    out
}

/// Index of the largest value in `v[lo..hi]` and a parabolic refinement (fractional bin).
fn peak_refined(v: &[f32], lo: usize, hi: usize) -> (f64, f32) {
    let mut bi = lo;
    for i in lo..hi {
        if v[i] > v[bi] {
            bi = i;
        }
    }
    let frac = if bi > 0 && bi + 1 < v.len() {
        let (a, b, c) = (v[bi - 1] as f64, v[bi] as f64, v[bi + 1] as f64);
        let d = a - 2.0 * b + c;
        if d.abs() > 1e-20 { 0.5 * (a - c) / d } else { 0.0 }
    } else {
        0.0
    };
    (bi as f64 + frac, v[bi])
}

/// Median of a slice (copies).
fn median(v: &[f32]) -> f32 {
    let mut s = v.to_vec();
    s.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    s[s.len() / 2]
}

// ------------------------------------------------------------------ estimators

/// Symbol rate from the spectral line that |x|² has at the symbol rate (a QAM signal is
/// cyclostationary with period 1/Rs). Searches `lo..hi` Hz. Returns (rate, line strength dB).
pub fn estimate_symbol_rate(x: &[C32], fs: f64, lo: f64, hi: f64) -> (f64, f32) {
    // largest power of two that fits, at most 2^19 (~26 ms at 20 Msps, 6 Hz resolution)
    let mut n = 1usize << 19;
    while n > x.len() {
        n >>= 1;
    }
    let mut buf: Vec<Complex<f32>> = x[..n]
        .iter()
        .map(|c| Complex::new(c.norm_sqr(), 0.0))
        .collect();
    // remove the mean (the huge DC line) before the FFT
    let mean = buf.iter().map(|c| c.re).sum::<f32>() / n as f32;
    buf.iter_mut().for_each(|c| c.re -= mean);
    fft_inplace(&mut buf);
    let mag: Vec<f32> = buf.iter().map(|c| c.norm_sqr()).collect();
    let bin_hz = fs / n as f64;
    let a = ((lo / bin_hz) as usize).max(1);
    let b = ((hi / bin_hz) as usize).min(n / 2 - 1);
    if b <= a + 4 {
        return (0.0, 0.0);
    }
    let (pk, pv) = peak_refined(&mag, a, b);
    let bg = median(&mag[a..b]).max(1e-30);
    (pk * bin_hz, 10.0 * (pv / bg).log10())
}

/// Carrier offset from the line x⁴ has at 4·Δf (square QAM has E[a⁴] ≠ 0). Searches ±`max` Hz.
fn estimate_freq_offset(y: &[C32], fs: f64, max: f64) -> (f64, f32) {
    let mut n = 1usize << 18;
    while n > y.len() {
        n >>= 1;
    }
    // skip the filter's start-up
    let start = (y.len() - n).min(2048);
    let mut buf: Vec<Complex<f32>> = y[start..start + n]
        .iter()
        .map(|c| {
            let c2 = c * c;
            c2 * c2
        })
        .collect();
    fft_inplace(&mut buf);
    let mag: Vec<f32> = buf.iter().map(|c| c.norm_sqr()).collect();
    let bin_hz = fs / n as f64;
    let kmax = ((4.0 * max / bin_hz) as usize).min(n / 2 - 2);
    // search bins −kmax..kmax (negative frequencies wrap to the top of the FFT)
    let mut best = (0i64, 0f32);
    for k in -(kmax as i64)..=(kmax as i64) {
        let idx = k.rem_euclid(n as i64) as usize;
        if mag[idx] > best.1 {
            best = (k, mag[idx]);
        }
    }
    // parabolic refinement around the peak
    let at = |k: i64| mag[k.rem_euclid(n as i64) as usize] as f64;
    let (a, b, c) = (at(best.0 - 1), at(best.0), at(best.0 + 1));
    let d = a - 2.0 * b + c;
    let frac = if d.abs() > 1e-30 { 0.5 * (a - c) / d } else { 0.0 };
    let bg = median(&mag[..mag.len().min(4096)]).max(1e-30);
    (
        (best.0 as f64 + frac) * bin_hz / 4.0,
        10.0 * (best.1 / bg).log10(),
    )
}

// ------------------------------------------------------------------ timing recovery

/// Cubic (4-point Lagrange) interpolation of `y` at fractional index `t`.
#[inline]
fn interp(y: &[C32], t: f64) -> C32 {
    let i = t.floor() as usize;
    let mu = (t - i as f64) as f32;
    let (a, b, c, d) = (y[i - 1], y[i], y[i + 1], y[i + 2]);
    // Lagrange weights for points at −1, 0, 1, 2
    let w0 = -mu * (mu - 1.0) * (mu - 2.0) / 6.0;
    let w1 = (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0;
    let w2 = -(mu + 1.0) * mu * (mu - 2.0) / 2.0;
    let w3 = (mu + 1.0) * mu * (mu - 1.0) / 6.0;
    a * w0 + b * w1 + c * w2 + d * w3
}

/// Gardner timing recovery. Returns samples at 2 per symbol: [mid, strobe, mid, strobe, …]
/// (strobes at odd indices) and the average period correction (fraction) at the end.
fn gardner(y: &[C32], sps: f64) -> (Vec<C32>, f64) {
    let n = y.len();
    let mut out = Vec::with_capacity((n as f64 / sps * 2.0) as usize + 4);
    // normalise the error by the signal power so the loop gain doesn't depend on the level
    let pwr = y.iter().step_by(7).map(|c| c.norm_sqr()).sum::<f32>() / (n / 7).max(1) as f32;
    let norm = 1.0 / pwr.max(1e-20) as f64;
    // loop gains (per symbol): proportional and integral. Small: the clock offset is found
    // by the integrator in a few thousand symbols, and the pattern jitter of Gardner's
    // detector at α = 0.15 stays well below the 256-QAM decision distance.
    let kp = knob("KP", 4e-3) as f64;
    let ki = knob("KI", 4e-6) as f64;
    let mut integ = 0.0f64;
    let mut t = 8.0f64; // position of the next mid-point sample
    let mut prev = C32::new(0.0, 0.0);
    while t + sps + 4.0 < n as f64 {
        let mid = interp(y, t);
        let ts = t + 0.5 * sps * (1.0 + integ);
        let st = interp(y, ts);
        // Gardner: e = Re{(y[k−1] − y[k]) · conj(y[k−½])}; e < 0 means sampling late
        let e = ((prev - st) * mid.conj()).re as f64 * norm;
        let e = e.clamp(-2.0, 2.0);
        integ += ki * e;
        integ = integ.clamp(-0.01, 0.01);
        out.push(mid);
        out.push(st);
        prev = st;
        t = ts + 0.5 * sps * (1.0 + integ + kp * e);
    }
    (out, integ)
}

// ------------------------------------------------------------------ equaliser + carrier loop

/// Grid scale: a square M-QAM with odd coordinates ±1, ±3, … has average power 2(M−1)/3.
fn grid_scale(order: u32) -> f32 {
    (2.0 * (order as f32 - 1.0) / 3.0).sqrt()
}

/// Nearest odd coordinate for `v` (already in grid units) with `half` levels per side.
#[inline]
fn slice_axis(v: f32, levels: i32) -> i32 {
    // odd values: 2·round((v−1)/2)+1, clamped to ±(2·levels−1)
    let k = ((v - 1.0) * 0.5).round() as i32;
    (2 * k + 1).clamp(-(2 * levels - 1), 2 * levels - 1)
}

/// Equaliser length in T/2 taps (32 symbols) and the position of the main tap. Most of the
/// span is after the main tap: cable echoes (reflections at taps, splitters and connectors)
/// arrive late, up to a few µs (1 µs ≈ 7 symbols).
const NTAPS: usize = 64;
const CENTER: usize = 16;

/// Development knob: a number from the environment (CATV_<NAME>) or the default.
pub fn knob(name: &str, default: f32) -> f32 {
    std::env::var(format!("CATV_{name}"))
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

/// Fractionally spaced, *widely linear* equaliser with its phase loop.
///
/// Widely linear: besides the usual taps `w` on the signal it has taps `v` on the conjugate
/// signal. A zero-IF receiver like the HackRF has a small gain/phase mismatch between its I
/// and Q paths, which adds a mirror image of the channel onto itself (the channel sits on
/// 0 Hz, so its image falls right on top of it); the `v` taps learn to cancel that image,
/// which an ordinary equaliser can't.
#[derive(Clone)]
struct Equalizer {
    w: [C32; NTAPS],
    v: [C32; NTAPS],
    theta: f32,
    freq: f32,
    /// phase loop gains (per symbol)
    ka: f32,
    kb: f32,
    /// adapt the conjugate taps in decision-directed mode
    wl: bool,
}

impl Equalizer {
    fn new() -> Self {
        let mut w = [C32::new(0.0, 0.0); NTAPS];
        w[CENTER] = C32::new(1.0, 0.0);
        Self {
            w,
            v: [C32::new(0.0, 0.0); NTAPS],
            theta: 0.0,
            freq: 0.0,
            ka: knob("KA", 0.15),
            kb: knob("KB", 2e-4),
            wl: knob("WL", 1.0) > 0.5,
        }
    }
    /// Filter output for symbol k: taps over z[2k+2 ..= 2k+1+NTAPS]; tap CENTER sits on the
    /// strobe sample 2k+1+NTAPS−CENTER (odd, because NTAPS − CENTER is even).
    #[inline]
    fn output(&self, z: &[C32], k: usize) -> C32 {
        let base = 2 * k + 1 + NTAPS;
        // the NTAPS samples as a fixed-size array (no bounds checks in the loop); tap i sits
        // on z[base − i] = xs[NTAPS − 1 − i]
        let xs: &[C32; NTAPS] = z[base + 1 - NTAPS..=base].try_into().unwrap();
        // w·x + v·x* written out in real arithmetic, summed in 8 lanes so the compiler can
        // use SIMD (a single running sum can't be reordered)
        let mut ar = [0f32; 8];
        let mut ai = [0f32; 8];
        for i in 0..NTAPS {
            let x = xs[NTAPS - 1 - i];
            let (w, v) = (self.w[i], self.v[i]);
            ar[i % 8] += (w.re + v.re) * x.re + (v.im - w.im) * x.im;
            ai[i % 8] += (w.im + v.im) * x.re + (w.re - v.re) * x.im;
        }
        C32::new(ar.iter().sum(), ai.iter().sum())
    }
    /// LMS-type update with error `err` (desired − output, in signal units) and step `mu`.
    /// `wl`: also adapt the conjugate taps. Not during CMA: the modulus of s* is that of s,
    /// so a blind widely linear equaliser can drift towards a mix of s and s*.
    #[inline]
    fn update(&mut self, z: &[C32], k: usize, err: C32, mu: f32, wl: bool) {
        let base = 2 * k + 1 + NTAPS;
        let xs: &[C32; NTAPS] = z[base + 1 - NTAPS..=base].try_into().unwrap();
        let e = err * mu;
        for i in 0..NTAPS {
            let x = xs[NTAPS - 1 - i];
            self.w[i] += e * x.conj();
        }
        if wl {
            for i in 0..NTAPS {
                let x = xs[NTAPS - 1 - i];
                self.v[i] += e * x;
            }
        }
    }
    /// Number of symbols available in `z`.
    fn symbols(z: &[C32]) -> usize {
        (z.len().saturating_sub(NTAPS + 2)) / 2
    }

    /// Blind CMA over symbols `k0..k1`. `r2` = E|a|⁴ / E|a|² of the constellation.
    fn cma(&mut self, z: &[C32], k0: usize, k1: usize, r2: f32, mu: f32) {
        for k in k0..k1 {
            let y = self.output(z, k);
            let e = y * (r2 - y.norm_sqr());
            self.update(z, k, e, mu, false);
        }
    }

    /// Decision-directed equalisation with a 2nd-order phase loop over `k0..k1`. Collects
    /// decisions (`dec`), points (`pts`, unit power), and returns the MER over the last half.
    #[allow(clippy::too_many_arguments)]
    fn dd(
        &mut self,
        z: &[C32],
        k0: usize,
        k1: usize,
        order: u32,
        mu: f32,
        mut dec: Option<&mut Vec<Decision>>,
        mut pts: Option<&mut Vec<C32>>,
    ) -> f32 {
        let levels = ((order as f32).sqrt() as i32) / 2;
        let scale = grid_scale(order);
        let (ka, kb) = (self.ka, self.kb);
        let mut es = 0f64;
        let mut ss = 0f64;
        let half = k0 + (k1 - k0) / 2;
        for k in k0..k1 {
            let raw = self.output(z, k);
            let rot = C32::new(self.theta.cos(), -self.theta.sin());
            let y = raw * rot * scale; // grid units
            let dd = decide(y, levels);
            let d = C32::new(dd.x as f32, dd.y as f32);
            let err = d - y;
            // phase error: angle of y relative to the decision
            let pe = (y * d.conj()).im / d.norm_sqr().max(1.0);
            self.freq += kb * pe;
            self.theta += self.freq + ka * pe;
            if self.theta > std::f32::consts::PI {
                self.theta -= 2.0 * std::f32::consts::PI;
            } else if self.theta < -std::f32::consts::PI {
                self.theta += 2.0 * std::f32::consts::PI;
            }
            // LMS on the un-rotated error, back in signal units
            let e_sig = err * rot.conj() * (1.0 / scale);
            self.update(z, k, e_sig, mu, self.wl);
            if k >= half {
                es += err.norm_sqr() as f64;
                ss += d.norm_sqr() as f64;
            }
            if let Some(v) = dec.as_deref_mut() {
                v.push(dd);
            }
            if let Some(p) = pts.as_deref_mut() {
                p.push(y * (1.0 / scale));
            }
        }
        if es <= 0.0 {
            return 60.0;
        }
        (10.0 * (ss / es).log10()) as f32
    }
}

// ------------------------------------------------------------------ the receiver

/// Demodulates a capture. `fs` = sample rate, `rs_hint` = symbol rate to use instead of the
/// estimate (None = estimate in 5.0–7.2 MHz), `want_decisions` = keep decisions for FEC.
pub fn demodulate(x: &[C32], fs: f64, rs_hint: Option<f64>, want_decisions: bool) -> QamResult {
    let mut r = QamResult::default();
    // CATV_TIMING=1: print how long each stage takes (development)
    let timing = std::env::var_os("CATV_TIMING").is_some();
    let t0 = std::time::Instant::now();
    let lap = |what: &str| {
        if timing {
            println!("timing: {what} at {:.0} ms", t0.elapsed().as_secs_f64() * 1000.0);
        }
    };
    if x.len() < 200_000 {
        r.notes.push("capture too short".into());
        return r;
    }
    // --- DC: the HackRF's LO leakage sits right in the middle of the channel; subtract it
    let mean = x.iter().fold(C32::new(0.0, 0.0), |a, &b| a + b) / x.len() as f32;
    // power and E[x²] from every third sample, DC removed on the fly (no copy of the
    // capture yet: these buffers are big and the memory traffic is what limits the speed
    // when many captures are decoded at once)
    let n3 = (x.len() / 3).max(1) as f32;
    let (pwr, m2) = x.iter().step_by(3).fold((0f32, C32::new(0.0, 0.0)), |(p, m), &c| {
        let d = c - mean;
        (p + d.norm_sqr(), m + d * d)
    });
    let (pwr, m2) = (pwr / n3, m2 / n3);
    r.level_db = 10.0 * pwr.max(1e-20).log10();
    // --- I/Q imbalance, first order: a proper (circular) signal has E[x²] = 0; a gain/phase
    // mismatch r = μs + νs* makes E[r²] ≈ 2·μν·E|s|². Removing β·r* with β = E[r²] / 2E|r|²
    // cancels most of the mirror image; the widely linear equaliser cleans up the rest.
    let beta = m2 / (2.0 * pwr.max(1e-20));
    let beta = if knob("IQ", 1.0) > 0.5 { beta } else { C32::new(0.0, 0.0) };
    // DC and image removed in one pass
    let xs: Vec<C32> = x
        .iter()
        .map(|&c| {
            let d = c - mean;
            d - beta * d.conj()
        })
        .collect();
    r.notes.push(format!(
        "I/Q image {:.1} dBc corrected",
        20.0 * beta.norm().max(1e-6).log10()
    ));

    // --- symbol rate. Look at |x|² after a wide channel filter (rejects the neighbours,
    // which have their own symbol-rate lines).
    let pre = rrc_taps(fs / 7.0e6, 0.35, 8);
    let xf = fir_parallel(&xs[..xs.len().min(1 << 19)], &pre);
    let (rs_est, line_db) = estimate_symbol_rate(&xf, fs, 5.0e6, 7.2e6);
    r.rate_line_db = line_db;
    drop(xf);
    let rs = match rs_hint {
        Some(v) => v,
        None => rs_est,
    };
    r.symbol_rate = rs;
    r.notes.push(format!(
        "symbol rate {:.4} MS/s (line {:.1} dB)",
        rs_est / 1e6,
        line_db
    ));
    if rs_hint.is_none() && line_db < 8.0 {
        r.notes.push("no symbol-rate line: not single-carrier QAM".into());
        return r;
    }
    let sps = fs / rs;
    lap("DC, I/Q, symbol rate");

    // --- matched filter
    let taps = rrc_taps(sps, ROLLOFF, 10);
    let mut y = fir_parallel(&xs, &taps);
    drop(xs);

    // --- coarse carrier offset, then derotate (f64 phase accumulator, no drift)
    let (df, fline) = estimate_freq_offset(&y, fs, 200e3);
    r.freq_offset = df;
    r.notes.push(format!("carrier offset {df:+.0} Hz (x⁴ line {fline:.1} dB)"));
    let w = -2.0 * std::f64::consts::PI * df / fs;
    for (i, v) in y.iter_mut().enumerate() {
        let ph = w * i as f64;
        *v *= C32::new(ph.cos() as f32, ph.sin() as f32);
    }

    lap("matched filter, carrier offset");
    // --- timing recovery
    let (mut z, integ) = gardner(&y, sps);
    lap("timing recovery");
    drop(y);
    r.clock_ppm = integ * 1e6;
    // normalise to unit power
    let p = z.iter().skip(1).step_by(2).map(|c| c.norm_sqr()).sum::<f32>()
        / (z.len() / 2).max(1) as f32;
    let g = 1.0 / p.max(1e-20).sqrt();
    z.iter_mut().for_each(|c| *c *= g);
    let nsym = Equalizer::symbols(&z);
    if nsym < 60_000 {
        r.notes.push("too few symbols".into());
        return r;
    }

    // --- blind start: CMA, two passes with falling step size
    let mut eq = Equalizer::new();
    let ncma = 40_000.min(nsym / 3);
    eq.cma(&z, 0, ncma / 2, 1.36, knob("MU_CMA1", 5e-4));
    eq.cma(&z, ncma / 2, ncma, 1.36, knob("MU_CMA2", 1e-4));
    if knob("DIAG", 0.0) > 0.5 {
        let raw: Vec<C32> = (ncma..ncma + 20_000).map(|k| eq.output(&z, k)).collect();
        save_png(&raw, "catv_cma.png");
        save_png(&raw[..2000], "catv_cma_short.png");
        // the same 2000 symbols derotated by the 4th-power phase of that short window
        let m4 = raw[..2000].iter().fold(C32::new(0.0, 0.0), |a, c| a + (c * c) * (c * c));
        let ph = (m4.arg() - std::f32::consts::PI) / 4.0;
        let rot = C32::new(ph.cos(), -ph.sin());
        let d: Vec<C32> = raw[..2000].iter().map(|c| c * rot).collect();
        save_png(&d, "catv_cma_short_rot.png");
        // all 20000, derotated block by block (500 symbols), phases unwrapped in quarter turns
        let mut out = Vec::new();
        let mut prev = 0f32;
        for blk in raw.chunks(500) {
            let m4 = blk.iter().fold(C32::new(0.0, 0.0), |a, c| a + (c * c) * (c * c));
            let mut ph = (m4.arg() - std::f32::consts::PI) / 4.0;
            let q = std::f32::consts::FRAC_PI_2;
            while ph - prev > q / 2.0 { ph -= q; }
            while ph - prev < -q / 2.0 { ph += q; }
            prev = ph;
            let rot = C32::new(ph.cos(), -ph.sin());
            out.extend(blk.iter().map(|c| c * rot));
            println!("block phase {:.1}°", ph.to_degrees());
        }
        save_png(&out, "catv_cma_blockrot.png");
        let pre: Vec<C32> = (ncma..ncma + 20_000).map(|k| z[2 * k + 1 + NTAPS - CENTER]).collect();
        save_png(&pre, "catv_pre.png");
    }

    lap("CMA");
    // --- order: try each from the CMA state on the same stretch, keep the best MER
    let ntry = 25_000.min((nsym - ncma) / 2);
    let mut best = (0u32, -99f32, eq.clone());
    for order in [16u32, 64, 256] {
        let mut e = eq.clone();
        let mer = e.dd(&z, ncma, ncma + ntry, order, knob("MU_DD1", 2e-4), None, None);
        r.mer_by_order.push((order, mer));
        if mer > best.1 {
            best = (order, mer, e);
        }
    }
    let (order, _, mut eq) = best;
    lap("order trial");
    // a wrong grid gives ~10–15 dB; locked 64-QAM needs ~22 dB and 256-QAM ~28 dB to decode
    let locked_mer = match order {
        16 => 14.0,
        64 => 19.0,
        _ => 24.0,
    };

    // --- the rest of the capture: decisions and the constellation
    let k0 = ncma + ntry;
    let mut dec = Vec::new();
    let mut pts = Vec::new();
    // In blocks of 20 000 symbols. A decision-directed loop that loses lock (a burst of noise,
    // a cycle slip) can wander off for good; when a block's MER falls well below the best
    // block so far, the equaliser and phase loop are put back to the state after the last good
    // block. The MER reported is the median over the blocks.
    let block = 20_000;
    let mu = knob("MU_DD2", 1e-4);
    let mut good = eq.clone();
    let mut best_mer = f32::MIN;
    let mut mers = Vec::new();
    let mut restores = 0;
    let mut k = k0;
    while k < nsym {
        let k1 = (k + block).min(nsym);
        if k1 - k < 2000 {
            break;
        }
        let m = eq.dd(
            &z,
            k,
            k1,
            order,
            mu,
            want_decisions.then_some(&mut dec),
            Some(&mut pts),
        );
        if m < best_mer - 4.0 && best_mer >= locked_mer {
            eq = good.clone();
            restores += 1;
        } else {
            good = eq.clone();
            best_mer = best_mer.max(m);
        }
        mers.push(m);
        if knob("DIAG", 0.0) > 0.5 && mers.len() <= 30 {
            println!("block {} MER {m:.1} freq {:.2e} theta {:.2}", mers.len(), eq.freq, eq.theta);
        }
        k = k1;
    }
    let mut mer = if mers.is_empty() { 0.0 } else { median(&mers) };
    lap("decision-directed equaliser");
    // --- second pass on the phase. The loop above is causal: it can only react to phase noise
    // after it happened. Offline we can do better: take each symbol's residual phase against its
    // decision, smooth it with a centred (zero-lag) moving average, take that out, decide again.
    let w = knob("SMOOTH", 8.0) as usize;
    if w > 0 && pts.len() > 4 * w {
        let (m2, newdec) = smooth_phase(&pts, order, w, &mut pts.clone());
        if m2 > mer {
            r.notes.push(format!("phase smoothing: MER {mer:.1} → {m2:.1} dB"));
            mer = m2;
            if want_decisions {
                dec = newdec.0;
            }
            pts = newdec.1;
        }
    }
    lap("phase smoothing");
    if restores > 0 {
        r.notes.push(format!("equaliser restored {restores}× after losing lock"));
    }
    r.mer_db = mer;
    r.order = if mer >= locked_mer { order } else { 0 };
    r.notes.push(format!(
        "best grid {order}-QAM, MER {mer:.1} dB ({})",
        r.mer_by_order
            .iter()
            .map(|(o, m)| format!("{o}: {m:.1}"))
            .collect::<Vec<_>>()
            .join(", ")
    ));
    if knob("DIAG", 0.0) > 0.5 {
        diag(&pts, order);
    }
    // keep the last few thousand points for the plot
    let keep = 4000.min(pts.len());
    r.points = pts[pts.len() - keep..].to_vec();
    if want_decisions {
        r.symbols = pts;
    }
    r.decisions = dec;
    r
}

/// Development: error split into radial / tangential parts per amplitude ring, and the
/// error spectrum's shape (white noise vs phase noise), printed to stdout.
/// Zero-lag phase smoothing (see the second pass in `demodulate`): returns the new MER and
/// (decisions, points). `scratch` is reused for the corrected points.
#[allow(clippy::type_complexity)]
fn smooth_phase(pts: &[C32], order: u32, w: usize, scratch: &mut Vec<C32>) -> (f32, (Vec<Decision>, Vec<C32>)) {
    let levels = ((order as f32).sqrt() as i32) / 2;
    let scale = grid_scale(order);
    // residual phase per symbol as a unit phasor weighted by |d|² (outer points tell the
    // phase best), summed over a sliding window → angle of the sum = smoothed phase
    let n = pts.len();
    let mut ph: Vec<C32> = Vec::with_capacity(n);
    for p in pts {
        let y = *p * scale;
        let d = C32::new(slice_axis(y.re, levels) as f32, slice_axis(y.im, levels) as f32);
        ph.push(y * d.conj());
    }
    let mut prefix = Vec::with_capacity(n + 1);
    prefix.push(C32::new(0.0, 0.0));
    for v in &ph {
        let last = *prefix.last().unwrap();
        prefix.push(last + v);
    }
    scratch.clear();
    let mut dec = Vec::with_capacity(n);
    let (mut es, mut ss) = (0f64, 0f64);
    for k in 0..n {
        let a = k.saturating_sub(w);
        let b = (k + w + 1).min(n);
        let sum = prefix[b] - prefix[a];
        let rot = if sum.norm() > 0.0 { sum.conj() / sum.norm() } else { C32::new(1.0, 0.0) };
        let y = pts[k] * rot * scale;
        let dd = decide(y, levels);
        let d = C32::new(dd.x as f32, dd.y as f32);
        es += (d - y).norm_sqr() as f64;
        ss += d.norm_sqr() as f64;
        dec.push(dd);
        scratch.push(y * (1.0 / scale));
    }
    let mer = if es > 0.0 { (10.0 * (ss / es).log10()) as f32 } else { 60.0 };
    (mer, (dec, std::mem::take(scratch)))
}

/// Data-aided second pass on the phase. Like the smoothing pass, but where the transmitted
/// symbol is known (from packets Reed-Solomon corrected, see `fec::known_decisions`) the
/// residual phase is measured against that symbol instead of the decision. Inside a burst of
/// phase noise the decisions themselves go wrong and drag the phase estimate along with them;
/// the known symbols (about 3 in 4 at the HackRF's ~29 dB MER) don't.
/// Returns the new MER (against the known symbols where known), decisions and points.
pub fn refine_phase(pts: &[C32], order: u32, known: &[Option<Decision>], w: usize) -> (f32, Vec<Decision>, Vec<C32>) {
    let levels = ((order as f32).sqrt() as i32) / 2;
    let scale = grid_scale(order);
    let n = pts.len().min(known.len());
    // residual phasor per symbol, weighted by |d|² (outer points tell the phase best); known
    // symbols get a higher weight since they can't be wrong
    let kw = knob("KNOWN_W", 16.0);
    let mut prefix = Vec::with_capacity(n + 1);
    prefix.push(C32::new(0.0, 0.0));
    for k in 0..n {
        let y = pts[k] * scale;
        let v = match known[k] {
            Some(d) => y * C32::new(d.x as f32, d.y as f32).conj() * kw,
            None => {
                let d = C32::new(slice_axis(y.re, levels) as f32, slice_axis(y.im, levels) as f32);
                y * d.conj()
            }
        };
        let last = *prefix.last().unwrap();
        prefix.push(last + v);
    }
    let mut dec = Vec::with_capacity(n);
    let mut out = Vec::with_capacity(n);
    let (mut es, mut ss) = (0f64, 0f64);
    for k in 0..n {
        let a = k.saturating_sub(w);
        let b = (k + w + 1).min(n);
        let sum = prefix[b] - prefix[a];
        let rot = if sum.norm() > 0.0 { sum.conj() / sum.norm() } else { C32::new(1.0, 0.0) };
        let y = pts[k] * rot * scale;
        let dd = decide(y, levels);
        let d = match known[k] {
            Some(kd) => C32::new(kd.x as f32, kd.y as f32),
            None => C32::new(dd.x as f32, dd.y as f32),
        };
        es += (d - y).norm_sqr() as f64;
        ss += d.norm_sqr() as f64;
        dec.push(dd);
        out.push(y * (1.0 / scale));
    }
    let mer = if es > 0.0 { (10.0 * (ss / es).log10()) as f32 } else { 60.0 };
    (mer, dec, out)
}

/// Development: density plot of points (unit power) into a PNG.
pub fn save_png(pts: &[C32], path: &str) {
    let n = 400u32;
    let mut img = image::GrayImage::new(n, n);
    let mut acc = vec![0u32; (n * n) as usize];
    for p in pts {
        let x = ((p.re / 1.6 + 1.0) * 0.5 * n as f32) as i64;
        let y = ((1.0 - p.im / 1.6) * 0.5 * n as f32) as i64;
        if x >= 0 && y >= 0 && x < n as i64 && y < n as i64 {
            acc[(y as u32 * n + x as u32) as usize] += 1;
        }
    }
    let mx = *acc.iter().max().unwrap_or(&1) as f32;
    for (i, a) in acc.iter().enumerate() {
        let v = ((*a as f32 / mx).sqrt() * 255.0) as u8;
        img.put_pixel(i as u32 % n, i as u32 / n, image::Luma([v]));
    }
    let _ = img.save(path);
}

fn diag(pts: &[C32], order: u32) {
    save_png(&pts[pts.len() / 2..], "catv_dd.png");
    let levels = ((order as f32).sqrt() as i32) / 2;
    let scale = grid_scale(order);
    let mut rings: std::collections::BTreeMap<i32, (f64, f64, usize)> = Default::default();
    for p in pts.iter().skip(pts.len() / 2) {
        let y = *p * scale;
        let d = C32::new(slice_axis(y.re, levels) as f32, slice_axis(y.im, levels) as f32);
        let e = y - d;
        let u = d / d.norm();
        let rad = (e * u.conj()).re;
        let tan = (e * u.conj()).im;
        let key = d.norm_sqr() as i32;
        let r = rings.entry(key).or_default();
        r.0 += (rad * rad) as f64;
        r.1 += (tan * tan) as f64;
        r.2 += 1;
    }
    for (k, (r, t, n)) in rings.iter().step_by(4) {
        println!(
            "ring |d|²={k:4}: rms radial {:.3} tangential {:.3} (n {n})",
            (r / *n as f64).sqrt(),
            (t / *n as f64).sqrt()
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Makes an RRC-shaped QAM signal at `fs` with symbol rate `rs`, a carrier offset and noise.
    fn synth(order: u32, fs: f64, rs: f64, df: f64, snr_db: f64, n: usize) -> (Vec<C32>, Vec<Decision>) {
        let levels = ((order as f64).sqrt() as i32) / 2;
        let mut seed = 12345u64;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        // symbols at 8 samples per symbol, then RRC, then resample to fs by linear interp
        let up = 8.0;
        let nsym = (n as f64 / fs * rs) as usize + 40;
        let mut syms = Vec::with_capacity(nsym);
        let mut dec = Vec::new();
        for _ in 0..nsym {
            let x = 2 * (rnd() % (2 * levels as u64)) as i32 - (2 * levels - 1);
            let y = 2 * (rnd() % (2 * levels as u64)) as i32 - (2 * levels - 1);
            dec.push(Decision { x: x as i8, y: y as i8, q: 255 });
            syms.push(C32::new(x as f32, y as f32) / grid_scale(order));
        }
        let mut upv = vec![C32::new(0.0, 0.0); (nsym as f64 * up) as usize];
        for (i, s) in syms.iter().enumerate() {
            upv[(i as f64 * up) as usize] = *s;
        }
        let h = rrc_taps(up, ROLLOFF, 10);
        let shaped = fir_parallel(&upv, &h);
        let mut out = Vec::with_capacity(n);
        let noise = 10f64.powf(-snr_db / 20.0) as f32 * 0.12;
        for i in 0..n {
            let t = i as f64 / fs * rs * up + 100.0;
            let k = t.floor() as usize;
            let mu = (t - k as f64) as f32;
            let s = shaped[k] * (1.0 - mu) + shaped[k + 1] * mu;
            let ph = 2.0 * std::f64::consts::PI * df * i as f64 / fs;
            let nr = ((rnd() % 2000) as f32 / 1000.0 - 1.0) * noise;
            let ni = ((rnd() % 2000) as f32 / 1000.0 - 1.0) * noise;
            out.push(s * C32::new(ph.cos() as f32, ph.sin() as f32) * 3.0 + C32::new(nr, ni));
        }
        (out, dec)
    }

    #[test]
    fn locks_256qam() {
        let (x, _) = synth(256, 20e6, 6.875e6, 3_000.0, 40.0, 600_000);
        let r = demodulate(&x, 20e6, None, false);
        eprintln!("{:#?}", r.notes);
        assert!((r.symbol_rate - 6.875e6).abs() < 2e3, "rate {}", r.symbol_rate);
        assert!((r.freq_offset - 3000.0).abs() < 200.0);
        assert_eq!(r.order, 256);
        assert!(r.mer_db > 26.0);
    }

    #[test]
    fn mer_vs_snr() {
        for snr in [24.0, 27.0, 30.0, 33.0] {
            let (x, _) = synth(256, 20e6, 6.9e6, 1_400.0, snr, 600_000);
            let r = demodulate(&x, 20e6, None, false);
            eprintln!("snr param {snr}: {}", r.notes.last().unwrap());
        }
    }

    #[test]
    fn locks_64qam() {
        let (x, _) = synth(64, 20e6, 6.952e6, -7_000.0, 35.0, 600_000);
        let r = demodulate(&x, 20e6, None, false);
        eprintln!("{:#?}", r.notes);
        assert!((r.symbol_rate - 6.952e6).abs() < 2e3);
        assert_eq!(r.order, 64);
    }
}
