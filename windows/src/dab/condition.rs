//! Cleans up the DAB channel samples before they reach the native decoder:
//!
//! 1. **Carrier removal.** Steady carriers inside the block (clock spurs, the HackRF's own DC
//!    offset) keep the level up during the null symbol, the short silence the decoder uses to
//!    find the start of a frame, so it never locked although the ensemble itself was fine.
//!    An averaged spectrum finds lines that stick out of their surroundings; each one is
//!    followed by a narrow tracking filter and subtracted.
//! 2. **Channel filter.** A low-pass that keeps the 1.536 MHz wide block and takes out what the
//!    2.048 MS/s capture holds beside it (the edge of a strong neighbouring block, noise).

use crate::dsp::C32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

const RATE: f64 = 2_048_000.0;
/// 1 kHz bins: the DAB subcarrier spacing, so the ensemble itself gives a flat spectrum.
const FFT_N: usize = 2048;
/// Spectra per detection: 0.1 s for the first one, so a scan isn't held up, then 0.5 s.
const FIRST_FRAMES: usize = 100;
const FRAMES: usize = 500;
/// Half width of the block in bins (768 kHz).
const BLOCK: i32 = 768;
/// A line must stand this far above the median of its surroundings (9 dB as power).
const LINE_RATIO: f32 = 8.0;
/// Surroundings: this many bins on each side, without the 3 nearest (the window's skirts).
const AROUND: i32 = 24;
const MAX_NOTCHES: usize = 8;
/// Tracking bandwidth of a notch (one-sided, Hz): about a third of one of 1536 subcarriers.
const NOTCH_HZ: f64 = 200.0;
/// Samples between frequency corrections of a notch (1 ms).
const TRACK_LEN: u32 = 2048;
const TAPS: usize = 65;
const CUTOFF_HZ: f64 = 856_000.0;

/// Follows one carrier: mixes it to 0 Hz, low-passes it to get its amplitude and phase, and
/// subtracts it again.
struct Notch {
    freq: f64,
    phase: C32,
    step: C32,
    est: C32,
    prev: C32,
    n: u32,
    /// Detections in a row that didn't see the line any more.
    missed: u32,
}

impl Notch {
    fn new(freq: f64) -> Self {
        let mut s = Self {
            freq,
            phase: C32::new(1.0, 0.0),
            step: C32::new(1.0, 0.0),
            est: C32::default(),
            prev: C32::default(),
            n: 0,
            missed: 0,
        };
        s.set_freq(freq);
        s
    }
    fn set_freq(&mut self, f: f64) {
        self.freq = f;
        let w = std::f64::consts::TAU * f / RATE;
        self.step = C32::new(w.cos() as f32, w.sin() as f32);
    }
    #[inline]
    fn run(&mut self, x: C32, k: f32) -> C32 {
        self.est += (x * self.phase.conj() - self.est) * k;
        let y = x - self.est * self.phase;
        self.phase *= self.step;
        self.n += 1;
        if self.n == TRACK_LEN {
            self.n = 0;
            // keep |phase| = 1 despite rounding
            self.phase /= self.phase.norm();
            // the estimate turns at the remaining frequency error: take a part of it out
            let turn = (self.est * self.prev.conj()).arg() as f64;
            if self.prev.norm_sqr() > 0.0 {
                let err = turn / std::f64::consts::TAU * RATE / TRACK_LEN as f64;
                self.set_freq(self.freq + 0.1 * err);
            }
            self.prev = self.est;
        }
        y
    }
}

pub struct Conditioner {
    fft: Arc<dyn Fft<f32>>,
    window: Vec<f32>,
    /// Input collected for the next spectrum, and the sum of spectra so far.
    block: Vec<C32>,
    power: Vec<f32>,
    frames: usize,
    wanted: usize,
    notches: Vec<Notch>,
    taps: [f32; TAPS],
    /// The last TAPS − 1 samples of the previous call, followed by the current ones.
    line: Vec<C32>,
}

impl Conditioner {
    pub fn new() -> Self {
        // Blackman-windowed sinc, unity gain at DC
        let mut taps = [0f32; TAPS];
        let fc = CUTOFF_HZ / RATE;
        let mut sum = 0.0;
        for (i, t) in taps.iter_mut().enumerate() {
            use std::f64::consts::{PI, TAU};
            let x = i as f64 - (TAPS - 1) as f64 / 2.0;
            let sinc = if x == 0.0 { 2.0 * fc } else { (TAU * fc * x).sin() / (PI * x) };
            let u = i as f64 / (TAPS - 1) as f64;
            let v = sinc * (0.42 - 0.5 * (TAU * u).cos() + 0.08 * (2.0 * TAU * u).cos());
            *t = v as f32;
            sum += v;
        }
        taps.iter_mut().for_each(|t| *t /= sum as f32);
        Self {
            fft: FftPlanner::new().plan_fft_forward(FFT_N),
            window: (0..FFT_N)
                .map(|i| 0.5 - 0.5 * (std::f32::consts::TAU * i as f32 / FFT_N as f32).cos())
                .collect(),
            block: Vec::with_capacity(FFT_N),
            power: vec![0.0; FFT_N],
            frames: 0,
            wanted: FIRST_FRAMES,
            notches: Vec::new(),
            taps,
            line: vec![C32::default(); TAPS - 1],
        }
    }

    /// Carriers being removed (Hz from the block centre).
    #[cfg(test)]
    pub fn carriers(&self) -> Vec<f64> {
        self.notches.iter().map(|n| n.freq).collect()
    }

    /// Forget everything (new channel).
    pub fn reset(&mut self) {
        self.block.clear();
        self.power.fill(0.0);
        self.frames = 0;
        self.wanted = FIRST_FRAMES;
        self.notches.clear();
        self.line.clear();
        self.line.resize(TAPS - 1, C32::default());
    }

    pub fn process(&mut self, x: &[C32], out: &mut Vec<C32>) {
        self.detect(x);
        let k = (std::f64::consts::TAU * NOTCH_HZ / RATE) as f32;
        let start = self.line.len();
        self.line.extend_from_slice(x);
        for n in &mut self.notches {
            for s in &mut self.line[start..] {
                *s = n.run(*s, k);
            }
        }
        out.clear();
        out.reserve(x.len());
        for w in self.line.windows(TAPS) {
            // real and imaginary parts apart, in a fixed-size loop the compiler can vectorise
            let (mut re, mut im) = (0f32, 0f32);
            // the taps are symmetric: fold the window to halve the multiplications
            for i in 0..TAPS / 2 {
                let s = w[i] + w[TAPS - 1 - i];
                re += s.re * self.taps[i];
                im += s.im * self.taps[i];
            }
            let m = w[TAPS / 2] * self.taps[TAPS / 2];
            out.push(C32::new(re + m.re, im + m.im));
        }
        let keep = self.line.len() - (TAPS - 1);
        self.line.drain(..keep);
    }

    /// Averages spectra of the (unfiltered) input and updates the notch list after `wanted`.
    fn detect(&mut self, mut x: &[C32]) {
        while !x.is_empty() {
            let n = (FFT_N - self.block.len()).min(x.len());
            self.block.extend_from_slice(&x[..n]);
            x = &x[n..];
            if self.block.len() < FFT_N {
                return;
            }
            for (s, w) in self.block.iter_mut().zip(&self.window) {
                *s *= *w;
            }
            self.fft.process(&mut self.block);
            for (p, s) in self.power.iter_mut().zip(&self.block) {
                *p += s.norm_sqr();
            }
            self.block.clear();
            self.frames += 1;
            if self.frames >= self.wanted {
                self.update_notches();
                self.power.fill(0.0);
                self.frames = 0;
                self.wanted = FRAMES;
            }
        }
    }

    fn update_notches(&mut self) {
        let at = |b: i32| self.power[b.rem_euclid(FFT_N as i32) as usize];
        // (ratio, frequency) of every line in the block
        let mut found: Vec<(f32, f64)> = Vec::new();
        let mut near = Vec::with_capacity(2 * AROUND as usize);
        for b in -BLOCK..=BLOCK {
            let p = at(b);
            if p <= at(b - 1) || p < at(b + 1) {
                continue;
            }
            near.clear();
            near.extend((4..=AROUND).flat_map(|d| [b - d, b + d]).filter(|i| i.abs() <= BLOCK).map(at));
            near.sort_by(f32::total_cmp);
            let ratio = p / near[near.len() / 2].max(1e-20);
            if ratio > LINE_RATIO {
                // Hann window: the amplitude ratio to the larger neighbour gives the position
                // between the bins
                let (l, r) = (at(b - 1).sqrt(), at(b + 1).sqrt());
                let (side, sign) = if r > l { (r, 1.0) } else { (l, -1.0) };
                let a = side / p.sqrt();
                let d = ((2.0 * a - 1.0) / (1.0 + a)).clamp(0.0, 0.5) as f64;
                found.push((ratio, (b as f64 + sign * d) * RATE / FFT_N as f64));
            }
        }
        found.sort_by(|a, b| b.0.total_cmp(&a.0));
        for n in &mut self.notches {
            if found.iter().any(|f| (f.1 - n.freq).abs() < 1500.0) {
                n.missed = 0;
            } else {
                n.missed += 1;
            }
        }
        self.notches.retain(|n| n.missed < 4);
        for (_, f) in found {
            if self.notches.len() >= MAX_NOTCHES {
                break;
            }
            if self.notches.iter().all(|n| (n.freq - f).abs() >= 1500.0) {
                self.notches.push(Notch::new(f));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Noise in the block with the DAB frame's silent null symbol (2656 of 196608 samples).
    fn frames(n: usize, carrier: Option<(f64, f32)>) -> Vec<C32> {
        let mut seed = 1u32;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed as f32 / u32::MAX as f32 - 0.5
        };
        (0..n)
            .map(|i| {
                let on = if i % 196_608 < 2656 { 0.0 } else { 0.1 };
                let mut s = C32::new(rnd(), rnd()) * on;
                if let Some((f, a)) = carrier {
                    let p = std::f64::consts::TAU * f * i as f64 / RATE;
                    s += C32::new(p.cos() as f32, p.sin() as f32) * a;
                }
                s
            })
            .collect()
    }
    /// Mean level inside the last null symbol over the overall mean level.
    fn null_ratio(y: &[C32]) -> f32 {
        let mean = |v: &[C32]| v.iter().map(|s| s.norm()).sum::<f32>() / v.len() as f32;
        let last = (y.len() / 196_608 - 1) * 196_608;
        mean(&y[last + 300..last + 2400]) / mean(&y[last..])
    }
    fn run(x: &[C32]) -> (Vec<C32>, Conditioner) {
        let mut c = Conditioner::new();
        let (mut all, mut out) = (Vec::new(), Vec::new());
        for b in x.chunks(65_536) {
            c.process(b, &mut out);
            all.extend_from_slice(&out);
        }
        (all, c)
    }

    #[test]
    fn carrier_in_the_null_symbol_is_removed() {
        let x = frames(196_608 * 12, Some((-344_310.0, 0.06)));
        assert!(null_ratio(&x) > 0.6, "the test signal must show the problem");
        let (y, c) = run(&x);
        assert_eq!(y.len(), x.len());
        assert_eq!(c.carriers().len(), 1);
        assert!((c.carriers()[0] + 344_310.0).abs() < 5.0, "{:?}", c.carriers());
        assert!(null_ratio(&y) < 0.15, "{}", null_ratio(&y));
    }

    #[test]
    fn clean_ensemble_gets_no_notches() {
        let (y, c) = run(&frames(196_608 * 12, None));
        assert!(c.carriers().is_empty(), "{:?}", c.carriers());
        assert!(null_ratio(&y) < 0.1);
    }

    #[test]
    fn neighbour_block_is_filtered_out() {
        let tone = |f: f64| -> f32 {
            let x: Vec<C32> = (0..20_000)
                .map(|i| {
                    let p = std::f64::consts::TAU * f * i as f64 / RATE;
                    C32::new(p.cos() as f32, p.sin() as f32)
                })
                .collect();
            let (y, _) = run(&x);
            20.0 * y[10_000].norm().log10()
        };
        assert!(tone(768_000.0).abs() < 1.0, "{}", tone(768_000.0));
        assert!(tone(950_000.0) < -40.0, "{}", tone(950_000.0));
    }
}
