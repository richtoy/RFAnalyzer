//! The wideband sweep (e.g. 100–1000 MHz) and the carrier classifier.
//!
//! **Sweep.** The HackRF runs at 20 MS/s; of each tuning only the middle ±5 MHz is used (the
//! analogue baseband filter droops towards ±7.5 MHz, which would put false dips into the
//! picture every segment). After each retune the blocks still stamped with the old frequency
//! and one more block (PLL settling) are thrown away, then one block of 131 072 samples is cut
//! into 200-point FFTs (100 kHz bins, Hann window) that are averaged in power. The DC bin is
//! interpolated from its neighbours. Complete sweeps are averaged (in power) with the previous
//! ones so the picture settles.
//!
//! **Classifier.** Cable downstream carriers are easy to tell apart by shape:
//! * SC-QAM (DVB-C and EuroDOCSIS 3.0): 8 MHz channels whose −3 dB width is the symbol rate
//!   (6.875–6.952 MHz), with a dip between neighbouring channels (roll-off 0.15)
//! * DOCSIS 3.1 OFDM: one flat block, typically 24–192 MHz wide, no dips inside
//! * narrow carriers: FM radio, out-of-band signalling, pilots, spurs
//!
//! The occupied parts of the spectrum are cut at their dips, and each piece is labelled by its
//! width. DVB-C and DOCSIS SC-QAM look identical here; the probe tells them apart (symbol rate,
//! then the transport stream: DOCSIS data travels on PID 0x1FFE).

use crate::dsp::C32;
use rustfft::num_complex::Complex;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// Sample rate for everything in CATV mode.
pub const RATE: u32 = 20_000_000;
/// Width used of each tuning (centred).
pub const SEG_HZ: f64 = 10e6;
/// Sweep bin width and the FFT size that gives it at 20 MS/s.
pub const BIN_HZ: f64 = 100e3;
const FFT_N: usize = 200;

/// What kind of carrier a piece of spectrum is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum CarrierKind {
    /// one 8 MHz single-carrier QAM channel (DVB-C or EuroDOCSIS)
    Qam,
    /// a wide flat block: DOCSIS 3.1 OFDM
    Ofdm,
    /// < 2 MHz: FM radio, OOB carrier, pilot, spur
    Narrow,
    /// wider than one channel but not flat: several channels without visible dips, analogue…
    #[default]
    Other,
}

impl CarrierKind {
    pub fn name(self) -> &'static str {
        match self {
            CarrierKind::Qam => "QAM 8 MHz",
            CarrierKind::Ofdm => "OFDM block",
            CarrierKind::Narrow => "narrow",
            CarrierKind::Other => "other",
        }
    }
}

/// One carrier found by the classifier.
#[derive(Clone, Debug, Default)]
pub struct Carrier {
    /// −3 dB edges and centre, Hz
    pub lo: f64,
    pub hi: f64,
    pub center: f64,
    /// mean level across the carrier, dBFS per 100 kHz
    pub level_db: f32,
    /// spread of the level inside the carrier, dB (OFDM blocks are flat: < 1.5 dB)
    pub ripple_db: f32,
    pub kind: CarrierKind,
}

impl Carrier {
    pub fn width(&self) -> f64 {
        self.hi - self.lo
    }
    /// Nominal 8 MHz channel centre: QAM centres are snapped to the nearest 0.25 MHz.
    pub fn tune_freq(&self) -> u64 {
        if self.kind == CarrierKind::Qam {
            ((self.center / 250e3).round() * 250e3) as u64
        } else {
            self.center.round() as u64
        }
    }
}

/// Sweep state (lives in the engine thread).
pub struct Sweep {
    pub start: f64,
    pub stop: f64,
    pub nbins: usize,
    /// power sums for the sweep in progress, and how many segments covered each bin
    acc: Vec<f64>,
    /// averaged result in dB (NaN where never measured)
    pub db: Vec<f32>,
    pub sweeps: u32,
    pub seg: usize,
    pub nseg: usize,
    /// blocks still to discard after a retune
    settle: u32,
    fft: Arc<dyn Fft<f32>>,
    window: Vec<f32>,
    /// power normalisation: 1 / (N · Σw²)
    norm: f32,
}

impl Sweep {
    pub fn new(start: f64, stop: f64) -> Self {
        let stop = stop.max(start + SEG_HZ);
        let nbins = ((stop - start) / BIN_HZ).round() as usize;
        let nseg = ((stop - start) / SEG_HZ).ceil() as usize;
        let window: Vec<f32> = (0..FFT_N)
            .map(|i| {
                let x = std::f32::consts::PI * 2.0 * i as f32 / FFT_N as f32;
                0.5 - 0.5 * x.cos()
            })
            .collect();
        let w2: f32 = window.iter().map(|w| w * w).sum();
        Self {
            start,
            stop,
            nbins,
            acc: vec![0.0; nbins],
            db: vec![f32::NAN; nbins],
            sweeps: 0,
            seg: 0,
            nseg,
            settle: 1,
            fft: FftPlanner::new().plan_fft_forward(FFT_N),
            window,
            norm: 1.0 / (FFT_N as f32 * w2),
        }
    }

    /// Hardware frequency for the current segment.
    pub fn tune(&self) -> u64 {
        (self.start + SEG_HZ * (self.seg as f64 + 0.5)).round() as u64
    }

    pub fn progress(&self) -> f32 {
        self.seg as f32 / self.nseg.max(1) as f32
    }

    /// Feeds one block. Returns true when a whole sweep was completed with this block.
    pub fn process(&mut self, samples: &[C32], blk_freq: u64) -> bool {
        let want = self.tune();
        if blk_freq != want {
            // still the old tuning (blocks in flight): wait, then discard one more
            self.settle = 1;
            return false;
        }
        if self.settle > 0 {
            self.settle -= 1;
            return false;
        }
        // average power spectrum over all full FFTs in the block
        let mut pw = vec![0f32; FFT_N];
        let mut buf = vec![Complex::new(0f32, 0f32); FFT_N];
        let mut count = 0;
        for chunk in samples.chunks_exact(FFT_N) {
            for ((b, &s), &w) in buf.iter_mut().zip(chunk).zip(&self.window) {
                *b = Complex::new(s.re * w, s.im * w);
            }
            self.fft.process(&mut buf);
            for (p, b) in pw.iter_mut().zip(&buf) {
                *p += b.norm_sqr();
            }
            count += 1;
        }
        if count == 0 {
            return false;
        }
        let scale = self.norm / count as f32;
        // FFT order is 0..+fs/2, then −fs/2..0; shift so index 0 = −fs/2
        let mut sh = vec![0f32; FFT_N];
        for (i, v) in sh.iter_mut().enumerate() {
            *v = pw[(i + FFT_N / 2) % FFT_N] * scale;
        }
        // DC spike: interpolate bins −1, 0, +1 from their neighbours
        let c = FFT_N / 2;
        let edge = 0.5 * (sh[c - 2] + sh[c + 2]);
        sh[c - 1] = edge;
        sh[c] = edge;
        sh[c + 1] = edge;
        // copy the middle ±SEG_HZ/2 into the sweep
        let half = (SEG_HZ / 2.0 / BIN_HZ) as i64; // 50 bins
        for k in -half..half {
            let f = want as f64 + k as f64 * BIN_HZ;
            let gi = ((f - self.start) / BIN_HZ).round();
            if gi < 0.0 || gi as usize >= self.nbins {
                continue;
            }
            self.acc[gi as usize] = sh[(c as i64 + k) as usize] as f64;
        }
        self.seg += 1;
        self.settle = 1;
        if self.seg < self.nseg {
            return false;
        }
        // sweep complete: average into db (first sweep replaces, then 1/4 weight)
        let wnew = if self.sweeps == 0 { 1.0 } else { 0.25 };
        for (d, &a) in self.db.iter_mut().zip(&self.acc) {
            let a = a.max(1e-20);
            let old = if d.is_nan() { a } else { 10f64.powf(*d as f64 / 10.0) };
            *d = (10.0 * (old * (1.0 - wnew) + a * wnew).log10()) as f32;
        }
        self.sweeps += 1;
        self.seg = 0;
        true
    }

    /// The partial sweep in progress merged over the averaged one (for the live plot).
    pub fn live_db(&self) -> Vec<f32> {
        let done = ((self.seg as f64 * SEG_HZ) / BIN_HZ) as usize;
        let mut v = self.db.clone();
        for (i, d) in v.iter_mut().enumerate().take(done.min(self.nbins)) {
            *d = (10.0 * self.acc[i].max(1e-20).log10()) as f32;
        }
        for d in v.iter_mut() {
            if d.is_nan() {
                *d = -150.0;
            }
        }
        v
    }
}

// ------------------------------------------------------------------ classifier

fn mean(v: &[f32]) -> f32 {
    v.iter().sum::<f32>() / v.len().max(1) as f32
}

fn percentile(v: &[f32], p: f32) -> f32 {
    let mut s: Vec<f32> = v.iter().copied().filter(|x| x.is_finite()).collect();
    if s.is_empty() {
        return -150.0;
    }
    s.sort_by(|a, b| a.partial_cmp(b).unwrap());
    s[((s.len() - 1) as f32 * p) as usize]
}

/// Dips inside `s[a..b]` at least `depth` dB below both sides (±0.5…1.5 MHz away), at least
/// 3 MHz apart; returns bin indices.
fn dips(s: &[f32], a: usize, b: usize, depth: f32) -> Vec<usize> {
    let mut found: Vec<(usize, f32)> = Vec::new();
    if b < a + 32 {
        return Vec::new();
    }
    for i in a + 15..b - 15 {
        // local minimum over ±5 bins
        if (i - 5..=i + 5).any(|j| s[j] < s[i]) {
            continue;
        }
        let left = mean(&s[i - 15..i - 5]);
        let right = mean(&s[i + 6..i + 16]);
        let d = left.min(right) - s[i];
        if d >= depth {
            // keep the deeper one of two dips closer than 3 MHz
            if let Some(last) = found.last_mut() {
                if (i - last.0) as f64 * BIN_HZ < 3e6 {
                    if d > last.1 {
                        *last = (i, d);
                    }
                    continue;
                }
            }
            found.push((i, d));
        }
    }
    found.into_iter().map(|x| x.0).collect()
}

/// Finds and labels the carriers in a sweep (`db` per `BIN_HZ` bin starting at `start` Hz).
pub fn classify(db: &[f32], start: f64) -> Vec<Carrier> {
    let n = db.len();
    if n < 40 {
        return Vec::new();
    }
    // 3-bin smoothing; unmeasured bins count as very low
    let raw: Vec<f32> = db.iter().map(|&v| if v.is_finite() { v } else { -150.0 }).collect();
    let s: Vec<f32> = (0..n)
        .map(|i| mean(&raw[i.saturating_sub(1)..(i + 2).min(n)]))
        .collect();
    let floor = percentile(&s, 0.08);
    let thr = floor + 8.0;
    // occupied runs, bridging gaps of up to 3 bins
    let mut runs: Vec<(usize, usize)> = Vec::new();
    let mut i = 0;
    while i < n {
        if s[i] <= thr {
            i += 1;
            continue;
        }
        let a = i;
        let mut b = i;
        let mut gap = 0;
        while i < n {
            if s[i] > thr {
                b = i + 1;
                gap = 0;
            } else {
                gap += 1;
                if gap > 3 {
                    break;
                }
            }
            i += 1;
        }
        runs.push((a, b));
    }
    let mut out = Vec::new();
    for (a, b) in runs {
        if b - a < 2 {
            continue;
        }
        // cut at clear dips
        let mut cuts = vec![a];
        cuts.extend(dips(&s, a, b, 3.0));
        cuts.push(b);
        for w in cuts.windows(2) {
            let (p, q) = (w[0], w[1]);
            if q <= p + 1 {
                continue;
            }
            let mut pieces = vec![(p, q)];
            // a wide piece that is a whole number of 8 MHz channels with shallow dips at the
            // channel edges: split it into those channels. Adjacent cable channels often leave
            // only a faint notch between them (and with different gains or averaging one notch
            // may vanish into the noise), so at least half of the expected notches is enough;
            // the missing cuts go where the 8 MHz raster puts them. A DOCSIS 3.1 OFDM block has
            // no notches at all, so it stays whole.
            let width = (q - p) as f64 * BIN_HZ;
            if width > 12e6 {
                let nch = (width / 8e6).round();
                if (width - nch * 8e6).abs() < 1.5e6 && nch <= 16.0 {
                    let shallow = dips(&s, p, q, 1.5);
                    let step = (q - p) as f64 / nch;
                    let mut ok = 0;
                    let mut sub = vec![p];
                    for k in 1..nch as usize {
                        let expect = p as f64 + step * k as f64;
                        if let Some(&d) = shallow.iter().find(|&&d| (d as f64 - expect).abs() * BIN_HZ < 0.8e6) {
                            sub.push(d);
                            ok += 1;
                        } else {
                            sub.push(expect.round() as usize);
                        }
                    }
                    sub.push(q);
                    let need = nch as usize - 1;
                    if ok >= 1 && 2 * ok >= need {
                        pieces = sub.windows(2).map(|x| (x[0], x[1])).collect();
                    }
                }
            }
            for (p, q) in pieces {
                if let Some(c) = describe(&s, p, q, start) {
                    out.push(c);
                }
            }
        }
    }
    out
}

/// Measures the −3 dB edges, level and ripple of the piece `s[p..q]` and labels it.
fn describe(s: &[f32], p: usize, q: usize, start: f64) -> Option<Carrier> {
    let mut sorted: Vec<f32> = s[p..q].to_vec();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
    // reference level: the 75th percentile (robust against the slopes at the edges)
    let reference = sorted[(sorted.len() - 1) * 3 / 4];
    let e1 = (p..q).find(|&i| s[i] >= reference - 3.0)?;
    let e2 = (p..q).rev().find(|&i| s[i] >= reference - 3.0)?;
    let lo = start + e1 as f64 * BIN_HZ - BIN_HZ / 2.0;
    let hi = start + e2 as f64 * BIN_HZ + BIN_HZ / 2.0;
    let inner = &s[e1..=e2];
    let m = mean(inner);
    let ripple = (inner.iter().map(|v| (v - m).powi(2)).sum::<f32>() / inner.len() as f32).sqrt();
    // mean in power
    let lin = inner.iter().map(|v| 10f32.powf(v / 10.0)).sum::<f32>() / inner.len() as f32;
    let width = hi - lo;
    let kind = if width < 2.0e6 {
        CarrierKind::Narrow
    } else if (6.0e6..=9.0e6).contains(&width) {
        CarrierKind::Qam
    } else if width > 14e6 && ripple < 2.0 {
        CarrierKind::Ofdm
    } else {
        CarrierKind::Other
    };
    Some(Carrier {
        lo,
        hi,
        center: (lo + hi) / 2.0,
        level_db: 10.0 * lin.log10(),
        ripple_db: ripple,
        kind,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Synthetic sweep: noise floor at −90, four QAM channels 114–146 MHz, an OFDM block
    /// 300–396 MHz, an FM carrier at 95 MHz.
    #[test]
    fn classifies_shapes() {
        let start = 90e6;
        let n = 400; // 90..130 MHz is too short; use 90..490
        let n = n * 10;
        let mut db = vec![-90f32; n];
        let f = |i: usize| start + i as f64 * BIN_HZ;
        for i in 0..n {
            let fr = f(i);
            // QAM channels centred on 114, 122, 130, 138 MHz (−3 dB width 6.9 MHz)
            for c in [114e6, 122e6, 130e6, 138e6] {
                let off = (fr - c).abs();
                if off < 3.45e6 {
                    db[i] = -50.0;
                } else if off < 3.95e6 {
                    db[i] = db[i].max(-50.0 - 40.0 * ((off - 3.45e6) / 0.5e6) as f32);
                }
            }
            if (300e6..396e6).contains(&fr) {
                db[i] = -55.0;
            }
            if (fr - 95e6).abs() < 0.1e6 {
                db[i] = -60.0;
            }
        }
        // five adjacent channels 418–458 MHz (centres 422…454) with faint 2 dB notches
        // between them, except one notch that is missing
        for i in 0..n {
            let fr = f(i);
            if (418e6..458e6).contains(&fr) {
                let edge = ((fr - 418e6) % 8e6).min(8e6 - (fr - 418e6) % 8e6);
                let missing = (fr - 434e6).abs() < 1e6;
                db[i] = if edge < 0.3e6 && !missing && fr > 419e6 && fr < 457e6 { -52.5 } else { -50.0 };
            }
        }
        let c = classify(&db, start);
        let block: Vec<_> = c.iter().filter(|x| x.lo > 410e6 && x.hi < 470e6).collect();
        assert_eq!(block.len(), 5, "{block:#?}");
        assert!(block.iter().all(|x| x.kind == CarrierKind::Qam), "{block:#?}");
        let qam: Vec<_> = c.iter().filter(|x| x.kind == CarrierKind::Qam && x.hi < 200e6).collect();
        assert_eq!(qam.len(), 4, "{c:#?}");
        assert!((qam[0].tune_freq() as f64 - 114e6).abs() < 300e3);
        assert!(c.iter().any(|x| x.kind == CarrierKind::Ofdm && x.width() > 90e6));
        assert!(c.iter().any(|x| x.kind == CarrierKind::Narrow));
    }
}
