//! Spectrum measurements for the Measure tab, computed from the spectrum frames the UI
//! already receives (dBFS per bin, lowest frequency first, Blackman-Harris window):
//!
//! * strongest signal: frequency (parabolic interpolation between bins) and level
//! * the other strong peaks, relative to the strongest (spurs, harmonics in view, FSK tones)
//! * noise floor (median bin), occupied bandwidth (99 % of the power above the floor)
//! * phase noise in dBc/Hz at fixed offsets from the strongest peak
//! * a peak-frequency history, for hopping and sweeps: distinct channels, spacing, dwell time

use std::collections::VecDeque;

/// Equivalent noise bandwidth of the 4-term Blackman-Harris window, in bins.
pub const BH_ENBW_BINS: f64 = 2.004;

#[derive(Clone, Debug, Default)]
pub struct Peak {
    pub freq: f64,
    pub db: f32,
}

#[derive(Clone, Debug, Default)]
pub struct Measurements {
    pub valid: bool,
    pub strongest: Peak,
    /// up to 10 further peaks, strongest first
    pub peaks: Vec<Peak>,
    pub noise_db: f32,
    pub snr_db: f32,
    /// 99 % occupied bandwidth and its edges
    pub obw_hz: f64,
    pub obw_lo: f64,
    pub obw_hi: f64,
    /// (offset Hz, dBc/Hz) for offsets that fit in the span
    pub phase_noise: Vec<(f64, f32)>,
    pub bin_hz: f64,
}

fn interp(db: &[f32], i: usize) -> (f64, f32) {
    // parabola through the peak bin and its neighbours (in dB): vertex offset in bins
    if i == 0 || i + 1 >= db.len() {
        return (i as f64, db[i]);
    }
    let (a, b, c) = (db[i - 1] as f64, db[i] as f64, db[i + 1] as f64);
    let den = a - 2.0 * b + c;
    if den.abs() < 1e-9 {
        return (i as f64, db[i]);
    }
    let d = (0.5 * (a - c) / den).clamp(-0.5, 0.5);
    (i as f64 + d, (b - 0.25 * (a - c) * d) as f32)
}

/// Analyse one spectrum frame. `ignore_dc_hz`: half-width around the centre to skip
/// (the HackRF's DC spike), 0 to keep it.
pub fn analyse(db: &[f32], center: f64, rate: f64, ignore_dc_hz: f64) -> Measurements {
    let n = db.len();
    if n < 16 || rate <= 0.0 {
        return Measurements::default();
    }
    let bin_hz = rate / n as f64;
    let f_of = |x: f64| center - rate / 2.0 + x * bin_hz;
    let dc_lo = ((rate / 2.0 - ignore_dc_hz) / bin_hz).floor() as usize;
    let dc_hi = ((rate / 2.0 + ignore_dc_hz) / bin_hz).ceil() as usize;
    let skip = |i: usize| ignore_dc_hz > 0.0 && i >= dc_lo && i <= dc_hi;
    let edge = n / 50; // ignore the filter roll-off at the band edges
    // noise floor: median
    let mut sorted: Vec<f32> = db[edge..n - edge].to_vec();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let noise = sorted[sorted.len() / 2];
    // strongest
    let (mut imax, mut vmax) = (edge, f32::MIN);
    for i in edge..n - edge {
        if !skip(i) && db[i] > vmax {
            vmax = db[i];
            imax = i;
        }
    }
    let (x, v) = interp(db, imax);
    let strongest = Peak {
        freq: f_of(x),
        db: v,
    };
    // other peaks: local maxima 10 dB above the floor, at least 6 bins from a stronger one
    let mut cands: Vec<(usize, f32)> = (edge.max(1)..n - edge.max(1))
        .filter(|&i| !skip(i) && db[i] > noise + 10.0 && db[i] >= db[i - 1] && db[i] > db[i + 1])
        .map(|i| (i, db[i]))
        .collect();
    cands.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
    let mut chosen: Vec<usize> = vec![imax];
    let mut peaks = Vec::new();
    for (i, _) in cands {
        if chosen.iter().all(|&c| c.abs_diff(i) > 6) {
            chosen.push(i);
            let (x, v) = interp(db, i);
            peaks.push(Peak {
                freq: f_of(x),
                db: v,
            });
            if peaks.len() >= 10 {
                break;
            }
        }
    }
    // occupied bandwidth: 99 % of the power above the floor, counting only bins clearly
    // (6 dB) above it, so thousands of noise bins don't add up to a fake wide signal
    let noise_lin = 10f64.powf(noise as f64 / 10.0);
    let lin: Vec<f64> = (0..n)
        .map(|i| {
            if skip(i) || i < edge || i >= n - edge || db[i] < noise + 6.0 {
                0.0
            } else {
                (10f64.powf(db[i] as f64 / 10.0) - noise_lin).max(0.0)
            }
        })
        .collect();
    let total: f64 = lin.iter().sum();
    let (mut lo, mut hi) = (0usize, n - 1);
    if total > 0.0 {
        let mut acc = 0.0;
        for (i, &p) in lin.iter().enumerate() {
            acc += p;
            if acc >= 0.005 * total {
                lo = i;
                break;
            }
        }
        acc = 0.0;
        for i in (0..n).rev() {
            acc += lin[i];
            if acc >= 0.005 * total {
                hi = i;
                break;
            }
        }
    }
    // phase noise at offsets that fit: average a few bins each side of the carrier, take the
    // quieter side (the other may hold another signal), normalise to 1 Hz
    let mut phase_noise = Vec::new();
    for off in [1e3, 1e4, 1e5, 1e6] {
        let k = off / bin_hz;
        if k < 4.0 {
            continue;
        }
        let w = ((k * 0.1) as usize).max(1);
        let side = |sign: f64| -> Option<f64> {
            let c = imax as f64 + sign * k;
            if c - w as f64 <= edge as f64 || c + w as f64 >= (n - edge) as f64 {
                return None;
            }
            let c = c as usize;
            let s: f64 = (c - w..=c + w)
                .map(|i| 10f64.powf(db[i] as f64 / 10.0))
                .sum();
            Some(s / (2 * w + 1) as f64)
        };
        let p = match (side(-1.0), side(1.0)) {
            (Some(a), Some(b)) => a.min(b),
            (Some(a), None) | (None, Some(a)) => a,
            _ => continue,
        };
        let dbc_hz = 10.0 * p.log10() - v as f64 - 10.0 * (BH_ENBW_BINS * bin_hz).log10();
        phase_noise.push((off, dbc_hz as f32));
    }
    Measurements {
        valid: true,
        strongest,
        peaks,
        noise_db: noise,
        snr_db: v - noise,
        obw_hz: (hi.saturating_sub(lo) + 1) as f64 * bin_hz,
        obw_lo: f_of(lo as f64),
        obw_hi: f_of(hi as f64),
        phase_noise,
        bin_hz,
    }
}

/// Peak frequency over time, for hopping and sweeps.
#[derive(Default)]
pub struct PeakTrack {
    /// (seconds, frequency) of frames with a clear peak; None = no signal in that frame
    pub hist: VecDeque<(f64, Option<f64>)>,
    pub keep_s: f64,
}

#[derive(Clone, Debug, Default)]
pub struct HopStats {
    pub channels: Vec<(f64, u32)>, // centre, hits
    pub spacing_hz: f64,
    pub dwell_ms: f64,
    pub hops_per_s: f64,
    pub span: (f64, f64),
}

impl PeakTrack {
    pub fn new(keep_s: f64) -> Self {
        Self {
            hist: VecDeque::new(),
            keep_s,
        }
    }
    pub fn push(&mut self, t: f64, db: &[f32], center: f64, rate: f64) {
        let m = analyse(db, center, rate, 0.0);
        let f = (m.valid && m.snr_db > 15.0).then_some(m.strongest.freq);
        self.hist.push_back((t, f));
        while self
            .hist
            .front()
            .map(|h| t - h.0 > self.keep_s)
            .unwrap_or(false)
        {
            self.hist.pop_front();
        }
    }
    pub fn clear(&mut self) {
        self.hist.clear();
    }
    /// Clusters the peak frequencies into channels (within `tol` Hz) and works out the
    /// channel spacing, mean dwell and hop rate.
    pub fn stats(&self, tol: f64) -> HopStats {
        let pts: Vec<(f64, f64)> = self
            .hist
            .iter()
            .filter_map(|&(t, f)| f.map(|f| (t, f)))
            .collect();
        if pts.len() < 4 {
            return HopStats::default();
        }
        let mut ch: Vec<(f64, u32)> = Vec::new();
        for &(_, f) in &pts {
            match ch.iter_mut().find(|c| (c.0 - f).abs() <= tol) {
                Some(c) => {
                    c.0 += (f - c.0) / (c.1 as f64 + 1.0);
                    c.1 += 1;
                }
                None => ch.push((f, 1)),
            }
        }
        ch.retain(|c| c.1 >= 2);
        ch.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        // spacing: the most common gap between neighbouring channels (median of gaps)
        let mut gaps: Vec<f64> = ch.windows(2).map(|w| w[1].0 - w[0].0).collect();
        gaps.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let spacing = gaps.get(gaps.len() / 2).copied().unwrap_or(0.0);
        // dwell: runs of consecutive frames in the same channel
        let mut runs = Vec::new();
        let (mut run_start, mut prev_f) = (pts[0].0, pts[0].1);
        let mut changes = 0;
        for w in pts.windows(2) {
            if (w[1].1 - prev_f).abs() > tol {
                runs.push(w[1].0 - run_start);
                run_start = w[1].0;
                prev_f = w[1].1;
                changes += 1;
            }
        }
        let dwell = if runs.len() > 1 {
            runs[1..].iter().sum::<f64>() / (runs.len() - 1) as f64
        } else {
            0.0
        };
        let dur = pts.last().unwrap().0 - pts[0].0;
        HopStats {
            span: (
                ch.first().map(|c| c.0).unwrap_or(0.0),
                ch.last().map(|c| c.0).unwrap_or(0.0),
            ),
            channels: ch,
            spacing_hz: spacing,
            dwell_ms: dwell * 1000.0,
            hops_per_s: if dur > 0.0 { changes as f64 / dur } else { 0.0 },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(n: usize, peaks: &[(usize, f32)], floor: f32) -> Vec<f32> {
        let mut v = vec![floor; n];
        for &(i, db) in peaks {
            v[i] = db;
            v[i - 1] = db - 6.0;
            v[i + 1] = db - 6.0;
        }
        v
    }

    #[test]
    fn finds_peaks_and_obw() {
        let n = 4096;
        let db = frame(n, &[(2048 + 400, -20.0), (2048 + 800, -50.0)], -100.0);
        let m = analyse(&db, 433.92e6, 2.048e6, 0.0);
        let bin = 2.048e6 / n as f64;
        assert!((m.strongest.freq - (433.92e6 + 400.0 * bin)).abs() < bin);
        assert_eq!(m.peaks.len(), 1);
        assert!((m.peaks[0].db - -50.0).abs() < 1.0);
        assert!(m.obw_hz < 10.0 * bin, "obw {}", m.obw_hz);
        assert!((m.noise_db - -100.0).abs() < 0.1);
    }

    #[test]
    fn hop_stats() {
        let mut t = PeakTrack::new(30.0);
        let n = 2048;
        let rate = 2.0e6;
        let seq = [3usize, 7, 1, 5, 0, 6, 2, 4];
        let mut time = 0.0;
        for cycle in 0..4 {
            for &c in &seq {
                for _ in 0..3 {
                    // 3 frames per 50 ms dwell (60 fps)
                    let bin = 200 + c * 100 + cycle % 2; // channels 100 bins apart
                    t.push(time, &frame(n, &[(bin, -10.0)], -90.0), 433e6, rate);
                    time += 1.0 / 60.0;
                }
            }
        }
        let s = t.stats(3.0 * rate / n as f64);
        assert_eq!(s.channels.len(), 8, "{:?}", s.channels);
        let bin_hz = rate / n as f64;
        assert!(
            (s.spacing_hz - 100.0 * bin_hz).abs() < 2.0 * bin_hz,
            "spacing {}",
            s.spacing_hz
        );
        assert!((s.dwell_ms - 50.0).abs() < 10.0, "dwell {}", s.dwell_ms);
    }
}
