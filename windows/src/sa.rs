//! Spectrum analyser mode (SA): the engine side.
//!
//! The SDR only sees `rate` Hz at a time, so the analyser picks one of three ways to make the
//! requested span, depending on how it compares with the usable part of that band
//! (`USABLE` × rate, the rest is lost to the anti-alias filter roll-off):
//!
//! * **Zoom FFT** (span ≤ usable band): one tuning. For narrow spans the wanted slice is
//!   shifted to 0 Hz and decimated first ([`Channelizer`]), so the FFT resolution follows the
//!   span: a 10 kHz span gets 1–10 Hz RBW instead of the 250 Hz of a full-band FFT. When the
//!   span leaves room, the hardware is tuned beside it (LO offset) so the DC spike is outside.
//! * **Swept** (span > usable band): the span is cut into equal segments; for each one the
//!   hardware is retuned, the first blocks after the retune are discarded (PLL settling and
//!   samples still in flight), `avg` FFTs are averaged in power and the middle bins are copied
//!   into the sweep buffer. A plot-only frame goes out after each segment and a full frame
//!   (which also makes a waterfall row) at the end of each sweep.
//! * **Zero span** (span = 0): power against time at the centre frequency, through an RBW-wide
//!   filter, optionally triggered by a rising level (video trigger).
//!
//! All spectra are in dBFS per bin with the Blackman-Harris window scaled for unity coherent
//! gain (a tone reads its power; noise reads N0 · ENBW, ENBW = 2.004 bins).

use crate::dsp::C32;
use crate::dsp::filters::{DecimFirC, design_lowpass};
use crate::dsp::resampler::Channelizer;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;
use std::time::Instant;

/// Fraction of the sample rate that is flat enough to use.
pub const USABLE: f64 = 0.75;
/// Largest sweep buffer (bins); the FFT gets coarser beyond this.
const MAX_SWEEP_BINS: usize = 400_000;
/// Blocks discarded after each retune.
const SETTLE_BLOCKS: u32 = 2;
/// Largest FFT used on the undecimated signal before the zoom FFT takes over.
const DIRECT_FFT_MAX: usize = 65536;
/// Points in a zero-span trace.
pub const ZS_POINTS: usize = 1000;

#[derive(Clone, Debug, PartialEq)]
pub struct SaParams {
    /// displayed centre frequency, Hz (including the converter offset)
    pub center: f64,
    /// Hz; 0 = zero span
    pub span: f64,
    /// requested resolution bandwidth, Hz
    pub rbw: f64,
    /// FFTs averaged (power) per update: the VBW, as RBW/VBW
    pub avg: usize,
    /// replace the bins around the hardware centre (DC spike) by interpolation
    pub dc_notch: bool,
    /// zero span: trace length in seconds and optional trigger level (dBFS, rising)
    pub zs_time: f64,
    pub zs_trigger: Option<f32>,
}

/// What the analyser is doing, for the panel.
#[derive(Clone, Debug, Default)]
pub struct SaInfo {
    /// "zoom FFT", "swept, 12 segments", "zero span"
    pub method: String,
    /// actual resolution bandwidth (3 dB, Blackman-Harris ≈ 1.9 bins), Hz
    pub rbw: f64,
    pub bin_hz: f64,
    pub fft_size: usize,
    /// last complete sweep / trace time, s
    pub sweep_s: f64,
    /// sweep progress 0..1
    pub progress: f32,
    pub waiting_trigger: bool,
}

/// One analyser spectrum frame.
pub struct SaFrame {
    pub db: Vec<f32>,
    pub center: f64,
    pub rate: f64,
    /// complete (a waterfall row); false for the partial frames of a sweep
    pub complete: bool,
}

/// A zero-span trace: power per point, `dt` seconds apart.
#[derive(Clone, Debug, Default)]
pub struct TimeTrace {
    pub db: Vec<f32>,
    pub dt: f64,
    pub serial: u64,
}

/// FFT size (power of two) for a resolution bandwidth at `rate`: the 3 dB width of the
/// Blackman-Harris window is about 1.9 bins.
pub fn fft_size_for(rate: f64, rbw: f64) -> usize {
    let n = (1.9 * rate / rbw.max(0.1)).max(64.0);
    (n.log2().ceil().exp2() as usize).clamp(64, 1 << 18)
}

/// RBW actually obtained with an FFT of `n` points at `rate`.
pub fn rbw_of(rate: f64, n: usize) -> f64 {
    1.9 * rate / n as f64
}

/// Windowed FFT returning linear power per bin, FFT-shifted (lowest frequency first).
struct PowerFft {
    n: usize,
    fft: Arc<dyn Fft<f32>>,
    window: Vec<f32>,
    buf: Vec<C32>,
    scratch: Vec<C32>,
}

impl PowerFft {
    fn new(n: usize) -> Self {
        let fft = FftPlanner::new().plan_fft_forward(n);
        let nf = n as f64;
        let mut window: Vec<f32> = (0..n)
            .map(|i| {
                let x = 2.0 * std::f64::consts::PI * i as f64 / (nf - 1.0);
                (0.35875 - 0.48829 * x.cos() + 0.14128 * (2.0 * x).cos()
                    - 0.01168 * (3.0 * x).cos()) as f32
            })
            .collect();
        let sum: f32 = window.iter().sum();
        window.iter_mut().for_each(|w| *w /= sum);
        let scratch = vec![C32::new(0.0, 0.0); fft.get_inplace_scratch_len()];
        Self {
            n,
            fft,
            window,
            buf: vec![C32::new(0.0, 0.0); n],
            scratch,
        }
    }
    /// Adds the power spectrum of `x` (exactly n samples) to `acc`.
    fn accumulate(&mut self, x: &[C32], acc: &mut [f32]) {
        let n = self.n;
        for i in 0..n {
            self.buf[i] = x[i] * self.window[i];
        }
        self.fft
            .process_with_scratch(&mut self.buf, &mut self.scratch);
        for i in 0..n {
            acc[i] += self.buf[(i + n / 2) % n].norm_sqr();
        }
    }
}

/// Linear interpolation across `db[a..b]` (the DC spike) from its neighbours.
fn notch(db: &mut [f32], centre: isize, half: isize) {
    let n = db.len() as isize;
    let a = centre - half - 1;
    let b = centre + half + 1;
    if b < 0 || a >= n {
        return;
    }
    let va = if a >= 0 {
        db[a as usize]
    } else {
        db[b.min(n - 1) as usize]
    };
    let vb = if b < n { db[b as usize] } else { va };
    for i in (a + 1).max(0)..b.min(n) {
        let t = (i - a) as f32 / (b - a) as f32;
        db[i as usize] = va + (vb - va) * t;
    }
}

fn to_db(p: f32) -> f32 {
    10.0 * p.max(1e-20).log10()
}

enum State {
    /// span within one tuning
    Zoom {
        chan: Option<Channelizer>,
        out_rate: f64,
        fft: PowerFft,
        avg: Vec<f32>,
        have_avg: bool,
        tail: Vec<C32>,
        since: usize,
        #[allow(dead_code)]
        lo_off: f64,
    },
    Sweep {
        fft: PowerFft,
        nseg: usize,
        seg_w: f64,
        /// hardware centre = segment centre − shift (puts DC beside the segment)
        shift: f64,
        bins_per_seg: usize,
        seg: usize,
        acc: Vec<f32>,
        acc_n: usize,
        carry: Vec<C32>,
        buf: Vec<f32>,
        t_start: Instant,
        last_partial: Instant,
    },
    Zero {
        chan: Option<Channelizer>,
        rbw_filter: Option<DecimFirC>,
        filt: Vec<C32>,
        out_rate: f64,
        #[allow(dead_code)]
        lo_off: f64,
        /// samples per point and the running (max power, count) of the current point
        spp: usize,
        cur: (f32, usize),
        pts: Vec<f32>,
        armed: bool,
        prev: f32,
        t_start: Instant,
    },
}

pub struct Analyzer {
    p: SaParams,
    rate: f64,
    frame_rate: u32,
    /// displayed frequency the hardware should be tuned to
    pub tune: f64,
    settle: u32,
    state: State,
    pub info: SaInfo,
    pub frames: Vec<SaFrame>,
    pub time_trace: Option<TimeTrace>,
    serial: u64,
    bb: Vec<C32>,
}

impl Analyzer {
    pub fn new(p: SaParams, rate: f64, frame_rate: u32) -> Self {
        let mut a = Self {
            p: p.clone(),
            rate,
            frame_rate,
            tune: p.center.round(),
            settle: SETTLE_BLOCKS,
            state: State::Zero {
                chan: None,
                rbw_filter: None,
                filt: Vec::new(),
                out_rate: 1.0,
                lo_off: 0.0,
                spp: 1,
                cur: (0.0, 0),
                pts: Vec::new(),
                armed: false,
                prev: 0.0,
                t_start: Instant::now(),
            },
            info: SaInfo::default(),
            frames: Vec::new(),
            time_trace: None,
            serial: 0,
            bb: Vec::new(),
        };
        a.configure();
        a
    }

    pub fn set_params(&mut self, p: SaParams, frame_rate: u32) {
        self.frame_rate = frame_rate;
        if p != self.p {
            self.p = p;
            self.configure();
        }
    }

    /// The LO offset that keeps the DC spike out of a span (0 if there is no room).
    fn lo_offset(&self, span: f64) -> f64 {
        let room = (USABLE * self.rate - span) / 2.0;
        let off = (self.rate / 4.0).min(room);
        if off > span / 2.0 + self.rate * 0.02 {
            (off / 1000.0).round() * 1000.0
        } else {
            0.0
        }
    }

    fn configure(&mut self) {
        let rate = self.rate;
        let p = self.p.clone();
        let usable = USABLE * rate;
        self.settle = SETTLE_BLOCKS;
        if p.span <= 0.0 {
            // zero span: RBW filter, then power per sample
            let rbw = p.rbw.clamp(100.0, rate / 3.0);
            let lo_off = (rate / 4.0 / 1000.0).round() * 1000.0;
            // the output rate must give ZS_POINTS points in the trace time (at least 2 samples
            // each) as well as cover the RBW; the channelizer only guarantees its passband, so a
            // separate low-pass then narrows the band to the RBW
            let need = 2.0 * ZS_POINTS as f64 / p.zs_time.max(1e-4);
            let out = (rbw * 2.0).max(need).max(2_000.0);
            let (chan, out_rate) = if out < rate / 2.0 {
                (
                    Some(Channelizer::new(rate, out, (rbw / 2.0).min(out * 0.45))),
                    out,
                )
            } else {
                (None, rate)
            };
            let rbw_filter = (rbw * 2.5 < out_rate)
                .then(|| DecimFirC::new(design_lowpass(out_rate, rbw * 0.3, rbw * 0.4, 2047), 1));
            let spp = ((out_rate * p.zs_time.max(1e-4)) / ZS_POINTS as f64)
                .round()
                .max(1.0) as usize;
            self.tune = (p.center - lo_off).round();
            self.info = SaInfo {
                method: "zero span".into(),
                rbw,
                bin_hz: 0.0,
                fft_size: 0,
                sweep_s: spp as f64 * ZS_POINTS as f64 / out_rate,
                progress: 0.0,
                waiting_trigger: false,
            };
            self.state = State::Zero {
                chan,
                rbw_filter,
                filt: Vec::new(),
                out_rate,
                lo_off,
                spp,
                cur: (0.0, 0),
                pts: Vec::with_capacity(ZS_POINTS),
                armed: p.zs_trigger.is_none(),
                prev: -200.0,
                t_start: Instant::now(),
            };
        } else if p.span <= usable {
            let lo_off = self.lo_offset(p.span);
            // decimate when the span is small compared with the band: the span then fills
            // 80 % of the decimated band
            // decimate only when a full-rate FFT can't reach the RBW: the FFT's cost depends
            // on the frame rate, the channelizer's on the sample rate (heavy at 20 Msps)
            let (chan, out_rate) =
                if p.span < rate * 0.3 && fft_size_for(rate, p.rbw) > DIRECT_FFT_MAX {
                    let out = p.span / 0.8;
                    (Some(Channelizer::new(rate, out, p.span / 2.0 * 1.02)), out)
                } else {
                    (None, rate)
                };
            let n = fft_size_for(out_rate, p.rbw);
            self.tune = (p.center - lo_off).round();
            self.info = SaInfo {
                method: if chan.is_some() {
                    format!("zoom FFT (÷{:.0})", rate / out_rate)
                } else {
                    "FFT".into()
                },
                rbw: rbw_of(out_rate, n),
                bin_hz: out_rate / n as f64,
                fft_size: n,
                sweep_s: n as f64 / out_rate,
                progress: 1.0,
                waiting_trigger: false,
            };
            self.state = State::Zoom {
                chan,
                out_rate,
                fft: PowerFft::new(n),
                avg: vec![0.0; n],
                have_avg: false,
                tail: Vec::new(),
                since: 0,
                lo_off,
            };
        } else {
            // With the DC spike hidden, each segment lies on one side of the hardware centre
            // (DC just outside it) instead of being interpolated over, which would also erase
            // any signal sitting exactly at a segment centre. That halves the segment width.
            let guard = rate * 0.01;
            let seg_max = if p.dc_notch {
                usable / 2.0 - guard
            } else {
                usable
            };
            let nseg = (p.span / seg_max).ceil() as usize;
            let mut n = fft_size_for(rate, p.rbw);
            while n > 64 && (p.span / (rate / n as f64)) as usize > MAX_SWEEP_BINS {
                n /= 2;
            }
            let bin = rate / n as f64;
            // each segment a whole number of bins, so the stitched frequency scale is exact
            // (the sweep may come out a fraction of a bin wider than asked)
            let bins_per_seg = ((p.span / nseg as f64 / bin).ceil() as usize).max(1);
            let seg_w = bins_per_seg as f64 * bin;
            let shift = if p.dc_notch { seg_w / 2.0 + guard } else { 0.0 };
            let start = p.center - seg_w * nseg as f64 / 2.0;
            self.tune = (start + seg_w / 2.0 - shift).round();
            self.info = SaInfo {
                method: format!("swept, {nseg} segments"),
                rbw: rbw_of(rate, n),
                bin_hz: bin,
                fft_size: n,
                sweep_s: self.info.sweep_s,
                progress: 0.0,
                waiting_trigger: false,
            };
            self.state = State::Sweep {
                fft: PowerFft::new(n),
                nseg,
                seg_w,
                shift,
                bins_per_seg,
                seg: 0,
                acc: vec![0.0; n],
                acc_n: 0,
                carry: Vec::new(),
                buf: vec![-150.0; bins_per_seg * nseg],
                t_start: Instant::now(),
                last_partial: Instant::now(),
            };
        }
    }

    /// Feeds one IQ block received with the hardware at displayed frequency `blk_center`.
    /// Afterwards `tune` holds where the hardware should be.
    pub fn process(&mut self, samples: &[C32], blk_center: f64, rate: f64) {
        if (rate - self.rate).abs() > 1.0 {
            self.rate = rate;
            self.configure();
            return;
        }
        if (blk_center - self.tune).abs() > 0.5 {
            // still the old frequency (blocks queued before the retune)
            self.settle = SETTLE_BLOCKS;
            return;
        }
        if self.settle > 0 {
            self.settle -= 1;
            return;
        }
        let p = &self.p;
        match &mut self.state {
            State::Zoom {
                chan,
                out_rate,
                fft,
                avg,
                have_avg,
                tail,
                since,
                ..
            } => {
                let n = fft.n;
                // data centre: the span centre after the channelizer, else the hardware centre
                let data_center = if let Some(ch) = chan.as_mut() {
                    ch.set_offset(p.center - blk_center);
                    self.bb.clear();
                    ch.process(samples, &mut self.bb);
                    tail.extend_from_slice(&self.bb);
                    *since += self.bb.len();
                    p.center
                } else {
                    tail.extend_from_slice(samples);
                    *since += samples.len();
                    blk_center
                };
                if tail.len() > 2 * n {
                    let d = tail.len() - 2 * n;
                    tail.drain(..d);
                }
                let every = ((*out_rate / self.frame_rate.max(1) as f64) as usize).max(n / 2);
                if *since < every || tail.len() < n {
                    return;
                }
                *since = 0;
                let mut pw = vec![0.0f32; n];
                let s = tail.len() - n;
                fft.accumulate(&tail[s..], &mut pw);
                // exponential average in power: 1/avg of the way to the new spectrum
                let alpha = 1.0 / p.avg.max(1) as f32;
                for i in 0..n {
                    avg[i] = if *have_avg {
                        avg[i] + alpha * (pw[i] - avg[i])
                    } else {
                        pw[i]
                    };
                }
                *have_avg = true;
                let bin = *out_rate / n as f64;
                let m = ((p.span / bin).round() as usize).clamp(2, n);
                let i0 = (n as f64 / 2.0 + (p.center - data_center - p.span / 2.0) / bin).round()
                    as isize;
                let mut db: Vec<f32> = (0..m as isize)
                    .map(|k| (i0 + k).clamp(0, n as isize - 1))
                    .map(|i| to_db(avg[i as usize]))
                    .collect();
                if p.dc_notch {
                    // the hardware centre in this frame
                    let dc =
                        (n as f64 / 2.0 + (blk_center - data_center) / bin).round() as isize - i0;
                    notch(&mut db, dc, 2);
                }
                self.frames.push(SaFrame {
                    db,
                    center: p.center,
                    rate: m as f64 * bin,
                    complete: true,
                });
            }
            State::Sweep {
                fft,
                nseg,
                seg_w,
                shift,
                bins_per_seg,
                seg,
                acc,
                acc_n,
                carry,
                buf,
                t_start,
                last_partial,
            } => {
                let n = fft.n;
                carry.extend_from_slice(samples);
                let mut off = 0;
                while carry.len() - off >= n && *acc_n < p.avg.max(1) {
                    fft.accumulate(&carry[off..off + n], acc);
                    *acc_n += 1;
                    off += n;
                }
                carry.drain(..off);
                if *acc_n < p.avg.max(1) {
                    return;
                }
                // segment done: its middle bins_per_seg bins → the sweep buffer
                let k = *bins_per_seg;
                let bin = self.rate / n as f64;
                let i0 = n as isize / 2 + (*shift / bin).round() as isize - k as isize / 2;
                let scale = 1.0 / *acc_n as f32;
                let seg_db: Vec<f32> = (0..k as isize)
                    .map(|j| (i0 + j).clamp(0, n as isize - 1))
                    .map(|i| to_db(acc[i as usize] * scale))
                    .collect();
                buf[*seg * k..(*seg + 1) * k].copy_from_slice(&seg_db);
                acc.iter_mut().for_each(|a| *a = 0.0);
                *acc_n = 0;
                carry.clear();
                *seg += 1;
                let rate_total = (k * *nseg) as f64 * self.rate / n as f64;
                self.info.progress = *seg as f32 / *nseg as f32;
                if *seg >= *nseg {
                    *seg = 0;
                    self.info.sweep_s = t_start.elapsed().as_secs_f64();
                    *t_start = Instant::now();
                    self.frames.push(SaFrame {
                        db: buf.clone(),
                        center: p.center,
                        rate: rate_total,
                        complete: true,
                    });
                } else if last_partial.elapsed().as_secs_f64()
                    > 1.0 / self.frame_rate.clamp(1, 30) as f64
                {
                    *last_partial = Instant::now();
                    self.frames.push(SaFrame {
                        db: buf.clone(),
                        center: p.center,
                        rate: rate_total,
                        complete: false,
                    });
                }
                self.tune = (p.center - *seg_w * *nseg as f64 / 2.0 + *seg_w * (*seg as f64 + 0.5)
                    - *shift)
                    .round();
                self.settle = SETTLE_BLOCKS;
            }
            State::Zero {
                chan,
                rbw_filter,
                filt,
                out_rate,
                spp,
                cur,
                pts,
                armed,
                prev,
                t_start,
                ..
            } => {
                let mut bb: &[C32] = if let Some(ch) = chan.as_mut() {
                    ch.set_offset(p.center - blk_center);
                    self.bb.clear();
                    ch.process(samples, &mut self.bb);
                    &self.bb
                } else {
                    samples
                };
                if let Some(f) = rbw_filter.as_mut() {
                    filt.clear();
                    f.process(bb, filt);
                    bb = filt;
                }
                for s in bb {
                    let pw = s.norm_sqr();
                    if cur.1 == 0 || pw > cur.0 {
                        cur.0 = pw;
                    }
                    cur.1 += 1;
                    if cur.1 < *spp {
                        continue;
                    }
                    let v = to_db(cur.0);
                    *cur = (0.0, 0);
                    if !*armed {
                        // video trigger: the trace starts where the level rises through it
                        let lvl = p.zs_trigger.unwrap_or(-200.0);
                        if *prev < lvl && v >= lvl {
                            *armed = true;
                        }
                        *prev = v;
                        if !*armed {
                            continue;
                        }
                    }
                    pts.push(v);
                    if pts.len() >= ZS_POINTS {
                        self.serial += 1;
                        self.info.sweep_s = t_start.elapsed().as_secs_f64();
                        *t_start = Instant::now();
                        self.time_trace = Some(TimeTrace {
                            db: std::mem::take(pts),
                            dt: *spp as f64 / *out_rate,
                            serial: self.serial,
                        });
                        *armed = p.zs_trigger.is_none();
                        *prev = 200.0; // a new rising edge is needed
                    }
                }
                self.info.waiting_trigger = !*armed && pts.is_empty();
                self.info.progress = pts.len() as f32 / ZS_POINTS as f32;
            }
        }
    }
}

/// Marker and measurement maths on a trace (dB per bin; works for dBFS or calibrated dBm).
pub mod meas {
    /// Equivalent noise bandwidth of the Blackman-Harris window, bins.
    pub const ENBW_BINS: f64 = 2.004;

    /// Index of the highest bin.
    pub fn peak(d: &[f32]) -> Option<usize> {
        d.iter()
            .enumerate()
            .fold(None, |m: Option<(usize, f32)>, (i, &v)| match m {
                Some((_, mv)) if mv >= v => m,
                _ => Some((i, v)),
            })
            .map(|m| m.0)
    }

    /// Peak position refined by a parabola through the top three bins: (fractional bin, dB).
    pub fn refine(d: &[f32], i: usize) -> (f64, f32) {
        if i == 0 || i + 1 >= d.len() {
            return (i as f64, d[i]);
        }
        let (a, b, c) = (d[i - 1] as f64, d[i] as f64, d[i + 1] as f64);
        let den = a - 2.0 * b + c;
        if den.abs() < 1e-9 {
            return (i as f64, d[i]);
        }
        let k = (0.5 * (a - c) / den).clamp(-0.5, 0.5);
        (i as f64 + k, (b - 0.25 * (a - c) * k) as f32)
    }

    /// Local peaks: the highest bin within ±w that also stands `excursion` dB above the lowest
    /// point on both sides before a higher bin (a simplified peak excursion test).
    pub fn local_peaks(d: &[f32], excursion: f32) -> Vec<usize> {
        let n = d.len();
        let w = (n / 1000).max(1);
        let mut out = Vec::new();
        let mut i = 0;
        while i < n {
            let lo = i.saturating_sub(w);
            let hi = (i + w).min(n - 1);
            let v = d[i];
            if d[lo..=hi].iter().all(|&x| x <= v)
                && (i == 0 || d[i - 1] < v || d[lo..i].iter().all(|&x| x < v))
            {
                // walk out on each side until a higher bin (or the edge), tracking the minimum
                let side = |range: &mut dyn Iterator<Item = usize>| {
                    let mut m = v;
                    for j in range {
                        if d[j] > v {
                            break;
                        }
                        m = m.min(d[j]);
                    }
                    m
                };
                let ml = side(&mut (0..i).rev());
                let mr = side(&mut (i + 1..n));
                if v - ml >= excursion && v - mr >= excursion {
                    out.push(i);
                    i = hi + 1;
                    continue;
                }
            }
            i += 1;
        }
        out
    }

    /// The highest peak lower than the one at `cur`.
    pub fn next_lower(d: &[f32], cur: usize, excursion: f32) -> Option<usize> {
        let v = d[cur];
        local_peaks(d, excursion)
            .into_iter()
            .filter(|&i| i != cur && d[i] < v)
            .max_by(|&a, &b| d[a].total_cmp(&d[b]))
    }

    /// The nearest peak to the right (dir > 0) or left of `cur`.
    pub fn next_side(d: &[f32], cur: usize, dir: i32, excursion: f32) -> Option<usize> {
        let p = local_peaks(d, excursion);
        if dir > 0 {
            p.into_iter().find(|&i| i > cur + 1)
        } else {
            p.into_iter().rev().find(|&i| i + 1 < cur)
        }
    }

    /// Total power of bins a..=b in dB: the window spreads a tone over ENBW bins of power, so
    /// summing bins and dividing by ENBW gives the right figure for tones and noise alike.
    pub fn band_power(d: &[f32], a: usize, b: usize) -> f32 {
        let (a, b) = (a.min(d.len() - 1), b.min(d.len() - 1));
        let s: f64 = d[a.min(b)..=b.max(a)]
            .iter()
            .map(|&x| 10f64.powf(x as f64 / 10.0))
            .sum();
        (10.0 * (s / ENBW_BINS).max(1e-30).log10()) as f32
    }

    /// Frequency counter: the strongest bin within ±`search` of bin `i`, refined by a parabola
    /// through the dB values (Gaussian interpolation, accurate to a few % of a bin with the
    /// Blackman-Harris window). Returns the fractional bin.
    pub fn count(d: &[f32], i: usize, search: usize) -> Option<f64> {
        if d.is_empty() {
            return None;
        }
        let a = i.saturating_sub(search);
        let b = (i + search).min(d.len() - 1);
        let (j, _) = d[a..=b]
            .iter()
            .enumerate()
            .fold((0, f32::MIN), |m, (k, &v)| if v > m.1 { (k, v) } else { m });
        Some(refine(d, a + j).0)
    }

    /// Parses a limit mask: "offset kHz : dB" points separated by commas, e.g.
    /// "-50:-60, -12.5:-60, -12.5:-20". Offsets must not decrease (equal offsets make a step).
    pub fn parse_mask(s: &str) -> Result<Vec<(f64, f32)>, String> {
        let mut pts = Vec::new();
        for part in s
            .split([',', ';', '\n'])
            .map(str::trim)
            .filter(|p| !p.is_empty())
        {
            let (f, l) = part
                .split_once(':')
                .ok_or_else(|| format!("\"{part}\": expected offset:level"))?;
            let f: f64 = f
                .trim()
                .parse()
                .map_err(|_| format!("\"{}\" is not a number", f.trim()))?;
            let l: f32 = l
                .trim()
                .parse()
                .map_err(|_| format!("\"{}\" is not a number", l.trim()))?;
            if let Some(&(pf, _)) = pts.last() {
                if f * 1e3 < pf {
                    return Err(format!("offsets must not decrease ({f} kHz)"));
                }
            }
            pts.push((f * 1e3, l));
        }
        if pts.len() < 2 {
            return Err("a mask needs at least two points".into());
        }
        Ok(pts)
    }

    /// The mask level at offset `f` (Hz), linear between points; None outside the mask. At a
    /// step (two points at the same offset) the higher level applies.
    pub fn mask_at(pts: &[(f64, f32)], f: f64) -> Option<f32> {
        let mut out: Option<f32> = None;
        for w in pts.windows(2) {
            let ((fa, la), (fb, lb)) = (w[0], w[1]);
            if f < fa || f > fb {
                continue;
            }
            let v = if fb > fa {
                la + (lb - la) * ((f - fa) / (fb - fa)) as f32
            } else {
                la.max(lb)
            };
            out = Some(out.map_or(v, |o: f32| o.max(v)));
        }
        out
    }

    /// Worst margin of a trace against a mask (dB below the limit; negative = fails) and the
    /// frequency where it occurs. `freq_of` maps a bin to Hz offset from the mask's origin.
    pub fn mask_margin(
        d: &[f32],
        pts: &[(f64, f32)],
        offset_db: f32,
        freq_of: impl Fn(usize) -> f64,
    ) -> Option<(f32, f64)> {
        let mut worst: Option<(f32, f64)> = None;
        for (i, &v) in d.iter().enumerate() {
            let f = freq_of(i);
            if let Some(l) = mask_at(pts, f) {
                let m = l + offset_db - v;
                if worst.is_none_or(|w| m < w.0) {
                    worst = Some((m, f));
                }
            }
        }
        worst
    }

    /// Noise density at bin i in dB/Hz: mean power of ±5 bins over the noise bandwidth of a bin.
    pub fn noise_density(d: &[f32], i: usize, bin_hz: f64) -> f32 {
        let a = i.saturating_sub(5);
        let b = (i + 5).min(d.len() - 1);
        let m: f64 = d[a..=b]
            .iter()
            .map(|&x| 10f64.powf(x as f64 / 10.0))
            .sum::<f64>()
            / (b - a + 1) as f64;
        (10.0 * m.max(1e-30).log10() - 10.0 * (ENBW_BINS * bin_hz).log10()) as f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(rate: f64, f: f64, n: usize, amp: f32, phase0: usize) -> Vec<C32> {
        (0..n)
            .map(|i| {
                let ph = 2.0 * std::f64::consts::PI * f * (i + phase0) as f64 / rate;
                C32::new(ph.cos() as f32 * amp, ph.sin() as f32 * amp)
            })
            .collect()
    }

    fn params(center: f64, span: f64, rbw: f64) -> SaParams {
        SaParams {
            center,
            span,
            rbw,
            avg: 1,
            dc_notch: true,
            zs_time: 0.01,
            zs_trigger: None,
        }
    }

    /// Runs blocks through the analyser, simulating a source that follows `tune`.
    fn run(a: &mut Analyzer, rate: f64, f_tone: f64, amp: f32, blocks: usize) {
        let bl = 16384;
        let mut t = 0;
        for _ in 0..blocks {
            let hw = a.tune;
            let s = tone(rate, f_tone - hw, bl, amp, t);
            t += bl;
            a.process(&s, hw, rate);
        }
    }

    fn peak(f: &SaFrame) -> (f64, f32) {
        let (i, v) = f.db.iter().enumerate().fold(
            (0, -999.0f32),
            |m, (i, &v)| if v > m.1 { (i, v) } else { m },
        );
        let bin = f.rate / f.db.len() as f64;
        (f.center - f.rate / 2.0 + i as f64 * bin, v)
    }

    #[test]
    fn marker_maths() {
        // noise floor -100 with peaks at 200 (-20), 500 (-40), 800 (-30)
        let mut d = vec![-100.0f32; 1000];
        for (c, v) in [(200usize, -20.0f32), (500, -40.0), (800, -30.0)] {
            d[c - 1] = v - 6.0;
            d[c] = v;
            d[c + 1] = v - 6.0;
        }
        assert_eq!(meas::peak(&d), Some(200));
        assert_eq!(meas::local_peaks(&d, 6.0), vec![200, 500, 800]);
        assert_eq!(meas::next_lower(&d, 200, 6.0), Some(800));
        assert_eq!(meas::next_lower(&d, 800, 6.0), Some(500));
        assert_eq!(meas::next_side(&d, 200, 1, 6.0), Some(500));
        assert_eq!(meas::next_side(&d, 800, -1, 6.0), Some(500));
        let (fi, _) = meas::refine(&d, 200);
        assert!((fi - 200.0).abs() < 1e-6);
        // white noise of density N0 per bin power N0·ENBW: a flat trace at -100 dB per bin with
        // 1 kHz bins → -100 - 10·log10(2004) = -133.0 dB/Hz
        let flat = vec![-100.0f32; 100];
        assert!((meas::noise_density(&flat, 50, 1000.0) + 133.02).abs() < 0.05);
    }

    #[test]
    fn counter_interpolates_between_bins() {
        // a tone 0.37 bins off a bin centre: the counter finds it to a few % of a bin
        let rate = 2_048_000.0;
        let mut a = Analyzer::new(params(100e6, 1_000_000.0, 1000.0), rate, 30);
        let bin = rate / a.info.fft_size as f64;
        let ft = 100e6 + 123_456.0;
        run(&mut a, rate, ft, 0.1, 40);
        let f = a.frames.last().unwrap();
        let fb = f.rate / f.db.len() as f64;
        let near = ((ft - (f.center - f.rate / 2.0)) / fb).round() as usize;
        let fi = meas::count(&f.db, near + 3, 5).unwrap();
        let fc = f.center - f.rate / 2.0 + fi * fb;
        assert!(
            (fc - ft).abs() < 0.05 * bin,
            "counted {fc}, true {ft}, bin {bin}"
        );
    }

    #[test]
    fn mask_parse_and_test() {
        let m =
            meas::parse_mask("-50:-60, -12.5:-60, -12.5:-20, 12.5:-20, 12.5:-60, 50:-60").unwrap();
        assert_eq!(m.len(), 6);
        assert_eq!(meas::mask_at(&m, 0.0), Some(-20.0));
        assert_eq!(meas::mask_at(&m, 30_000.0), Some(-60.0));
        assert_eq!(meas::mask_at(&m, 12_500.0), Some(-20.0)); // the step takes the higher level
        assert_eq!(meas::mask_at(&m, 60_000.0), None);
        assert!(meas::parse_mask("10:-3, 5:-3").is_err());
        assert!(meas::parse_mask("10").is_err());
        // a trace with a spur at +30 kHz, -50 dB: fails by 10 dB there
        let n = 1001;
        let mut d = vec![-80.0f32; n];
        d[500] = -25.0; // carrier at the centre
        d[800] = -50.0; // spur at +30 kHz (100 Hz bins)
        let (m_db, f) = meas::mask_margin(&d, &m, 0.0, |i| (i as f64 - 500.0) * 100.0).unwrap();
        assert!(
            (m_db + 10.0).abs() < 1e-4 && (f - 30_000.0).abs() < 1.0,
            "{m_db} {f}"
        );
    }

    #[test]
    fn channel_power_of_tone_and_noise() {
        // a tone through the analyser reads its power in band_power
        let rate = 2_048_000.0;
        let mut a = Analyzer::new(params(100e6, 1_000_000.0, 1000.0), rate, 30);
        run(&mut a, rate, 100e6 + 100_000.0, 0.1, 40);
        let f = a.frames.last().unwrap();
        let (i, _) = f.db.iter().enumerate().fold(
            (0, -999.0f32),
            |m, (i, &v)| if v > m.1 { (i, v) } else { m },
        );
        let p = meas::band_power(&f.db, i - 20, i + 20);
        assert!((p + 20.0).abs() < 0.3, "tone power {p}");
    }

    #[test]
    fn fft_size_follows_rbw() {
        assert_eq!(fft_size_for(2_048_000.0, 1000.0), 4096);
        assert!(rbw_of(2_048_000.0, 4096) <= 1000.0);
    }

    #[test]
    fn zoom_fft_resolves_narrow_span() {
        let rate = 2_048_000.0;
        // 10 kHz span around 100 MHz, 10 Hz RBW; tone 1.2 kHz above centre at -20 dBFS
        let mut a = Analyzer::new(params(100e6, 10_000.0, 10.0), rate, 30);
        assert!(a.info.method.starts_with("zoom"), "{}", a.info.method);
        assert!(a.info.rbw <= 10.0, "rbw {}", a.info.rbw);
        // LO offset: hardware tuned away from the span
        assert!((a.tune - 100e6).abs() > 100_000.0);
        run(&mut a, rate, 100e6 + 1_200.0, 0.1, 400);
        let f = a.frames.last().expect("a frame");
        assert!((f.rate - 10_000.0).abs() < 50.0, "rate {}", f.rate);
        let (pf, pv) = peak(f);
        assert!((pf - 100_001_200.0).abs() < 5.0, "peak at {pf}");
        assert!((pv + 20.0).abs() < 1.5, "level {pv}");
    }

    #[test]
    fn full_band_fft() {
        let rate = 2_048_000.0;
        let mut a = Analyzer::new(params(433.92e6, 1_500_000.0, 1000.0), rate, 30);
        assert_eq!(a.info.method, "FFT");
        run(&mut a, rate, 433.92e6 + 300_000.0, 0.1, 30);
        let f = a.frames.last().unwrap();
        let (pf, pv) = peak(f);
        assert!((pf - 434.22e6).abs() < 1000.0, "{pf}");
        assert!((pv + 20.0).abs() < 1.5);
    }

    #[test]
    fn sweep_stitches_segments() {
        let rate = 2_048_000.0;
        // 20 MHz span needs 14 segments of 1.43 MHz
        let mut a = Analyzer::new(params(100e6, 20e6, 10_000.0), rate, 30);
        assert!(a.info.method.starts_with("swept"), "{}", a.info.method);
        // tone 7.3 MHz above centre; the simulated source only sees it within ±rate/2
        let ft = 107.3e6;
        let bl = 16384;
        let mut t = 0;
        let mut complete = None;
        for _ in 0..2000 {
            let hw = a.tune;
            let s = if (ft - hw).abs() < rate / 2.0 {
                tone(rate, ft - hw, bl, 0.1, t)
            } else {
                vec![C32::new(1e-4, 0.0); bl]
            };
            t += bl;
            a.process(&s, hw, rate);
            if let Some(f) = a.frames.iter().find(|f| f.complete) {
                complete = Some((f.db.clone(), f.center, f.rate));
                break;
            }
        }
        let (db, center, r) = complete.expect("a complete sweep");
        // whole bins per segment: never narrower than asked, at most a bin per segment wider
        assert!(r >= 20e6 && r < 20e6 * 1.006, "span {r}");
        let f = SaFrame {
            db,
            center,
            rate: r,
            complete: true,
        };
        let (pf, pv) = peak(&f);
        assert!((pf - ft).abs() < 10_000.0, "peak {pf}");
        assert!((pv + 20.0).abs() < 2.0, "level {pv}");
    }

    #[test]
    fn sweep_keeps_signal_at_segment_centre() {
        // DC spike plus a tone: with the spike hidden, a tone where a segment would be centred
        // must still show, and the spike itself must not
        let rate = 2_048_000.0;
        let mut a = Analyzer::new(params(100e6, 10e6, 10_000.0), rate, 30);
        let ft = 100e6; // the span centre
        let bl = 16384;
        let mut t = 0;
        for _ in 0..3000 {
            let hw = a.tune;
            let mut s = if (ft - hw).abs() < rate / 2.0 {
                tone(rate, ft - hw, bl, 0.1, t)
            } else {
                vec![C32::new(0.0, 0.0); bl]
            };
            for x in s.iter_mut() {
                *x += C32::new(0.05, 0.0); // DC spike at -26 dBFS
                *x += C32::new(1e-4, 0.0);
            }
            t += bl;
            a.process(&s, hw, rate);
            if a.frames.iter().any(|f| f.complete) {
                break;
            }
        }
        let f = a.frames.iter().find(|f| f.complete).expect("a sweep");
        let (pf, pv) = peak(f);
        assert!(
            (pf - ft).abs() < 20_000.0 && (pv + 20.0).abs() < 2.0,
            "peak {pf} {pv}"
        );
        // no other bin near the DC level (−26 dBFS) away from the tone
        let bin = f.rate / f.db.len() as f64;
        let far = f
            .db
            .iter()
            .enumerate()
            .filter(|(i, _)| ((f.center - f.rate / 2.0 + *i as f64 * bin) - ft).abs() > 50_000.0)
            .map(|(_, &v)| v)
            .fold(f32::MIN, f32::max);
        assert!(far < -60.0, "DC spike visible: {far}");
    }

    #[test]
    fn zero_span_trace_and_trigger() {
        let rate = 2_048_000.0;
        let mut p = params(100e6, 0.0, 10_000.0);
        p.zs_time = 0.01;
        p.zs_trigger = Some(-30.0);
        let mut a = Analyzer::new(p, rate, 30);
        // silence: no trace while waiting for the trigger
        for _ in 0..10 {
            let hw = a.tune;
            a.process(&vec![C32::new(1e-4, 0.0); 16384], hw, rate);
        }
        assert!(a.time_trace.is_none());
        // a burst at -20 dBFS starts it
        run(&mut a, rate, 100e6, 0.1, 10);
        let t = a.time_trace.as_ref().expect("triggered trace");
        assert_eq!(t.db.len(), ZS_POINTS);
        let late = t.db[ZS_POINTS / 2];
        assert!((late + 20.0).abs() < 1.5, "level {late}");
        // 1000 points in the 10 ms asked for, even with a narrow RBW
        assert!(
            (t.dt * ZS_POINTS as f64 - 0.01).abs() < 0.001,
            "trace {} s",
            t.dt * ZS_POINTS as f64
        );
    }

    #[test]
    fn zero_span_rbw_is_selective() {
        let rate = 2_048_000.0;
        let mut p = params(100e6, 0.0, 1_000.0);
        p.zs_time = 0.02;
        // a tone 5 kHz away is outside a 1 kHz RBW
        let mut a = Analyzer::new(p.clone(), rate, 30);
        run(&mut a, rate, 100e6 + 5_000.0, 0.1, 20);
        let off = a
            .time_trace
            .as_ref()
            .expect("trace")
            .db
            .iter()
            .copied()
            .fold(f32::MIN, f32::max);
        let mut b = Analyzer::new(p, rate, 30);
        run(&mut b, rate, 100e6 + 100.0, 0.1, 20);
        let on = b.time_trace.as_ref().expect("trace").db[ZS_POINTS / 2];
        assert!((on + 20.0).abs() < 1.5, "on {on}");
        assert!(off < on - 30.0, "off {off} on {on}");
    }
}

#[cfg(test)]
mod bench {
    use super::*;
    #[test]
    #[ignore]
    fn bench_zoom_20msps() {
        let rate = 20e6;
        for span in [20_000.0, 1e6, 10e6, 200e6] {
            let mut a = Analyzer::new(
                SaParams {
                    center: 350e6,
                    span,
                    rbw: crate::settings::auto_rbw(span) as f64,
                    avg: 1,
                    dc_notch: true,
                    zs_time: 0.02,
                    zs_trigger: None,
                },
                rate,
                30,
            );
            let blk: Vec<C32> = (0..131072)
                .map(|i| C32::new((i as f32 * 0.01).cos(), (i as f32 * 0.013).sin()))
                .collect();
            let t = std::time::Instant::now();
            let mut n = 0usize;
            while n < 20_000_000 {
                let hw = a.tune;
                a.process(&blk, hw, rate);
                n += blk.len();
            }
            eprintln!(
                "span {span}: {} ({}) {:.2} s per s of signal",
                a.info.method,
                a.info.fft_size,
                t.elapsed().as_secs_f64()
            );
        }
    }
}
