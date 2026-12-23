//! Spectrum plot and waterfall, with tuning by click, drag, wheel and zoom.
//!
//! Waterfall storage: one GPU texture of `wf_w` × WF_ROWS pixels used as a circular buffer.
//! Each new spectrum frame becomes one row, written with `set_partial` (only that row is
//! uploaded) at `wf_row`, which moves *up* one row per frame. So reading the texture from
//! `wf_row` downwards (wrapping at the bottom) gives newest → oldest, and drawing it takes two
//! textured rectangles: rows wf_row..end at the top of the screen, then rows 0..wf_row below.
//!
//! Coordinates: `view()` gives the visible span (centre, width in Hz); zooming only changes
//! that span, while the data always covers the full sample rate. The closures `x_of`/`f_of`
//! convert between Hz and screen x, `y_of` between dB and screen y.
//!
//! The view never changes settings itself: user input becomes [`Action`]s that `show` returns
//! and the app applies (tuning, dB range).

use super::colormap;
use crate::settings::{ColorMap, Detector, Mode, TraceMode};
use eframe::egui::{
    self, Color32, Mesh, Pos2, Rect, Sense, Shape, Stroke, TextureHandle, TextureOptions, Ui, pos2,
    vec2,
};

const WF_ROWS: usize = 1024;
const AXIS_W: f32 = 48.0;

pub enum Action {
    /// New channel frequency (displayed Hz)
    SetChannel(u64),
    /// Move the source centre by this many Hz
    TuneSource(f64),
    /// Step the channel by n tune steps
    StepChannel(i32),
    SetDbRange(f32, f32),
    /// SA: new centre frequency
    SaCenter(f64),
    /// SA: new centre and span (wheel zoom)
    SaSpan(f64, f64),
    /// SA: move marker `idx` to this frequency (click or drag)
    Marker(usize, f64),
}

/// SA mode overlay: what to draw on top of (or instead of) the spectrum.
pub struct SaView {
    pub detector: Detector,
    /// (marker number 0..3, frequency, active)
    pub markers: Vec<(usize, f64, bool)>,
    pub active_marker: usize,
    /// limit line or mask: absolute (Hz, dB) points, empty = none
    pub limit: Vec<(f64, f32)>,
    pub db_div: f32,
    /// axis unit, "dBm" or "dBFS"
    pub unit: &'static str,
    /// shaded bands (channel power / adjacent channels)
    pub bands: Vec<(f64, f64, Color32)>,
    /// zero span: the time trace to show instead of the spectrum
    pub zero_span: Option<crate::sa::TimeTrace>,
    pub zs_trigger: Option<f32>,
    /// requested centre and span (frames may lag behind a change)
    pub center: f64,
    pub span: f64,
}

/// Trace colours: 1 blue (the spectrum colour), 2 yellow, 3 magenta.
pub const TRACE_COLORS: [Color32; 3] = [
    Color32::from_rgb(120, 200, 255),
    Color32::from_rgb(250, 210, 70),
    Color32::from_rgb(235, 110, 220),
];
pub const MARKER_COLORS: [Color32; 4] = [
    Color32::from_rgb(255, 120, 80),
    Color32::from_rgb(120, 255, 140),
    Color32::from_rgb(140, 170, 255),
    Color32::from_rgb(255, 240, 120),
];

#[derive(PartialEq)]
enum Drag {
    None,
    Pan,
    Channel(f64),
    Axis,
    Marker(usize),
}

pub struct SpectrumView {
    /// Waterfall texture (circular buffer of rows, see module docs).
    tex: Option<TextureHandle>,
    /// Waterfall texture width in pixels (bins are max-pooled down to this).
    wf_w: usize,
    /// Texture row holding the newest line.
    wf_row: usize,
    /// 256-entry colour lookup table for the current colour map.
    cmap: Vec<Color32>,
    cmap_kind: Option<ColorMap>,
    /// Latest spectrum (dB per bin) and the decaying peak-hold trace.
    pub latest: Vec<f32>,
    peak: Vec<f32>,
    /// Centre frequency and sample rate of the latest frame (the full data span).
    pub center: f64,
    pub rate: f64,
    /// Zoom/pan; None = full span centred on the data.
    view_center: Option<f64>,
    view_span: Option<f64>,
    /// What the current mouse drag is doing (decided when the drag starts).
    drag: Drag,
    has_frame: bool,
    /// SA traces 1-3 (dB per bin, same layout as `latest`), their modes and update counts
    pub traces: [Vec<f32>; 3],
    tr_modes: [TraceMode; 3],
    tr_count: [u32; 3],
}

pub struct ViewParams {
    pub db_min: f32,
    pub db_max: f32,
    pub channel: u64,
    pub mode: Mode,
    pub width: u32,
    pub step: u32,
    pub fill: bool,
    pub peak_hold: bool,
    pub split: f32,
    pub squelch_db: Option<f32>,
    pub dab_label: Option<String>,
    pub sa: Option<SaView>,
}

impl SpectrumView {
    pub fn new() -> Self {
        Self {
            tex: None,
            wf_w: 2048,
            wf_row: 0,
            cmap: colormap::build(ColorMap::Gqrx),
            cmap_kind: None,
            latest: Vec::new(),
            peak: Vec::new(),
            center: 100e6,
            rate: 2.4e6,
            view_center: None,
            view_span: None,
            drag: Drag::None,
            has_frame: false,
            traces: Default::default(),
            tr_modes: [TraceMode::Clear, TraceMode::Off, TraceMode::Off],
            tr_count: [0; 3],
        }
    }

    /// Sets the SA trace modes; a trace whose mode changed starts again (except View, which
    /// freezes what is there).
    pub fn set_trace_modes(&mut self, m: [TraceMode; 3]) {
        for i in 0..3 {
            if m[i] != self.tr_modes[i] {
                if m[i] != TraceMode::View {
                    self.traces[i].clear();
                    self.tr_count[i] = 0;
                }
                self.tr_modes[i] = m[i];
            }
        }
    }

    pub fn clear_traces(&mut self) {
        for i in 0..3 {
            self.traces[i].clear();
            self.tr_count[i] = 0;
        }
    }

    /// Frequency spacing of the bins in the current data.
    pub fn bin_hz(&self) -> f64 {
        if self.latest.is_empty() {
            0.0
        } else {
            self.rate / self.latest.len() as f64
        }
    }

    /// Frequency of (fractional) bin i, and bin of a frequency.
    pub fn freq_of_bin(&self, i: f64) -> f64 {
        self.center - self.rate / 2.0 + i * self.bin_hz()
    }
    pub fn bin_of_freq(&self, f: f64) -> f64 {
        (f - (self.center - self.rate / 2.0)) / self.bin_hz().max(1e-9)
    }

    /// The trace markers and measurements read: trace 1 unless it is off (then the first
    /// visible one), falling back to the latest spectrum.
    pub fn measure_trace(&self) -> &[f32] {
        for i in 0..3 {
            if !matches!(self.tr_modes[i], TraceMode::Off | TraceMode::Diff)
                && self.traces[i].len() == self.latest.len()
            {
                return &self.traces[i];
            }
        }
        &self.latest
    }

    fn update_traces(&mut self, db: &[f32], complete: bool) {
        for i in 0..3 {
            let t = &mut self.traces[i];
            let mode = self.tr_modes[i];
            if matches!(mode, TraceMode::Off | TraceMode::Diff) {
                continue;
            }
            if t.len() != db.len() {
                if mode == TraceMode::View && !t.is_empty() {
                    // a frozen trace that no longer fits the data is dropped
                    t.clear();
                    continue;
                }
                if !complete && matches!(mode, TraceMode::MinHold | TraceMode::Average) {
                    continue;
                }
                *t = db.to_vec();
                self.tr_count[i] = 1;
                continue;
            }
            match mode {
                TraceMode::Clear => t.copy_from_slice(db),
                TraceMode::MaxHold => t.iter_mut().zip(db).for_each(|(a, &b)| *a = a.max(b)),
                // partial sweep frames still hold unswept (−150 dB) bins: min only on complete ones
                TraceMode::MinHold if complete => {
                    t.iter_mut().zip(db).for_each(|(a, &b)| *a = a.min(b))
                }
                TraceMode::Average if complete => {
                    // running mean in power over up to 100 spectra, then exponential
                    let n = (self.tr_count[i] + 1).min(100);
                    let k = 1.0 / n as f32;
                    for (a, &b) in t.iter_mut().zip(db) {
                        let pa = 10f32.powf(*a / 10.0);
                        let pb = 10f32.powf(b / 10.0);
                        *a = 10.0 * (pa + k * (pb - pa)).max(1e-20).log10();
                    }
                    self.tr_count[i] = n;
                }
                _ => {}
            }
        }
    }

    pub fn reset_zoom(&mut self) {
        self.view_center = None;
        self.view_span = None;
    }

    pub fn clear(&mut self) {
        self.has_frame = false;
        self.latest.clear();
        self.peak.clear();
    }

    /// Adds a spectrum frame: updates the plot data and writes one waterfall row.
    pub fn push_frame(
        &mut self,
        ctx: &egui::Context,
        db: &[f32],
        center: f64,
        rate: f64,
        db_min: f32,
        db_max: f32,
        cmap: ColorMap,
        complete: bool,
    ) {
        if self.cmap_kind != Some(cmap) {
            self.cmap = colormap::build(cmap);
            self.cmap_kind = Some(cmap);
        }
        if (rate - self.rate).abs() > 1.0 {
            // a new sample rate (or SA span): the zoom no longer applies, and the old waterfall
            // rows would be drawn at the wrong scale
            self.reset_zoom();
            if let Some(t) = self.tex.as_mut() {
                t.set(
                    egui::ColorImage::filled([self.wf_w, WF_ROWS], Color32::BLACK),
                    TextureOptions::LINEAR,
                );
            }
        }
        self.rate = rate;
        self.has_frame = true;
        if self.peak.len() != db.len() {
            self.peak = db.to_vec();
        } else {
            // peak hold: jump up to a new maximum, otherwise decay 0.05 dB per frame
            for (p, &v) in self.peak.iter_mut().zip(db) {
                *p = if v > *p { v } else { *p - 0.05 };
            }
        }
        if (center - self.center).abs() > 0.5
            && !self.latest.is_empty()
            && self.latest.len() == db.len()
        {
            // retuned (SA centre change): the held traces no longer line up
            for i in 0..3 {
                if self.tr_modes[i] != TraceMode::Clear {
                    self.traces[i].clear();
                }
            }
        }
        self.center = center;
        self.latest.clear();
        self.latest.extend_from_slice(db);
        self.update_traces(db, complete);
        if !complete {
            return;
        }

        let w = self.wf_w;
        if self.tex.is_none() {
            let img = egui::ColorImage::filled([w, WF_ROWS], Color32::BLACK);
            self.tex = Some(ctx.load_texture("waterfall", img, TextureOptions::LINEAR));
        }
        // one row: max of the bins in each column
        let n = db.len();
        let range = (db_max - db_min).max(1.0);
        let mut row = Vec::with_capacity(w);
        for x in 0..w {
            // bins b0..b1 fall into pixel column x; take their maximum so narrow carriers
            // don't vanish, then map dB to 0..1 and look up the colour
            let b0 = x * n / w;
            let b1 = ((x + 1) * n / w).max(b0 + 1).min(n);
            let v = db[b0..b1].iter().copied().fold(f32::MIN, f32::max);
            let t = ((v - db_min) / range).clamp(0.0, 1.0);
            row.push(self.cmap[(t * 255.0) as usize]);
        }
        // rows are written upwards, so texture rows wf_row.. are newest to oldest
        self.wf_row = (self.wf_row + WF_ROWS - 1) % WF_ROWS;
        let img = egui::ColorImage::new([w, 1], row);
        if let Some(t) = self.tex.as_mut() {
            t.set_partial([0, self.wf_row], img, TextureOptions::LINEAR);
        }
    }

    /// Visible (centre, span) in Hz, clamped so the view stays inside the data.
    fn view(&self) -> (f64, f64) {
        let span = self.view_span.unwrap_or(self.rate).min(self.rate);
        let lo_lim = self.center - self.rate / 2.0 + span / 2.0;
        let hi_lim = self.center + self.rate / 2.0 - span / 2.0;
        let vc = self
            .view_center
            .unwrap_or(self.center)
            .clamp(lo_lim, hi_lim.max(lo_lim));
        (vc, span)
    }

    pub fn show(&mut self, ui: &mut Ui, p: &ViewParams) -> Vec<Action> {
        let mut actions = Vec::new();
        let full = ui.available_rect_before_wrap();
        let resp = ui.allocate_rect(full, Sense::click_and_drag());
        // too small to draw (side panels dragged over it): the plot rectangles below would come
        // out inverted, and f32::clamp panics when min > max
        if full.width() < AXIS_W + 60.0 || full.height() < 160.0 {
            return actions;
        }
        let painter = ui.painter_at(full);
        let dark = ui.visuals().dark_mode;
        let bg = if dark {
            Color32::from_rgb(12, 14, 18)
        } else {
            Color32::from_rgb(250, 250, 252)
        };
        painter.rect_filled(full, 0.0, bg);

        let plot = Rect::from_min_max(pos2(full.left() + AXIS_W, full.top()), full.max);
        let split_y = plot.top() + plot.height() * p.split.clamp(0.15, 0.85);
        let spec = Rect::from_min_max(plot.min, pos2(plot.right(), split_y - 18.0));
        let axis_rect = Rect::from_min_max(
            pos2(plot.left(), split_y - 18.0),
            pos2(plot.right(), split_y),
        );
        let wf = Rect::from_min_max(pos2(plot.left(), split_y), plot.max);
        let db_axis = Rect::from_min_max(full.min, pos2(full.left() + AXIS_W, split_y - 18.0));

        let (vc, span) = self.view();
        let f_lo = vc - span / 2.0;
        let x_of = |f: f64| plot.left() + ((f - f_lo) / span) as f32 * plot.width();
        let f_of = |x: f32| f_lo + ((x - plot.left()) / plot.width()) as f64 * span;
        let db_range = (p.db_max - p.db_min).max(1.0);
        let y_of = |db: f32| spec.top() + (p.db_max - db) / db_range * spec.height();

        let grid = if dark {
            Color32::from_rgba_unmultiplied(255, 255, 255, 22)
        } else {
            Color32::from_rgba_unmultiplied(0, 0, 0, 25)
        };
        let text_col = if dark {
            Color32::from_gray(170)
        } else {
            Color32::from_gray(70)
        };
        let font = egui::FontId::proportional(12.0);

        // dB grid: SA mode has ten divisions down from the reference level
        if let Some(sa) = &p.sa {
            for k in 0..=10 {
                let db = p.db_max - k as f32 * sa.db_div;
                let y = y_of(db);
                painter.line_segment(
                    [pos2(spec.left(), y), pos2(spec.right(), y)],
                    Stroke::new(1.0, grid),
                );
                painter.text(
                    pos2(full.left() + AXIS_W - 4.0, y),
                    egui::Align2::RIGHT_CENTER,
                    format!("{db:.0}"),
                    font.clone(),
                    text_col,
                );
            }
            painter.text(
                pos2(full.left() + 2.0, spec.top() + 2.0),
                egui::Align2::LEFT_TOP,
                sa.unit,
                egui::FontId::proportional(10.0),
                text_col,
            );
        } else {
            let mut db = (p.db_min / 10.0).ceil() * 10.0;
            while db <= p.db_max {
                let y = y_of(db);
                painter.line_segment(
                    [pos2(spec.left(), y), pos2(spec.right(), y)],
                    Stroke::new(1.0, grid),
                );
                painter.text(
                    pos2(full.left() + AXIS_W - 4.0, y),
                    egui::Align2::RIGHT_CENTER,
                    format!("{db:.0}"),
                    font.clone(),
                    text_col,
                );
                db += 10.0;
            }
        }

        // frequency grid
        let zero_span = p.sa.as_ref().and_then(|sa| sa.zero_span.as_ref());
        let step = nice_step(span / (plot.width() as f64 / 110.0));
        let mut f = if zero_span.is_some() {
            f64::INFINITY
        } else {
            (f_lo / step).ceil() * step
        };
        let decimals = if step >= 1e6 {
            1
        } else if step >= 1e5 {
            2
        } else if step >= 1e4 {
            3
        } else if step >= 1e3 {
            4
        } else {
            6
        };
        while f <= f_lo + span {
            let x = x_of(f);
            painter.line_segment(
                [pos2(x, spec.top()), pos2(x, spec.bottom())],
                Stroke::new(1.0, grid),
            );
            painter.line_segment(
                [pos2(x, axis_rect.top()), pos2(x, axis_rect.top() + 4.0)],
                Stroke::new(1.0, text_col),
            );
            painter.text(
                pos2(x, axis_rect.center().y + 2.0),
                egui::Align2::CENTER_CENTER,
                format!("{:.*}", decimals, f / 1e6),
                font.clone(),
                text_col,
            );
            f += step;
        }

        if let (Some(sa), Some(zs)) = (&p.sa, zero_span) {
            // zero span: power against time, the x axis in ms
            let total = zs.dt * zs.db.len().max(1) as f64;
            let tstep = nice_step(total / (plot.width() as f64 / 110.0));
            let mut t = 0.0;
            while t <= total + 1e-12 {
                let x = plot.left() + (t / total) as f32 * plot.width();
                painter.line_segment(
                    [pos2(x, spec.top()), pos2(x, spec.bottom())],
                    Stroke::new(1.0, grid),
                );
                let label = if total < 0.01 {
                    format!("{:.0} µs", t * 1e6)
                } else {
                    format!("{:.1} ms", t * 1e3)
                };
                painter.text(
                    pos2(x, axis_rect.center().y + 2.0),
                    egui::Align2::CENTER_CENTER,
                    label,
                    font.clone(),
                    text_col,
                );
                t += tstep;
            }
            let nz = zs.db.len();
            if nz > 1 {
                let pts: Vec<Pos2> = zs
                    .db
                    .iter()
                    .enumerate()
                    .map(|(i, &v)| {
                        pos2(
                            plot.left() + i as f32 / (nz - 1) as f32 * plot.width(),
                            y_of(v).clamp(spec.top(), spec.bottom()),
                        )
                    })
                    .collect();
                painter.add(Shape::line(pts, Stroke::new(1.2, TRACE_COLORS[0])));
            }
            if let Some(tl) = sa.zs_trigger {
                let y = y_of(tl);
                if y > spec.top() && y < spec.bottom() {
                    painter.add(Shape::dashed_line(
                        &[pos2(spec.left(), y), pos2(spec.right(), y)],
                        Stroke::new(1.0, Color32::from_rgb(250, 160, 60)),
                        6.0,
                        4.0,
                    ));
                }
            }
            painter.text(
                wf.center(),
                egui::Align2::CENTER_CENTER,
                format!("Zero span at {:.6} MHz", sa.center / 1e6),
                egui::FontId::proportional(16.0),
                text_col,
            );
        } else if p.sa.as_ref().is_some_and(|sa| sa.span <= 0.0) {
            painter.text(
                spec.center(),
                egui::Align2::CENTER_CENTER,
                "Zero span: waiting for a trace (trigger?)",
                egui::FontId::proportional(18.0),
                text_col,
            );
        } else if self.has_frame && !self.latest.is_empty() {
            let n = self.latest.len();
            let band_lo = self.center - self.rate / 2.0;
            let cols = plot.width().max(1.0) as usize;
            let bin_of = |f: f64| ((f - band_lo) / self.rate * n as f64).clamp(0.0, n as f64 - 1.0);
            let det =
                p.sa.as_ref()
                    .map(|sa| sa.detector)
                    .unwrap_or(Detector::Peak);
            // one point per screen column from the bins under that column, by the detector
            // (peak: max, so narrow carriers don't vanish; sample: the middle bin; average:
            // mean power; negative peak: min). When zoomed past the bins, interpolate.
            let curve = |data: &[f32]| -> Vec<Pos2> {
                let mut pts = Vec::with_capacity(cols + 1);
                for c in 0..=cols {
                    let x0 = plot.left() + c as f32;
                    let fb0 = bin_of(f_of(x0));
                    let b0 = fb0 as usize;
                    let b1 = (bin_of(f_of(x0 + 1.0)) as usize).max(b0).min(n - 1);
                    let v = if b1 == b0 {
                        data[b0]
                    } else {
                        let sl = &data[b0..=b1];
                        match det {
                            Detector::Peak => sl.iter().copied().fold(f32::MIN, f32::max),
                            Detector::NegPeak => sl.iter().copied().fold(f32::MAX, f32::min),
                            Detector::Sample => sl[sl.len() / 2],
                            Detector::Average => {
                                10.0 * (sl.iter().map(|&d| 10f32.powf(d / 10.0)).sum::<f32>()
                                    / sl.len() as f32)
                                    .max(1e-20)
                                    .log10()
                            }
                        }
                    };
                    pts.push(pos2(x0, y_of(v).clamp(spec.top(), spec.bottom())));
                }
                pts
            };
            // SA: the curve under the fill is trace 1 (if on); the other traces are lines
            let main: &[f32] = match &p.sa {
                Some(_) if self.tr_modes[0] != TraceMode::Off && self.traces[0].len() == n => {
                    &self.traces[0]
                }
                Some(_) => &[],
                None => &self.latest,
            };
            let pts = if main.is_empty() {
                Vec::new()
            } else {
                curve(main)
            };
            let line_col = if dark {
                Color32::from_rgb(120, 200, 255)
            } else {
                Color32::from_rgb(20, 90, 180)
            };
            if p.fill && !pts.is_empty() {
                // filled area under the curve as a triangle strip: for each point a vertex on
                // the curve (index 2i) and one at the bottom (2i+1); two triangles per column
                let mut mesh = Mesh::default();
                let top_col = if dark {
                    Color32::from_rgba_unmultiplied(80, 160, 230, 120)
                } else {
                    Color32::from_rgba_unmultiplied(40, 110, 200, 90)
                };
                let bot_col = Color32::from_rgba_unmultiplied(40, 80, 140, 10);
                for (i, pt) in pts.iter().enumerate() {
                    mesh.colored_vertex(*pt, top_col);
                    mesh.colored_vertex(pos2(pt.x, spec.bottom()), bot_col);
                    if i > 0 {
                        let k = (i * 2) as u32;
                        mesh.add_triangle(k - 2, k - 1, k);
                        mesh.add_triangle(k - 1, k + 1, k);
                    }
                }
                painter.add(Shape::mesh(mesh));
            }
            if !pts.is_empty() {
                painter.add(Shape::line(pts, Stroke::new(1.2, line_col)));
            }
            if p.sa.is_some() {
                // trace 3 as T1 − T2: around the middle graticule line, which then means 0 dB
                if self.tr_modes[2] == TraceMode::Diff
                    && self.traces[0].len() == n
                    && self.traces[1].len() == n
                {
                    let mid = (p.db_max + p.db_min) / 2.0;
                    let diff: Vec<f32> = self.traces[0]
                        .iter()
                        .zip(&self.traces[1])
                        .map(|(a, b)| a - b + mid)
                        .collect();
                    let y0 = y_of(mid);
                    painter.add(Shape::dashed_line(
                        &[pos2(spec.left(), y0), pos2(spec.right(), y0)],
                        Stroke::new(1.0, TRACE_COLORS[2].gamma_multiply(0.6)),
                        6.0,
                        4.0,
                    ));
                    painter.text(
                        pos2(spec.left() + 4.0, y0 - 2.0),
                        egui::Align2::LEFT_BOTTOM,
                        "T1 − T2 = 0 dB",
                        egui::FontId::proportional(11.0),
                        TRACE_COLORS[2],
                    );
                    painter.add(Shape::line(curve(&diff), Stroke::new(1.2, TRACE_COLORS[2])));
                }
                for i in 1..3 {
                    if !matches!(self.tr_modes[i], TraceMode::Off | TraceMode::Diff)
                        && self.traces[i].len() == n
                    {
                        painter.add(Shape::line(
                            curve(&self.traces[i]),
                            Stroke::new(1.2, TRACE_COLORS[i]),
                        ));
                    }
                }
            }
            if p.peak_hold && self.peak.len() == n {
                let pk = curve(&self.peak);
                painter.add(Shape::line(
                    pk,
                    Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 200, 60, 160)),
                ));
            }

            // waterfall
            if let Some(tex) = &self.tex {
                // texture coordinates: u0..u1 = the zoomed frequency range (0..1 = full span);
                // r = the newest row's position, where the circular buffer is split in two
                let u0 = ((f_lo - band_lo) / self.rate) as f32;
                let u1 = ((f_lo + span - band_lo) / self.rate) as f32;
                let r = self.wf_row as f32 / WF_ROWS as f32;
                let h1 = wf.height() * (1.0 - r);
                let top = Rect::from_min_max(wf.min, pos2(wf.right(), wf.top() + h1));
                painter.image(
                    tex.id(),
                    top,
                    Rect::from_min_max(pos2(u0, r), pos2(u1, 1.0)),
                    Color32::WHITE,
                );
                if r > 0.0 {
                    let bottom = Rect::from_min_max(pos2(wf.left(), wf.top() + h1), wf.max);
                    painter.image(
                        tex.id(),
                        bottom,
                        Rect::from_min_max(pos2(u0, 0.0), pos2(u1, r)),
                        Color32::WHITE,
                    );
                }
            }
        } else {
            painter.text(
                spec.center(),
                egui::Align2::CENTER_CENTER,
                "Press Start (or F5) to begin",
                egui::FontId::proportional(22.0),
                text_col,
            );
        }

        // SA overlays: bands, limit line, markers
        if let Some(sa) = &p.sa {
            if zero_span.is_none() {
                for &(a, b, col) in &sa.bands {
                    let r = Rect::from_min_max(
                        pos2(x_of(a), spec.top()),
                        pos2(x_of(b).max(x_of(a) + 1.0), spec.bottom()),
                    );
                    painter.rect_filled(r.intersect(spec), 0.0, col);
                }
            }
            if sa.limit.len() >= 2 && zero_span.is_none() {
                let pts: Vec<Pos2> = sa
                    .limit
                    .iter()
                    .map(|&(f, l)| {
                        pos2(
                            x_of(f).clamp(plot.left(), plot.right()),
                            y_of(l).clamp(spec.top(), spec.bottom()),
                        )
                    })
                    .collect();
                painter.add(Shape::line(
                    pts,
                    Stroke::new(1.5, Color32::from_rgb(230, 70, 70)),
                ));
            }
            if zero_span.is_none() && self.has_frame && !self.latest.is_empty() {
                let data = self.measure_trace();
                let n = data.len();
                for &(k, f, active) in &sa.markers {
                    let x = x_of(f);
                    if x < plot.left() - 1.0 || x > plot.right() + 1.0 {
                        continue;
                    }
                    let bi = self.bin_of_freq(f).round().clamp(0.0, n as f64 - 1.0) as usize;
                    let y = y_of(data[bi]).clamp(spec.top(), spec.bottom());
                    let col = MARKER_COLORS[k % 4];
                    // a downward triangle on the trace, the number above it
                    let pts = vec![
                        pos2(x - 6.0, y - 11.0),
                        pos2(x + 6.0, y - 11.0),
                        pos2(x, y - 1.0),
                    ];
                    painter.add(Shape::convex_polygon(
                        pts,
                        if active {
                            col
                        } else {
                            col.gamma_multiply(0.55)
                        },
                        Stroke::new(1.0, Color32::BLACK),
                    ));
                    painter.text(
                        pos2(x, y - 13.0),
                        egui::Align2::CENTER_BOTTOM,
                        format!("{}", k + 1),
                        egui::FontId::proportional(13.0),
                        col,
                    );
                    if active {
                        painter.line_segment(
                            [pos2(x, wf.top()), pos2(x, wf.bottom())],
                            Stroke::new(1.0, col.gamma_multiply(0.5)),
                        );
                    }
                }
            }
        }

        // channel overlay
        if p.mode != Mode::Off && p.sa.is_none() {
            let (lo, hi) = p.mode.passband(p.width);
            let ch = p.channel as f64;
            let xa = x_of(ch + lo);
            let xb = x_of(ch + hi);
            let xc = x_of(ch);
            let band = Rect::from_min_max(
                pos2(xa.min(xb - 2.0), spec.top()),
                pos2(xb.max(xa + 2.0), wf.bottom()),
            );
            painter.rect_filled(
                band.intersect(plot),
                0.0,
                Color32::from_rgba_unmultiplied(255, 255, 255, if dark { 22 } else { 40 }),
            );
            if xc >= plot.left() && xc <= plot.right() {
                painter.line_segment(
                    [pos2(xc, spec.top()), pos2(xc, wf.bottom())],
                    Stroke::new(1.5, Color32::from_rgb(230, 60, 60)),
                );
            }
            if let Some(sq) = p.squelch_db {
                let y = y_of(sq);
                if y > spec.top() && y < spec.bottom() {
                    painter.line_segment(
                        [pos2(xa.max(plot.left()), y), pos2(xb.min(plot.right()), y)],
                        Stroke::new(1.5, Color32::from_rgb(250, 180, 40)),
                    );
                }
            }
            if let Some(label) = &p.dab_label {
                painter.text(
                    pos2(xc + 6.0, spec.top() + 6.0),
                    egui::Align2::LEFT_TOP,
                    label,
                    egui::FontId::proportional(14.0),
                    Color32::from_rgb(240, 240, 240),
                );
            }
        }

        // hover readout
        if let Some(pos) = resp.hover_pos() {
            if plot.contains(pos) {
                let f = f_of(pos.x);
                let mut text = format!("{:.4} MHz", f / 1e6);
                if spec.contains(pos) {
                    let dbv = p.db_max - (pos.y - spec.top()) / spec.height() * db_range;
                    text += &format!("   {dbv:.1} dB");
                }
                painter.line_segment(
                    [pos2(pos.x, plot.top()), pos2(pos.x, plot.bottom())],
                    Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 40)),
                );
                // one line below the ensemble name and the zoom indicator, on its own background so
                // it stays readable over the trace
                let galley =
                    painter.layout_no_wrap(text, egui::FontId::monospace(14.0), text_col);
                let at = pos2(spec.right() - 8.0 - galley.size().x, spec.top() + 26.0);
                painter.rect_filled(
                    Rect::from_min_size(at, galley.size()).expand(3.0),
                    3.0,
                    if dark {
                        Color32::from_black_alpha(180)
                    } else {
                        Color32::from_white_alpha(200)
                    },
                );
                painter.galley(at, galley, text_col);
            }
        }

        // ---- interaction
        if let Some(sa) = &p.sa {
            self.sa_input(ui, &resp, sa, p, plot, spec, db_axis, &mut actions);
            return actions;
        }
        let snap = |f: f64| {
            let s = p.step.max(1) as f64;
            ((f / s).round() * s).max(0.0) as u64
        };
        if resp.drag_started() {
            if let Some(pos) = resp.interact_pointer_pos() {
                self.drag = if db_axis.contains(pos) {
                    Drag::Axis
                } else if p.mode != Mode::Off && p.mode != Mode::Dab && {
                    let (lo, hi) = p.mode.passband(p.width);
                    let ch = p.channel as f64;
                    let xa = x_of(ch + lo).min(x_of(ch) - 6.0);
                    let xb = x_of(ch + hi).max(x_of(ch) + 6.0);
                    pos.x >= xa && pos.x <= xb
                } {
                    Drag::Channel(f_of(pos.x) - p.channel as f64)
                } else {
                    Drag::Pan
                };
            }
        }
        if resp.dragged() {
            let d = resp.drag_delta();
            match self.drag {
                Drag::Pan => {
                    let df = -(d.x as f64) / plot.width() as f64 * span;
                    if self.view_span.is_some() && span < self.rate - 1.0 {
                        // zoomed: pan the view, retune only beyond the band edge
                        let new_vc = vc + df;
                        let lo_lim = self.center - self.rate / 2.0 + span / 2.0;
                        let hi_lim = self.center + self.rate / 2.0 - span / 2.0;
                        if new_vc < lo_lim {
                            actions.push(Action::TuneSource(new_vc - lo_lim));
                        } else if new_vc > hi_lim {
                            actions.push(Action::TuneSource(new_vc - hi_lim));
                        }
                        self.view_center = Some(new_vc);
                    } else {
                        actions.push(Action::TuneSource(df));
                    }
                }
                Drag::Channel(off) => {
                    if let Some(pos) = resp.interact_pointer_pos() {
                        actions.push(Action::SetChannel(snap(f_of(pos.x) - off)));
                    }
                }
                Drag::Axis => {
                    let ddb = d.y / spec.height() * db_range;
                    actions.push(Action::SetDbRange(p.db_min + ddb, p.db_max + ddb));
                }
                Drag::None | Drag::Marker(_) => {}
            }
        }
        if resp.drag_stopped() {
            self.drag = Drag::None;
        }
        if resp.clicked() {
            if let Some(pos) = resp.interact_pointer_pos() {
                if plot.contains(pos) && p.mode != Mode::Off && p.mode != Mode::Dab {
                    actions.push(Action::SetChannel(snap(f_of(pos.x))));
                }
            }
        }
        if resp.double_clicked() {
            self.reset_zoom();
        }
        if resp.hovered() {
            let (zoom, notches, pos) = ui.input(|i| {
                let mut notches = 0f32;
                for e in &i.events {
                    if let egui::Event::MouseWheel {
                        unit,
                        delta,
                        modifiers,
                        ..
                    } = e
                    {
                        if modifiers.ctrl || modifiers.command {
                            continue;
                        }
                        notches += match unit {
                            egui::MouseWheelUnit::Line => delta.y,
                            egui::MouseWheelUnit::Page => delta.y * 3.0,
                            egui::MouseWheelUnit::Point => delta.y / 50.0,
                        };
                    }
                }
                (i.zoom_delta(), notches, i.pointer.hover_pos())
            });
            if let Some(pos) = pos {
                if (zoom - 1.0).abs() > 1e-3 {
                    if db_axis.contains(pos) {
                        // scale the dB range around the pointer
                        let at = p.db_max - (pos.y - spec.top()) / spec.height() * db_range;
                        let k = 1.0 / zoom;
                        actions.push(Action::SetDbRange(
                            at - (at - p.db_min) * k,
                            at + (p.db_max - at) * k,
                        ));
                    } else {
                        // zoom around the pointer: keep the frequency under it at the same x
                        let at = f_of(pos.x);
                        let new_span = (span / zoom as f64).clamp(self.rate / 512.0, self.rate);
                        let frac = ((pos.x - plot.left()) / plot.width()) as f64;
                        self.view_span = if new_span >= self.rate - 1.0 {
                            None
                        } else {
                            Some(new_span)
                        };
                        self.view_center = Some(at - (frac - 0.5) * new_span);
                    }
                } else if notches.abs() >= 0.5 && plot.contains(pos) && p.mode != Mode::Off {
                    actions.push(Action::StepChannel(notches.round() as i32));
                } else if notches.abs() >= 0.5 && db_axis.contains(pos) {
                    let ddb = notches * 5.0;
                    actions.push(Action::SetDbRange(p.db_min + ddb, p.db_max + ddb));
                }
            }
        }
        // zoom indicator
        if self.view_span.is_some() {
            painter.text(
                pos2(spec.left() + 6.0, spec.top() + 6.0),
                egui::Align2::LEFT_TOP,
                format!("zoom {:.0}x (double-click to reset)", self.rate / span),
                egui::FontId::proportional(12.0),
                text_col,
            );
        }
        let _ = vec2(0.0, 0.0);
        actions
    }
}

impl SpectrumView {
    /// SA mode mouse handling: click places the active marker, dragging a marker moves it,
    /// dragging elsewhere moves the centre, Ctrl+wheel changes the span around the pointer,
    /// the wheel steps the centre; the dB axis drags/zooms the reference level as usual.
    #[allow(clippy::too_many_arguments)]
    fn sa_input(
        &mut self,
        ui: &Ui,
        resp: &egui::Response,
        sa: &SaView,
        p: &ViewParams,
        plot: Rect,
        spec: Rect,
        db_axis: Rect,
        actions: &mut Vec<Action>,
    ) {
        let (vc, span) = self.view();
        let f_lo = vc - span / 2.0;
        let x_of = |f: f64| plot.left() + ((f - f_lo) / span) as f32 * plot.width();
        let f_of = |x: f32| f_lo + ((x - plot.left()) / plot.width()) as f64 * span;
        let db_range = (p.db_max - p.db_min).max(1.0);
        let zero = sa.span <= 0.0;
        if resp.drag_started() {
            if let Some(pos) = resp.interact_pointer_pos() {
                self.drag = if db_axis.contains(pos) {
                    Drag::Axis
                } else if let Some(&(k, _, _)) = sa
                    .markers
                    .iter()
                    .filter(|_| !zero)
                    .find(|m| (x_of(m.1) - pos.x).abs() < 8.0)
                {
                    Drag::Marker(k)
                } else {
                    Drag::Pan
                };
            }
        }
        if resp.dragged() {
            let d = resp.drag_delta();
            match self.drag {
                Drag::Pan if !zero => actions.push(Action::SaCenter(
                    sa.center - d.x as f64 / plot.width() as f64 * sa.span,
                )),
                Drag::Marker(k) => {
                    if let Some(pos) = resp.interact_pointer_pos() {
                        actions.push(Action::Marker(
                            k,
                            f_of(pos.x.clamp(plot.left(), plot.right())),
                        ));
                    }
                }
                Drag::Axis => {
                    let ddb = d.y / spec.height() * db_range;
                    actions.push(Action::SetDbRange(p.db_min + ddb, p.db_max + ddb));
                }
                _ => {}
            }
        }
        if resp.drag_stopped() {
            self.drag = Drag::None;
        }
        if resp.clicked() && !zero {
            if let Some(pos) = resp.interact_pointer_pos() {
                if plot.contains(pos) {
                    actions.push(Action::Marker(sa.active_marker, f_of(pos.x)));
                }
            }
        }
        if !resp.hovered() {
            return;
        }
        let (zoom, notches, pos) = ui.input(|i| {
            let mut notches = 0f32;
            for e in &i.events {
                if let egui::Event::MouseWheel {
                    unit,
                    delta,
                    modifiers,
                    ..
                } = e
                {
                    if modifiers.ctrl || modifiers.command {
                        continue;
                    }
                    notches += match unit {
                        egui::MouseWheelUnit::Line => delta.y,
                        egui::MouseWheelUnit::Page => delta.y * 3.0,
                        egui::MouseWheelUnit::Point => delta.y / 50.0,
                    };
                }
            }
            (i.zoom_delta(), notches, i.pointer.hover_pos())
        });
        let Some(pos) = pos else { return };
        if (zoom - 1.0).abs() > 1e-3 {
            if db_axis.contains(pos) {
                let at = p.db_max - (pos.y - spec.top()) / spec.height() * db_range;
                let k = 1.0 / zoom;
                actions.push(Action::SetDbRange(
                    at - (at - p.db_min) * k,
                    at + (p.db_max - at) * k,
                ));
            } else if !zero && plot.contains(pos) {
                let at = f_of(pos.x);
                let frac = ((pos.x - plot.left()) / plot.width()) as f64;
                let new_span = (sa.span / zoom as f64).clamp(100.0, 7e9);
                actions.push(Action::SaSpan(at - (frac - 0.5) * new_span, new_span));
            }
        } else if notches.abs() >= 0.5 && plot.contains(pos) {
            actions.push(Action::StepChannel(notches.round() as i32));
        } else if notches.abs() >= 0.5 && db_axis.contains(pos) {
            let ddb = notches * 5.0;
            actions.push(Action::SetDbRange(p.db_min + ddb, p.db_max + ddb));
        }
    }
}

/// Rounds a grid spacing up to 1, 2, 2.5 or 5 × a power of ten.
fn nice_step(raw: f64) -> f64 {
    let exp = raw.log10().floor();
    let base = 10f64.powf(exp);
    let m = raw / base;
    let k = if m <= 1.0 {
        1.0
    } else if m <= 2.0 {
        2.0
    } else if m <= 2.5 {
        2.5
    } else if m <= 5.0 {
        5.0
    } else {
        10.0
    };
    k * base
}
