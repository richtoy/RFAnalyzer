//! SA (spectrum analyser) mode panel: frequency (centre/span/start/stop), bandwidths (RBW,
//! VBW, detector), amplitude (reference level, dB/div, dBm calibration), traces, markers and
//! measurements (channel power, ACPR, limit line, zero span).
//!
//! The engine side is in `sa.rs`; the overlay drawing and mouse handling in `spectrum.rs`.
//! All settings live in `Settings::sa`, so they persist and reach the engine through
//! `RfaApp::sa_params()`.

use crate::app::{RfaApp, fmt_hz};
use crate::sa::meas;
use crate::settings::{Detector, MarkerKind, SourceKind, TraceMode, auto_rbw};
use crate::ui::freq::parse_frequency;
use crate::ui::spectrum::{MARKER_COLORS, TRACE_COLORS};
use eframe::egui::{self, Color32, RichText};

const GOOD: Color32 = Color32::from_rgb(46, 157, 87);
const BAD: Color32 = Color32::from_rgb(210, 70, 60);
const RBWS: [u32; 16] = [
    1, 3, 10, 30, 100, 300, 1_000, 3_000, 10_000, 30_000, 100_000, 300_000, 1_000_000, 3_000_000,
    10_000_000, 30_000_000,
];
const VBW_RATIOS: [u32; 6] = [1, 3, 10, 30, 100, 300];
const DIVS: [f32; 5] = [1.0, 2.0, 5.0, 10.0, 20.0];
/// Peak excursion for next-peak searches, dB.
const EXCURSION: f32 = 6.0;

/// A frequency entry: shows the value, accepts "433.92M", "100k", "2.4G" or plain MHz on Enter.
fn freq_field(ui: &mut egui::Ui, id: &str, value: u64, width: f32) -> Option<u64> {
    let id = ui.make_persistent_id(id);
    let mut buf: String = ui
        .data_mut(|d| d.get_temp::<String>(id))
        .unwrap_or_else(|| fmt_freq(value as f64));
    let r = ui.add_sized([width, 20.0], egui::TextEdit::singleline(&mut buf));
    let mut out = None;
    if r.lost_focus() {
        if ui.input(|i| i.key_pressed(egui::Key::Enter)) {
            out = parse_frequency(&buf);
        }
        ui.data_mut(|d| d.remove::<String>(id));
    } else if r.has_focus() {
        ui.data_mut(|d| d.insert_temp(id, buf));
    }
    r.on_hover_text("Type a value and press Enter: 433.92M, 100k, 2.4G, or plain MHz");
    out
}

/// Hz with a unit and enough digits for a centre frequency.
pub fn fmt_freq(f: f64) -> String {
    let a = f.abs();
    if a >= 1e9 {
        format!("{:.6} GHz", f / 1e9)
    } else if a >= 1e6 {
        format!("{:.6} MHz", f / 1e6)
    } else if a >= 1e3 {
        format!("{:.3} kHz", f / 1e3)
    } else {
        format!("{f:.1} Hz")
    }
}

/// A counted frequency: MHz with Hz resolution and one more digit.
fn fmt_count(f: f64) -> String {
    if f.abs() >= 1e6 {
        format!("{:.7} MHz", f / 1e6)
    } else {
        format!("{:.1} Hz", f)
    }
}

fn fmt_bw(f: f64) -> String {
    if f >= 1e6 {
        format!("{:.3} MHz", f / 1e6).replace(".000 ", " ")
    } else if f >= 1e3 {
        let s = format!("{:.2} kHz", f / 1e3);
        s.replace(".00 ", " ")
    } else {
        format!("{f:.1} Hz").replace(".0 ", " ")
    }
}

impl RfaApp {
    /// dB offset added to the engine's dBFS figures (0 when not calibrated).
    pub fn sa_cal(&self) -> f32 {
        if self.s.sa.cal_on {
            self.s.sa.cal_db
        } else {
            0.0
        }
    }

    pub fn sa_unit(&self) -> &'static str {
        if self.s.sa.cal_on { "dBm" } else { "dBFS" }
    }

    /// RBW requested of the engine.
    pub fn sa_rbw(&self) -> u32 {
        let c = &self.s.sa;
        if c.rbw_auto && c.span > 0 {
            auto_rbw(c.span as f64)
        } else {
            c.rbw
        }
    }

    pub fn sa_params(&self) -> crate::sa::SaParams {
        let c = &self.s.sa;
        crate::sa::SaParams {
            center: c.center as f64,
            span: c.span as f64,
            rbw: self.sa_rbw() as f64,
            avg: c.vbw_ratio.max(1) as usize,
            dc_notch: c.dc_notch,
            zs_time: (c.zs_ms as f64 / 1000.0).clamp(1e-4, 10.0),
            zs_trigger: c.zs_trigger.then(|| c.zs_trig_db - self.sa_cal()),
        }
    }

    /// Sample rate for the span when the rate is automatic: the lowest whose usable band holds
    /// the span (less data to process, lower CPU), the fastest stable one for sweeps.
    pub fn sa_auto_rate(&self) -> Option<u32> {
        let kind = self.s.source.kind;
        if !self.s.sa.auto_rate || kind == SourceKind::File {
            return None;
        }
        // the RTL-SDR drops samples above 2.4 Msps on many machines
        let rates: Vec<u32> = kind
            .sample_rates()
            .iter()
            .copied()
            .filter(|&r| kind != SourceKind::RtlSdr && kind != SourceKind::RtlTcp || r <= 2_400_000)
            .collect();
        let max = *rates.last()?;
        let span = self.s.sa.span as f64;
        let need = if span <= 0.0 {
            3.0 * self.sa_rbw() as f64
        } else {
            span / crate::sa::USABLE
        };
        Some(
            rates
                .iter()
                .copied()
                .find(|&r| r as f64 >= need)
                .unwrap_or(max),
        )
    }

    /// Gains the calibration depends on, as text.
    fn sa_gain_text(&self) -> String {
        let s = &self.s.source;
        match s.kind {
            SourceKind::HackRf => format!(
                "HackRF amp {} LNA {} VGA {}",
                if s.hackrf_amp { "on" } else { "off" },
                s.hackrf_lna,
                s.hackrf_vga
            ),
            _ if s.rtl_agc || !s.rtl_manual_gain => "RTL-SDR auto gain".into(),
            _ => format!("RTL-SDR gain {:.1} dB", s.rtl_gain as f64 / 10.0),
        }
    }

    /// Widest span for the source: its tuning range.
    fn sa_max_range(&self) -> (f64, f64) {
        match self.s.source.kind {
            SourceKind::HackRf => (1e6, 6e9),
            _ => (24e6, 1766e6),
        }
    }

    /// Sets centre and span from start/stop.
    fn sa_set_start_stop(&mut self, start: f64, stop: f64) {
        let (a, b) = if stop > start {
            (start, stop)
        } else {
            (stop, start)
        };
        self.s.sa.center = ((a + b) / 2.0).round() as u64;
        self.s.sa.span = (b - a).round().max(100.0) as u64;
    }

    /// Moves the marker to the trace's highest point.
    fn marker_to_peak(&mut self, k: usize) {
        let d = self.view.measure_trace();
        if let Some(i) = meas::peak(d) {
            let (fi, _) = meas::refine(d, i);
            self.s.sa.markers[k].freq = self.view.freq_of_bin(fi);
            self.s.sa.markers[k].on = true;
        }
    }

    fn marker_bin(&self, k: usize) -> Option<usize> {
        let n = self.view.measure_trace().len();
        if n == 0 {
            return None;
        }
        Some(
            self.view
                .bin_of_freq(self.s.sa.markers[k].freq)
                .round()
                .clamp(0.0, n as f64 - 1.0) as usize,
        )
    }

    fn marker_jump(&mut self, k: usize, to: Option<usize>) {
        if let Some(i) = to {
            let d = self.view.measure_trace();
            let (fi, _) = meas::refine(d, i);
            self.s.sa.markers[k].freq = self.view.freq_of_bin(fi);
            self.s.sa.markers[k].on = true;
        }
    }

    /// Marker readout: (frequency, value text) for marker k.
    fn marker_readout(&self, k: usize) -> Option<(String, String)> {
        let m = &self.s.sa.markers[k];
        let d = self.view.measure_trace();
        let i = self.marker_bin(k)?;
        let unit = self.sa_unit();
        Some(match m.kind {
            MarkerKind::Normal if m.count => {
                // frequency counter: the interpolated peak of the signal under the marker
                let fi = meas::count(d, i, 5)?;
                let v = meas::refine(d, fi.round() as usize).1;
                (
                    format!("≈ {}", fmt_count(self.view.freq_of_bin(fi))),
                    format!("{v:.2} {unit}"),
                )
            }
            MarkerKind::Normal => (fmt_freq(m.freq), format!("{:.2} {unit}", d[i])),
            MarkerKind::Noise => (
                fmt_freq(m.freq),
                format!(
                    "{:.1} {unit}/Hz",
                    meas::noise_density(d, i, self.view.bin_hz())
                ),
            ),
            MarkerKind::Delta => {
                let r = &self.s.sa.markers[0];
                let ri = self
                    .view
                    .bin_of_freq(r.freq)
                    .round()
                    .clamp(0.0, d.len() as f64 - 1.0) as usize;
                let df = m.freq - r.freq;
                (
                    format!("Δ {}{}", if df < 0.0 { "−" } else { "+" }, fmt_bw(df.abs())),
                    format!("Δ {:+.2} dB", d[i] - d[ri]),
                )
            }
        })
    }

    /// Called every frame in SA mode, before drawing: keeps tracking markers on the peak.
    pub fn sa_update(&mut self) {
        let (c, sp) = (self.s.sa.center as f64, self.s.sa.span as f64);
        // markers only make sense on the data that is shown: wait until frames for the
        // current span arrive (a span change takes a moment), then bring stray markers back
        let data_ok = (self.view.rate - sp).abs() < sp * 0.05 + 1.0
            && (self.view.center - c).abs() < sp * 0.05 + 1.0;
        for k in 0..4 {
            let m = &self.s.sa.markers[k];
            if !m.on || sp <= 0.0 || !data_ok {
                continue;
            }
            if m.track {
                self.marker_to_peak(k);
            } else if (m.freq - c).abs() > sp / 2.0 {
                // left outside by a span/centre change: noise markers to a quarter span below
                // the centre, the others to the peak
                if m.kind == MarkerKind::Noise {
                    self.s.sa.markers[k].freq = c - sp / 4.0;
                } else {
                    self.marker_to_peak(k);
                }
            }
        }
    }

    /// Channel power (main) and adjacent channels as (dB, lower dBc, upper dBc), with the bands.
    pub fn sa_channel_power(&self) -> Option<(f32, Option<(f32, f32)>, Vec<(f64, f64)>)> {
        let c = &self.s.sa;
        if !c.chpow_on || c.span == 0 {
            return None;
        }
        let d = self.view.measure_trace();
        if d.is_empty() {
            return None;
        }
        let bw = c.chpow_bw as f64;
        let ctr = c.center as f64;
        let band = |f0: f64| -> Option<f32> {
            let a = self.view.bin_of_freq(f0 - bw / 2.0).round();
            let b = self.view.bin_of_freq(f0 + bw / 2.0).round();
            if b < 0.0 || a > d.len() as f64 - 1.0 {
                return None;
            }
            Some(meas::band_power(
                d,
                a.max(0.0) as usize,
                b.min(d.len() as f64 - 1.0) as usize,
            ))
        };
        let main = band(ctr)?;
        let mut bands = vec![(ctr - bw / 2.0, ctr + bw / 2.0)];
        let acp = if c.acp_spacing > 0 {
            let s = c.acp_spacing as f64;
            bands.push((ctr - s - bw / 2.0, ctr - s + bw / 2.0));
            bands.push((ctr + s - bw / 2.0, ctr + s + bw / 2.0));
            match (band(ctr - s), band(ctr + s)) {
                (Some(l), Some(u)) => Some((l - main, u - main)),
                _ => None,
            }
        } else {
            None
        };
        Some((main, acp, bands))
    }

    /// Limit line or mask: (the limit as an absolute polyline for drawing, worst margin and its
    /// frequency — negative = fail, or an error in the mask text). None when off.
    pub fn sa_limit(&self) -> Option<(Vec<(f64, f32)>, Result<Option<(f32, f64)>, String>)> {
        let c = &self.s.sa;
        if !c.limit_on || c.span == 0 {
            return None;
        }
        let d = self.view.measure_trace();
        let (ctr, sp) = (c.center as f64, c.span as f64);
        if !c.mask_on {
            let line = vec![(ctr - sp / 2.0, c.limit_db), (ctr + sp / 2.0, c.limit_db)];
            let worst = meas::peak(d).map(|i| (c.limit_db - d[i], self.view.freq_of_bin(i as f64)));
            return Some((line, Ok(worst)));
        }
        match meas::parse_mask(&c.mask_text) {
            Err(e) => Some((Vec::new(), Err(e))),
            Ok(pts) => {
                let off = if c.mask_dbc {
                    meas::peak(d).map(|i| d[i]).unwrap_or(0.0)
                } else {
                    0.0
                };
                let line = pts.iter().map(|&(f, l)| (ctr + f, l + off)).collect();
                let worst =
                    meas::mask_margin(d, &pts, off, |i| self.view.freq_of_bin(i as f64) - ctr)
                        .map(|(m, f)| (m, f + ctr));
                Some((line, Ok(worst)))
            }
        }
    }

    /// Reference level so the highest point sits one division below the top.
    pub fn sa_autoscale(&mut self) {
        let div = self.s.sa.db_div;
        let peak = if self.s.sa.span == 0 {
            self.sa_time
                .as_ref()
                .map(|t| t.db.iter().copied().fold(f32::MIN, f32::max))
        } else {
            let d = self.view.measure_trace();
            if d.is_empty() {
                None
            } else {
                Some(d.iter().copied().fold(f32::MIN, f32::max))
            }
        };
        if let Some(p) = peak {
            self.s.sa.ref_db = ((p + div) / div).ceil() * div;
        }
    }

    pub fn sa_panel(&mut self, ui: &mut egui::Ui) {
        ui.add_space(6.0);
        let info = self.sa_info.clone().unwrap_or_default();
        // ---- headline
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Spectrum analyser").strong().size(16.0));
            if self.running {
                ui.label(RichText::new(&info.method).weak());
            } else {
                ui.label(RichText::new("press Start").weak());
            }
        });
        if self.running {
            egui::Grid::new("sa-head")
                .num_columns(4)
                .spacing([12.0, 2.0])
                .show(ui, |ui| {
                    ui.label(RichText::new("RBW").weak());
                    ui.label(fmt_bw(info.rbw));
                    ui.label(
                        RichText::new(if self.s.sa.span == 0 {
                            "Trace"
                        } else {
                            "Sweep"
                        })
                        .weak(),
                    );
                    ui.label(if info.sweep_s > 0.0 {
                        format!("{:.0} ms", info.sweep_s * 1e3)
                    } else {
                        "—".into()
                    });
                    ui.end_row();
                    if self.s.sa.span > 0 {
                        ui.label(RichText::new("Bin").weak());
                        ui.label(format!(
                            "{} ({} pt FFT)",
                            fmt_bw(info.bin_hz),
                            info.fft_size
                        ));
                        ui.label(RichText::new("Points").weak());
                        ui.label(format!("{}", self.view.latest.len()));
                        ui.end_row();
                    }
                });
            if info.method.starts_with("swept") || self.s.sa.span == 0 {
                ui.add(
                    egui::ProgressBar::new(info.progress)
                        .desired_height(6.0)
                        .desired_width(ui.available_width().min(320.0)),
                );
            }
            if info.waiting_trigger {
                ui.label(
                    RichText::new("Waiting for trigger…").color(Color32::from_rgb(250, 170, 60)),
                );
            }
        }
        ui.separator();

        // ---- frequency
        egui::CollapsingHeader::new(RichText::new("Frequency").strong())
            .default_open(true)
            .show(ui, |ui| {
                let c = self.s.sa.center as f64;
                let sp = self.s.sa.span as f64;
                egui::Grid::new("sa-freq")
                    .num_columns(4)
                    .spacing([8.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("Centre");
                        if let Some(v) = freq_field(ui, "sa-c", self.s.sa.center, 120.0) {
                            self.s.sa.center = v;
                        }
                        ui.label("Span");
                        if let Some(v) = freq_field(ui, "sa-s", self.s.sa.span, 100.0) {
                            self.s.sa.span = v;
                        }
                        ui.end_row();
                        ui.label("Start");
                        if let Some(v) =
                            freq_field(ui, "sa-a", (c - sp / 2.0).max(0.0) as u64, 120.0)
                        {
                            self.sa_set_start_stop(v as f64, c + sp / 2.0);
                        }
                        ui.label("Stop");
                        if let Some(v) = freq_field(ui, "sa-b", (c + sp / 2.0) as u64, 100.0) {
                            self.sa_set_start_stop(c - sp / 2.0, v as f64);
                        }
                        ui.end_row();
                    });
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    let rate = self.s.source.sample_rate as f64;
                    let one = (rate * crate::sa::USABLE / 1e3).floor() * 1e3;
                    if ui
                        .small_button("One tuning")
                        .on_hover_text(format!("{} (the usable band, no sweep)", fmt_bw(one)))
                        .clicked()
                    {
                        self.s.sa.span = one as u64;
                    }
                    for (l, v) in [
                        ("100 MHz", 100e6),
                        ("10 MHz", 10e6),
                        ("1 MHz", 1e6),
                        ("100 kHz", 1e5),
                        ("10 kHz", 1e4),
                        ("1 kHz", 1e3),
                    ] {
                        if ui.small_button(l).clicked() {
                            self.s.sa.span = v as u64;
                        }
                    }
                    if ui
                        .small_button("Zero span")
                        .on_hover_text("Power against time at the centre frequency")
                        .clicked()
                    {
                        self.s.sa.span = 0;
                    }
                    let (lo, hi) = self.sa_max_range();
                    if ui
                        .small_button("Full range")
                        .on_hover_text(format!("{} – {}: a long sweep", fmt_hz(lo), fmt_hz(hi)))
                        .clicked()
                    {
                        self.sa_set_start_stop(lo, hi);
                    }
                    if ui.small_button("Span ×2").clicked() {
                        self.s.sa.span = (self.s.sa.span * 2).max(1000);
                    }
                    if ui.small_button("Span ÷2").clicked() {
                        self.s.sa.span = (self.s.sa.span / 2).max(100);
                    }
                });
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.s.sa.auto_rate, "Auto sample rate")
                        .on_hover_text("Lowest sample rate that holds the span (less CPU, fewer clock spurs); the fastest for swept spans");
                    ui.label(RichText::new(format!("{:.3} Msps", self.s.source.sample_rate as f64 / 1e6)).weak());
                });
            });

        // ---- bandwidth
        egui::CollapsingHeader::new(RichText::new("Bandwidth and detector").strong()).default_open(true).show(ui, |ui| {
            egui::Grid::new("sa-bw").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
                ui.label("RBW");
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.s.sa.rbw_auto, "Auto").on_hover_text("RBW follows the span (about span/600)");
                    let cur = self.sa_rbw();
                    ui.add_enabled_ui(!self.s.sa.rbw_auto || self.s.sa.span == 0, |ui| {
                        egui::ComboBox::from_id_salt("sa-rbw").selected_text(fmt_bw(cur as f64)).show_ui(ui, |ui| {
                            for r in RBWS {
                                if ui.selectable_label(cur == r, fmt_bw(r as f64)).clicked() {
                                    self.s.sa.rbw = r;
                                    self.s.sa.rbw_auto = false;
                                }
                            }
                        });
                    });
                });
                ui.end_row();
                ui.label("VBW");
                let v = self.s.sa.vbw_ratio;
                egui::ComboBox::from_id_salt("sa-vbw")
                    .selected_text(if v <= 1 { "= RBW (no averaging)".to_string() } else { format!("RBW/{v} (average {v})") })
                    .show_ui(ui, |ui| {
                        for r in VBW_RATIOS {
                            let t = if r == 1 { "= RBW (no averaging)".to_string() } else { format!("RBW/{r} (average {r})") };
                            if ui.selectable_label(v == r, t).clicked() {
                                self.s.sa.vbw_ratio = r;
                            }
                        }
                    })
                    .response
                    .on_hover_text("Video bandwidth as power averaging of successive spectra: smooths the noise so weak carriers stand out");
                ui.end_row();
                ui.label("Detector");
                egui::ComboBox::from_id_salt("sa-det").selected_text(self.s.sa.detector.name()).show_ui(ui, |ui| {
                    for d in Detector::ALL {
                        ui.selectable_value(&mut self.s.sa.detector, d, d.name());
                    }
                }).response.on_hover_text("How the points under one screen column become one plotted value (matters when there are more points than pixels)");
                ui.end_row();
            });
            ui.checkbox(&mut self.s.sa.dc_notch, "Hide the DC spike").on_hover_text("Interpolate across the receiver's DC spike at the hardware centre (narrow spans avoid it with an LO offset)");
        });

        // ---- amplitude
        egui::CollapsingHeader::new(RichText::new("Amplitude").strong()).default_open(true).show(ui, |ui| {
            let unit = self.sa_unit();
            ui.horizontal(|ui| {
                ui.label("Ref level");
                ui.add(egui::DragValue::new(&mut self.s.sa.ref_db).speed(0.5).range(-200.0..=60.0).suffix(format!(" {unit}")));
                ui.label("Scale");
                egui::ComboBox::from_id_salt("sa-div").width(70.0).selected_text(format!("{} dB/div", self.s.sa.db_div)).show_ui(ui, |ui| {
                    for d in DIVS {
                        ui.selectable_value(&mut self.s.sa.db_div, d, format!("{d} dB/div"));
                    }
                });
                if ui.button("Auto").on_hover_text("Reference level just above the highest point").clicked() {
                    self.sa_autoscale();
                }
            });
            ui.horizontal(|ui| {
                let was = self.s.sa.cal_on;
                ui.checkbox(&mut self.s.sa.cal_on, "Calibrated (dBm)").on_hover_text("Show absolute power: dBFS + offset. The offset is only valid at the gain it was measured with.");
                if self.s.sa.cal_on != was {
                    // keep the trace where it is on screen
                    let d = if self.s.sa.cal_on { self.s.sa.cal_db } else { -self.s.sa.cal_db };
                    self.s.sa.ref_db += d;
                    self.s.sa.zs_trig_db += d;
                    self.s.sa.limit_db += d;
                    self.view.clear_traces();
                }
                ui.label("offset");
                if ui.add(egui::DragValue::new(&mut self.s.sa.cal_db).speed(0.1).suffix(" dB")).changed() {
                    self.view.clear_traces();
                }
            });
            let gain = self.sa_gain_text();
            if self.s.sa.cal_on && !self.s.sa.cal_gain.is_empty() && self.s.sa.cal_gain != gain {
                ui.label(RichText::new(format!("⚠ calibrated at {}, now {gain}", self.s.sa.cal_gain)).color(Color32::from_rgb(250, 170, 60)));
            }
            ui.collapsing("Calibrate with a known signal", |ui| {
                ui.label(RichText::new("Put marker 1 on a signal of known level, e.g. the ADF Lab generator through an attenuator.").weak());
                ui.horizontal(|ui| {
                    ui.label("Generator");
                    ui.add(egui::DragValue::new(&mut self.s.sa.cal_level_dbm).speed(0.1).range(-150.0..=30.0).suffix(" dBm"));
                    ui.label("attenuation");
                    ui.add(egui::DragValue::new(&mut self.s.sa.cal_atten_db).speed(0.1).range(0.0..=150.0).suffix(" dB"));
                });
                let at_input = self.s.sa.cal_level_dbm - self.s.sa.cal_atten_db;
                ui.label(format!("Level at the SDR input: {at_input:.1} dBm"));
                let m1 = self.s.sa.markers[0].on.then(|| self.marker_bin(0)).flatten();
                ui.horizontal(|ui| {
                    if ui.button("Marker 1 → peak").clicked() {
                        self.marker_to_peak(0);
                        self.s.sa.markers[0].kind = MarkerKind::Normal;
                    }
                    if ui.add_enabled(m1.is_some(), egui::Button::new("Calibrate on marker 1")).clicked() {
                        if let Some(i) = m1 {
                            let raw = self.view.measure_trace()[i] - self.sa_cal();
                            let was_on = self.s.sa.cal_on;
                            let old = self.sa_cal();
                            self.s.sa.cal_db = at_input - raw;
                            self.s.sa.cal_on = true;
                            self.s.sa.cal_gain = gain.clone();
                            let d = self.s.sa.cal_db - if was_on { old } else { 0.0 };
                            let div = self.s.sa.db_div;
                            self.s.sa.ref_db = ((self.s.sa.ref_db + d) / div).round() * div;
                            self.s.sa.limit_db += d;
                            self.s.sa.zs_trig_db += d;
                            self.view.clear_traces();
                            self.toast(format!("Calibrated: offset {:+.1} dB at {gain}", self.s.sa.cal_db));
                        }
                    }
                });
            });
        });

        // ---- traces
        egui::CollapsingHeader::new(RichText::new("Traces").strong())
            .default_open(true)
            .show(ui, |ui| {
                for i in 0..3 {
                    ui.horizontal(|ui| {
                        let (r, p) =
                            ui.allocate_painter(egui::vec2(14.0, 14.0), egui::Sense::hover());
                        p.rect_filled(r.rect.shrink(2.0), 2.0, TRACE_COLORS[i]);
                        ui.label(format!("Trace {}", i + 1));
                        egui::ComboBox::from_id_salt(("sa-tr", i))
                            .width(110.0)
                            .selected_text(self.s.sa.traces[i].name())
                            .show_ui(ui, |ui| {
                                for m in TraceMode::ALL {
                                    ui.selectable_value(&mut self.s.sa.traces[i], m, m.name());
                                }
                                if i == 2 {
                                    ui.selectable_value(&mut self.s.sa.traces[i], TraceMode::Diff, TraceMode::Diff.name())
                                        .on_hover_text("Trace 1 minus trace 2, drawn around the middle graticule line (= 0 dB). E.g. trace 2 frozen as a reference, trace 1 live: shows what changed.");
                                }
                            });
                        if ui.small_button("Clear").clicked() {
                            let mut m = self.s.sa.traces;
                            let keep = m[i];
                            m[i] = TraceMode::Off;
                            self.view.set_trace_modes(m);
                            m[i] = keep;
                            self.view.set_trace_modes(m);
                        }
                    });
                }
                ui.label(
                    RichText::new(
                        "Markers and measurements read trace 1 (or the first trace that is on).",
                    )
                    .weak()
                    .small(),
                );
            });

        // ---- markers
        egui::CollapsingHeader::new(RichText::new("Markers").strong()).default_open(true).show(ui, |ui| {
            if self.s.sa.span == 0 {
                ui.label(RichText::new("No markers in zero span.").weak());
                return;
            }
            egui::Grid::new("sa-mk").num_columns(5).spacing([8.0, 3.0]).striped(true).show(ui, |ui| {
                for k in 0..4 {
                    ui.horizontal(|ui| {
                        ui.radio_value(&mut self.s.sa.active_marker, k, RichText::new(format!("{}", k + 1)).color(MARKER_COLORS[k]).strong()).on_hover_text("Active marker: clicks on the spectrum and the buttons below move it");
                    });
                    let was = self.s.sa.markers[k].on;
                    ui.checkbox(&mut self.s.sa.markers[k].on, "");
                    if self.s.sa.markers[k].on && !was {
                        let f = self.s.sa.markers[k].freq;
                        let (c, sp) = (self.s.sa.center as f64, self.s.sa.span as f64);
                        if f <= 0.0 || (f - c).abs() > sp / 2.0 {
                            self.marker_to_peak(k);
                        }
                        self.s.sa.active_marker = k;
                    }
                    let kinds: &[(MarkerKind, &str)] = if k == 0 { &[(MarkerKind::Normal, "Normal"), (MarkerKind::Noise, "Noise")] } else { &[(MarkerKind::Normal, "Normal"), (MarkerKind::Delta, "Δ to 1"), (MarkerKind::Noise, "Noise")] };
                    let cur = kinds.iter().find(|x| x.0 == self.s.sa.markers[k].kind).map(|x| x.1).unwrap_or("Normal");
                    egui::ComboBox::from_id_salt(("sa-mkind", k)).width(70.0).selected_text(cur).show_ui(ui, |ui| {
                        for (m, l) in kinds {
                            ui.selectable_value(&mut self.s.sa.markers[k].kind, *m, *l);
                        }
                    });
                    match (self.s.sa.markers[k].on, self.marker_readout(k)) {
                        (true, Some((f, v))) => {
                            ui.label(RichText::new(f).monospace());
                            ui.label(RichText::new(v).monospace().strong());
                        }
                        _ => {
                            ui.label("—");
                            ui.label("");
                        }
                    }
                    ui.end_row();
                }
            });
            let k = self.s.sa.active_marker;
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                if ui.button("Peak").on_hover_text("Active marker to the highest point").clicked() {
                    self.marker_to_peak(k);
                }
                let cur = self.marker_bin(k).filter(|_| self.s.sa.markers[k].on);
                if ui.add_enabled(cur.is_some(), egui::Button::new("Next peak")).on_hover_text("The next lower peak").clicked() {
                    let to = cur.and_then(|i| meas::next_lower(self.view.measure_trace(), i, EXCURSION));
                    self.marker_jump(k, to);
                }
                if ui.add_enabled(cur.is_some(), egui::Button::new("◀")).on_hover_text("Next peak to the left").clicked() {
                    let to = cur.and_then(|i| meas::next_side(self.view.measure_trace(), i, -1, EXCURSION));
                    self.marker_jump(k, to);
                }
                if ui.add_enabled(cur.is_some(), egui::Button::new("▶")).on_hover_text("Next peak to the right").clicked() {
                    let to = cur.and_then(|i| meas::next_side(self.view.measure_trace(), i, 1, EXCURSION));
                    self.marker_jump(k, to);
                }
                if ui.add_enabled(cur.is_some(), egui::Button::new("→ Centre")).on_hover_text("Centre frequency = marker").clicked() {
                    self.s.sa.center = self.s.sa.markers[k].freq.round().max(0.0) as u64;
                }
                if ui.add_enabled(cur.is_some(), egui::Button::new("→ Ref")).on_hover_text("Reference level = marker level").clicked() {
                    if let Some(i) = cur {
                        let v = self.view.measure_trace()[i];
                        self.s.sa.ref_db = (v / self.s.sa.db_div).ceil() * self.s.sa.db_div;
                    }
                }
                ui.checkbox(&mut self.s.sa.markers[k].track, "Track peak").on_hover_text("Keep this marker on the highest peak");
                ui.checkbox(&mut self.s.sa.markers[k].count, "Count").on_hover_text("Frequency counter: the signal's frequency interpolated between bins (to a few % of a bin)");
                if ui.button("All off").clicked() {
                    for m in self.s.sa.markers.iter_mut() {
                        m.on = false;
                        m.track = false;
                    }
                }
            });
        });

        // ---- measurements
        egui::CollapsingHeader::new(RichText::new("Measurements").strong()).default_open(true).show(ui, |ui| {
            let unit = self.sa_unit();
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.s.sa.chpow_on, "Channel power").on_hover_text("Total power in a band around the centre frequency (and adjacent channels for ACPR)");
                let mut bw = self.s.sa.chpow_bw as f64 / 1e3;
                if ui.add(egui::DragValue::new(&mut bw).speed(0.5).range(0.01..=50_000.0).suffix(" kHz").max_decimals(3)).on_hover_text("Channel bandwidth").changed() {
                    self.s.sa.chpow_bw = (bw * 1e3).round().max(10.0) as u32;
                }
                ui.label("ACP spacing");
                let mut sp = self.s.sa.acp_spacing as f64 / 1e3;
                if ui.add(egui::DragValue::new(&mut sp).speed(0.5).range(0.0..=50_000.0).suffix(" kHz").max_decimals(3)).on_hover_text("Adjacent channel spacing, 0 = off").changed() {
                    self.s.sa.acp_spacing = (sp * 1e3).round().max(0.0) as u32;
                }
            });
            if let Some((p, acp, _)) = self.sa_channel_power() {
                ui.horizontal(|ui| {
                    ui.label(RichText::new(format!("{p:.2} {unit}")).monospace().strong().size(15.0));
                    ui.label(RichText::new(format!("in {}", fmt_bw(self.s.sa.chpow_bw as f64))).weak());
                    if let Some((l, u)) = acp {
                        ui.label(RichText::new(format!("ACPR lower {l:+.1} dBc, upper {u:+.1} dBc")).monospace());
                    }
                });
            }
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.s.sa.limit_on, "Limit");
                ui.selectable_value(&mut self.s.sa.mask_on, false, "Line");
                ui.selectable_value(&mut self.s.sa.mask_on, true, "Mask").on_hover_text("A spectrum mask: points relative to the centre frequency");
                if !self.s.sa.mask_on {
                    ui.add(egui::DragValue::new(&mut self.s.sa.limit_db).speed(0.5).range(-200.0..=60.0).suffix(format!(" {unit}")));
                } else {
                    ui.checkbox(&mut self.s.sa.mask_dbc, "dBc").on_hover_text("Mask levels relative to the highest peak (e.g. a transmitter mask); off: absolute levels");
                }
            });
            if self.s.sa.mask_on {
                ui.add(egui::TextEdit::multiline(&mut self.s.sa.mask_text).desired_rows(2).desired_width(ui.available_width().min(420.0)))
                    .on_hover_text("Points \"offset kHz : level dB\", separated by commas, in increasing offset. The same offset twice makes a step. Example: -50:-60, -12.5:-60, -12.5:-25, 12.5:-25, 12.5:-60, 50:-60");
            }
            match self.sa_limit() {
                Some((_, Err(e))) => {
                    ui.label(RichText::new(format!("Mask: {e}")).color(BAD));
                }
                Some((_, Ok(Some((m, f))))) => {
                    let at = if self.s.sa.mask_on { format!(" at {:+.3} kHz", (f - self.s.sa.center as f64) / 1e3) } else { String::new() };
                    if m >= 0.0 {
                        ui.label(RichText::new(format!("PASS, margin {m:.1} dB{at}")).color(GOOD).strong());
                    } else {
                        ui.label(RichText::new(format!("FAIL by {:.1} dB{at}", -m)).color(BAD).strong());
                    }
                }
                Some((_, Ok(None))) => {
                    ui.label(RichText::new("The mask is outside the span").weak());
                }
                None => {}
            }
        });

        // ---- zero span
        egui::CollapsingHeader::new(RichText::new("Zero span").strong())
            .default_open(self.s.sa.span == 0)
            .show(ui, |ui| {
                let unit = self.sa_unit();
                ui.horizontal(|ui| {
                    ui.label("Trace time");
                    ui.add(
                        egui::DragValue::new(&mut self.s.sa.zs_ms)
                            .speed(0.5)
                            .range(0.1..=10_000.0)
                            .suffix(" ms"),
                    );
                    ui.checkbox(&mut self.s.sa.zs_trigger, "Video trigger");
                    ui.add_enabled(
                        self.s.sa.zs_trigger,
                        egui::DragValue::new(&mut self.s.sa.zs_trig_db)
                            .speed(0.5)
                            .range(-200.0..=60.0)
                            .suffix(format!(" {unit}")),
                    );
                });
                if self.s.sa.span != 0 {
                    if ui.button("Zero span at the centre").clicked() {
                        self.s.sa.span = 0;
                    }
                } else if let Some(t) = &self.sa_time {
                    let mx = t.db.iter().copied().fold(f32::MIN, f32::max);
                    let mean = 10.0
                        * (t.db.iter().map(|&d| 10f32.powf(d / 10.0)).sum::<f32>()
                            / t.db.len().max(1) as f32)
                            .max(1e-20)
                            .log10();
                    ui.label(
                        RichText::new(format!(
                            "max {mx:.1} {unit}   mean {mean:.1} {unit}   RBW {}",
                            fmt_bw(info.rbw)
                        ))
                        .monospace(),
                    );
                }
            });
    }
}
