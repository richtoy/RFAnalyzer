//! LAB mode panel (right side) and the Measure tab (left side).
//!
//! LAB: decoder controls, frequency-vs-time and amplitude-vs-time traces (triggered on each
//! burst), eye diagram, histogram of symbol levels, decoded frames, Morse text, and the link
//! to an ADF Lab transmitter (follow its settings, compare sent vs received).
//!
//! Measure: strongest signal, other peaks in dBc, noise floor, occupied bandwidth, phase noise,
//! and a peak-frequency history with hop/sweep analysis. Works in every mode.
//!
//! Plots are drawn with egui's painter like the other custom views (see info.rs).

use crate::app::RfaApp;
use crate::dsp::lab::{LabMod, LabStatus};
use crate::settings::Mode;
use eframe::egui::{self, Color32, RichText, Sense, Stroke, pos2, vec2};

const GOOD: Color32 = Color32::from_rgb(46, 157, 87);
const BAD: Color32 = Color32::from_rgb(192, 57, 43);
const TRACE: Color32 = Color32::from_rgb(242, 212, 52);
const AMP: Color32 = Color32::from_rgb(120, 200, 255);
const LEVEL: Color32 = Color32::from_rgba_premultiplied(60, 200, 120, 160);
const THRESH: Color32 = Color32::from_rgba_premultiplied(230, 120, 60, 160);
const GRID: Color32 = Color32::from_gray(45);

/// Frequency with enough digits for measurements (Hz resolution in MHz/GHz).
fn fhz(f: f64) -> String {
    let (a, sg) = (f.abs(), if f < 0.0 { "-" } else { "" });
    if a >= 1e9 {
        format!("{sg}{:.9} GHz", a / 1e9)
    } else if a >= 1e6 {
        format!("{sg}{:.6} MHz", a / 1e6)
    } else if a >= 1e3 {
        format!("{sg}{:.3} kHz", a / 1e3)
    } else {
        format!("{sg}{a:.0} Hz")
    }
}

/// Signed frequency offset, e.g. "+5.341 kHz".
fn fmt_off(v: f64) -> String {
    if v < 0.0 {
        fhz(v)
    } else {
        format!("+{}", fhz(v))
    }
}

fn fmt_val(v: f32, unit: &str) -> String {
    if unit == "Hz" {
        fhz(v as f64)
    } else {
        format!("{v:.1} dB")
    }
}

/// A trace plot: `data` evenly spaced, y range lo..hi, optional horizontal markers and a
/// trigger marker at sample index `trig`.
fn trace_plot(
    ui: &mut egui::Ui,
    height: f32,
    data: &[f32],
    lo: f32,
    hi: f32,
    col: Color32,
    marks: &[(f32, Color32)],
    trig: Option<usize>,
    top_left: &str,
    bottom_right: &str,
) {
    let w = ui.available_width().max(100.0);
    let (rect, _) = ui.allocate_exact_size(vec2(w, height), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 3.0, Color32::from_gray(22));
    for k in 1..10 {
        let x = rect.left() + rect.width() * k as f32 / 10.0;
        p.line_segment(
            [pos2(x, rect.top()), pos2(x, rect.bottom())],
            Stroke::new(1.0, GRID),
        );
    }
    let span = (hi - lo).max(1e-6);
    let y_of = |v: f32| rect.bottom() - ((v - lo) / span).clamp(0.0, 1.0) * rect.height();
    for &(v, c) in marks {
        let y = y_of(v);
        p.line_segment(
            [pos2(rect.left(), y), pos2(rect.right(), y)],
            Stroke::new(1.0, c),
        );
    }
    if data.len() >= 2 {
        let n = data.len();
        let pts: Vec<_> = data
            .iter()
            .enumerate()
            .map(|(i, &v)| {
                pos2(
                    rect.left() + i as f32 / (n - 1) as f32 * rect.width(),
                    y_of(v),
                )
            })
            .collect();
        p.add(egui::Shape::line(pts, Stroke::new(1.2, col)));
        if let Some(t) = trig {
            let x = rect.left() + t as f32 / (n - 1) as f32 * rect.width();
            p.add(egui::Shape::convex_polygon(
                vec![
                    pos2(x - 5.0, rect.top()),
                    pos2(x + 5.0, rect.top()),
                    pos2(x, rect.top() + 8.0),
                ],
                Color32::from_rgb(46, 196, 214),
                Stroke::NONE,
            ));
        }
    } else {
        p.text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            "waiting for a burst…",
            egui::FontId::proportional(12.0),
            Color32::GRAY,
        );
    }
    let f = egui::FontId::monospace(10.0);
    p.text(
        rect.left_top() + vec2(4.0, 2.0),
        egui::Align2::LEFT_TOP,
        top_left,
        f.clone(),
        Color32::from_gray(170),
    );
    p.text(
        rect.right_bottom() - vec2(4.0, 2.0),
        egui::Align2::RIGHT_BOTTOM,
        bottom_right,
        f,
        Color32::from_gray(140),
    );
}

fn eye_plot(ui: &mut egui::Ui, w: f32, h: f32, s: &LabStatus, lo: f32, hi: f32) {
    let (rect, _) = ui.allocate_exact_size(vec2(w, h), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 3.0, Color32::from_gray(22));
    let span = (hi - lo).max(1e-6);
    let y_of = |v: f32| rect.bottom() - ((v - lo) / span).clamp(0.0, 1.0) * rect.height();
    for &t in &s.thresholds {
        p.line_segment(
            [pos2(rect.left(), y_of(t)), pos2(rect.right(), y_of(t))],
            Stroke::new(1.0, THRESH),
        );
    }
    // symbol centres are at 1/2 and the end... the eye opens at the middle of the trace
    let xm = rect.center().x;
    p.line_segment(
        [pos2(xm, rect.top()), pos2(xm, rect.bottom())],
        Stroke::new(1.0, GRID),
    );
    let col = Color32::from_rgba_unmultiplied(242, 212, 52, 50);
    for tr in &s.eye {
        let n = tr.len();
        if n < 2 {
            continue;
        }
        let pts: Vec<_> = tr
            .iter()
            .enumerate()
            .map(|(i, &v)| {
                pos2(
                    rect.left() + i as f32 / (n - 1) as f32 * rect.width(),
                    y_of(v),
                )
            })
            .collect();
        p.add(egui::Shape::line(pts, Stroke::new(1.0, col)));
    }
    p.text(
        rect.left_top() + vec2(4.0, 2.0),
        egui::Align2::LEFT_TOP,
        "eye (2 symbols)",
        egui::FontId::proportional(10.0),
        Color32::from_gray(170),
    );
}

fn hist_plot(ui: &mut egui::Ui, w: f32, h: f32, s: &LabStatus) {
    let (rect, _) = ui.allocate_exact_size(vec2(w, h), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 3.0, Color32::from_gray(22));
    let mx = s.hist.iter().copied().max().unwrap_or(0).max(1) as f32;
    let n = s.hist.len().max(1);
    // horizontal bars: value on the y axis (same orientation as the eye), count on x
    for (i, &c) in s.hist.iter().enumerate() {
        let y0 = rect.bottom() - (i as f32 / n as f32) * rect.height();
        let y1 = rect.bottom() - ((i + 1) as f32 / n as f32) * rect.height();
        let x1 = rect.left() + (c as f32 / mx) * rect.width();
        if c > 0 {
            p.rect_filled(
                egui::Rect::from_min_max(pos2(rect.left(), y1), pos2(x1, y0)),
                0.0,
                Color32::from_rgb(90, 160, 220),
            );
        }
    }
    let span = (s.hist_hi - s.hist_lo).max(1e-6);
    for &l in &s.levels {
        let y = rect.bottom() - ((l - s.hist_lo) / span).clamp(0.0, 1.0) * rect.height();
        p.line_segment(
            [pos2(rect.left(), y), pos2(rect.right(), y)],
            Stroke::new(1.0, LEVEL),
        );
    }
    p.text(
        rect.left_top() + vec2(4.0, 2.0),
        egui::Align2::LEFT_TOP,
        "symbol levels",
        egui::FontId::proportional(10.0),
        Color32::from_gray(170),
    );
}

impl RfaApp {
    pub fn lab_panel(&mut self, ui: &mut egui::Ui) {
        ui.add_space(6.0);
        let s = self.lab.clone().unwrap_or_default();
        // ---- headline
        ui.horizontal_wrapped(|ui| {
            let (txt, col) = if s.in_burst {
                ("BURST", GOOD)
            } else {
                ("idle", Color32::GRAY)
            };
            ui.label(RichText::new(txt).color(col).strong().size(18.0));
            ui.label(RichText::new(format!("SNR {:.0} dB", s.signal_db - s.noise_db)).weak());
            ui.label(RichText::new(format!("{} bursts · {} symbols", s.bursts, s.symbols)).weak());
        });
        egui::Grid::new("labhead")
            .num_columns(4)
            .spacing([14.0, 2.0])
            .show(ui, |ui| {
                ui.label(RichText::new("Carrier offset").weak());
                ui.label(fmt_off(s.offset_hz as f64));
                ui.label(RichText::new("Measured rate").weak());
                ui.label(if s.baud_est > 0.0 {
                    format!("{:.0} Bd", s.baud_est)
                } else {
                    "—".into()
                });
                ui.end_row();
                ui.label(RichText::new("Tone spacing").weak());
                ui.label(if s.spacing_hz > 0.0 {
                    fhz(s.spacing_hz as f64)
                } else {
                    "—".into()
                });
                ui.label(RichText::new("Last burst").weak());
                ui.label(format!("{:.0} ms", s.last_burst_ms));
                ui.end_row();
                ui.label(RichText::new("Frames OK / bad").weak());
                let tot = s.frames_ok + s.frames_bad;
                ui.label(
                    RichText::new(format!("{} / {}", s.frames_ok, s.frames_bad))
                        .color(if s.frames_bad == 0 { GOOD } else { BAD }),
                );
                ui.label(RichText::new("Frame error rate").weak());
                ui.label(if tot > 0 {
                    format!("{:.1} %", 100.0 * s.frames_bad as f64 / tot as f64)
                } else {
                    "—".into()
                });
                ui.end_row();
            });
        ui.separator();

        // ---- controls
        let lab = &mut self.s.lab;
        ui.horizontal_wrapped(|ui| {
            for m in LabMod::ALL {
                ui.selectable_value(&mut lab.modulation, m, m.name());
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.add_enabled(
                !lab.baud_auto && lab.modulation != LabMod::Morse,
                egui::DragValue::new(&mut lab.baud)
                    .range(1.0..=20000.0)
                    .speed(5.0)
                    .suffix(" Bd"),
            );
            ui.checkbox(&mut lab.baud_auto, "auto").on_hover_text(
                "Estimate the symbol rate from the transitions (best for 2-level signals)",
            );
            ui.separator();
            egui::ComboBox::from_id_salt("labwin")
                .selected_text(format!("{} ms", (lab.window_s * 1000.0).round()))
                .show_ui(ui, |ui| {
                    for ms in [
                        2.0f32, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0,
                    ] {
                        ui.selectable_value(&mut lab.window_s, ms / 1000.0, format!("{ms} ms"));
                    }
                });
            ui.checkbox(&mut lab.trigger, "trigger")
                .on_hover_text("Freeze the traces at the start of each burst");
            if ui.button("Reset").clicked() {
                self.engine.send(crate::engine::Cmd::LabReset);
                self.lab_match = (0, 0);
            }
        });

        // ---- traces
        let unit_f = "Hz";
        // scale: around the learned tone levels when known (idle noise and PLL glitches are
        // clipped), otherwise the 2nd..98th percentile of the trace
        let (mut flo, mut fhi) = (f32::MAX, f32::MIN);
        if s.unit == "Hz" && s.levels.len() >= 2 {
            let l0 = s.levels[0];
            let l1 = s.levels[s.levels.len() - 1];
            let sp = (l1 - l0).abs().max(100.0);
            flo = l0.min(l1) - 0.75 * sp;
            fhi = l0.max(l1) + 0.75 * sp;
        } else if !s.trace_f.is_empty() {
            let mut v = s.trace_f.clone();
            v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            flo = v[v.len() / 50];
            fhi = v[v.len() - 1 - v.len() / 50];
        }
        let w = self.s.width(Mode::Lab) as f32;
        if flo > fhi {
            flo = -w;
            fhi = w;
        }
        let pad = ((fhi - flo) * 0.1).max(200.0);
        let (flo, fhi) = ((flo - pad).max(-w * 1.2), (fhi + pad).min(w * 1.2));
        let dur = s.trace_dt * s.trace_f.len() as f32;
        let mut marks: Vec<(f32, Color32)> = Vec::new();
        if s.unit == "Hz" {
            marks.extend(s.levels.iter().map(|&l| (l, LEVEL)));
            marks.extend(s.thresholds.iter().map(|&t| (t, THRESH)));
        }
        ui.add_space(4.0);
        ui.label(RichText::new("Frequency vs time").strong());
        trace_plot(
            ui,
            150.0,
            &s.trace_f,
            flo,
            fhi,
            TRACE,
            &marks,
            s.trace_trig,
            &format!("{} … {}", fmt_val(flo, unit_f), fmt_val(fhi, unit_f)),
            &format!("{:.1} ms", dur * 1000.0),
        );
        let (alo, ahi) = (s.noise_db - 5.0, s.signal_db.max(s.noise_db + 10.0) + 5.0);
        let amarks: Vec<(f32, Color32)> = if s.unit == "dB" {
            s.levels
                .iter()
                .map(|&l| (l, LEVEL))
                .chain(s.thresholds.iter().map(|&t| (t, THRESH)))
                .collect()
        } else {
            vec![]
        };
        ui.label(RichText::new("Amplitude vs time").strong());
        trace_plot(
            ui,
            90.0,
            &s.trace_a,
            alo,
            ahi,
            AMP,
            &amarks,
            s.trace_trig,
            &format!("{alo:.0} … {ahi:.0} dB"),
            "",
        );

        // ---- eye + histogram
        if s.modulation != LabMod::Morse {
            let (elo, ehi) = if s.unit == "Hz" {
                (flo, fhi)
            } else {
                (alo, ahi)
            };
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                let half = (ui.available_width() - 8.0) / 2.0;
                eye_plot(ui, half * 1.2, 130.0, &s, elo, ehi);
                hist_plot(ui, half * 0.8, 130.0, &s);
            });
            ui.label(
                RichText::new(format!(
                    "levels: {}",
                    s.levels
                        .iter()
                        .map(|&l| fmt_val(l, s.unit))
                        .collect::<Vec<_>>()
                        .join("  ")
                ))
                .weak()
                .small(),
            );
        }

        // ---- decoded output
        ui.separator();
        if s.modulation == LabMod::Morse {
            ui.label(RichText::new(format!("Morse  ·  {:.0} WPM", s.morse_wpm)).strong());
            ui.label(
                RichText::new(if s.morse.is_empty() {
                    "…".to_string()
                } else {
                    s.morse.clone()
                })
                .monospace()
                .size(16.0),
            );
        } else {
            ui.label(RichText::new("Decoded frames").strong());
            if s.frames.is_empty() {
                ui.label(
                    RichText::new(
                        "none yet: frames need preamble AA…, sync 2D D4, length, payload, CRC-16",
                    )
                    .weak(),
                );
            }
            for f in s.frames.iter().rev().take(12) {
                let hex: String = f.bytes.iter().map(|b| format!("{b:02X} ")).collect();
                let age = (s.frames.last().map(|l| l.t).unwrap_or(f.t) - f.t).max(0.0);
                ui.horizontal_wrapped(|ui| {
                    ui.label(
                        RichText::new(if f.crc_ok { "✔" } else { "✘" }).color(if f.crc_ok {
                            GOOD
                        } else {
                            BAD
                        }),
                    );
                    ui.label(RichText::new(&f.text).monospace())
                        .on_hover_text(format!("len + payload + CRC:\n{hex}"));
                    if age > 0.0 {
                        ui.label(RichText::new(format!("{age:.1} s earlier")).weak().small());
                    }
                });
            }
            ui.label(
                RichText::new(format!("bits: {}", s.bits))
                    .monospace()
                    .small()
                    .weak(),
            );
        }

        // ---- ADF Lab link
        ui.separator();
        self.lab_link_ui(ui, &s);
    }

    fn lab_link_ui(&mut self, ui: &mut egui::Ui, s: &LabStatus) {
        ui.horizontal(|ui| {
            ui.checkbox(
                &mut self.s.lab.link,
                RichText::new("Link to ADF Lab").strong(),
            );
            ui.add(egui::TextEdit::singleline(&mut self.s.lab.link_host).desired_width(140.0));
            ui.checkbox(&mut self.s.lab.follow, "follow").on_hover_text(
                "Copy the transmitter's modulation and rate, and keep the channel on its frequency",
            );
        });
        if !self.s.lab.link {
            ui.label(RichText::new("Reads http://adflab.local/api/rf once a second (ADF Lab firmware with /api/rf).").weak().small());
            return;
        }
        let ls = &self.link_status;
        if !ls.ok {
            ui.label(
                RichText::new(if ls.error.is_empty() {
                    "connecting…".to_string()
                } else {
                    ls.error.clone()
                })
                .color(BAD),
            );
            return;
        }
        let Some(tx) = ls.tx.clone() else { return };
        let mod_name = match tx.mode_id {
            2 => ["2-FSK", "4-FSK", "OOK", "4-ASK"]
                .get(tx.data_mod as usize)
                .copied()
                .unwrap_or("?"),
            _ => tx.mode.as_str(),
        };
        // plain wrapping lines (a grid row never wraps, and changing numbers in it would keep
        // resizing the panel, which makes the controls above it move and miss clicks)
        let line = |ui: &mut egui::Ui, k: &str, v: RichText| {
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(k).weak());
                ui.label(v);
            });
        };
        line(
            ui,
            "Transmitter",
            RichText::new(format!(
                "{mod_name} · {} · {:+.0} dBm · {} · RF {}",
                fhz(tx.f_out),
                tx.power_dbm,
                if tx.locked { "locked" } else { "NO LOCK" },
                if !tx.rf_on {
                    "off"
                } else if tx.rf_live {
                    "on air"
                } else {
                    "keyed off"
                }
            )),
        );
        line(
            ui,
            "PLL",
            RichText::new(format!(
                "PFD {} · INT {} + {}/{} · VCO {} · step {}",
                fhz(tx.f_pfd),
                tx.int_n,
                tx.frac,
                tx.modulus,
                fhz(tx.f_vco),
                fhz(tx.step)
            )),
        );
        if tx.mode_id == 2 {
            line(
                ui,
                "Sending",
                RichText::new(format!(
                    "\"{}\" at {:.0} Bd, spacing {}",
                    tx.data_text,
                    tx.baud,
                    fhz(tx.shift)
                )),
            );
            let (m, n) = self.lab_match;
            line(
                ui,
                "Matches",
                RichText::new(format!("{m} of {n} frames identical to what was sent")).color(
                    if m == n && n > 0 {
                        GOOD
                    } else if n > 0 {
                        BAD
                    } else {
                        Color32::GRAY
                    },
                ),
            );
        }
        if tx.mode_id == 1 {
            line(
                ui,
                "Sending",
                RichText::new(format!("\"{}\" at {:.0} WPM", tx.morse_text, tx.wpm)),
            );
        }
        if matches!(tx.mode_id, 0 | 1 | 2) && s.bursts > 0 {
            let measured = self.channel_freq() as f64 + s.offset_hz as f64;
            line(
                ui,
                "Frequency error",
                RichText::new(format!(
                    "{:+.0} Hz (received vs. the transmitter's PLL; includes the SDR's own error)",
                    measured - tx.f_out
                )),
            );
        }
    }

    /// LAB + link + follow: copy the transmitter's settings and keep the channel on it.
    pub fn lab_follow(&mut self) {
        if self.s.mode != Mode::Lab || !self.s.lab.link {
            return;
        }
        let Some(tx) = self.link_status.tx.clone().filter(|_| self.link_status.ok) else {
            return;
        };
        // count frames that match the transmitted payload (new frames since last look)
        if let Some(s) = &self.lab {
            let total = s.frames_ok + s.frames_bad;
            if total > self.lab_seen_frames {
                let new = (total - self.lab_seen_frames) as usize;
                for f in s.frames.iter().rev().take(new) {
                    self.lab_match.1 += 1;
                    if f.crc_ok && f.text == tx.data_text {
                        self.lab_match.0 += 1;
                    }
                }
            } else if total < self.lab_seen_frames {
                self.lab_match = (0, 0);
            }
            self.lab_seen_frames = total;
        }
        if !self.s.lab.follow {
            return;
        }
        let lab = &mut self.s.lab;
        match tx.mode_id {
            1 => lab.modulation = LabMod::Morse,
            2 => {
                lab.modulation = [LabMod::Fsk2, LabMod::Fsk4, LabMod::Ook, LabMod::Ask4]
                    .get(tx.data_mod as usize)
                    .copied()
                    .unwrap_or(LabMod::Fsk2);
                lab.baud = tx.baud as f32;
                lab.baud_auto = false;
                // channel wide enough for the tones plus the symbol rate
                let need = match tx.data_mod {
                    0 => tx.shift / 2.0 + 2.0 * tx.baud,
                    1 => 1.5 * tx.shift + 2.0 * tx.baud,
                    _ => 3.0 * tx.baud,
                } as u32;
                if self.s.width(Mode::Lab) < need {
                    self.s.set_width(Mode::Lab, need);
                }
            }
            _ => {}
        }
        if matches!(tx.mode_id, 0 | 1 | 2)
            && tx.f_out > 0.0
            && (self.channel_freq() as f64 - tx.f_out).abs() > 50.0
        {
            self.set_channel(tx.f_out.round() as u64);
        }
    }

    // ------------------------------------------------------------------ Measure tab

    pub fn measure_tab(&mut self, ui: &mut egui::Ui) {
        let m = self.meas.clone();
        ui.checkbox(
            &mut self.meas_ignore_dc,
            "Ignore the DC spike (centre ±2 kHz)",
        )
        .on_hover_text(
            "HackRF and RTL-SDR show a spike at the tuned centre that is not a real signal",
        );
        ui.checkbox(&mut self.meas_hold, "Max hold (1 s)").on_hover_text("Measure the strongest value of each bin over the last second: steadier readings for bursts, hopping and sweeps (raises the noise floor a little)");
        if !m.valid {
            ui.label(RichText::new("Start the source to measure.").weak());
            return;
        }
        ui.label(RichText::new("Strongest signal").strong());
        ui.label(RichText::new(fhz(m.strongest.freq)).size(22.0).monospace());
        egui::Grid::new("meas")
            .num_columns(2)
            .spacing([14.0, 2.0])
            .show(ui, |ui| {
                let row = |ui: &mut egui::Ui, k: &str, v: String| {
                    ui.label(RichText::new(k).weak());
                    ui.label(v);
                    ui.end_row();
                };
                row(ui, "Level", format!("{:.1} dBFS", m.strongest.db));
                row(ui, "Noise floor", format!("{:.1} dBFS per bin", m.noise_db));
                row(ui, "Signal / noise", format!("{:.1} dB", m.snr_db));
                // short, fixed-format values: a long or changing line would keep resizing the side
                // panel, and the moving widgets beside it then miss clicks
                row(ui, "Occupied BW (99 %)", fhz(m.obw_hz));
                row(
                    ui,
                    "   from … to",
                    format!("{:.4} … {:.4} MHz", m.obw_lo / 1e6, m.obw_hi / 1e6),
                );
                row(ui, "Resolution", format!("{} per bin", fhz(m.bin_hz)));
                if self.s.lab.link && self.link_status.ok {
                    if let Some(tx) = self.link_status.tx.as_ref().filter(|t| t.mode_id <= 2) {
                        row(
                            ui,
                            "vs ADF Lab",
                            format!(
                                "{:+.0} Hz from its PLL frequency",
                                m.strongest.freq - tx.cur_f
                            ),
                        );
                    }
                }
            });
        if !m.peaks.is_empty() {
            ui.add_space(6.0);
            ui.label(RichText::new("Other peaks").strong());
            egui::Grid::new("peaks")
                .num_columns(3)
                .striped(true)
                .spacing([14.0, 2.0])
                .show(ui, |ui| {
                    ui.label(RichText::new("frequency").weak());
                    ui.label(RichText::new("offset").weak());
                    ui.label(RichText::new("dBc").weak());
                    ui.end_row();
                    for p in &m.peaks {
                        ui.label(RichText::new(fhz(p.freq)).monospace());
                        ui.label(RichText::new(fmt_off(p.freq - m.strongest.freq)).monospace());
                        ui.label(
                            RichText::new(format!("{:.1}", p.db - m.strongest.db)).monospace(),
                        );
                        ui.end_row();
                    }
                });
        }
        if !m.phase_noise.is_empty() {
            ui.add_space(6.0);
            ui.label(RichText::new("Phase noise").strong()).on_hover_text("From the averaged spectrum, normalised to 1 Hz. The SDR's own oscillator sets a floor: treat as an upper bound.");
            egui::Grid::new("pn")
                .num_columns(2)
                .spacing([14.0, 2.0])
                .show(ui, |ui| {
                    for (off, v) in &m.phase_noise {
                        ui.label(RichText::new(format!("at {}", fhz(*off))).weak());
                        ui.label(format!("{v:.0} dBc/Hz"));
                        ui.end_row();
                    }
                });
        }

        // ---- peak frequency history (hops, sweeps)
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            ui.label(RichText::new("Peak frequency vs time").strong());
            if ui.small_button("Clear").clicked() {
                self.peak_track.clear();
            }
        });
        let pts: Vec<(f64, f64)> = self
            .peak_track
            .hist
            .iter()
            .filter_map(|&(t, f)| f.map(|f| (t, f)))
            .collect();
        let w = ui.available_width().max(100.0);
        let (rect, _) = ui.allocate_exact_size(vec2(w, 140.0), Sense::hover());
        let p = ui.painter_at(rect);
        p.rect_filled(rect, 3.0, Color32::from_gray(22));
        if pts.len() >= 2 {
            let (t0, t1) = (
                self.peak_track.hist.front().unwrap().0,
                self.peak_track
                    .hist
                    .back()
                    .unwrap()
                    .0
                    .max(self.peak_track.hist.front().unwrap().0 + 1e-3),
            );
            let (mut lo, mut hi) = (f64::MAX, f64::MIN);
            for &(_, f) in &pts {
                lo = lo.min(f);
                hi = hi.max(f);
            }
            let pad = ((hi - lo) * 0.1).max(m.bin_hz * 4.0);
            let (lo, hi) = (lo - pad, hi + pad);
            for &(t, f) in &pts {
                let x = rect.left() + ((t - t0) / (t1 - t0)) as f32 * rect.width();
                let y = rect.bottom() - ((f - lo) / (hi - lo)) as f32 * rect.height();
                p.circle_filled(pos2(x, y), 1.6, TRACE);
            }
            let fo = egui::FontId::monospace(10.0);
            p.text(
                rect.left_top() + vec2(4.0, 2.0),
                egui::Align2::LEFT_TOP,
                fhz(hi),
                fo.clone(),
                Color32::from_gray(170),
            );
            p.text(
                rect.left_bottom() + vec2(4.0, -2.0),
                egui::Align2::LEFT_BOTTOM,
                fhz(lo),
                fo.clone(),
                Color32::from_gray(170),
            );
            p.text(
                rect.right_bottom() - vec2(4.0, 2.0),
                egui::Align2::RIGHT_BOTTOM,
                format!("{:.0} s", t1 - t0),
                fo,
                Color32::from_gray(140),
            );
        } else {
            p.text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "no clear peak yet",
                egui::FontId::proportional(12.0),
                Color32::GRAY,
            );
        }
        let hs = self.peak_track.stats(m.bin_hz * 3.0);
        if hs.channels.len() >= 2 {
            egui::Grid::new("hops")
                .num_columns(2)
                .spacing([14.0, 2.0])
                .show(ui, |ui| {
                    ui.label(RichText::new("Channels seen").weak());
                    ui.label(format!(
                        "{}  ({} … {})",
                        hs.channels.len(),
                        fhz(hs.span.0),
                        fhz(hs.span.1)
                    ));
                    ui.end_row();
                    ui.label(RichText::new("Channel spacing").weak());
                    ui.label(fhz(hs.spacing_hz));
                    ui.end_row();
                    ui.label(RichText::new("Dwell / hop rate").weak());
                    ui.label(format!(
                        "{:.0} ms  ·  {:.1} hops/s",
                        hs.dwell_ms, hs.hops_per_s
                    ));
                    ui.end_row();
                });
            if self.s.lab.link && self.link_status.ok {
                if let Some(tx) = self
                    .link_status
                    .tx
                    .as_ref()
                    .filter(|t| t.mode_id == 3 && !t.hops.is_empty())
                {
                    let tol = m.bin_hz * 3.0;
                    let found = tx
                        .hops
                        .iter()
                        .filter(|&&h| hs.channels.iter().any(|c| (c.0 - h).abs() <= tol))
                        .count();
                    ui.label(
                        RichText::new(format!(
                            "ADF Lab hops over {} channels: {} of them seen here",
                            tx.hops.len(),
                            found
                        ))
                        .color(if found == tx.hops.len() {
                            GOOD
                        } else {
                            Color32::GRAY
                        }),
                    );
                }
            }
            ui.label(RichText::new(format!("Time resolution is one spectrum frame ({} fps): raise the frame rate on the Display tab for fast hops.", self.s.display.frame_rate)).weak().small());
        }
    }
}
