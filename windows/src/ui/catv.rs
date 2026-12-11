//! CATV panel (right side).
//!
//! Top to bottom: what the mode is doing, the sweep / probe / lock controls and the HackRF
//! gains, an overview of the last sweep with the carriers coloured by kind, the carrier table
//! (click a row to select it, Lock to decode it), and for the locked channel: constellation,
//! MER, FEC counters, and what the transport stream carries (services, NIT channel list, PIDs).
//!
//! Everything shown comes from `self.catv`, the engine's snapshot; the controls only send
//! [`Action`]s and edit the settings.

use crate::app::RfaApp;
use crate::catv::{Action, CarrierKind, CatvStatus, ChannelReport};
use crate::engine::Cmd;
use crate::settings::SourceKind;
use eframe::egui::{self, Color32, RichText, Sense, Stroke, pos2, vec2};

const GOOD: Color32 = Color32::from_rgb(46, 157, 87);
const WARN: Color32 = Color32::from_rgb(208, 138, 0);
const BAD: Color32 = Color32::from_rgb(192, 57, 43);
const GRID: Color32 = Color32::from_gray(50);
/// carrier colours: DVB-C, DOCSIS, QAM not yet identified, OFDM, narrow, other
const C_DVBC: Color32 = Color32::from_rgb(70, 200, 110);
const C_DOCSIS: Color32 = Color32::from_rgb(240, 150, 50);
const C_QAM: Color32 = Color32::from_rgb(90, 160, 255);
const C_OFDM: Color32 = Color32::from_rgb(190, 110, 230);
const C_NARROW: Color32 = Color32::from_gray(170);
const C_OTHER: Color32 = Color32::from_gray(110);

fn mono(s: impl Into<String>) -> RichText {
    RichText::new(s.into()).monospace()
}

/// Colour and label for a carrier, using its probe result when there is one.
fn carrier_style(kind: CarrierKind, probe: Option<&ChannelReport>) -> (Color32, String) {
    match kind {
        CarrierKind::Qam => match probe {
            Some(r) => {
                let v = r.verdict();
                let col = if v.starts_with("DVB-C") {
                    C_DVBC
                } else if v.starts_with("DOCSIS") {
                    C_DOCSIS
                } else {
                    C_QAM
                };
                (col, v)
            }
            None => (C_QAM, "QAM 8 MHz".into()),
        },
        CarrierKind::Ofdm => (C_OFDM, "OFDM (DOCSIS 3.1?)".into()),
        CarrierKind::Narrow => (C_NARROW, "narrow carrier".into()),
        CarrierKind::Other => (C_OTHER, "other / unresolved".into()),
    }
}

/// MER colour for a QAM order: green when it decodes comfortably, amber when marginal.
fn mer_color(order: u32, mer: f32) -> Color32 {
    let need = match order {
        16 => 17.0,
        64 => 23.0,
        256 => 29.0,
        _ => 30.0,
    };
    if mer >= need + 3.0 {
        GOOD
    } else if mer >= need {
        WARN
    } else {
        BAD
    }
}

impl RfaApp {
    pub fn catv_panel(&mut self, ui: &mut egui::Ui) {
        ui.add_space(6.0);
        let c = self.catv.clone().unwrap_or_default();

        // ---- what's happening
        ui.horizontal_wrapped(|ui| {
            let task = if c.task.is_empty() { "Idle" } else { c.task.as_str() };
            ui.label(RichText::new(task).size(17.0).strong());
            if c.busy {
                ui.add(egui::ProgressBar::new(c.progress).desired_width(140.0).show_percentage());
            }
        });
        if self.s.source.kind != SourceKind::HackRf {
            ui.label(RichText::new("CATV needs the HackRF: choose it on the Source tab.").color(BAD));
        } else if !self.running {
            ui.label(RichText::new("Press Start (▶) first, then Sweep.").color(WARN));
        }
        if let Some(w) = &c.warning {
            ui.label(RichText::new(w).color(BAD));
        }
        ui.separator();

        // ---- controls
        let mut action: Option<Action> = None;
        {
            let cs = &mut self.s.catv;
            ui.horizontal_wrapped(|ui| {
                ui.label("Sweep");
                ui.add(egui::DragValue::new(&mut cs.start_mhz).range(1.0..=6000.0).speed(1.0).suffix(" MHz"));
                ui.label("–");
                ui.add(egui::DragValue::new(&mut cs.stop_mhz).range(10.0..=6000.0).speed(1.0).suffix(" MHz"));
                ui.checkbox(&mut cs.continuous, "repeat").on_hover_text("Keep sweeping; the picture is averaged over the sweeps");
                if ui.button("Sweep").on_hover_text("Measure the spectrum and label the carriers by shape (about 1–2 s for 100–1000 MHz)").clicked() {
                    action = Some(Action::Sweep {
                        start: (cs.start_mhz * 1e6) as u64,
                        stop: (cs.stop_mhz.max(cs.start_mhz + 10.0) * 1e6) as u64,
                        continuous: cs.continuous,
                    });
                }
            });
            ui.horizontal_wrapped(|ui| {
                let qams: Vec<u64> = c
                    .carriers
                    .iter()
                    .filter(|k| k.kind == CarrierKind::Qam)
                    .map(|k| k.tune_freq())
                    .collect();
                if ui
                    .add_enabled(!qams.is_empty(), egui::Button::new(format!("Probe {} QAM channels", qams.len())))
                    .on_hover_text("Capture 26 ms of each QAM channel: symbol rate, QAM order, MER, and whether its transport stream decodes (DVB-C or DOCSIS). About 0.3 s per channel.")
                    .clicked()
                {
                    action = Some(Action::Probe(qams));
                }
                // the channel to lock: set by clicking the overview or a table row, or typed
                // here (any centre frequency works, whatever the sweep labelled it)
                let mut mhz = cs.lock_freq as f64 / 1e6;
                if ui
                    .add(egui::DragValue::new(&mut mhz).range(0.0..=6000.0).speed(0.25).max_decimals(3).suffix(" MHz"))
                    .on_hover_text("Channel centre to lock (Ziggo DVB-C: 258, 266 … 474 MHz in 8 MHz steps)")
                    .changed()
                {
                    cs.lock_freq = (mhz.max(0.0) * 1e6).round() as u64;
                }
                let can_lock = cs.lock_freq > 0;
                if ui
                    .add_enabled(can_lock, egui::Button::new(format!("Lock {:.3} MHz", cs.lock_freq as f64 / 1e6)))
                    .on_hover_text("Decode the selected channel continuously: 0.4 s captures, constellation, MER, Reed-Solomon counters, services")
                    .clicked()
                {
                    action = Some(Action::Lock(cs.lock_freq));
                }
                if ui.button("Stop").clicked() {
                    action = Some(Action::Stop);
                }
                if ui.button("Clear").on_hover_text("Forget the sweep and all results").clicked() {
                    action = Some(Action::Clear);
                }
                ui.checkbox(&mut cs.only_qam, "QAM only");
            });
        }
        // gains (they live in the source settings while CATV is on; kept apart from the other modes)
        ui.horizontal_wrapped(|ui| {
            let src = &mut self.s.source;
            ui.label("HackRF");
            ui.checkbox(&mut src.hackrf_amp, "amp")
                .on_hover_text("RF amplifier (+14 dB). Off by default here: a cable carries strong signals. On the Ziggo feed (no attenuator) amp on, LNA 40, VGA 10 gave the best MER (~28.7 dB on 256-QAM) with almost no clipping; amp off is fine for sweeping.");
            ui.label("LNA");
            ui.add(egui::Slider::new(&mut src.hackrf_lna, 0..=40).step_by(8.0).suffix(" dB"));
            ui.label("VGA");
            ui.add(egui::Slider::new(&mut src.hackrf_vga, 0..=62).step_by(2.0).suffix(" dB"));
        });
        {
            // input level from the normal spectrum path (idle / locked); peak shown as dBFS mean
            let lvl = self.input_db;
            let (col, hint) = if lvl > -4.0 {
                (BAD, "too high: clipping, lower the VGA")
            } else if lvl > -7.0 {
                (WARN, "high")
            } else if lvl < -35.0 {
                (WARN, "low: raise LNA (then VGA)")
            } else {
                (GOOD, "ok")
            };
            ui.label(RichText::new(format!("Input {lvl:.1} dBFS (mean power) – {hint}")).color(col))
                .on_hover_text("Best MER around −8 to −15 dBFS. Raise the LNA first (it adds the least noise), then the VGA. Measured while idle or locked, not during a sweep.");
        }
        if let Some(a) = action {
            if let Action::Lock(f) = &a {
                self.s.catv.lock_freq = *f;
            }
            self.engine.send(Cmd::Catv(a));
        }
        ui.separator();

        // ---- radio being played
        if let Some(rs) = &c.radio {
            if radio_view(ui, rs) {
                self.engine.send(Cmd::Catv(Action::Stop));
            }
            ui.separator();
        }

        // ---- sweep overview
        if !c.sweep_db.is_empty() {
            if let Some(f) = sweep_overview(ui, &c, self.s.catv.lock_freq) {
                self.s.catv.lock_freq = self.catv_snap(f);
            }
            legend(ui);
            ui.separator();
        }

        // ---- carrier table
        self.carrier_table(ui, &c);

        // ---- locked channel
        if let Some(r) = &c.lock {
            ui.separator();
            lock_view(ui, r);
            ui.separator();
            match ts_view(ui, r, c.radio.as_ref()) {
                Some(TsClick::Lock(f)) => {
                    self.s.catv.lock_freq = f;
                    self.engine.send(Cmd::Catv(Action::Lock(f)));
                }
                Some(TsClick::Listen(sid, name)) => {
                    self.engine.send(Cmd::Catv(Action::Listen { freq: r.freq, sid, name }));
                }
                None => {}
            }
        } else if c.lock_freq.is_some() {
            ui.separator();
            ui.label(RichText::new("Capturing and decoding the first 0.4 s…").weak());
        }
    }

    fn carrier_table(&mut self, ui: &mut egui::Ui, c: &CatvStatus) {
        let rows: Vec<_> = c
            .carriers
            .iter()
            .filter(|k| !self.s.catv.only_qam || k.kind == CarrierKind::Qam)
            .collect();
        let nq = c.carriers.iter().filter(|k| k.kind == CarrierKind::Qam).count();
        let ndvb = c.probes.values().filter(|p| p.verdict().starts_with("DVB-C")).count();
        let ndoc = c.probes.values().filter(|p| p.verdict().starts_with("DOCSIS")).count();
        ui.label(RichText::new(format!(
            "Carriers ({}): {nq} QAM channels{}",
            c.carriers.len(),
            if c.probes.is_empty() { String::new() } else { format!(", probed: {ndvb} DVB-C, {ndoc} DOCSIS") }
        )).strong());
        if rows.is_empty() {
            ui.label(RichText::new("Press Sweep to find the carriers.").weak());
            return;
        }
        let mut lock: Option<u64> = None;
        egui::ScrollArea::vertical()
            .id_salt("catv-carriers")
            .max_height(260.0)
            .auto_shrink([false, true])
            .show(ui, |ui| {
                egui::Grid::new("catv-grid").striped(true).spacing(vec2(10.0, 3.0)).show(ui, |ui| {
                    for h in ["MHz", "width", "level", "what", "MER", "MS/s", ""] {
                        ui.label(RichText::new(h).weak().small());
                    }
                    ui.end_row();
                    for k in rows {
                        let f = k.tune_freq();
                        let probe = c.probes.get(&f);
                        let (col, label) = carrier_style(k.kind, probe);
                        let sel = self.s.catv.lock_freq == f;
                        let txt = if k.kind == CarrierKind::Qam {
                            format!("{:.3}", f as f64 / 1e6)
                        } else {
                            format!("{:.1}–{:.1}", k.lo / 1e6, k.hi / 1e6)
                        };
                        if ui.selectable_label(sel, mono(txt)).clicked() {
                            self.s.catv.lock_freq = f;
                        }
                        ui.label(mono(format!("{:.1}", k.width() / 1e6)));
                        ui.label(mono(format!("{:.0}", k.level_db)));
                        ui.label(RichText::new(label).color(col));
                        match probe {
                            Some(p) if p.order > 0 => {
                                ui.label(mono(format!("{:.1}", p.mer_db)).color(mer_color(p.order, p.mer_db)));
                            }
                            _ => {
                                ui.label("");
                            }
                        }
                        match probe {
                            Some(p) if p.symbol_rate > 0.0 => {
                                ui.label(mono(format!("{:.3}", p.symbol_rate / 1e6)));
                            }
                            _ => {
                                ui.label("");
                            }
                        }
                        if k.kind == CarrierKind::Qam {
                            if ui.small_button("Lock").clicked() {
                                lock = Some(f);
                            }
                        } else {
                            ui.label("");
                        }
                        ui.end_row();
                    }
                });
            });
        if let Some(f) = lock {
            self.s.catv.lock_freq = f;
            self.engine.send(Cmd::Catv(Action::Lock(f)));
        }
    }
}

/// The last sweep as a small spectrum with the carriers as coloured bars underneath. Returns a
/// clicked frequency.
fn sweep_overview(ui: &mut egui::Ui, c: &CatvStatus, selected: u64) -> Option<u64> {
    let w = ui.available_width().max(200.0);
    let h = 110.0;
    let (rect, resp) = ui.allocate_exact_size(vec2(w, h + 14.0), Sense::click());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 2.0, Color32::from_gray(18));
    let plot = egui::Rect::from_min_size(rect.min, vec2(w, h));
    let n = c.sweep_db.len();
    let f0 = c.sweep_start;
    let f1 = f0 + n as f64 * c.sweep_bin;
    let fx = |f: f64| plot.left() + ((f - f0) / (f1 - f0)) as f32 * plot.width();
    // level range from the data
    let mut v: Vec<f32> = c.sweep_db.iter().copied().filter(|x| x.is_finite()).collect();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let lo = v.first().copied().unwrap_or(-100.0) - 2.0;
    let hi = v.last().copied().unwrap_or(-40.0) + 3.0;
    let fy = |d: f32| plot.bottom() - ((d - lo) / (hi - lo)).clamp(0.0, 1.0) * plot.height();
    // grid every 100 MHz
    let mut g = ((f0 / 100e6).ceil() * 100e6) as u64;
    while (g as f64) < f1 {
        let x = fx(g as f64);
        p.line_segment([pos2(x, plot.top()), pos2(x, plot.bottom())], Stroke::new(1.0, GRID));
        p.text(pos2(x + 2.0, plot.top() + 1.0), egui::Align2::LEFT_TOP, format!("{}", g / 1_000_000), egui::FontId::proportional(10.0), Color32::from_gray(130));
        g += 100_000_000;
    }
    // carriers: tinted background + bar under the plot
    for k in &c.carriers {
        let (col, _) = carrier_style(k.kind, c.probes.get(&k.tune_freq()));
        let r = egui::Rect::from_x_y_ranges(fx(k.lo)..=fx(k.hi).max(fx(k.lo) + 1.0), plot.top()..=plot.bottom());
        p.rect_filled(r, 0.0, col.gamma_multiply(0.12));
        let bar = egui::Rect::from_x_y_ranges(r.x_range(), (plot.bottom() + 3.0)..=(plot.bottom() + 11.0));
        p.rect_filled(bar, 1.0, col);
    }
    // the spectrum, max per pixel column
    let cols = plot.width() as usize;
    let mut pts = Vec::with_capacity(cols);
    for x in 0..cols {
        let a = x * n / cols;
        let b = ((x + 1) * n / cols).max(a + 1).min(n);
        let m = c.sweep_db[a..b].iter().copied().fold(f32::MIN, f32::max);
        pts.push(pos2(plot.left() + x as f32, fy(m)));
    }
    p.add(egui::Shape::line(pts, Stroke::new(1.0, Color32::from_rgb(220, 220, 120))));
    if selected > 0 {
        let x = fx(selected as f64);
        p.line_segment([pos2(x, plot.top()), pos2(x, rect.bottom())], Stroke::new(1.5, Color32::WHITE));
    }
    let mut clicked = None;
    if let Some(pos) = resp.hover_pos() {
        let f = f0 + ((pos.x - plot.left()) / plot.width()) as f64 * (f1 - f0);
        resp.clone().on_hover_text(format!("{:.2} MHz", f / 1e6));
        if resp.clicked() {
            clicked = Some(f.max(0.0) as u64);
        }
    }
    clicked
}

fn legend(ui: &mut egui::Ui) {
    ui.horizontal_wrapped(|ui| {
        for (col, name) in [
            (C_DVBC, "DVB-C"),
            (C_DOCSIS, "DOCSIS SC-QAM"),
            (C_QAM, "QAM (not probed)"),
            (C_OFDM, "OFDM"),
            (C_NARROW, "narrow"),
            (C_OTHER, "other"),
        ] {
            ui.label(RichText::new("■").color(col));
            ui.label(RichText::new(name).small());
        }
    });
}

/// Constellation and the receiver / FEC figures of the locked channel.
fn lock_view(ui: &mut egui::Ui, r: &ChannelReport) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(format!("{:.3} MHz", r.freq as f64 / 1e6)).size(18.0).strong());
        ui.label(RichText::new(r.verdict()).size(16.0).color(if r.ts_sync { GOOD } else if r.order > 0 { WARN } else { BAD }));
    });
    ui.horizontal_top(|ui| {
        constellation(ui, r);
        ui.vertical(|ui| {
            egui::Grid::new("catv-lock").spacing(vec2(10.0, 3.0)).show(ui, |ui| {
                let row = |ui: &mut egui::Ui, k: &str, v: RichText| {
                    ui.label(RichText::new(k).weak());
                    ui.label(v);
                    ui.end_row();
                };
                if r.order > 0 {
                    row(ui, "MER", mono(format!("{:.1} dB", r.mer_db)).color(mer_color(r.order, r.mer_db)).strong());
                } else {
                    row(ui, "MER", mono(format!("{:.1} dB (no lock)", r.mer_db)).color(BAD));
                }
                row(ui, "QAM", mono(if r.order > 0 { format!("{}", r.order) } else { "?".into() }));
                row(ui, "symbol rate", mono(format!("{:.4} MS/s", r.symbol_rate / 1e6)));
                row(ui, "carrier offset", mono(format!("{:+.1} kHz", r.freq_offset / 1e3)));
                row(ui, "level", mono(format!("{:.1} dBFS", r.level_db)));
                row(ui, "symbol clock", mono(format!("{:+.1} ppm vs HackRF", r.clock_ppm)));
                let f = &r.fec;
                if f.packets > 0 {
                    let pct = |n: usize| 100.0 * n as f64 / f.packets as f64;
                    row(ui, "TS sync", RichText::new(if r.ts_sync { "yes" } else { "partial" }).color(if r.ts_sync { GOOD } else { WARN }));
                    row(ui, "packets", mono(format!("{}", f.packets)));
                    row(ui, "RS clean", mono(format!("{:.1} %", pct(f.clean))));
                    row(ui, "RS corrected", mono(format!("{:.1} % ({} bytes)", pct(f.corrected), f.bytes_fixed)));
                    // packets with more than 8 byte errors, saved by marking the least reliable
                    // bytes (judged from the constellation) as erasures
                    row(ui, "  of which via erasures", mono(format!("{:.1} %", pct(f.by_erasures))));
                    row(ui, "RS failed", mono(format!("{:.1} %", pct(f.failed))).color(if f.failed == 0 { GOOD } else if pct(f.failed) < 1.0 { WARN } else { BAD }));
                } else {
                    row(ui, "TS sync", RichText::new("no").color(BAD));
                }
                row(ui, "captures", mono(format!("{} ({:.0} ms each to process)", r.rounds, r.took_ms)));
            });
        });
    });
    egui::CollapsingHeader::new("Receiver details").id_salt("catv-notes").show(ui, |ui| {
        for n in &r.notes {
            ui.label(RichText::new(n).small());
        }
        if !r.mapping.is_empty() {
            ui.label(RichText::new(format!("symbol mapping: {}", r.mapping)).small());
        }
        let mers: Vec<String> = r.mer_by_order.iter().map(|(o, m)| format!("{o}-QAM {m:.1} dB")).collect();
        ui.label(RichText::new(format!("grids tried: {}", mers.join(", "))).small());
    });
}

/// Constellation plot: density of the last few thousand equalised symbols, with the decision
/// grid of the detected order.
fn constellation(ui: &mut egui::Ui, r: &ChannelReport) {
    let size = 260.0;
    let (rect, _) = ui.allocate_exact_size(vec2(size, size), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 2.0, Color32::from_gray(12));
    let span = 1.45f32; // unit-power points of 256-QAM reach ±1.15
    let to = |x: f32, y: f32| {
        pos2(
            rect.center().x + x / span * size * 0.5,
            rect.center().y - y / span * size * 0.5,
        )
    };
    // decision boundaries
    if r.order >= 16 {
        let levels = ((r.order as f32).sqrt() as i32) / 2;
        let scale = (2.0 * (r.order as f32 - 1.0) / 3.0).sqrt();
        for k in -(levels - 1)..levels {
            let v = (2 * k) as f32 / scale;
            p.line_segment([to(v, -span), to(v, span)], Stroke::new(0.5, GRID));
            p.line_segment([to(-span, v), to(span, v)], Stroke::new(0.5, GRID));
        }
    }
    p.line_segment([to(0.0, -span), to(0.0, span)], Stroke::new(1.0, Color32::from_gray(70)));
    p.line_segment([to(-span, 0.0), to(span, 0.0)], Stroke::new(1.0, Color32::from_gray(70)));
    let col = Color32::from_rgba_unmultiplied(120, 220, 255, 90);
    for pt in &r.points {
        let q = to(pt.re, pt.im);
        if rect.contains(q) {
            p.rect_filled(egui::Rect::from_center_size(q, vec2(1.6, 1.6)), 0.0, col);
        }
    }
}

/// Transport stream contents. Returns a NIT multiplex to lock onto, if one was clicked.
/// What was clicked in the transport stream view.
enum TsClick {
    /// lock this channel (from the NIT list)
    Lock(u64),
    /// play this radio service of the locked channel
    Listen(u16, String),
}

/// The radio player: what plays, how well, and a Stop button. Returns true when Stop was
/// pressed.
fn radio_view(ui: &mut egui::Ui, r: &crate::catv::radio::RadioStatus) -> bool {
    let mut stop = false;
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(format!("🔊 {}", r.name)).size(16.0).strong());
        ui.label(mono(format!("service {} · {:.3} MHz", r.sid, r.freq as f64 / 1e6)));
        if ui.button("Stop radio").clicked() {
            stop = true;
        }
    });
    ui.label(&r.state);
    if r.load > 0.0 {
        let col = if r.loss < 0.05 { GOOD } else if r.loss < 0.25 { WARN } else { BAD };
        ui.label(RichText::new(format!(
            "{:.0} % of audio frames lost in the last chunk · {:.1} s buffered · decoding takes {:.0} % of real time",
            r.loss * 100.0,
            r.buffered_s,
            r.load * 100.0
        )).color(col));
    }
    if !r.detail.is_empty() {
        ui.label(RichText::new(&r.detail).small().weak());
    }
    ui.label(RichText::new(format!(
        "Records {:.1} s at a time and decodes it on all cores while the next records, so the sound starts ~12 s after pressing Listen and runs that far behind.",
        crate::catv::radio::CHUNK_SECS
    )).small().weak());
    stop
}

fn ts_view(ui: &mut egui::Ui, r: &ChannelReport, radio: Option<&crate::catv::radio::RadioStatus>) -> Option<TsClick> {
    let t = &r.ts;
    let mut go = None;
    if t.packets == 0 {
        ui.label(RichText::new("No transport stream yet.").weak());
        return None;
    }
    ui.label(RichText::new("Transport stream").strong());
    ui.label(RichText::new(format!(
        "{} packets · {} errored · {} continuity errors · sections {} ok / {} bad{}",
        t.packets,
        t.errored,
        t.cc_errors,
        t.sections_ok,
        t.sections_bad,
        if t.utc.is_empty() { String::new() } else { format!(" · UTC {}", t.utc) }
    )).small());
    ui.label(format!(
        "transport_stream_id {} · network {} {}",
        t.ts_id.map(|v| v.to_string()).unwrap_or("?".into()),
        t.network_id.map(|v| v.to_string()).unwrap_or("?".into()),
        if t.network_name.is_empty() { String::new() } else { format!("\"{}\"", t.network_name) }
    ));
    if t.is_docsis() {
        ui.label(RichText::new("Most packets are on PID 0x1FFE: this is a DOCSIS downstream (internet data), not TV.").color(C_DOCSIS));
    }

    // services
    let named = t.services.values().filter(|s| !s.name.is_empty()).count();
    egui::CollapsingHeader::new(format!("Services ({}, {named} named)", t.services.len()))
        .id_salt("catv-svc")
        .default_open(true)
        .show(ui, |ui| {
            if t.services.is_empty() {
                ui.label(RichText::new("Waiting for the PAT / SDT (sent every 0.1–2 s).").weak());
            }
            egui::Grid::new("catv-svc-grid").striped(true).spacing(vec2(10.0, 2.0)).show(ui, |ui| {
                for h in ["id", "name", "provider", "type", "", "audio", ""] {
                    ui.label(RichText::new(h).weak().small());
                }
                ui.end_row();
                for s in t.services.values() {
                    ui.label(mono(format!("{}", s.id)));
                    ui.label(if s.name.is_empty() { RichText::new("(no SDT entry yet)").weak() } else { RichText::new(&s.name).strong() });
                    ui.label(&s.provider);
                    ui.label(s.kind_name());
                    ui.label(if s.scrambled { RichText::new("scrambled").color(WARN) } else { RichText::new("free").color(GOOD) });
                    // the audio stream from the PMT, and Listen for the ones the player can decode
                    let audio = s.streams.iter().find(|e| e.playable());
                    ui.label(RichText::new(audio.map(|e| e.kind_name()).unwrap_or("")).small());
                    let playing = radio.is_some_and(|p| p.sid == s.id && p.freq == r.freq);
                    if playing {
                        ui.label(RichText::new("playing").color(GOOD));
                    } else if audio.is_some() && !s.scrambled {
                        if ui
                            .small_button("▶ Listen")
                            .on_hover_text("Play this radio service (stops the lock; the sound starts after ~12 s)")
                            .clicked()
                        {
                            let name = if s.name.is_empty() { format!("service {}", s.id) } else { s.name.clone() };
                            go = Some(TsClick::Listen(s.id, name));
                        }
                    } else {
                        ui.label("");
                    }
                    ui.end_row();
                }
            });
        });

    // services of the other multiplexes (SDT other): often the first names to arrive,
    // because those sections are short and survive a marginal MER better
    if !t.other_services.is_empty() {
        egui::CollapsingHeader::new(format!("Other multiplexes' services from SDT-other ({})", t.other_services.len()))
            .id_salt("catv-svc-other")
            .show(ui, |ui| {
                egui::Grid::new("catv-svc-other-grid").striped(true).spacing(vec2(10.0, 2.0)).show(ui, |ui| {
                    for h in ["ts_id", "id", "name", "provider", "type", ""] {
                        ui.label(RichText::new(h).weak().small());
                    }
                    ui.end_row();
                    for ((ts, _), s) in &t.other_services {
                        ui.label(mono(format!("{ts}")));
                        ui.label(mono(format!("{}", s.id)));
                        ui.label(RichText::new(&s.name).strong());
                        ui.label(&s.provider);
                        ui.label(s.kind_name());
                        ui.label(if s.scrambled { RichText::new("scrambled").color(WARN) } else { RichText::new("free").color(GOOD) });
                        ui.end_row();
                    }
                });
            });
    }

    // NIT channel list
    if !t.muxes.is_empty() {
        egui::CollapsingHeader::new(format!("Network channel list from the NIT ({} multiplexes)", t.muxes.len()))
            .id_salt("catv-nit")
            .show(ui, |ui| {
                egui::Grid::new("catv-nit-grid").striped(true).spacing(vec2(10.0, 2.0)).show(ui, |ui| {
                    for h in ["ts_id", "MHz", "QAM", "MS/s", ""] {
                        ui.label(RichText::new(h).weak().small());
                    }
                    ui.end_row();
                    for m in &t.muxes {
                        ui.label(mono(format!("{}", m.ts_id)));
                        ui.label(mono(format!("{:.3}", m.frequency as f64 / 1e6)));
                        ui.label(mono(format!("{}", m.qam)));
                        ui.label(mono(format!("{:.3}", m.symbol_rate as f64 / 1e6)));
                        if ui.small_button("Lock").clicked() {
                            go = Some(TsClick::Lock(m.frequency));
                        }
                        ui.end_row();
                    }
                });
            });
    }

    // PIDs
    egui::CollapsingHeader::new(format!("PIDs ({})", t.pids.len())).id_salt("catv-pids").show(ui, |ui| {
        let total: u64 = t.pids.values().sum::<u64>().max(1);
        let mut v: Vec<_> = t.pids.iter().collect();
        v.sort_by(|a, b| b.1.cmp(a.1));
        egui::Grid::new("catv-pid-grid").striped(true).spacing(vec2(10.0, 2.0)).show(ui, |ui| {
            for (pid, n) in v.into_iter().take(40) {
                let name = match *pid {
                    0x0000 => "PAT",
                    0x0001 => "CAT",
                    0x0010 => "NIT",
                    0x0011 => "SDT/BAT",
                    0x0012 => "EIT",
                    0x0014 => "TDT/TOT",
                    0x1FFE => "DOCSIS",
                    0x1FFF => "null",
                    _ => "",
                };
                ui.label(mono(format!("0x{pid:04X}")));
                ui.label(mono(format!("{:5.1} %", 100.0 * *n as f64 / total as f64)));
                ui.label(name);
                ui.end_row();
            }
        });
    });
    go
}
