//! The application: window layout, settings, and the link between the UI and the engine.
//!
//! egui is an *immediate-mode* UI: there are no widget objects. Every frame (`eframe::App::ui`)
//! the whole window is rebuilt from `RfaApp`'s fields, and a widget's return value says whether
//! it was clicked/changed this frame. So the app's state lives entirely in [`RfaApp`]:
//! * `s`: the persisted [`Settings`] (widgets edit it directly; saved by `autosave_settings`).
//! * Engine status snapshot (`running`, `fm`, `rds`, `dab`, ...): copied from the engine's
//!   shared `Status` once per frame by `poll_status`, so drawing never holds the lock.
//! * `last_*`: what was last sent to the engine. `sync_engine` compares the settings against
//!   these and sends a `Cmd` only when something changed, so widgets don't need callbacks.
//! * Scan state machines (DAB `scan`, FM `fm_scan`), advanced a little every frame.
//!
//! Per-frame order (see `ui` at the bottom): poll status → keyboard → audio health → source
//! reconnect → autosave → scan steps → draw panels → `sync_engine`.

use crate::audio::{AudioOut, AudioShared};
use crate::dab::model::{self, DabScanState, DabState, SavedEnsemble};
use crate::engine::{Cmd, DemodParams, Engine, FmStats, RdsStats, RecordingInfo};
use crate::rds::RdsStation;
use crate::settings::{Mode, Settings, SourceConfig, SourceKind};
use crate::ui::freq::{frequency_display, parse_frequency};
use crate::ui::spectrum::{Action, SpectrumView, ViewParams};
use eframe::egui::{self, Color32, RichText};
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SideTab {
    Source,
    Demod,
    Display,
    Recording,
    Bookmarks,
    Measure,
}

/// DAB scan steps per channel: wait for the tune to take effect, wait for OFDM sync (4 s),
/// wait for ensemble name and services (10 s), then collect for 2.5 s and move on.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ScanPhase {
    Tuning,
    WaitSync,
    WaitInfo,
    Collect,
}

#[allow(dead_code)]
/// A DAB Band III scan in progress.
pub struct Scan {
    pub channels: Vec<model::DabChannel>,
    /// Channel being scanned (index into `channels`).
    pub index: usize,
    pub phase: ScanPhase,
    /// Start of the current phase (seconds since app start); timeouts count from here.
    pub t0: f64,
    pub previous_channel: String,
    /// false when this step's channel was already tuned, so no fresh tune will come
    pub retune: bool,
}

pub struct RfaApp {
    pub s: Settings,
    pub engine: Engine,
    pub audio: Arc<AudioShared>,
    pub audio_out: Option<AudioOut>,
    pub audio_error: Option<String>,
    pub view: SpectrumView,
    pub tab: SideTab,
    // engine status snapshot
    pub running: bool,
    pub error: Option<String>,
    pub description: String,
    pub gains: Vec<i32>,
    pub channel_db: f32,
    pub squelch_open: bool,
    pub load: f32,
    pub sample_rate: u32,
    pub input_db: f32,
    pub recording: Option<RecordingInfo>,
    pub last_recording: Option<RecordingInfo>,
    pub fm: FmStats,
    pub rds: Option<RdsStation>,
    pub rds_stats: RdsStats,
    pub mpx: Vec<f32>,
    pub dab: Option<DabState>,
    /// LAB mode snapshot from the engine
    pub lab: Option<crate::dsp::lab::LabStatus>,
    last_lab: Option<crate::dsp::lab::LabParams>,
    /// (frames identical to what ADF Lab sent, frames compared) and frames already counted
    pub lab_match: (u64, u64),
    pub lab_seen_frames: u64,
    /// ADF Lab link
    pub link: crate::link::Link,
    pub link_status: crate::link::LinkStatus,
    /// Measure tab
    pub meas: crate::measure::Measurements,
    pub meas_ignore_dc: bool,
    pub meas_hold: bool,
    meas_hold_buf: Vec<f32>,
    meas_hold_t: f64,
    pub peak_track: crate::measure::PeakTrack,
    pub dab_error: Option<String>,
    pub overflows: u64,
    // what was sent to the engine last
    last_src: Option<SourceConfig>,
    /// (mode, width, channel freq, stereo, de-emphasis µs, rds) as a tuple so a single `!=`
    /// detects any change
    last_demod: Option<(Mode, u32, u64, bool, u32, bool)>,
    last_disp: (usize, usize, u32),
    last_sq: (bool, i32),
    last_mpx_view: bool,
    // UI state
    pub freq_input: String,
    pub bookmark_name: String,
    pub show_rds_window: bool,
    pub show_dab_window: bool,
    pub dab_tab: usize,
    pub show_about: bool,
    pub show_help: bool,
    pub scan: Option<Scan>,
    pub scan_state: DabScanState,
    /// Uploaded slideshow texture and the `slide_serial` it was made from.
    pub slide_tex: Option<(u32, egui::TextureHandle)>,
    pub rtl_devices: Vec<String>,
    pub audio_devices: Vec<String>,
    /// Sample rate to restore when leaving DAB (which forces 2.048 Msps).
    pub rate_before_dab: Option<u32>,
    /// Sample rate to restore when leaving SA (whose automatic rate changes it).
    pub rate_before_sa: Option<u32>,
    /// Sample rate and frequency to restore when leaving WIFI/BT (which force 20 Msps).
    pub before_wireless: Option<(u32, u64)>,
    /// WIFI / BT snapshots from the engine
    pub wifi: Option<crate::wireless::WifiStatus>,
    pub ble: Option<crate::wireless::BleStatus>,
    /// SA mode: analyser state from the engine and the latest zero-span trace (calibrated)
    pub sa_info: Option<crate::sa::SaInfo>,
    pub sa_time: Option<crate::sa::TimeTrace>,
    /// CATV mode: the engine's sweep / probe / lock results (copied when they change)
    pub catv: Option<crate::catv::CatvStatus>,
    last_sa: Option<crate::sa::SaParams>,
    last_wireless: Option<crate::wireless::WirelessParams>,
    pub start_time: std::time::Instant,
    pub toast: Option<(String, f64)>,
    pub pty_rbds: bool,
    applied_scale: f32,
    applied_dark: Option<bool>,
    /// when the title bar colours were last set (see `window::color_title_bar`)
    title_bar_set: Option<std::time::Instant>,
    /// --scan N: scans still to run automatically, LNA step between them, quit when done
    pub auto_scans: u32,
    auto_lna_step: i32,
    pub auto_quit: bool,
    /// When the next automatic scan starts; −1 means "close the app now".
    pub auto_next_at: f64,
    pub fm_scan: Option<crate::fmscan::FmScan>,
    pub fm_scan_status: crate::fmscan::FmScanStatus,
    pub show_fm_window: bool,
    auto_fm_scan: bool,
    audio_retry_at: f64,
    next_settings_check: f64,
    /// JSON of the settings as last written; a save happens only when this differs.
    saved_settings: String,
    /// Source stopped by itself (e.g. USB reset after sleep): restart it at this time
    reconnect_at: Option<f64>,
    reconnect_tries: u32,
    /// Stop was pressed but the engine has not yet reported `running = false`. `Cmd::Stop`
    /// is handled asynchronously (stopping an RTL-SDR can take a few hundred ms while the
    /// driver cancels its USB transfers), so until then the shared status still says
    /// running and must not switch the app back to "running" (that made Stop need two presses).
    stop_pending: bool,
    /// (audio callback count, when it last changed): detects a stream that stopped silently.
    audio_watch: (u32, f64),
    next_default_check: f64,
}

pub fn icon() -> egui::IconData {
    // a simple generated icon: a spectrum peak on dark blue
    let n = 64usize;
    let mut rgba = vec![0u8; n * n * 4];
    for y in 0..n {
        for x in 0..n {
            let i = (y * n + x) * 4;
            let fx = (x as f32 - 32.0) / 10.0;
            let curve = 52.0 - 38.0 * (-fx * fx).exp() - 4.0 * ((x as f32) * 0.7).sin().abs();
            let (r, g, b) = if (y as f32) > curve {
                (40, 170, 240)
            } else {
                (14, 22, 40)
            };
            rgba[i] = r;
            rgba[i + 1] = g;
            rgba[i + 2] = b;
            rgba[i + 3] = 255;
        }
    }
    egui::IconData {
        rgba,
        width: n as u32,
        height: n as u32,
    }
}

impl RfaApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        // settings.json (written on every change) wins over eframe's store
        // Option chain: each step yields None on failure (no dir, no file, bad JSON), falling
        // through to eframe's stored copy and finally to the defaults.
        let s: Settings = crate::config_dir()
            .and_then(|d| std::fs::read_to_string(d.join("settings.json")).ok())
            .and_then(|js| serde_json::from_str(&js).ok())
            .or_else(|| cc.storage.and_then(|st| eframe::get_value(st, "settings")))
            .unwrap_or_default();
        let audio = AudioShared::new();
        let ctx = cc.egui_ctx.clone();
        // the engine wakes the UI (request_repaint) when it publishes new status
        let engine = Engine::spawn(audio.clone(), move || ctx.request_repaint());
        let (audio_out, audio_error) = match AudioOut::open(audio.clone(), &s.audio_device) {
            Ok(a) => (Some(a), None),
            Err(e) => (None, Some(e)),
        };
        let mut style = (*cc.egui_ctx.global_style()).clone();
        style.spacing.item_spacing = egui::vec2(8.0, 6.0);
        style.spacing.button_padding = egui::vec2(8.0, 4.0);
        cc.egui_ctx.set_global_style(style);
        let mut app = Self {
            engine,
            audio,
            audio_out,
            audio_error,
            view: SpectrumView::new(),
            tab: SideTab::Source,
            running: false,
            error: None,
            description: String::new(),
            gains: Vec::new(),
            channel_db: -150.0,
            squelch_open: true,
            load: 0.0,
            sample_rate: 0,
            input_db: -100.0,
            recording: None,
            last_recording: None,
            fm: FmStats::default(),
            rds: None,
            rds_stats: RdsStats::default(),
            mpx: Vec::new(),
            dab: None,
            lab: None,
            last_lab: None,
            lab_match: (0, 0),
            lab_seen_frames: 0,
            link: crate::link::Link::spawn(),
            link_status: Default::default(),
            meas: Default::default(),
            meas_ignore_dc: true,
            meas_hold: false,
            meas_hold_buf: Vec::new(),
            meas_hold_t: 0.0,
            peak_track: crate::measure::PeakTrack::new(20.0),
            dab_error: None,
            overflows: 0,
            last_src: None,
            last_demod: None,
            last_disp: (0, 0, 0),
            last_sq: (false, 0),
            last_mpx_view: false,
            freq_input: String::new(),
            bookmark_name: String::new(),
            show_rds_window: false,
            show_dab_window: false,
            dab_tab: 0,
            show_about: false,
            show_help: false,
            scan: None,
            scan_state: DabScanState {
                found: s.dab_ensembles.clone(),
                ..Default::default()
            },
            slide_tex: None,
            rtl_devices: crate::source::rtlsdr::list_devices(),
            audio_devices: crate::audio::output_device_names(),
            rate_before_dab: None,
            rate_before_sa: None,
            before_wireless: None,
            wifi: None,
            ble: None,
            sa_info: None,
            sa_time: None,
            catv: None,
            last_sa: None,
            last_wireless: None,
            start_time: std::time::Instant::now(),
            toast: None,
            pty_rbds: false,
            applied_scale: 0.0,
            applied_dark: None,
            title_bar_set: None,
            auto_scans: 0,
            auto_lna_step: 0,
            auto_quit: false,
            auto_next_at: 0.0,
            fm_scan: None,
            fm_scan_status: Default::default(),
            show_fm_window: false,
            auto_fm_scan: false,
            audio_retry_at: 0.0,
            next_settings_check: 0.0,
            saved_settings: String::new(),
            reconnect_at: None,
            reconnect_tries: 0,
            stop_pending: false,
            audio_watch: (0, 0.0),
            next_default_check: 5.0,
            s,
        };
        app.engine
            .send(Cmd::DabRemembered(app.s.dab_last_service.clone()));
        let start = app.apply_args();
        app.sync_engine(true);
        if start {
            app.start();
        }
        app
    }

    /// Command line: [IQ file] [--file PATH] [--mode wfm|am|nfm|usb|lsb|cw|dab|off] [--freq HZ|97.3M]
    /// [--dab-channel 12C] [--start]. Opening an IQ file (e.g. by dropping it on the exe) plays it.
    fn apply_args(&mut self) -> bool {
        let args: Vec<String> = std::env::args().skip(1).collect();
        let mut start = false;
        let mut i = 0;
        while i < args.len() {
            let a = args[i].as_str();
            let next = args.get(i + 1).cloned();
            match a {
                "--file" => {
                    if let Some(p) = next {
                        self.s.source.kind = SourceKind::File;
                        self.s.source.file_path = p;
                        i += 1;
                    }
                }
                "--mode" => {
                    if let Some(m) = next {
                        if let Some(mode) = Mode::ALL.iter().copied().find(|x| {
                            x.name()
                                .trim_end_matches('+')
                                .eq_ignore_ascii_case(m.trim_end_matches('+'))
                        }) {
                            self.s.mode = mode;
                        }
                        i += 1;
                    }
                }
                "--freq" => {
                    if let Some(f) = next.as_deref().and_then(parse_frequency) {
                        self.s.channel_freq = f;
                        i += 1;
                    }
                }
                "--dab-channel" => {
                    if let Some(c) = next {
                        self.s.dab_channel = c.to_ascii_uppercase();
                        i += 1;
                    }
                }
                "--start" => start = true,
                "--scan" => {
                    self.auto_scans = next.as_deref().and_then(|x| x.parse().ok()).unwrap_or(1);
                    self.auto_next_at = 3.0;
                    self.s.mode = Mode::Dab;
                    start = true;
                    i += 1;
                }
                "--scan-lna-step" => {
                    self.auto_lna_step = next.as_deref().and_then(|x| x.parse().ok()).unwrap_or(0);
                    i += 1;
                }
                "--quit-after-scan" => self.auto_quit = true,
                "--fm-scan" => {
                    self.auto_fm_scan = true;
                    self.auto_next_at = 3.0;
                    self.s.mode = Mode::Wfm;
                    self.show_fm_window = true;
                    start = true;
                }
                other if !other.starts_with("--") && std::path::Path::new(other).is_file() => {
                    self.s.source.kind = SourceKind::File;
                    self.s.source.file_path = other.to_string();
                    start = true;
                }
                _ => {}
            }
            i += 1;
        }
        start
    }

    pub fn now(&self) -> f64 {
        self.start_time.elapsed().as_secs_f64()
    }

    pub fn reopen_audio(&mut self) {
        self.audio_out = None;
        match AudioOut::open(self.audio.clone(), &self.s.audio_device) {
            Ok(a) => {
                self.audio_out = Some(a);
                self.audio_error = None;
            }
            Err(e) => self.audio_error = Some(e),
        }
    }

    /// Rebuilds the audio stream after the device changed or went away (WASAPI invalidates it),
    /// retrying every 2 s while it fails.
    fn check_audio(&mut self) {
        let mut failed = self
            .audio
            .stream_failed
            .load(std::sync::atomic::Ordering::Relaxed);
        // a stream that silently stopped calling back (seen after sleep/wake) counts as failed
        let n = self
            .audio
            .callbacks
            .load(std::sync::atomic::Ordering::Relaxed);
        let now = self.now();
        if n != self.audio_watch.0 || self.audio_out.is_none() {
            self.audio_watch = (n, now);
        } else if now - self.audio_watch.1 > 3.0 {
            crate::log_line("audio output stalled (no callbacks for 3 s), reopening");
            self.audio_watch = (n, now);
            failed = true;
        }
        // "System default" is opened as a concrete device, so follow the default when it changes
        // (e.g. after wake the monitor's HDMI audio returns a few seconds after the fallback).
        if self.s.audio_device.is_empty() && now >= self.next_default_check {
            self.next_default_check = now + 3.0;
            if let (Some(def), Some(out)) =
                (crate::audio::default_device_name(), self.audio_out.as_ref())
            {
                if def != out.device_name {
                    crate::log_line(&format!("default output changed to {def}, reopening"));
                    failed = true;
                    self.audio_retry_at = 0.0;
                }
            }
        }
        let missing = self.audio_out.is_none();
        if (failed || missing) && self.now() >= self.audio_retry_at {
            self.audio_retry_at = self.now() + 2.0;
            self.reopen_audio();
            match &self.audio_error {
                None => crate::log_line("audio output reopened"),
                Some(e) if !missing || failed => {
                    crate::log_line(&format!("audio reopen failed: {e}"))
                }
                _ => {}
            }
        }
    }

    /// Writes the settings to %APPDATA%\\RFAnalyzer\\settings.json whenever they change, so they
    /// survive even if the app is killed or eframe's own store isn't written.
    fn autosave_settings(&mut self) {
        if self.now() < self.next_settings_check {
            return;
        }
        self.next_settings_check = self.now() + 2.0;
        let Ok(js) = serde_json::to_string_pretty(&self.s) else {
            return;
        };
        if js == self.saved_settings {
            return;
        }
        // write to a temp file and rename: a crash mid-write can't leave a truncated file
        if let Some(dir) = crate::config_dir() {
            let tmp = dir.join("settings.json.tmp");
            if std::fs::write(&tmp, &js).is_ok()
                && std::fs::rename(&tmp, dir.join("settings.json")).is_ok()
            {
                self.saved_settings = js;
            }
        }
    }

    pub fn toast(&mut self, msg: impl Into<String>) {
        self.toast = Some((msg.into(), self.now() + 4.0));
    }

    // ------------------------------------------------------------------ engine link

    /// The channel frequency the demodulator uses.
    pub fn channel_freq(&self) -> u64 {
        match self.s.mode {
            Mode::Dab => model::channel_by_name(&self.s.dab_channel)
                .map(|c| c.freq)
                .unwrap_or(227_360_000),
            Mode::Wifi => crate::dsp::wifi::channel_freq(self.wifi_channel_now()),
            Mode::Bt => crate::wireless::bt_freq(self.ble_channel_now()),
            Mode::Sa => self.s.sa.center,
            Mode::Catv => self.s.catv.lock_freq,
            _ => self.s.channel_freq,
        }
    }

    /// Wi-Fi channel being received (the scan's current one while scanning).
    pub fn wifi_channel_now(&self) -> u8 {
        match &self.wifi {
            Some(w) if self.s.wireless.wifi_scan && w.channel > 0 => w.channel,
            _ => self.wireless_params().channel_at(0),
        }
    }
    /// BLE advertising channel or classic Bluetooth range being received.
    pub fn ble_channel_now(&self) -> u8 {
        use crate::wireless::CLASSIC_CYCLE;
        match (&self.ble, self.s.wireless.ble_channel) {
            (Some(b), 0 | CLASSIC_CYCLE) if b.channel > 0 => b.channel,
            _ => self.wireless_params().channel_at(0),
        }
    }

    pub fn wireless_params(&self) -> crate::wireless::WirelessParams {
        let w = &self.s.wireless;
        crate::wireless::WirelessParams {
            mode: self.s.mode.wireless().unwrap_or(crate::wireless::Mode::Bt),
            wifi_channel: if w.wifi_band5 {
                w.wifi_channel5
            } else {
                w.wifi_channel.clamp(1, 13)
            },
            wifi_band5: w.wifi_band5,
            wifi_scan: w.wifi_scan,
            wifi_dwell_ms: w.wifi_dwell_ms.clamp(100, 5000),
            threshold_db: w.threshold_db,
            ble_channel: w.ble_channel,
            ble_dwell_ms: w.ble_dwell_ms.clamp(200, 20_000),
        }
    }

    /// WIFI/BT need 20 Msps, centred on the channel (BT: 5 MHz below it).
    fn prepare_wireless_tuning(&mut self) {
        if self.s.source.kind == SourceKind::File {
            return;
        }
        if self.before_wireless.is_none() {
            self.before_wireless = Some((self.s.source.sample_rate, self.s.source.frequency));
        }
        self.s.source.sample_rate = crate::wireless::RATE;
        let p = self.wireless_params();
        self.s.source.frequency = p.tune_freq(p.channel_at(0));
    }

    /// Sends the engine whatever changed in the settings since the last call (or everything
    /// with `force`). Called at the end of every frame.
    fn sync_engine(&mut self, force: bool) {
        let dp = (
            self.s.mode,
            self.s.width(self.s.mode),
            self.channel_freq(),
            self.s.wfm_stereo,
            self.s.deemphasis_us as u32,
            self.s.rds_enabled,
        );
        if force || self.last_demod != Some(dp) {
            self.engine.send(Cmd::Demod(DemodParams {
                mode: dp.0,
                width: dp.1,
                channel_freq: dp.2,
                stereo: dp.3,
                deemphasis_us: self.s.deemphasis_us,
                rds: dp.5,
            }));
            self.last_demod = Some(dp);
        }
        let d = &self.s.display;
        let disp = (d.fft_size, d.averaging, d.frame_rate);
        if force || disp != self.last_disp {
            self.engine.send(Cmd::Display {
                fft_size: disp.0,
                averaging: disp.1,
                frame_rate: disp.2,
            });
            self.last_disp = disp;
        }
        let sq = (self.s.squelch_enabled, (self.s.squelch_db * 10.0) as i32);
        if force || sq != self.last_sq {
            self.engine.send(Cmd::Squelch {
                enabled: self.s.squelch_enabled,
                db: self.s.squelch_db,
            });
            self.last_sq = sq;
        }
        if self.running && self.last_src.as_ref() != Some(&self.s.source) {
            self.engine.send(Cmd::Source(self.s.source.clone()));
            self.last_src = Some(self.s.source.clone());
        }
        let mpx_view = self.show_rds_window && self.s.mode == Mode::Wfm;
        if mpx_view != self.last_mpx_view {
            self.engine.send(Cmd::MpxView(mpx_view));
            self.last_mpx_view = mpx_view;
        }
        let l = &self.s.lab;
        let lp = crate::dsp::lab::LabParams {
            modulation: l.modulation,
            baud: l.baud,
            baud_auto: l.baud_auto,
            window_s: l.window_s,
            trigger: l.trigger,
            width: self.s.width(Mode::Lab),
        };
        if force || self.last_lab.as_ref() != Some(&lp) {
            self.engine.send(Cmd::Lab(lp.clone()));
            self.last_lab = Some(lp);
        }
        if self.s.mode == Mode::Sa {
            if let Some(r) = self.sa_auto_rate() {
                if r != self.s.source.sample_rate {
                    if self.rate_before_sa.is_none() {
                        self.rate_before_sa = Some(self.s.source.sample_rate);
                    }
                    self.s.source.sample_rate = r;
                }
            }
            let sp = self.sa_params();
            if force || self.last_sa.as_ref() != Some(&sp) {
                self.engine.send(Cmd::Analyzer(sp.clone()));
                self.last_sa = Some(sp);
            }
            self.view.set_trace_modes(self.s.sa.traces);
        } else {
            self.view.set_trace_modes([
                crate::settings::TraceMode::Clear,
                crate::settings::TraceMode::Off,
                crate::settings::TraceMode::Off,
            ]);
        }
        if matches!(self.s.mode, Mode::Wifi | Mode::Bt) {
            let wp = self.wireless_params();
            if force || self.last_wireless.as_ref() != Some(&wp) {
                // a fixed channel: keep the source settings on it (the engine retunes while scanning)
                if !wp.scanning() && self.s.source.kind != SourceKind::File {
                    self.s.source.frequency = wp.tune_freq(wp.channel_at(0));
                }
                self.engine.send(Cmd::Wireless(wp.clone()));
                self.last_wireless = Some(wp);
            }
        }
        self.link.configure(self.s.lab.link, &self.s.lab.link_host);
        self.link_status = self.link.status();
        self.audio.set_volume(self.s.volume);
        self.audio.set_muted(self.s.muted);
    }

    pub fn start(&mut self) {
        if self.s.source.kind == SourceKind::File {
            let (f, r, fmt) = crate::source::file::parse_file_name(&self.s.source.file_path);
            if let Some(f) = f {
                self.s.source.file_frequency = f;
            }
            if let Some(r) = r {
                self.s.source.file_rate = r;
            }
            if let Some(fmt) = fmt {
                self.s.source.file_format = fmt;
            }
            self.s.source.frequency = self.s.source.file_frequency;
            self.s.source.sample_rate = self.s.source.file_rate;
        }
        if self.s.mode == Mode::Dab {
            self.prepare_dab_tuning();
        } else if matches!(self.s.mode, Mode::Wifi | Mode::Bt) {
            self.prepare_wireless_tuning();
            self.last_wireless = None;
        } else if self.s.mode == Mode::Catv {
            self.prepare_catv();
        } else {
            self.ensure_channel_in_band();
        }
        self.stop_pending = false;
        self.engine.send(Cmd::Start(self.s.source.clone()));
        self.last_src = Some(self.s.source.clone());
        self.view.clear();
        self.running = true;
        self.error = None;
    }

    pub fn stop(&mut self) {
        if self.fm_scan.is_some() {
            self.stop_fm_scan(false);
        }
        self.reconnect_at = None;
        self.reconnect_tries = 0;
        self.stop_pending = true;
        self.engine.send(Cmd::Stop);
        self.running = false;
        self.scan = None;
        self.scan_state.running = false;
    }

    pub fn toggle_run(&mut self) {
        if self.running {
            self.stop()
        } else {
            self.start()
        }
    }

    /// Copies the engine's shared status into the app (lock held only for the copy), then
    /// feeds the new spectrum frames to the waterfall and the FM survey.
    fn poll_status(&mut self, ctx: &egui::Context) {
        // clone the Arc first so the guard borrows a local, not `self`, leaving self mutable
        let st = self.engine.status.clone();
        let mut st = st.lock();
        // take ownership of the queued frames, leaving the engine's queue empty
        let frames: Vec<_> = st.frames.drain(..).collect();
        let was_running = self.running;
        if self.stop_pending {
            // the user stopped the source: stay stopped whatever the stale status says, and
            // ignore the "source stopped" error the driver thread may raise while shutting down
            // (it must not trigger an auto-reconnect)
            self.running = false;
            if !st.running {
                self.stop_pending = false;
            }
            st.error = None;
        } else {
            self.running = st.running || (self.running && st.error.is_none());
        }
        if !st.running && st.error.is_some() {
            self.running = false;
        }
        if !st.running && st.error.is_some() {
            if let Some(e) = &st.error {
                crate::log_line(&format!("source error: {e}"));
            }
            // a live SDR that stops by itself (USB reset on sleep/wake, brief unplug): keep retrying
            if (was_running || self.reconnect_at.is_some())
                && self.s.source.kind != SourceKind::File
            {
                self.reconnect_tries += 1;
                let delay = if self.reconnect_tries <= 5 { 2.0 } else { 5.0 };
                self.reconnect_at = Some(self.start_time.elapsed().as_secs_f64() + delay);
            }
        } else if st.running
            && self.reconnect_at.is_none()
            && self.reconnect_tries > 0
            && !frames.is_empty()
        {
            crate::log_line(&format!(
                "source running again after {} attempt(s)",
                self.reconnect_tries
            ));
            self.reconnect_tries = 0;
        }
        if st.error != self.error && st.error.is_some() {
            self.error = st.error.clone();
        }
        // the error is consumed (shown once in the status bar)
        st.error = None;
        self.description = st.description.clone();
        self.gains = st.gains.clone();
        self.channel_db = st.channel_db;
        self.squelch_open = st.squelch_open;
        self.load = st.load;
        self.sample_rate = st.sample_rate;
        self.input_db = st.input_level_db;
        self.recording = st.recording.clone();
        if let Some(fin) = st.recording_finished.take() {
            self.last_recording = Some(fin.clone());
            self.toast = Some((
                format!(
                    "Recording saved: {} ({:.1} MB)",
                    fin.path,
                    fin.bytes as f64 / 1e6
                ),
                self.start_time.elapsed().as_secs_f64() + 6.0,
            ));
        }
        self.fm = st.fm.clone();
        self.rds = st.rds.clone();
        self.rds_stats = st.rds_stats.clone();
        if !st.mpx_spectrum.is_empty() {
            self.mpx = st.mpx_spectrum.clone();
        }
        self.dab = st.dab.clone();
        match (&st.lab, &self.lab) {
            (Some(n), Some(o)) if n.serial == o.serial => {}
            _ => self.lab = st.lab.clone(),
        }
        let wl = st.wireless.lock();
        match (&wl.wifi, &self.wifi) {
            (Some(n), Some(o)) if n.serial == o.serial => {}
            _ => self.wifi = wl.wifi.clone(),
        }
        match (&wl.ble, &self.ble) {
            (Some(n), Some(o)) if n.serial == o.serial => {}
            _ => self.ble = wl.ble.clone(),
        }
        drop(wl);
        self.sa_info = st.sa_info.clone();
        match (&st.catv, &self.catv) {
            (Some(a), Some(b)) if a.serial == b.serial => {}
            _ => self.catv = st.catv.clone(),
        }
        let cal = self.sa_cal();
        match (&st.sa_time, &self.sa_time) {
            (Some(n), Some(o)) if n.serial == o.serial => {}
            (Some(n), _) => {
                let mut t = n.clone();
                t.db.iter_mut().for_each(|v| *v += cal);
                self.sa_time = Some(t);
            }
            (None, _) => self.sa_time = None,
        }
        self.dab_error = st.dab_error.clone();
        self.overflows = st.overflow_blocks;
        if !st.dab_remembered.is_empty() && st.dab_remembered != self.s.dab_last_service {
            self.s.dab_last_service = st.dab_remembered.clone();
        }
        // release the lock before the (slower) texture uploads below
        drop(st);
        if self.fm_scan.is_some() {
            self.fm_scan_frames(&frames);
        }
        let want_meas = self.tab == SideTab::Measure && self.s.show_side_panel;
        if want_meas {
            let now = self.now();
            for f in &frames {
                self.peak_track.push(now, &f.db, f.center, f.rate);
            }
            if let Some(f) = frames.last() {
                let dc = if self.meas_ignore_dc { 2_000.0 } else { 0.0 };
                if self.meas_hold {
                    // max hold over ~1 s, restarted every second (and when the frame size changes)
                    if self.meas_hold_buf.len() != f.db.len() || now - self.meas_hold_t > 1.0 {
                        if self.meas_hold_buf.len() == f.db.len() {
                            self.meas =
                                crate::measure::analyse(&self.meas_hold_buf, f.center, f.rate, dc);
                        }
                        self.meas_hold_buf = f.db.clone();
                        self.meas_hold_t = now;
                    }
                    for fr in &frames {
                        if fr.db.len() == self.meas_hold_buf.len() {
                            for (h, &v) in self.meas_hold_buf.iter_mut().zip(&fr.db) {
                                *h = h.max(v);
                            }
                        }
                    }
                    if !self.meas.valid {
                        self.meas =
                            crate::measure::analyse(&self.meas_hold_buf, f.center, f.rate, dc);
                    }
                } else {
                    self.meas = crate::measure::analyse(&f.db, f.center, f.rate, dc);
                }
            }
        }
        let d = &self.s.display;
        if self.s.mode == Mode::Sa {
            // analyser frames: calibrated, coloured on the SA amplitude scale
            let (lo, hi) = (self.s.sa.ref_db - 10.0 * self.s.sa.db_div, self.s.sa.ref_db);
            for mut f in frames {
                if cal != 0.0 {
                    f.db.iter_mut().for_each(|v| *v += cal);
                }
                self.view
                    .push_frame(ctx, &f.db, f.center, f.rate, lo, hi, d.colormap, f.complete);
            }
        } else {
            for f in frames {
                self.view.push_frame(
                    ctx, &f.db, f.center, f.rate, d.db_min, d.db_max, d.colormap, f.complete,
                );
            }
        }
    }

    // ------------------------------------------------------------------ tuning

    /// Sets the channel and retunes the source if the channel would leave the received band.
    pub fn set_channel(&mut self, f: u64) {
        match self.s.mode {
            Mode::Dab => return,
            Mode::Wifi => {
                // nearest Wi-Fi channel, in whichever band it falls
                use crate::dsp::wifi::{CHANNELS_5, CHANNELS_24, channel_freq};
                let ch = CHANNELS_24
                    .iter()
                    .chain(CHANNELS_5.iter())
                    .copied()
                    .min_by_key(|&c| channel_freq(c).abs_diff(f))
                    .unwrap_or(6);
                let w = &mut self.s.wireless;
                w.wifi_band5 = ch > 14;
                if w.wifi_band5 {
                    w.wifi_channel5 = ch;
                } else {
                    w.wifi_channel = ch;
                }
                w.wifi_scan = false;
                return;
            }
            Mode::Bt => {
                let ch = [37u8, 38, 39]
                    .into_iter()
                    .min_by_key(|&c| crate::dsp::ble::adv_freq(c).abs_diff(f))
                    .unwrap_or(37);
                self.s.wireless.ble_channel = ch;
                return;
            }
            Mode::Sa => {
                self.s.sa.center = f;
                return;
            }
            Mode::Catv => {
                // selects the channel (nearest QAM carrier if one is close); Lock in the panel
                self.s.catv.lock_freq = self.catv_snap(f);
                return;
            }
            _ => {}
        }
        self.s.channel_freq = f;
        if self.s.mode == Mode::Off {
            if self.s.source.kind != SourceKind::File {
                self.s.source.frequency = f;
            }
            return;
        }
        self.ensure_channel_in_band();
    }

    /// CATV needs 20 Msps and its own (low) HackRF gains: remember the current settings, so
    /// leaving the mode puts them back, and switch.
    fn prepare_catv(&mut self) {
        if self.s.source.kind == SourceKind::File {
            return;
        }
        let src = &self.s.source;
        if self.s.catv.restore.is_none() {
            self.s.catv.restore = Some((
                src.sample_rate,
                src.frequency,
                src.hackrf_amp,
                src.hackrf_lna,
                src.hackrf_vga,
            ));
        }
        let c = &self.s.catv;
        self.s.source.sample_rate = crate::catv::RATE;
        self.s.source.hackrf_amp = c.hackrf_amp;
        self.s.source.hackrf_lna = c.hackrf_lna;
        self.s.source.hackrf_vga = c.hackrf_vga;
        if c.lock_freq > 0 {
            self.s.source.frequency = c.lock_freq;
        }
    }

    /// Back from CATV: keep its gains for next time, restore the previous source settings.
    fn leave_catv(&mut self) {
        self.engine.send(Cmd::Catv(crate::catv::Action::Stop));
        let src = &self.s.source;
        self.s.catv.hackrf_amp = src.hackrf_amp;
        self.s.catv.hackrf_lna = src.hackrf_lna;
        self.s.catv.hackrf_vga = src.hackrf_vga;
        if let Some((r, f, amp, lna, vga)) = self.s.catv.restore.take() {
            if self.s.source.kind != SourceKind::File {
                self.s.source.sample_rate = r;
                self.s.source.frequency = f;
            }
            self.s.source.hackrf_amp = amp;
            self.s.source.hackrf_lna = lna;
            self.s.source.hackrf_vga = vga;
        }
    }

    /// A frequency clicked in CATV mode → the centre of the carrier it falls in, if any.
    pub fn catv_snap(&self, f: u64) -> u64 {
        if let Some(c) = &self.catv {
            let ff = f as f64;
            if let Some(k) = c.carriers.iter().find(|k| ff >= k.lo - 0.5e6 && ff <= k.hi + 0.5e6) {
                return k.tune_freq();
            }
        }
        f
    }

    pub fn ensure_channel_in_band(&mut self) {
        if self.s.source.kind == SourceKind::File
            || matches!(self.s.mode, Mode::Off | Mode::Sa | Mode::Wifi | Mode::Bt | Mode::Catv)
        {
            return;
        }
        let rate = self.s.source.sample_rate as f64;
        let ch = self.s.channel_freq as f64;
        let center = self.s.source.frequency as f64;
        let (lo, hi) = self.s.mode.passband(self.s.width(self.s.mode));
        let margin = rate * 0.45;
        if ch + lo < center - margin || ch + hi > center + margin {
            // put the channel a quarter of the band away from the centre (off the DC spike)
            let nf = (ch - rate / 4.0).max(0.0);
            self.s.source.frequency = ((nf / 1000.0).round() * 1000.0) as u64;
        }
    }

    pub fn step_channel(&mut self, n: i32) {
        match self.s.mode {
            Mode::Wifi => {
                let w = &mut self.s.wireless;
                let list = crate::dsp::wifi::band_channels(w.wifi_band5);
                let cur = if w.wifi_band5 {
                    w.wifi_channel5
                } else {
                    w.wifi_channel
                };
                let i = list.iter().position(|&c| c == cur).unwrap_or(0) as i32;
                let c = list[(i + n).clamp(0, list.len() as i32 - 1) as usize];
                if w.wifi_band5 {
                    w.wifi_channel5 = c;
                } else {
                    w.wifi_channel = c;
                }
                w.wifi_scan = false;
                return;
            }
            Mode::Bt => {
                let w = &mut self.s.wireless;
                let list = crate::wireless::bt_channels(w.ble_channel);
                let i = list.iter().position(|&c| c == w.ble_channel).unwrap_or(0) as i32;
                w.ble_channel = list[(i + n).rem_euclid(list.len() as i32) as usize];
                return;
            }
            Mode::Sa => {
                // a tenth of the span per notch (or the tuning step in zero span)
                let st = if self.s.sa.span > 0 {
                    (self.s.sa.span / 10).max(1) as i64
                } else {
                    self.s.step(Mode::Sa) as i64
                };
                self.s.sa.center = (self.s.sa.center as i64 + n as i64 * st).max(0) as u64;
                return;
            }
            _ => {}
        }
        if self.s.mode == Mode::Dab {
            // channel by channel through Band III
            let list = &model::BAND_III;
            let i = list
                .iter()
                .position(|c| c.name == self.s.dab_channel)
                .unwrap_or(0) as i32;
            let j = (i + n).clamp(0, list.len() as i32 - 1) as usize;
            self.set_dab_channel(list[j].name.to_string());
            return;
        }
        // snap to the step grid, then move n steps (integer division truncates down)
        let step = self.s.step(self.s.mode) as i64;
        let f = (self.s.channel_freq as i64 / step + n as i64) * step;
        self.set_channel(f.max(0) as u64);
    }

    pub fn set_mode(&mut self, m: Mode) {
        if m == self.s.mode {
            return;
        }
        let was_sa = self.s.mode == Mode::Sa;
        let old_low = self.s.source.low_latency;
        if m == Mode::Sa {
            // start the analyser on what was being looked at
            let f = self.channel_freq();
            if f > 0 {
                self.s.sa.center = f;
            }
            if self.s.sa.span == 0 && self.s.sa.center == 0 {
                self.s.sa.span = 1_000_000;
            }
            self.s.source.low_latency = true;
            self.sa_info = None;
            self.sa_time = None;
            self.last_sa = None;
            self.view.clear_traces();
        } else if was_sa {
            // leave the source and the channel where the analyser was looking
            self.s.channel_freq = self.s.sa.center;
            if self.s.source.kind != SourceKind::File {
                self.s.source.frequency = self.s.sa.center;
            }
            self.s.source.low_latency = false;
            if let Some(r) = self.rate_before_sa.take() {
                if self.s.source.kind != SourceKind::File {
                    self.s.source.sample_rate = r;
                }
            }
            self.last_src = None;
        }
        self.set_mode_inner(m);
        // the RTL-SDR's USB transfer size is fixed while streaming: restart for the new one
        if self.running
            && self.s.source.low_latency != old_low
            && self.s.source.kind == SourceKind::RtlSdr
        {
            self.start();
        }
    }

    fn set_mode_inner(&mut self, m: Mode) {
        let was_dab = self.s.mode == Mode::Dab;
        let was_wireless = matches!(self.s.mode, Mode::Wifi | Mode::Bt);
        let was_catv = self.s.mode == Mode::Catv;
        self.s.mode = m;
        if was_catv {
            self.leave_catv();
        }
        if m == Mode::Catv {
            if was_wireless {
                if let Some((r, f)) = self.before_wireless.take() {
                    self.s.source.sample_rate = r;
                    self.s.source.frequency = f;
                }
            }
            if was_dab {
                if let Some(r) = self.rate_before_dab.take() {
                    self.s.source.sample_rate = r;
                }
                self.scan = None;
                self.scan_state.running = false;
            }
            self.prepare_catv();
            self.view.reset_zoom();
            return;
        }
        if matches!(m, Mode::Wifi | Mode::Bt) {
            if was_dab {
                if let Some(r) = self.rate_before_dab.take() {
                    self.s.source.sample_rate = r;
                }
            }
            self.wifi = None;
            self.ble = None;
            self.last_wireless = None;
            self.prepare_wireless_tuning();
            self.view.reset_zoom();
            return;
        }
        if was_wireless {
            if let Some((r, f)) = self.before_wireless.take() {
                self.s.source.sample_rate = r;
                self.s.source.frequency = f;
            } else if self.s.source.kind != SourceKind::File
                && self.s.source.sample_rate == crate::wireless::RATE
            {
                // started in WIFI/BT (nothing saved to go back to): 20 Msps would overload the
                // other modes
                self.s.source.sample_rate = 2_048_000;
            }
        }
        if m == Mode::Dab {
            self.prepare_dab_tuning();
        } else {
            if was_dab {
                if let Some(r) = self.rate_before_dab.take() {
                    self.s.source.sample_rate = r;
                }
                self.scan = None;
                self.scan_state.running = false;
            }
            self.ensure_channel_in_band();
        }
        self.view.reset_zoom();
    }

    fn prepare_dab_tuning(&mut self) {
        if self.s.source.kind == SourceKind::File {
            return;
        }
        if self.s.source.sample_rate != 2_048_000 {
            if self.rate_before_dab.is_none() {
                self.rate_before_dab = Some(self.s.source.sample_rate);
            }
            self.s.source.sample_rate = 2_048_000;
        }
        self.s.source.frequency = self.channel_freq();
    }

    pub fn set_dab_channel(&mut self, name: String) {
        self.s.dab_channel = name;
        self.prepare_dab_tuning();
    }

    pub fn dab_select(&mut self, sid: u32) {
        self.engine.send(Cmd::DabSelect(sid));
    }

    // ------------------------------------------------------------------ DAB scan

    pub fn start_scan(&mut self) {
        if !self.running {
            self.start();
        }
        scan_log_line(&format!(
            "=== scan start: source {:?}, rate {}, lna {}, vga {}, amp {}, rtl gain {}, agc {}, dwell {:.1} s",
            self.s.source.kind,
            self.s.source.sample_rate,
            self.s.source.hackrf_lna,
            self.s.source.hackrf_vga,
            self.s.source.hackrf_amp,
            self.s.source.rtl_gain,
            self.s.source.rtl_agc,
            self.s.dab_scan_dwell_s.clamp(2.0, 20.0)
        ));
        let channels = model::scan_list();
        self.scan_state = DabScanState {
            running: true,
            count: channels.len(),
            ..Default::default()
        };
        let first = channels[0].name.to_string();
        let retune = self.needs_retune(channels[0].freq);
        self.scan = Some(Scan {
            channels,
            index: 0,
            phase: ScanPhase::Tuning,
            t0: self.now(),
            previous_channel: self.s.dab_channel.clone(),
            retune,
        });
        self.set_dab_channel(first);
    }

    fn auto_scan_step(&mut self) {
        if self.auto_scans == 0 || self.scan.is_some() || self.now() < self.auto_next_at {
            return;
        }
        if self.scan_state.finished && self.auto_lna_step != 0 {
            let lna = (self.s.source.hackrf_lna as i32 + self.auto_lna_step).clamp(0, 40) as u32;
            self.s.source.hackrf_lna = lna;
            scan_log_line(&format!("auto: LNA set to {lna}"));
        }
        self.auto_scans -= 1;
        self.start_scan();
        self.auto_next_at = 0.0;
    }

    /// Whether tuning to `freq` will give the DAB receiver a fresh start (it only restarts when the
    /// channel moves by more than 100 kHz).
    fn needs_retune(&self, freq: u64) -> bool {
        match &self.dab {
            Some(d) if d.active => d.frequency.abs_diff(freq) > 100_000,
            _ => true,
        }
    }

    pub fn stop_scan(&mut self) {
        self.scan = None;
        self.scan_state.running = false;
        if self.scan_state.found.is_empty() {
            self.scan_state.found = self.s.dab_ensembles.clone();
        }
    }

    /// Advances the DAB scan (once per frame). Reads the latest DAB state snapshot, moves
    /// through the phases with timeouts, logs a line per channel and saves found ensembles.
    fn scan_step(&mut self) {
        let dwell = self.s.dab_scan_dwell_s.clamp(2.0, 20.0) as f64;
        let Some(scan) = self.scan.as_mut() else {
            return;
        };
        let now = self.start_time.elapsed().as_secs_f64();
        let ch = scan.channels[scan.index];
        let el = now - scan.t0;
        let st = self.dab.clone().unwrap_or_default();
        let on_channel = st.active && st.frequency.abs_diff(ch.freq) < 1000;
        let mut next = false;
        let mut note: Option<String> = None;
        match scan.phase {
            ScanPhase::Tuning => {
                // tuned since this step began (the age is only refreshed every 0.5 s)
                if on_channel && (!scan.retune || (st.seconds_since_tune as f64) < el + 0.6) {
                    scan.phase = ScanPhase::WaitSync;
                    scan.t0 = now;
                } else if el > 4.0 {
                    note = Some(format!("{}: not tuned (is the source running?)", ch.name));
                    next = true;
                }
            }
            ScanPhase::WaitSync => {
                if st.sync_seen {
                    scan.phase = ScanPhase::WaitInfo;
                    scan.t0 = now;
                } else if el > dwell {
                    note = Some(format!("{}: no signal", ch.name));
                    next = true;
                }
            }
            ScanPhase::WaitInfo => {
                if !st.ensemble_label.is_empty() && !st.services.is_empty() {
                    scan.phase = ScanPhase::Collect;
                    scan.t0 = now;
                } else if el > 10.0 {
                    note = Some(format!(
                        "{}: DAB signal but no ensemble info (SNR {} dB, FIC {}%)",
                        ch.name, st.snr, st.quality.fic
                    ));
                    next = true;
                }
            }
            ScanPhase::Collect => {
                if el > 2.5 {
                    let label = if st.ensemble_label.is_empty() {
                        "(unnamed)".to_string()
                    } else {
                        st.ensemble_label.clone()
                    };
                    self.scan_state.found.push(SavedEnsemble {
                        channel: ch.name.to_string(),
                        frequency: ch.freq,
                        label: label.clone(),
                        ensemble_id: st.ensemble_id,
                        services: st.services.iter().map(|s| s.label.clone()).collect(),
                    });
                    note = Some(format!(
                        "{}: {}, {} services (SNR {} dB)",
                        ch.name,
                        label,
                        st.services.len(),
                        st.snr
                    ));
                    next = true;
                }
            }
        }
        if let Some(n) = note {
            let diag = format!(
                "  [t {:.1}s, in {:.2} Msps, level {:.1} dB, dropped {}, overflows {}, since tune {:.1}s, sync {}]",
                now,
                st.input_rate as f64 / 1e6,
                st.input_level_db,
                st.dropped_samples,
                self.overflows,
                st.seconds_since_tune,
                st.sync_seen
            );
            scan_log_line(&format!("{n}{diag}"));
            self.scan_state.log.push(n);
        }
        // `scan` (a &mut into self.scan) can't be held across the self.* calls above, so it is
        // borrowed again here
        if next {
            let scan = self.scan.as_mut().unwrap();
            scan.index += 1;
            if scan.index >= scan.channels.len() {
                let found = self.scan_state.found.clone();
                self.scan = None;
                self.scan_state.running = false;
                self.scan_state.finished = true;
                scan_log_line(&format!("=== scan finished: {} ensembles", found.len()));
                if self.auto_scans > 0 {
                    self.auto_next_at = now + 20.0;
                } else if self.auto_quit {
                    self.auto_next_at = -1.0;
                }
                if !found.is_empty() {
                    self.s.dab_ensembles = found.clone();
                    self.set_dab_channel(found[0].channel.clone());
                    self.toast(format!("Scan finished: {} ensembles found", found.len()));
                } else {
                    self.scan_state.found = self.s.dab_ensembles.clone();
                    self.toast("Scan finished: nothing found. Check the antenna and gain.");
                }
            } else {
                let f = scan.channels[scan.index].freq;
                let retune = self.needs_retune(f);
                let scan = self.scan.as_mut().unwrap();
                scan.retune = retune;
                scan.phase = ScanPhase::Tuning;
                scan.t0 = now;
                let name = scan.channels[scan.index].name.to_string();
                self.scan_state.index = scan.index;
                self.scan_state.current = name.clone();
                self.set_dab_channel(name);
            }
        } else {
            self.scan_state.current = ch.name.to_string();
            self.scan_state.index = scan.index;
        }
    }

    // ------------------------------------------------------------------ recording

    pub fn start_recording(&mut self) {
        if !self.running {
            self.toast("Start the source first.");
            return;
        }
        let dir = if self.s.record_dir.is_empty() {
            dirs_home().join("RFAnalyzer recordings")
        } else {
            std::path::PathBuf::from(&self.s.record_dir)
        };
        if let Err(e) = std::fs::create_dir_all(&dir) {
            self.toast(format!("Could not create {}: {e}", dir.display()));
            return;
        }
        let fmt = match self.s.source.kind {
            SourceKind::HackRf => crate::settings::FileFormat::Cs8,
            SourceKind::File => self.s.source.file_format,
            _ => crate::settings::FileFormat::Cu8,
        };
        let name = format!(
            "RFA_{}_{}Hz_{}sps.{}",
            chrono::Local::now().format("%Y%m%d_%H%M%S"),
            self.s.source.frequency,
            self.s.source.sample_rate,
            fmt.ext()
        );
        let path = dir.join(name).to_string_lossy().into_owned();
        self.engine.send(Cmd::StartRecording {
            path,
            only_squelch: self.s.record_only_squelch,
            stop_bytes: self.s.record_stop_mb as u64 * 1_000_000,
            stop_secs: self.s.record_stop_sec as u64,
        });
    }

    pub fn stop_recording(&mut self) {
        self.engine.send(Cmd::StopRecording);
    }

    // ------------------------------------------------------------------ UI

    fn apply_look(&mut self, ctx: &egui::Context, frame: &eframe::Frame) {
        if (self.s.display.ui_scale - self.applied_scale).abs() > 0.001 {
            ctx.set_zoom_factor(self.s.display.ui_scale);
            self.applied_scale = self.s.display.ui_scale;
        }
        if self.applied_dark != Some(self.s.display.dark) {
            ctx.set_theme(if self.s.display.dark {
                egui::Theme::Dark
            } else {
                egui::Theme::Light
            });
            self.applied_dark = Some(self.s.display.dark);
            self.title_bar_set = None;
        }
        // Repeated every second: winit goes back to the Windows theme on any system settings change
        if self.title_bar_set.is_none_or(|t| t.elapsed().as_secs() >= 1) {
            if let Some(w) = frame.winit_window() {
                crate::window::color_title_bar(w, self.s.display.dark);
            }
            self.title_bar_set = Some(std::time::Instant::now());
        }
    }

    fn shortcuts(&mut self, ctx: &egui::Context) {
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        let (f5, left, right, pgup, pgdn, m, space) = ctx.input(|i| {
            (
                i.key_pressed(egui::Key::F5),
                i.key_pressed(egui::Key::ArrowLeft),
                i.key_pressed(egui::Key::ArrowRight),
                i.key_pressed(egui::Key::PageUp),
                i.key_pressed(egui::Key::PageDown),
                i.key_pressed(egui::Key::M),
                i.key_pressed(egui::Key::Space),
            )
        });
        if f5 || space {
            self.toggle_run();
        }
        if left {
            self.step_channel(-1);
        }
        if right {
            self.step_channel(1);
        }
        if pgup {
            self.step_channel(10);
        }
        if pgdn {
            self.step_channel(-10);
        }
        if m {
            self.s.muted = !self.s.muted;
        }
    }

    fn top_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            let (label, col) = if self.running { ("■  Stop", Color32::from_rgb(190, 50, 50)) } else { ("▶  Start", Color32::from_rgb(40, 140, 70)) };
            if ui.add(egui::Button::new(RichText::new(label).size(16.0).color(Color32::WHITE)).fill(col).min_size(egui::vec2(96.0, 36.0))).clicked() {
                self.toggle_run();
            }
            ui.vertical(|ui| {
                ui.label(RichText::new(self.s.source.kind.name()).strong());
                let info = if self.running && self.sample_rate > 0 { format!("{:.3} Msps", self.sample_rate as f64 / 1e6) } else { "stopped".into() };
                ui.label(RichText::new(info).weak());
            });
            ui.separator();
            // channel frequency
            let freq = self.channel_freq();
            let editable = self.s.mode != Mode::Dab;
            if let Some(nf) = frequency_display(ui, "chan", freq, 32.0, editable) {
                if self.s.mode == Mode::Off {
                    self.s.channel_freq = nf;
                    self.s.source.frequency = nf;
                } else {
                    self.set_channel(nf);
                }
            }
            ui.label(RichText::new("Hz").weak());
            ui.vertical(|ui| {
                let r = ui.add(egui::TextEdit::singleline(&mut self.freq_input).hint_text("Go to…").desired_width(80.0));
                if r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                    if let Some(f) = parse_frequency(&self.freq_input) {
                        if self.s.mode == Mode::Dab {
                            if let Some(c) = model::channel_for_freq(f) {
                                self.set_dab_channel(c.name.to_string());
                            }
                        } else if self.s.mode == Mode::Off {
                            self.s.channel_freq = f;
                            self.s.source.frequency = f;
                        } else {
                            self.set_channel(f);
                        }
                        self.freq_input.clear();
                    }
                }
                if self.s.mode == Mode::Dab {
                    let ch = model::channel_by_name(&self.s.dab_channel);
                    ui.label(RichText::new(format!("DAB channel {}", ch.map(|c| c.name).unwrap_or("-"))).weak());
                } else {
                    ui.label(RichText::new(format!("Step {}", fmt_hz(self.s.step(self.s.mode) as f64))).weak());
                }
            });
            ui.separator();
            // modes: compact buttons; the status line below is clipped to the button row's width
            // so a long description never widens the bar
            ui.vertical(|ui| {
                let row = ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    ui.spacing_mut().button_padding = egui::vec2(5.0, 2.0);
                    // WIFI and BT need 20 Msps at 2.4 GHz: the HackRF (or a recording made with one)
                    let wideband = matches!(self.s.source.kind, SourceKind::HackRf | SourceKind::File);
                    // (CATV too: 8 MHz channels need 20 Msps)
                    for m in Mode::ALL {
                        let sel = self.s.mode == m;
                        let b = egui::Button::selectable(sel, RichText::new(m.name()).size(12.5).strong()).min_size(egui::vec2(0.0, 22.0));
                        let ok = wideband || !matches!(m, Mode::Wifi | Mode::Bt | Mode::Catv) || sel;
                        let r = ui.add_enabled(ok, b).on_hover_text(m.description()).on_disabled_hover_text(format!("{}. Needs the HackRF (2.4 GHz at 20 Msps): choose it on the Source tab.", m.description()));
                        if r.clicked() {
                            self.set_mode(m);
                        }
                    }
                });
                ui.set_max_width(row.response.rect.width());
                // status line under the modes
                let txt = match self.s.mode {
                    Mode::Wfm => {
                        let mut t = if self.fm.stereo { "STEREO".to_string() } else if self.fm.pilot_locked { "pilot (stereo off)".into() } else { "MONO".into() };
                        if let Some(r) = &self.rds {
                            t += &format!("   RDS {}   {}", r.ps.trim(), r.pi.map(|p| format!("PI {p:04X}")).unwrap_or_default());
                        }
                        t
                    }
                    Mode::Dab => self
                        .dab
                        .as_ref()
                        .map(|d| {
                            let svc = d.selected().map(|s| s.label.clone()).unwrap_or_default();
                            format!("{}  {}  {}", if d.sync { "SYNC" } else { "no sync" }, d.ensemble_label, svc)
                        })
                        .unwrap_or_else(|| "DAB+ (start the source)".into()),
                    _ => self.s.mode.description().to_string(),
                };
                ui.add(egui::Label::new(RichText::new(txt).weak()).truncate());
            });
            ui.separator();
            // level meter
            ui.vertical(|ui| {
                let lvl = if matches!(self.s.mode, Mode::Off | Mode::Sa) { self.input_db } else { self.channel_db };
                let frac = ((lvl + 100.0) / 80.0).clamp(0.0, 1.0);
                let col = if self.s.squelch_enabled && !self.squelch_open { Color32::from_rgb(120, 120, 120) } else { Color32::from_rgb(60, 180, 90) };
                ui.add(egui::ProgressBar::new(frac).desired_width(96.0).fill(col).text(format!("{lvl:.1} dB")));
                ui.horizontal(|ui| {
                    ui.spacing_mut().slider_width = 64.0;
                    let mute = if self.s.muted { "🔇" } else { "🔊" };
                    if ui.button(mute).on_hover_text("Mute (M)").clicked() {
                        self.s.muted = !self.s.muted;
                    }
                    ui.add(egui::Slider::new(&mut self.s.volume, 0.0..=1.5).show_value(false)).on_hover_text("Volume");
                });
            });
            ui.separator();
            let rec = self.recording.is_some();
            let rec_label = if rec { RichText::new("⏺ Rec").color(Color32::from_rgb(230, 60, 60)) } else { RichText::new("⏺ Rec") };
            if ui.add(egui::Button::new(rec_label.size(14.0)).min_size(egui::vec2(0.0, 30.0))).on_hover_text("Record IQ or audio (see the Recording tab)").clicked() {
                if rec { self.stop_recording() } else { self.start_recording() }
            }
            if let Some(r) = &self.recording {
                ui.label(format!("{:.1} MB\n{:.0} s", r.bytes as f64 / 1e6, r.seconds));
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.menu_button(RichText::new("⚙").size(20.0), |ui| {
                    ui.checkbox(&mut self.s.show_side_panel, "Settings panel");
                    ui.checkbox(&mut self.s.show_info_panel, "Info panel (RDS / DAB)");
                    ui.checkbox(&mut self.s.display.dark, "Dark theme");
                    ui.add(egui::Slider::new(&mut self.s.display.ui_scale, 0.8..=2.5).text("UI scale"));
                    ui.separator();
                    if ui.button("FM stations (scan and presets)").clicked() {
                        self.show_fm_window = true;
                    }
                    if ui.button("Keyboard and mouse help").clicked() {
                        self.show_help = true;
                    }
                    if ui.button("About").clicked() {
                        self.show_about = true;
                    }
                });
            });
        });
    }

    fn status_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            if let Some(e) = &self.error {
                ui.label(RichText::new(format!("⚠ {e}")).color(Color32::from_rgb(230, 90, 80)));
                if ui.small_button("✕").clicked() {
                    self.error = None;
                }
                ui.separator();
            }
            if self.running {
                ui.label(&self.description);
                ui.separator();
                ui.label(format!("centre {:.4} MHz", self.view.center / 1e6));
                ui.separator();
                ui.label(format!("CPU {:.0}%", self.load * 100.0));
                if self.overflows > 0 {
                    ui.label(
                        RichText::new(format!("{} overflows", self.overflows))
                            .color(Color32::from_rgb(230, 160, 60)),
                    );
                }
            } else {
                ui.label("Stopped");
            }
            ui.separator();
            match (&self.audio_out, &self.audio_error) {
                (Some(a), _) => {
                    ui.label(format!("Audio: {} ({} Hz)", a.device_name, a.device_rate));
                }
                (None, Some(e)) => {
                    ui.label(
                        RichText::new(format!("Audio: {e}")).color(Color32::from_rgb(230, 90, 80)),
                    );
                }
                _ => {}
            }
            if let Some((msg, until)) = self.toast.clone() {
                if self.now() < until {
                    ui.separator();
                    ui.label(RichText::new(msg).color(Color32::from_rgb(120, 200, 255)));
                } else {
                    self.toast = None;
                }
            }
        });
    }

    fn spectrum_area(&mut self, ui: &mut egui::Ui) {
        let dab_label = if self.s.mode == Mode::Dab {
            self.dab
                .as_ref()
                .map(|d| format!("{} {}", self.s.dab_channel, d.ensemble_label))
                .or(Some(self.s.dab_channel.clone()))
        } else {
            None
        };
        let sa = (self.s.mode == Mode::Sa).then(|| self.sa_view());
        let (db_min, db_max) = if self.s.mode == Mode::Sa {
            (self.s.sa.ref_db - 10.0 * self.s.sa.db_div, self.s.sa.ref_db)
        } else {
            (self.s.display.db_min, self.s.display.db_max)
        };
        let p = ViewParams {
            db_min,
            db_max,
            channel: self.channel_freq(),
            mode: self.s.mode,
            width: self.s.width(self.s.mode),
            step: self.s.step(self.s.mode),
            fill: self.s.display.fill_spectrum,
            peak_hold: self.s.display.peak_hold,
            split: self.s.display.split,
            squelch_db: None,
            dab_label,
            sa,
        };
        for a in self.view.show(ui, &p) {
            match a {
                Action::SetChannel(f) => self.set_channel(f),
                Action::StepChannel(n) => self.step_channel(n),
                Action::TuneSource(df) => {
                    if self.s.source.kind != SourceKind::File
                        && !matches!(self.s.mode, Mode::Dab | Mode::Sa)
                    {
                        let nf = (self.s.source.frequency as f64 + df).max(0.0);
                        self.s.source.frequency = nf as u64;
                        if self.s.mode == Mode::Off {
                            self.s.channel_freq = nf as u64;
                        }
                    }
                }
                Action::SetDbRange(lo, hi) => {
                    if self.s.mode == Mode::Sa {
                        self.s.sa.ref_db = hi.clamp(-200.0, 60.0);
                        self.s.sa.db_div = ((hi - lo) / 10.0).clamp(0.5, 30.0);
                    } else {
                        self.s.display.db_min = lo.clamp(-200.0, 50.0);
                        self.s.display.db_max = hi.clamp(lo + 5.0, 60.0);
                    }
                }
                Action::SaCenter(f) => self.s.sa.center = f.round().max(0.0) as u64,
                Action::SaSpan(c, sp) => {
                    self.s.sa.center = c.round().max(0.0) as u64;
                    self.s.sa.span = sp.round().max(100.0) as u64;
                }
                Action::Marker(k, f) => {
                    let m = &mut self.s.sa.markers[k.min(3)];
                    m.on = true;
                    m.track = false;
                    m.freq = f;
                    self.s.sa.active_marker = k.min(3);
                }
            }
        }
    }

    /// Sets the dB range from the latest spectrum: 20th percentile (noise) − 10 dB to the
    /// 99.9th percentile (peaks, ignoring a few outlier bins) + 10 dB.
    /// What the spectrum view draws for SA mode.
    fn sa_view(&mut self) -> crate::ui::spectrum::SaView {
        self.sa_update();
        let c = &self.s.sa;
        let markers = (0..4)
            .filter(|&k| c.markers[k].on)
            .map(|k| (k, c.markers[k].freq, k == c.active_marker))
            .collect();
        let mut bands = Vec::new();
        if let Some((_, _, b)) = self.sa_channel_power() {
            for (i, (a, z)) in b.into_iter().enumerate() {
                let col = if i == 0 {
                    Color32::from_rgba_unmultiplied(90, 200, 120, 40)
                } else {
                    Color32::from_rgba_unmultiplied(230, 180, 70, 30)
                };
                bands.push((a, z, col));
            }
        }
        let limit_line = self.sa_limit().map(|l| l.0).unwrap_or_default();
        let c = &self.s.sa;
        crate::ui::spectrum::SaView {
            detector: c.detector,
            markers,
            active_marker: c.active_marker,
            limit: limit_line,
            db_div: c.db_div,
            unit: self.sa_unit(),
            bands,
            zero_span: if c.span == 0 {
                self.sa_time.clone()
            } else {
                None
            },
            zs_trigger: (c.span == 0 && c.zs_trigger).then_some(c.zs_trig_db),
            center: c.center as f64,
            span: c.span as f64,
        }
    }

    pub fn autoscale(&mut self) {
        if self.s.mode == Mode::Sa {
            self.sa_autoscale();
            return;
        }
        if self.view.latest.is_empty() {
            return;
        }
        let mut v = self.view.latest.clone();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let noise = v[v.len() / 5];
        let peak = v[v.len() - 1 - v.len() / 1000];
        self.s.display.db_min = (noise - 10.0).floor();
        self.s.display.db_max = (peak + 10.0).max(noise + 30.0).ceil();
    }
}

pub fn dirs_home() -> std::path::PathBuf {
    std::env::var_os("USERPROFILE")
        .or_else(|| std::env::var_os("HOME"))
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| ".".into())
}

pub fn fmt_hz(f: f64) -> String {
    if f >= 1e6 {
        format!("{:.3} MHz", f / 1e6)
    } else if f >= 1e3 {
        let k = f / 1e3;
        if (k - k.round()).abs() < 1e-6 {
            format!("{k:.0} kHz")
        } else {
            format!("{k} kHz")
        }
    } else {
        format!("{f:.0} Hz")
    }
}

impl eframe::App for RfaApp {
    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.apply_look(&ctx, frame);
        self.poll_status(&ctx);
        self.shortcuts(&ctx);
        self.check_audio();
        if let Some(t) = self.reconnect_at {
            if self.now() >= t {
                self.reconnect_at = None;
                crate::log_line(&format!(
                    "reconnecting to the source (attempt {})",
                    self.reconnect_tries
                ));
                self.start();
                self.toast(format!(
                    "The SDR stopped; reconnecting (attempt {})…",
                    self.reconnect_tries
                ));
            } else {
                ctx.request_repaint_after(std::time::Duration::from_millis(250));
            }
        }
        self.autosave_settings();
        self.scan_step();
        self.auto_scan_step();
        if self.auto_fm_scan && self.now() >= self.auto_next_at && self.auto_next_at > 0.0 {
            self.auto_fm_scan = false;
            self.auto_next_at = 0.0;
            self.start_fm_scan();
        }
        self.fm_scan_step();
        if self.fm_scan.is_some() || self.auto_fm_scan {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
        }
        if self.auto_next_at < 0.0 && self.scan.is_none() {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
        if self.scan.is_some() || self.auto_scans > 0 {
            ctx.request_repaint_after(std::time::Duration::from_millis(100));
        }

        // minimized (0x0): keep the radio running but don't lay out panels in no space
        let r = ctx.content_rect();
        if r.width() < 200.0 || r.height() < 150.0 {
            return;
        }
        egui::Panel::top("top")
            .frame(
                egui::Frame::side_top_panel(ui.style())
                    .inner_margin(egui::Margin::symmetric(10, 8)),
            )
            .show(ui, |ui| self.top_bar(ui));
        egui::Panel::bottom("status").show(ui, |ui| self.status_bar(ui));
        if self.s.show_side_panel {
            egui::Panel::left("side")
                .default_size(340.0)
                .min_size(260.0)
                .show(ui, |ui| self.side_panel(ui));
        }
        let info_wanted = self.s.show_info_panel
            && matches!(
                self.s.mode,
                Mode::Wfm | Mode::Dab | Mode::Lab | Mode::Sa | Mode::Wifi | Mode::Bt | Mode::Catv
            );
        self.lab_follow();
        if info_wanted {
            if matches!(self.s.mode, Mode::Wifi | Mode::Bt) {
                // wider tables: a panel of its own (egui remembers each panel's width by id)
                egui::Panel::right("info-wireless")
                    .default_size(640.0)
                    .min_size(420.0)
                    .show(ui, |ui| self.info_panel(ui));
            } else if self.s.mode == Mode::Catv {
                egui::Panel::right("info-catv")
                    .default_size(660.0)
                    .min_size(460.0)
                    .show(ui, |ui| self.info_panel(ui));
            } else if self.s.mode == Mode::Sa {
                egui::Panel::right("info-sa")
                    .default_size(430.0)
                    .min_size(340.0)
                    .show(ui, |ui| self.info_panel(ui));
            } else {
                egui::Panel::right("info")
                    .default_size(400.0)
                    .min_size(300.0)
                    .show(ui, |ui| self.info_panel(ui));
            }
        }
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ui, |ui| self.spectrum_area(ui));

        self.windows(&ctx);
        self.sync_engine(false);
        ctx.request_repaint_after(std::time::Duration::from_millis(100));
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        eframe::set_value(storage, "settings", &self.s);
        self.next_settings_check = 0.0;
        self.autosave_settings();
    }

    fn on_exit(&mut self) {
        self.engine.send(Cmd::Stop);
        std::thread::sleep(std::time::Duration::from_millis(150));
    }
}

/// Appends a line to %APPDATA%\\RFAnalyzer\\dab_scan_log.txt (scan diagnostics).
fn scan_log_line(line: &str) {
    use std::io::Write;
    let Some(dir) = crate::config_dir() else {
        return;
    };
    let _ = std::fs::create_dir_all(&dir);
    if let Ok(mut f) = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(dir.join("dab_scan_log.txt"))
    {
        let _ = writeln!(f, "{} {}", chrono::Local::now().format("%H:%M:%S"), line);
    }
}
