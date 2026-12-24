//! Persistent settings, saved to %APPDATA%\RFAnalyzer\settings.json whenever they change
//! (see `RfaApp::autosave_settings`).
//!
//! All structs derive serde's Serialize/Deserialize and most carry `#[serde(default)]`: a
//! field missing from an older settings file takes its `Default` value instead of failing the
//! whole load, so new options can be added freely. The enums are stored by variant name.

use serde::{Deserialize, Serialize};

/// Demodulation mode. Each mode's fixed parameters (rate, width limits, tuning steps) are
/// methods here, so adding a mode means adding a variant and filling in each `match`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Hash)]
pub enum Mode {
    Off,
    Am,
    Nfm,
    Wfm,
    Lsb,
    Usb,
    Cw,
    Dab,
    /// Test-signal analysis: FSK/OOK/ASK/Morse decoder, frequency trace, eye diagram
    Lab,
    /// Spectrum analyser: centre/span, RBW/VBW, zoom FFT, swept spans, markers, traces
    Sa,
    /// 2.4 GHz Wi-Fi: 802.11b beacons/probes, OFDM bursts, channel occupancy (HackRF, 20 MS/s)
    Wifi,
    /// Bluetooth Low Energy advertising on channels 37/38/39 (HackRF, 20 MS/s)
    Bt,
    /// Cable TV: sweep, DVB-C / DOCSIS carriers, QAM lock and transport stream (HackRF, 20 MS/s)
    Catv,
}

impl Mode {
    pub const ALL: [Mode; 13] = [
        Mode::Off,
        Mode::Am,
        Mode::Nfm,
        Mode::Wfm,
        Mode::Lsb,
        Mode::Usb,
        Mode::Cw,
        Mode::Dab,
        Mode::Lab,
        Mode::Sa,
        Mode::Wifi,
        Mode::Bt,
        Mode::Catv,
    ];
    /// What the Wi-Fi / Bluetooth decoder receives in this mode, if anything.
    pub fn wireless(self) -> Option<crate::wireless::Mode> {
        match self {
            Mode::Wifi => Some(crate::wireless::Mode::Wifi),
            Mode::Bt => Some(crate::wireless::Mode::Bt),
            _ => None,
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            Mode::Off => "OFF",
            Mode::Am => "AM",
            Mode::Nfm => "NFM",
            Mode::Wfm => "WFM",
            Mode::Lsb => "LSB",
            Mode::Usb => "USB",
            Mode::Cw => "CW",
            Mode::Dab => "DAB+",
            Mode::Lab => "LAB",
            Mode::Sa => "SA",
            Mode::Wifi => "WIFI",
            Mode::Bt => "BT",
            Mode::Catv => "CATV",
        }
    }
    pub fn description(self) -> &'static str {
        match self {
            Mode::Off => "Spectrum and waterfall only",
            Mode::Am => "Amplitude modulation: aviation, CB, shortwave broadcast",
            Mode::Nfm => "Narrow FM: PMR, ham repeaters",
            Mode::Wfm => "Wide FM: broadcast radio, stereo and RDS",
            Mode::Lsb => "Lower sideband: HF voice below 10 MHz",
            Mode::Usb => "Upper sideband: HF/VHF voice above 10 MHz",
            Mode::Cw => "Continuous wave: Morse code",
            Mode::Dab => "DAB/DAB+ digital radio (Band III)",
            Mode::Lab => "Test signals: FSK/OOK/ASK/Morse decoder, frequency trace, eye diagram",
            Mode::Sa => {
                "Spectrum analyser: centre/span, RBW/VBW, swept spans, markers, traces, zero span"
            }
            Mode::Wifi => {
                "Wi-Fi 2.4 and 5 GHz: networks, devices, channel occupancy, packet timing (HackRF)"
            }
            Mode::Bt => {
                "Bluetooth: devices nearby and classic connections (HackRF)"
            }
            Mode::Catv => {
                "Cable TV: sweep, DVB-C and DOCSIS carriers, QAM constellation, MER, services (HackRF)"
            }
        }
    }
    /// Demodulator input rate.
    pub fn baseband_rate(self) -> u32 {
        match self {
            Mode::Off | Mode::Sa => 48_000,
            Mode::Am | Mode::Nfm | Mode::Lsb | Mode::Usb => 96_000,
            Mode::Wfm => 192_000,
            Mode::Cw => 48_000,
            Mode::Dab => 2_048_000,
            Mode::Lab => 192_000,
            Mode::Wifi | Mode::Bt | Mode::Catv => 20_000_000,
        }
    }
    pub fn width_range(self) -> (u32, u32) {
        match self {
            Mode::Off => (0, 50_000),
            Mode::Sa => (0, 0),
            Mode::Am => (3_000, 20_000),
            Mode::Nfm => (5_000, 25_000),
            Mode::Wfm => (30_000, 95_000),
            Mode::Lsb | Mode::Usb => (1_500, 5_000),
            Mode::Cw => (100, 600),
            Mode::Dab => (768_000, 768_000),
            Mode::Lab => (1_000, 90_000),
            Mode::Wifi => (10_000_000, 10_000_000),
            Mode::Bt => (1_000_000, 1_000_000),
            Mode::Catv => (4_000_000, 4_000_000),
        }
    }
    pub fn default_width(self) -> u32 {
        match self {
            Mode::Off | Mode::Sa => 0,
            Mode::Am => 10_000,
            Mode::Nfm => 12_500,
            Mode::Wfm => 95_000,
            Mode::Lsb | Mode::Usb => 2_800,
            Mode::Cw => 200,
            Mode::Dab => 768_000,
            Mode::Lab => 40_000,
            Mode::Wifi => 10_000_000,
            Mode::Bt => 1_000_000,
            Mode::Catv => 4_000_000,
        }
    }
    pub fn tune_steps(self) -> &'static [u32] {
        match self {
            Mode::Off => &[1_000, 10_000, 100_000],
            Mode::Sa => &[1_000, 10_000, 100_000, 1_000_000],
            Mode::Am => &[100, 1_000, 5_000, 9_000, 10_000],
            Mode::Nfm => &[100, 250, 500, 1_000, 6_250, 12_500, 25_000],
            Mode::Wfm => &[10_000, 50_000, 100_000, 200_000],
            Mode::Lsb | Mode::Usb => &[10, 50, 100, 500, 1_000],
            Mode::Cw => &[10, 20, 50, 100, 500],
            Mode::Dab => &[1_000, 8_000, 16_000],
            Mode::Lab => &[100, 1_000, 5_000, 12_500, 25_000, 100_000],
            Mode::Wifi => &[5_000_000],
            Mode::Bt => &[24_000_000],
            Mode::Catv => &[250_000, 1_000_000, 8_000_000],
        }
    }
    pub fn default_step(self) -> u32 {
        match self {
            Mode::Off => 10_000,
            Mode::Sa => 100_000,
            Mode::Am => 1_000,
            Mode::Nfm => 12_500,
            Mode::Wfm => 100_000,
            Mode::Lsb | Mode::Usb => 100,
            Mode::Cw => 50,
            Mode::Dab => 16_000,
            Mode::Lab => 1_000,
            Mode::Wifi => 5_000_000,
            Mode::Bt => 24_000_000,
            Mode::Catv => 8_000_000,
        }
    }
    /// The channel's extent relative to the channel frequency, for the spectrum overlay
    /// (and for the channel power measurement in the engine).
    pub fn passband(self, width: u32) -> (f64, f64) {
        let w = width as f64;
        match self {
            Mode::Off | Mode::Sa => (0.0, 0.0),
            Mode::Am | Mode::Nfm | Mode::Wfm | Mode::Dab | Mode::Lab | Mode::Wifi | Mode::Bt | Mode::Catv => {
                (-w, w)
            }
            Mode::Lsb => (-w, 0.0),
            Mode::Usb => (0.0, w),
            Mode::Cw => (-w / 2.0, w / 2.0),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SourceKind {
    RtlSdr,
    HackRf,
    RtlTcp,
    File,
}

impl SourceKind {
    pub const ALL: [SourceKind; 4] = [
        SourceKind::RtlSdr,
        SourceKind::HackRf,
        SourceKind::RtlTcp,
        SourceKind::File,
    ];
    pub fn name(self) -> &'static str {
        match self {
            SourceKind::RtlSdr => "RTL-SDR",
            SourceKind::HackRf => "HackRF",
            SourceKind::RtlTcp => "rtl_tcp (network)",
            SourceKind::File => "IQ file",
        }
    }
    pub fn sample_rates(self) -> &'static [u32] {
        match self {
            SourceKind::RtlSdr | SourceKind::RtlTcp => &[
                1_000_000, 1_024_000, 1_400_000, 1_800_000, 2_000_000, 2_048_000, 2_400_000,
                2_560_000, 2_880_000, 3_200_000,
            ],
            SourceKind::HackRf => &[
                2_000_000, 2_048_000, 4_000_000, 6_000_000, 8_000_000, 10_000_000, 12_500_000,
                16_000_000, 20_000_000,
            ],
            SourceKind::File => &[],
        }
    }
    pub fn default_rate(self) -> u32 {
        match self {
            SourceKind::HackRf => 8_000_000,
            _ => 2_400_000,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum FileFormat {
    Cu8,
    Cs8,
    Cs16,
    Cf32,
}

impl FileFormat {
    pub const ALL: [FileFormat; 4] = [
        FileFormat::Cu8,
        FileFormat::Cs8,
        FileFormat::Cs16,
        FileFormat::Cf32,
    ];
    pub fn name(self) -> &'static str {
        match self {
            FileFormat::Cu8 => "8-bit unsigned (RTL-SDR, .cu8)",
            FileFormat::Cs8 => "8-bit signed (HackRF, .cs8)",
            FileFormat::Cs16 => "16-bit signed (.cs16)",
            FileFormat::Cf32 => "32-bit float (.cf32)",
        }
    }
    pub fn ext(self) -> &'static str {
        match self {
            FileFormat::Cu8 => "cu8",
            FileFormat::Cs8 => "cs8",
            FileFormat::Cs16 => "cs16",
            FileFormat::Cf32 => "cf32",
        }
    }
    pub fn bytes_per_sample(self) -> usize {
        match self {
            FileFormat::Cu8 | FileFormat::Cs8 => 2,
            FileFormat::Cs16 => 4,
            FileFormat::Cf32 => 8,
        }
    }
    pub fn from_ext(ext: &str) -> Option<Self> {
        match ext.to_ascii_lowercase().as_str() {
            "cu8" | "raw" | "bin" => Some(FileFormat::Cu8),
            "cs8" | "iq" => Some(FileFormat::Cs8),
            "cs16" => Some(FileFormat::Cs16),
            "cf32" | "fc32" => Some(FileFormat::Cf32),
            _ => None,
        }
    }
}

/// Everything about the input. Sent to the engine as a whole (`Cmd::Start` / `Cmd::Source`);
/// each source compares it with the previous one and applies only the differences.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SourceConfig {
    pub kind: SourceKind,
    /// Centre frequency as displayed (Hz, including `freq_offset`); see `source::hw_freq`.
    pub frequency: u64,
    pub sample_rate: u32,
    /// Added to the displayed frequency (up/down converter), Hz
    pub freq_offset: i64,
    pub ppm: i32,
    // RTL-SDR
    pub rtl_device_index: u32,
    pub rtl_agc: bool,
    pub rtl_manual_gain: bool,
    /// tenths of dB
    pub rtl_gain: i32,
    pub rtl_bias_tee: bool,
    /// 0 off, 1 I, 2 Q
    pub rtl_direct_sampling: u32,
    /// small USB transfers (8 ms instead of 50 ms) for fast retuning: SA sweeps
    pub low_latency: bool,
    // HackRF: RF amp on/off (+14 dB), LNA 0-40 dB in 8 dB steps, VGA 0-62 dB in 2 dB steps
    pub hackrf_amp: bool,
    pub hackrf_lna: u32,
    pub hackrf_vga: u32,
    pub hackrf_bias_tee: bool,
    // rtl_tcp
    pub tcp_host: String,
    pub tcp_port: u16,
    // file
    pub file_path: String,
    pub file_format: FileFormat,
    pub file_rate: u32,
    pub file_frequency: u64,
    pub file_repeat: bool,
}

impl Default for SourceConfig {
    fn default() -> Self {
        Self {
            kind: SourceKind::RtlSdr,
            frequency: 97_000_000,
            sample_rate: 2_400_000,
            freq_offset: 0,
            ppm: 0,
            rtl_device_index: 0,
            rtl_agc: false,
            rtl_manual_gain: true,
            rtl_gain: 340,
            rtl_bias_tee: false,
            rtl_direct_sampling: 0,
            low_latency: false,
            hackrf_amp: true,
            hackrf_lna: 24,
            hackrf_vga: 40,
            hackrf_bias_tee: false,
            tcp_host: "127.0.0.1".into(),
            tcp_port: 1234,
            file_path: String::new(),
            file_format: FileFormat::Cu8,
            file_rate: 2_400_000,
            file_frequency: 100_000_000,
            file_repeat: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ColorMap {
    Gqrx,
    Jet,
    Turbo,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DisplayConfig {
    pub fft_size: usize,
    pub averaging: usize,
    pub frame_rate: u32,
    pub db_min: f32,
    pub db_max: f32,
    pub colormap: ColorMap,
    pub peak_hold: bool,
    pub fill_spectrum: bool,
    /// Fraction of the plot area given to the spectrum (rest is waterfall)
    pub split: f32,
    pub ui_scale: f32,
    pub dark: bool,
}

impl Default for DisplayConfig {
    fn default() -> Self {
        Self {
            fft_size: 8192,
            averaging: 3,
            frame_rate: 30,
            db_min: -110.0,
            db_max: -20.0,
            colormap: ColorMap::Gqrx,
            peak_hold: false,
            fill_spectrum: true,
            split: 0.4,
            ui_scale: 1.25,
            dark: true,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Bookmark {
    pub name: String,
    pub frequency: u64,
    pub mode: Mode,
    pub width: u32,
    #[serde(default)]
    pub notes: String,
}

/// The whole persisted state. The UI edits `RfaApp::s` directly; changes reach the engine
/// through `RfaApp`'s helpers and are saved by comparing against the last saved copy.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub source: SourceConfig,
    pub display: DisplayConfig,
    pub mode: Mode,
    /// Channel frequency (Hz, as displayed, i.e. including the converter offset)
    pub channel_freq: u64,
    /// Per-mode channel width and tuning step, keyed by `Mode::name()` ("WFM" → 95000).
    /// Accessed through `width()` / `step()`, which fall back to the mode's default.
    pub widths: std::collections::HashMap<String, u32>,
    pub steps: std::collections::HashMap<String, u32>,
    pub volume: f32,
    pub muted: bool,
    pub squelch_enabled: bool,
    pub squelch_db: f32,
    pub wfm_stereo: bool,
    pub deemphasis_us: f32,
    pub rds_enabled: bool,
    pub audio_device: String,
    pub record_dir: String,
    pub record_only_squelch: bool,
    pub record_stop_mb: u32,
    pub record_stop_sec: u32,
    pub bookmarks: Vec<Bookmark>,
    pub dab_channel: String,
    /// Ensemble key ("e<id>" / "f<kHz>") → last service played there.
    pub dab_last_service: std::collections::HashMap<String, u32>,
    /// Ensembles found by the last DAB scan.
    pub dab_ensembles: Vec<crate::dab::model::SavedEnsemble>,
    /// DAB scan: seconds to wait for sync on each channel before "no signal" (2–20).
    pub dab_scan_dwell_s: f32,
    /// Stations found by the last FM scan, in frequency order.
    pub fm_presets: Vec<crate::fmscan::FmPreset>,
    pub fm_scan: crate::fmscan::FmScanConfig,
    pub show_side_panel: bool,
    pub show_info_panel: bool,
    /// LAB mode (test-signal analysis) and the ADF Lab link
    pub lab: LabConfig,
    /// WIFI and BT modes
    pub wireless: WirelessConfig,
    /// SA mode
    pub sa: SaConfig,
    /// CATV mode
    pub catv: CatvConfig,
}

/// Settings for the CATV mode. The HackRF gains are kept apart from the other modes' gains:
/// cable levels are much higher than antenna levels, so the mode starts low (amp off).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CatvConfig {
    /// sweep range, MHz
    pub start_mhz: f64,
    pub stop_mhz: f64,
    /// keep sweeping (and averaging) instead of one sweep
    pub continuous: bool,
    pub hackrf_amp: bool,
    pub hackrf_lna: u32,
    pub hackrf_vga: u32,
    /// channel last locked, Hz
    pub lock_freq: u64,
    /// table filter: show only QAM channels
    pub only_qam: bool,
    /// the source settings before entering CATV (rate, frequency, amp, LNA, VGA), put back on
    /// leaving; persisted so that quitting in CATV mode doesn't lose them
    pub restore: Option<(u32, u64, bool, u32, u32)>,
}

impl Default for CatvConfig {
    fn default() -> Self {
        Self {
            start_mhz: 100.0,
            stop_mhz: 1000.0,
            continuous: false,
            hackrf_amp: false,
            hackrf_lna: 16,
            hackrf_vga: 16,
            lock_freq: 0,
            only_qam: false,
            restore: None,
        }
    }
}

/// How a trace is updated from new spectra.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum TraceMode {
    Off,
    /// each new spectrum replaces the trace
    Clear,
    MaxHold,
    MinHold,
    /// running average (power) of the spectra since the last clear
    Average,
    /// frozen: kept as it is
    View,
    /// trace 1 − trace 2 (trace 3 only), drawn around the middle graticule line = 0 dB
    Diff,
}
impl TraceMode {
    pub const ALL: [TraceMode; 6] = [
        TraceMode::Clear,
        TraceMode::MaxHold,
        TraceMode::MinHold,
        TraceMode::Average,
        TraceMode::View,
        TraceMode::Off,
    ];
    pub fn name(self) -> &'static str {
        match self {
            TraceMode::Off => "Off",
            TraceMode::Clear => "Clear/write",
            TraceMode::MaxHold => "Max hold",
            TraceMode::MinHold => "Min hold",
            TraceMode::Average => "Average",
            TraceMode::View => "View (freeze)",
            TraceMode::Diff => "T1 − T2",
        }
    }
}

/// How the bins under one screen column become one plotted point.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Detector {
    Peak,
    Sample,
    Average,
    NegPeak,
}
impl Detector {
    pub const ALL: [Detector; 4] = [
        Detector::Peak,
        Detector::Sample,
        Detector::Average,
        Detector::NegPeak,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Detector::Peak => "Peak",
            Detector::Sample => "Sample",
            Detector::Average => "Average (RMS)",
            Detector::NegPeak => "Negative peak",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum MarkerKind {
    Normal,
    /// relative to marker 1
    Delta,
    /// noise density, dB/Hz
    Noise,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SaMarker {
    pub on: bool,
    pub freq: f64,
    pub kind: MarkerKind,
    /// follow the highest peak on every update
    pub track: bool,
    /// frequency counter: report the interpolated frequency of the signal under the marker
    #[serde(default)]
    pub count: bool,
}
impl Default for SaMarker {
    fn default() -> Self {
        Self {
            on: false,
            freq: 0.0,
            kind: MarkerKind::Normal,
            track: false,
            count: false,
        }
    }
}

/// Settings for SA (spectrum analyser) mode.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SaConfig {
    pub center: u64,
    /// Hz, 0 = zero span
    pub span: u64,
    pub rbw_auto: bool,
    pub rbw: u32,
    /// RBW/VBW ratio = spectra averaged per update
    pub vbw_ratio: u32,
    pub ref_db: f32,
    pub db_div: f32,
    pub detector: Detector,
    pub traces: [TraceMode; 3],
    pub dc_notch: bool,
    /// calibration: dBFS + cal_db = dBm (valid for the gain it was measured at)
    pub cal_on: bool,
    pub cal_db: f32,
    pub cal_gain: String,
    /// known signal for the calibration: generator level and attenuation in between
    pub cal_level_dbm: f32,
    pub cal_atten_db: f32,
    pub markers: [SaMarker; 4],
    pub active_marker: usize,
    pub limit_on: bool,
    pub limit_db: f32,
    /// a mask (points "offset kHz : dB", relative to the centre) instead of a flat line
    pub mask_on: bool,
    pub mask_text: String,
    /// mask levels relative to the highest peak (dBc) rather than absolute
    pub mask_dbc: bool,
    pub chpow_on: bool,
    pub chpow_bw: u32,
    /// adjacent-channel spacing for ACPR, 0 = off
    pub acp_spacing: u32,
    /// zero span: trace time (ms), video trigger
    pub zs_ms: f32,
    pub zs_trigger: bool,
    pub zs_trig_db: f32,
    /// choose the sample rate from the span (low for narrow spans, the fastest for sweeps)
    pub auto_rate: bool,
}
impl Default for SaConfig {
    fn default() -> Self {
        Self {
            center: 0,
            span: 1_000_000,
            rbw_auto: true,
            rbw: 1_000,
            vbw_ratio: 1,
            ref_db: -10.0,
            db_div: 10.0,
            detector: Detector::Peak,
            traces: [TraceMode::Clear, TraceMode::Off, TraceMode::Off],
            dc_notch: true,
            cal_on: false,
            cal_db: 0.0,
            cal_gain: String::new(),
            cal_level_dbm: -4.0,
            cal_atten_db: 20.0,
            markers: Default::default(),
            active_marker: 0,
            limit_on: false,
            limit_db: -40.0,
            mask_on: false,
            mask_text: "-50:-60, -12.5:-60, -12.5:-25, -6.25:-25, -6.25:0, 6.25:0, 6.25:-25, 12.5:-25, 12.5:-60, 50:-60".into(),
            mask_dbc: true,
            chpow_on: false,
            chpow_bw: 25_000,
            acp_spacing: 0,
            zs_ms: 20.0,
            zs_trigger: false,
            zs_trig_db: -40.0,
            auto_rate: true,
        }
    }
}

/// RBW for a span when RBW is automatic: about span/600, on a 1-3-10 grid.
pub fn auto_rbw(span: f64) -> u32 {
    let raw = (span / 600.0).max(1.0);
    let e = raw.log10().floor();
    let b = 10f64.powf(e);
    let m = raw / b;
    let k = if m >= 3.0 { 3.0 } else { 1.0 };
    (k * b) as u32
}

/// Settings for the WIFI and BT modes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WirelessConfig {
    /// Wi-Fi channel 1–13
    pub wifi_channel: u8,
    /// 5 GHz band instead of 2.4 GHz, and the channel used there (36–165)
    pub wifi_band5: bool,
    pub wifi_channel5: u8,
    pub wifi_scan: bool,
    pub wifi_dwell_ms: u32,
    /// burst detector threshold above the noise floor, dB
    pub threshold_db: f32,
    /// BT mode: BLE advertising channel 37/38/39, 0 = cycle through all three; or classic
    /// Bluetooth, see [`crate::wireless::CLASSIC_CYCLE`]
    pub ble_channel: u8,
    pub ble_dwell_ms: u32,
    /// width of the Wi-Fi packet timing strip, ms
    pub timing_ms: u32,
}
impl Default for WirelessConfig {
    fn default() -> Self {
        Self {
            wifi_channel: 6,
            wifi_band5: false,
            wifi_channel5: 36,
            wifi_scan: false,
            wifi_dwell_ms: 400,
            threshold_db: 6.0,
            ble_channel: 37,
            ble_dwell_ms: 2000,
            timing_ms: 100,
        }
    }
}

/// Settings for LAB mode and the link to an ADF Lab transmitter.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LabConfig {
    pub modulation: crate::dsp::lab::LabMod,
    pub baud: f32,
    pub baud_auto: bool,
    /// trace window, seconds
    pub window_s: f32,
    pub trigger: bool,
    /// poll an ADF Lab transmitter for its settings (http://host/api/rf)
    pub link: bool,
    pub link_host: String,
    /// follow the transmitter: copy its modulation/rate and keep the channel on its frequency
    pub follow: bool,
}
impl Default for LabConfig {
    fn default() -> Self {
        Self {
            modulation: Default::default(),
            baud: 100.0,
            baud_auto: false,
            window_s: 0.2,
            trigger: true,
            link: false,
            link_host: "adflab.local".into(),
            follow: true,
        }
    }
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            source: SourceConfig::default(),
            display: DisplayConfig::default(),
            mode: Mode::Wfm,
            channel_freq: 97_000_000,
            widths: Default::default(),
            steps: Default::default(),
            volume: 0.7,
            muted: false,
            squelch_enabled: false,
            squelch_db: -80.0,
            wfm_stereo: true,
            deemphasis_us: 50.0,
            rds_enabled: true,
            audio_device: String::new(),
            record_dir: String::new(),
            record_only_squelch: false,
            record_stop_mb: 0,
            record_stop_sec: 0,
            bookmarks: Vec::new(),
            dab_channel: "12C".into(),
            dab_last_service: Default::default(),
            dab_ensembles: Vec::new(),
            dab_scan_dwell_s: 5.0,
            fm_presets: Vec::new(),
            fm_scan: Default::default(),
            show_side_panel: true,
            show_info_panel: true,
            lab: LabConfig::default(),
            wireless: WirelessConfig::default(),
            catv: CatvConfig::default(),
            sa: SaConfig::default(),
        }
    }
}

impl Settings {
    pub fn width(&self, mode: Mode) -> u32 {
        let (lo, hi) = mode.width_range();
        self.widths
            .get(mode.name())
            .copied()
            .unwrap_or(mode.default_width())
            .clamp(lo, hi)
    }
    pub fn set_width(&mut self, mode: Mode, w: u32) {
        let (lo, hi) = mode.width_range();
        self.widths.insert(mode.name().into(), w.clamp(lo, hi));
    }
    pub fn step(&self, mode: Mode) -> u32 {
        self.steps
            .get(mode.name())
            .copied()
            .unwrap_or(mode.default_step())
    }
    pub fn set_step(&mut self, mode: Mode, s: u32) {
        self.steps.insert(mode.name().into(), s);
    }
}
