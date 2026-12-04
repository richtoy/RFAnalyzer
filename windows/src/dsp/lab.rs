//! "Lab" analyser for simple digital test signals, such as the ones ADF Lab sends:
//! 2-FSK, 4-FSK, OOK, 4-ASK frames and CW Morse.
//!
//! Input: complex baseband centred on the channel at `rate` (192 kHz, see `Mode::Lab`).
//!
//! ```text
//!  IQ ─▶ channel low-pass ─▶ instantaneous frequency f(t) = arg(x·x*₋₁)·rate/2π   (FSK)
//!                         └▶ envelope |x| in dB                                   (OOK/ASK/Morse)
//!     ─▶ burst detector (envelope vs. tracked noise floor)
//!     ─▶ decision variable d(t) (f or dB) ─▶ boxcar (½ symbol) ─▶ slicer + clock recovery
//!     ─▶ symbols ─▶ bits ─▶ frame sync 0x2DD4 ─▶ length, payload, CRC-16/CCITT-FALSE
//! ```
//!
//! Frame format (ADF Lab): AA AA AA AA | 2D D4 | len | payload | CRC-16 over len+payload,
//! MSB first. 4-level schemes carry Gray-coded dibits: levels low→high = 00, 01, 11, 10.
//!
//! The analyser also keeps what the UI plots: frequency and amplitude traces (optionally
//! triggered on burst start), an eye diagram, a histogram of symbol-centre values, and
//! measurements (carrier offset, tone levels, estimated symbol rate, SNR). Everything the UI
//! needs is copied into [`LabStatus`].

use super::C32;
use super::filters::{DecimFirC, design_lowpass};
use std::collections::VecDeque;
use std::f32::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize, Default)]
pub enum LabMod {
    #[default]
    Fsk2,
    Fsk4,
    Ook,
    Ask4,
    Morse,
}
impl LabMod {
    pub const ALL: [LabMod; 5] = [
        LabMod::Fsk2,
        LabMod::Fsk4,
        LabMod::Ook,
        LabMod::Ask4,
        LabMod::Morse,
    ];
    pub fn name(self) -> &'static str {
        match self {
            LabMod::Fsk2 => "2-FSK",
            LabMod::Fsk4 => "4-FSK",
            LabMod::Ook => "OOK",
            LabMod::Ask4 => "4-ASK",
            LabMod::Morse => "Morse (CW)",
        }
    }
    fn levels(self) -> usize {
        match self {
            LabMod::Fsk4 | LabMod::Ask4 => 4,
            _ => 2,
        }
    }
    fn uses_freq(self) -> bool {
        matches!(self, LabMod::Fsk2 | LabMod::Fsk4)
    }
}

/// Settings from the UI.
#[derive(Clone, Debug, PartialEq)]
pub struct LabParams {
    pub modulation: LabMod,
    /// symbols per second (used unless `baud_auto`)
    pub baud: f32,
    pub baud_auto: bool,
    /// trace window length, seconds
    pub window_s: f32,
    /// freeze the traces at the start of each burst (like a scope trigger)
    pub trigger: bool,
    /// one-sided channel width, Hz
    pub width: u32,
}

/// One decoded frame.
#[derive(Clone, Debug)]
pub struct LabFrame {
    pub text: String,
    pub bytes: Vec<u8>,
    pub crc_ok: bool,
    /// seconds since the analyser started
    pub t: f64,
}

/// Snapshot for the UI.
#[derive(Clone, Debug, Default)]
pub struct LabStatus {
    pub serial: u64,
    pub modulation: LabMod,
    /// frequency trace (Hz from the channel centre) and amplitude trace (dB)
    pub trace_f: Vec<f32>,
    pub trace_a: Vec<f32>,
    /// seconds per trace point
    pub trace_dt: f32,
    /// index of the trigger point in the traces
    pub trace_trig: Option<usize>,
    /// eye diagram: each entry is 2 symbol periods of the filtered decision variable
    pub eye: Vec<Vec<f32>>,
    /// slicer thresholds and estimated level centres, same units as the decision variable
    pub thresholds: Vec<f32>,
    pub levels: Vec<f32>,
    /// unit of the decision variable: "Hz" or "dB"
    pub unit: &'static str,
    /// histogram of symbol-centre values over `hist_lo..hist_hi`
    pub hist: Vec<u32>,
    pub hist_lo: f32,
    pub hist_hi: f32,
    pub frames: Vec<LabFrame>,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub bursts: u64,
    pub symbols: u64,
    pub in_burst: bool,
    /// measured carrier offset from the channel centre (mean frequency over the last burst)
    pub offset_hz: f32,
    pub baud_est: f32,
    /// tone spacing (FSK) estimated from the level centres
    pub spacing_hz: f32,
    pub signal_db: f32,
    pub noise_db: f32,
    pub last_burst_ms: f32,
    pub bits: String,
    pub morse: String,
    pub morse_wpm: f32,
}

const TRACE_RATE_DIV: usize = 8; // trace points are averages of 8 input samples
const TRACE_SECONDS: f32 = 2.5; // history kept for the traces
const EYE_POINTS: usize = 64;
const EYE_KEEP: usize = 160;
const HIST_BINS: usize = 64;

/// Frame assembler: hunts for the sync word, then collects len + payload + CRC.
#[derive(Default)]
struct Framer {
    shift: u32,
    state: u8, // 0 hunt, 1 len, 2 body
    len: usize,
    cur: u8,
    nbits: u8,
    buf: Vec<u8>,
}

pub fn crc16_ccitt_false(d: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in d {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

impl Framer {
    fn reset(&mut self) {
        *self = Framer::default();
    }
    /// Feeds one bit; returns a finished frame (bytes = len + payload + crc) if one completed.
    fn bit(&mut self, b: u8) -> Option<(Vec<u8>, bool)> {
        match self.state {
            0 => {
                self.shift = (self.shift << 1) | b as u32;
                // preamble tail (at least 8 bits of 1010...) + sync word
                if self.shift & 0xFF_FFFF == 0xAA_2DD4
                    || self.shift & 0xFFFF == 0x2DD4 && (self.shift >> 16) & 0xF == 0xA
                {
                    self.state = 1;
                    self.cur = 0;
                    self.nbits = 0;
                    self.buf.clear();
                }
                None
            }
            _ => {
                self.cur = (self.cur << 1) | b;
                self.nbits += 1;
                if self.nbits < 8 {
                    return None;
                }
                let byte = self.cur;
                self.cur = 0;
                self.nbits = 0;
                self.buf.push(byte);
                if self.state == 1 {
                    self.len = byte as usize;
                    self.state = 2;
                    return None;
                }
                if self.buf.len() == 1 + self.len + 2 {
                    let n = self.buf.len();
                    let crc = ((self.buf[n - 2] as u16) << 8) | self.buf[n - 1] as u16;
                    let ok = crc16_ccitt_false(&self.buf[..n - 2]) == crc;
                    let out = std::mem::take(&mut self.buf);
                    self.state = 0;
                    self.shift = 0;
                    return Some((out, ok));
                }
                None
            }
        }
    }
}

/// Morse timing decoder working on keyed on/off durations.
#[derive(Default)]
struct MorseDec {
    dot: f32,    // estimated dot length, seconds
    sym: String, // dits/dahs of the current character
    text: String,
    on: bool,
    run: f32, // length of the current on/off run, s
    flushed: bool,
}

fn morse_char(s: &str) -> char {
    const T: [(&str, char); 44] = [
        (".-", 'A'),
        ("-...", 'B'),
        ("-.-.", 'C'),
        ("-..", 'D'),
        (".", 'E'),
        ("..-.", 'F'),
        ("--.", 'G'),
        ("....", 'H'),
        ("..", 'I'),
        (".---", 'J'),
        ("-.-", 'K'),
        (".-..", 'L'),
        ("--", 'M'),
        ("-.", 'N'),
        ("---", 'O'),
        (".--.", 'P'),
        ("--.-", 'Q'),
        (".-.", 'R'),
        ("...", 'S'),
        ("-", 'T'),
        ("..-", 'U'),
        ("...-", 'V'),
        (".--", 'W'),
        ("-..-", 'X'),
        ("-.--", 'Y'),
        ("--..", 'Z'),
        ("-----", '0'),
        (".----", '1'),
        ("..---", '2'),
        ("...--", '3'),
        ("....-", '4'),
        (".....", '5'),
        ("-....", '6'),
        ("--...", '7'),
        ("---..", '8'),
        ("----.", '9'),
        ("-..-.", '/'),
        ("..--..", '?'),
        (".-.-.-", '.'),
        ("--..--", ','),
        ("-...-", '='),
        (".-.-.", '+'),
        ("-....-", '-'),
        ("---...", ':'),
    ];
    T.iter()
        .find(|(k, _)| *k == s)
        .map(|(_, c)| *c)
        .unwrap_or('*')
}

impl MorseDec {
    fn push_text(&mut self, c: char) {
        self.text.push(c);
        if self.text.chars().count() > 400 {
            let cut = self
                .text
                .char_indices()
                .nth(100)
                .map(|(i, _)| i)
                .unwrap_or(0);
            self.text.drain(..cut);
        }
    }
    fn flush_char(&mut self) {
        if !self.sym.is_empty() {
            let c = morse_char(&self.sym);
            self.push_text(c);
            self.sym.clear();
        }
    }
    /// One sample of the keyed state; dt = sample period.
    fn step(&mut self, on: bool, dt: f32) {
        if on == self.on {
            self.run += dt;
            // long silence: finish the character / add a word space without waiting for the next tone
            if !on && self.dot > 0.0 {
                if self.run > 2.0 * self.dot && !self.sym.is_empty() {
                    self.flush_char();
                }
                if self.run > 5.0 * self.dot && !self.flushed {
                    if !self.text.ends_with(' ') && !self.text.is_empty() {
                        self.push_text(' ');
                    }
                    self.flushed = true;
                }
            }
            return;
        }
        let len = self.run;
        if self.on {
            // a tone just ended: dit or dah
            if len > 0.005 {
                if self.dot <= 0.0 {
                    self.dot = len;
                }
                if len < 2.0 * self.dot {
                    self.sym.push('.');
                    self.dot += 0.2 * (len - self.dot);
                } else {
                    self.sym.push('-');
                    self.dot += 0.2 * (len / 3.0 - self.dot);
                }
                if self.sym.len() > 7 {
                    self.sym.clear();
                }
            }
        } else {
            self.flushed = false;
        }
        self.on = on;
        self.run = 0.0;
    }
}

pub struct LabAnalyzer {
    rate: f32,
    params: LabParams,
    chan: DecimFirC,
    tmp: Vec<C32>,
    last: C32,
    t: f64,
    // ---- level tracking (dB): noise = minimum, peak = maximum of the envelope over the last
    // ~3 s, kept as per-50 ms block extremes (minimum statistics)
    env_db: f32,
    noise_db: f32,
    peak_db: f32,
    blk_min: f32,
    blk_max: f32,
    blk_n: usize,
    blk_mins: VecDeque<f32>,
    blk_maxs: VecDeque<f32>,
    in_burst: bool,
    warm: usize,
    quiet_samples: usize,
    burst_samples: usize,
    burst_freq_sum: f64,
    burst_freq_n: u64,
    offset_hz: f32,
    // ---- traces
    acc_f: f32,
    acc_a: f32,
    acc_n: usize,
    hist_f: VecDeque<f32>,
    hist_a: VecDeque<f32>,
    trig_pending: Option<usize>, // trace index (in the ring) where the burst started
    frozen: Option<(Vec<f32>, Vec<f32>, usize)>,
    // ---- symbol timing
    box_buf: VecDeque<f32>,
    box_sum: f32,
    box_age: u32,
    phase: f32,
    prev_bin: i32,
    since_transition: usize,
    intervals: VecDeque<usize>,
    /// recent transitions: (time s, from level, to level, burst number)
    edges: VecDeque<(f64, i32, i32, u64)>,
    baud_due: f64,
    baud_est: f32,
    dvec: VecDeque<f32>, // recent filtered decision values for the eye
    // ---- slicing: centres of the lowest and highest level (Hz or dB), learned per signal
    lvl_lo: f32,
    lvl_hi: f32,
    lvl_init: bool,
    held_bin: i32,
    sym_vals: VecDeque<f32>,
    level_vals: [VecDeque<f32>; 4],
    hist: Vec<u32>,
    // ---- outputs
    eye: VecDeque<Vec<f32>>,
    framer: Framer,
    frames: VecDeque<LabFrame>,
    frames_ok: u64,
    frames_bad: u64,
    bursts: u64,
    symbols: u64,
    bits: VecDeque<u8>,
    morse: MorseDec,
    last_burst_ms: f32,
    serial: u64,
}

impl LabAnalyzer {
    pub fn new(rate: f64, params: LabParams) -> Self {
        let mut s = Self {
            rate: rate as f32,
            params: params.clone(),
            chan: DecimFirC::new(vec![1.0], 1),
            tmp: Vec::new(),
            last: C32::new(1.0, 0.0),
            t: 0.0,
            env_db: -120.0,
            noise_db: -120.0,
            peak_db: -120.0,
            blk_min: f32::MAX,
            blk_max: f32::MIN,
            blk_n: 0,
            blk_mins: VecDeque::new(),
            blk_maxs: VecDeque::new(),
            in_burst: false,
            warm: 0,
            quiet_samples: 0,
            burst_samples: 0,
            burst_freq_sum: 0.0,
            burst_freq_n: 0,
            offset_hz: 0.0,
            acc_f: 0.0,
            acc_a: 0.0,
            acc_n: 0,
            hist_f: VecDeque::new(),
            hist_a: VecDeque::new(),
            trig_pending: None,
            frozen: None,
            box_buf: VecDeque::new(),
            box_sum: 0.0,
            box_age: 0,
            phase: 0.0,
            prev_bin: 0,
            since_transition: 0,
            intervals: VecDeque::new(),
            edges: VecDeque::new(),
            baud_due: 0.0,
            baud_est: 0.0,
            dvec: VecDeque::new(),
            lvl_lo: 0.0,
            lvl_hi: 1.0,
            lvl_init: false,
            held_bin: 0,
            sym_vals: VecDeque::new(),
            level_vals: Default::default(),
            hist: vec![0; HIST_BINS],
            eye: VecDeque::new(),
            framer: Framer::default(),
            frames: VecDeque::new(),
            frames_ok: 0,
            frames_bad: 0,
            bursts: 0,
            symbols: 0,
            bits: VecDeque::new(),
            morse: MorseDec::default(),
            last_burst_ms: 0.0,
            serial: 0,
        };
        s.set_params(params);
        s
    }

    pub fn set_params(&mut self, p: LabParams) {
        let filter_changed = p.width != self.params.width || self.chan.num_taps() <= 1;
        let mod_changed = p.modulation != self.params.modulation;
        self.params = p;
        if filter_changed {
            let w = self.params.width.max(1000) as f64;
            self.chan = DecimFirC::new(design_lowpass(self.rate as f64, w, w * 0.5, 255), 1);
        }
        if mod_changed {
            self.reset_stats();
        }
        self.frozen = None;
    }

    pub fn reset_stats(&mut self) {
        self.framer.reset();
        self.frames.clear();
        self.frames_ok = 0;
        self.frames_bad = 0;
        self.bursts = 0;
        self.symbols = 0;
        self.hist.iter_mut().for_each(|h| *h = 0);
        self.eye.clear();
        self.level_vals = Default::default();
        self.bits.clear();
        self.morse = MorseDec::default();
        self.intervals.clear();
        self.edges.clear();
        self.frozen = None;
        self.lvl_init = false;
        self.sym_vals.clear();
        // the boxcar holds the old modulation's decision variable (Hz vs amplitude): a stale
        // sum would put every new value far off-scale
        self.box_buf.clear();
        self.box_sum = 0.0;
        self.dvec.clear();
        self.held_bin = 0;
        self.prev_bin = 0;
        self.baud_est = 0.0;
        self.baud_due = 0.0;
    }

    fn sps(&self) -> f32 {
        let baud = if self.params.baud_auto && self.baud_est > 0.0 {
            self.baud_est
        } else {
            self.params.baud
        };
        (self.rate / baud.max(1.0)).max(2.0)
    }

    /// Decision variable range for the histogram, per modulation.
    fn hist_range(&self) -> (f32, f32) {
        if self.params.modulation.uses_freq() {
            let w = self.params.width as f32;
            (-w, w)
        } else {
            (
                self.noise_db - 3.0,
                self.peak_db.max(self.noise_db + 10.0) + 3.0,
            )
        }
    }

    pub fn process(&mut self, input: &[C32]) {
        self.tmp.clear();
        self.chan.process(input, &mut self.tmp);
        let dt = 1.0 / self.rate;
        let k2f = self.rate / (2.0 * PI);
        let sps = self.sps();
        let boxlen = ((sps * 0.5).round() as usize).max(1);
        let trace_len = (TRACE_SECONDS * self.rate / TRACE_RATE_DIV as f32) as usize;
        let tmp = std::mem::take(&mut self.tmp);
        for &x in &tmp {
            self.t += dt as f64;
            // ---- instantaneous frequency and envelope
            let d = x * self.last.conj();
            self.last = x;
            let f = d.im.atan2(d.re) * k2f;
            let p = x.norm_sqr().max(1e-20);
            let a_db = 10.0 * p.log10();
            // skip the channel filter's warm-up (it outputs zeros), then seed the envelope
            if self.warm < 1000 {
                self.warm += 1;
                self.env_db = a_db.max(-150.0);
                continue;
            }
            // envelope: fast attack, slower release (~0.3 ms / 2 ms)
            let k = if a_db > self.env_db { 0.02 } else { 0.0025 };
            self.env_db += k * (a_db - self.env_db);

            // ---- noise floor and peak: extremes of 50 ms blocks over the last 3 s
            self.blk_min = self.blk_min.min(self.env_db);
            self.blk_max = self.blk_max.max(self.env_db);
            self.blk_n += 1;
            if self.blk_n >= (0.05 * self.rate) as usize {
                self.blk_mins.push_back(self.blk_min);
                self.blk_maxs.push_back(self.blk_max);
                if self.blk_mins.len() > 60 {
                    self.blk_mins.pop_front();
                    self.blk_maxs.pop_front();
                }
                self.noise_db = self.blk_mins.iter().copied().fold(f32::MAX, f32::min) + 1.0;
                self.peak_db = self.blk_maxs.iter().copied().fold(f32::MIN, f32::max);
                self.blk_min = f32::MAX;
                self.blk_max = f32::MIN;
                self.blk_n = 0;
            } else if self.env_db > self.peak_db {
                self.peak_db = self.env_db; // a new signal is seen immediately
            }
            let thr = self.noise_db + 0.5 * (self.peak_db - self.noise_db).max(6.0);
            // nothing counts as signal until the first 50 ms noise block has been measured
            let keyed = !self.blk_mins.is_empty()
                && self.env_db > thr
                && self.peak_db - self.noise_db > 8.0;

            // ---- burst detection: ends after 20 symbols (Morse: 2 s) without signal
            let hang = if self.params.modulation == LabMod::Morse {
                (2.0 * self.rate) as usize
            } else {
                (20.0 * sps) as usize
            };
            if keyed {
                self.quiet_samples = 0;
                if !self.in_burst {
                    self.in_burst = true;
                    self.bursts += 1;
                    self.burst_samples = 0;
                    self.burst_freq_sum = 0.0;
                    self.burst_freq_n = 0;
                    self.framer.reset();
                    self.phase = 0.5;
                    if self.params.trigger && self.trig_pending.is_none() {
                        self.trig_pending = Some(self.hist_f.len());
                    }
                }
            } else if self.in_burst {
                self.quiet_samples += 1;
                if self.quiet_samples > hang {
                    self.in_burst = false;
                    self.last_burst_ms =
                        (self.burst_samples as f32 - self.quiet_samples as f32) * dt * 1000.0;
                    if self.params.modulation.uses_freq() && self.lvl_init {
                        self.offset_hz = 0.5 * (self.lvl_lo + self.lvl_hi);
                    } else if self.burst_freq_n > 0 {
                        self.offset_hz = (self.burst_freq_sum / self.burst_freq_n as f64) as f32;
                    }
                }
            }
            if self.in_burst {
                self.burst_samples += 1;
                if keyed {
                    self.burst_freq_sum += f as f64;
                    self.burst_freq_n += 1;
                }
            }

            // ---- traces (averaged)
            self.acc_f += f;
            self.acc_a += a_db;
            self.acc_n += 1;
            if self.acc_n == TRACE_RATE_DIV {
                self.hist_f.push_back(self.acc_f / TRACE_RATE_DIV as f32);
                self.hist_a.push_back(self.acc_a / TRACE_RATE_DIV as f32);
                self.acc_f = 0.0;
                self.acc_a = 0.0;
                self.acc_n = 0;
                if self.hist_f.len() > trace_len {
                    self.hist_f.pop_front();
                    self.hist_a.pop_front();
                    if let Some(t) = self.trig_pending.as_mut() {
                        if *t == 0 {
                            self.trig_pending = None;
                        } else {
                            *t -= 1;
                        }
                    }
                }
                self.check_trigger();
            }

            // ---- Morse uses the keyed state directly
            if self.params.modulation == LabMod::Morse {
                self.morse.step(keyed, dt);
                continue;
            }

            // ---- decision variable and boxcar filter
            let mid = 0.5 * (self.lvl_lo + self.lvl_hi);
            let fsk = self.params.modulation.uses_freq();
            // FSK: frequency; OOK/ASK: linear amplitude (averaged, then converted to dB below),
            // not the smoothed envelope, whose slow release would stretch every "on" pulse
            let dv = if fsk {
                if keyed { f } else { mid }
            } else {
                p.sqrt()
            };
            self.box_buf.push_back(dv);
            self.box_sum += dv;
            while self.box_buf.len() > boxlen {
                self.box_sum -= self.box_buf.pop_front().unwrap();
            }
            // re-sum now and then so f32 rounding in the running sum can't accumulate
            self.box_age += 1;
            if self.box_age >= 65536 {
                self.box_age = 0;
                self.box_sum = self.box_buf.iter().sum();
            }
            let ym = self.box_sum / self.box_buf.len() as f32;
            let y = if fsk {
                ym
            } else {
                20.0 * ym.max(1e-10).log10()
            };
            self.dvec.push_back(y);
            let eye_len = (2.0 * sps) as usize + 1;
            while self.dvec.len() > eye_len {
                self.dvec.pop_front();
            }
            if !self.in_burst {
                continue;
            }

            // ---- slicer: thresholds from tracked centre/spread (FSK) or level range (dB)
            let bin = self.slice_hyst(y);
            // ---- clock recovery: transitions should fall on phase 0.5
            self.since_transition += 1;
            if bin != self.prev_bin {
                let err = self.phase - 0.5;
                self.phase -= 0.15 * err;
                if self.since_transition > 1 {
                    self.intervals.push_back(self.since_transition);
                    if self.intervals.len() > 400 {
                        self.intervals.pop_front();
                    }
                }
                self.edges
                    .push_back((self.t, self.prev_bin, bin, self.bursts));
                if self.edges.len() > 600 {
                    self.edges.pop_front();
                }
                self.since_transition = 0;
                self.prev_bin = bin;
            }
            self.phase += 1.0 / sps;
            if self.phase >= 1.0 {
                self.phase -= 1.0;
                self.on_symbol(y);
            }
        }
        self.tmp = tmp;
        self.update_baud_estimate();
    }

    /// Level index 0..levels-1 for value y: nearest of the equally spaced level centres
    /// between `lvl_lo` and `lvl_hi`.
    /// Smallest believable distance between the outer levels.
    fn min_span(&self) -> f32 {
        if self.params.modulation.uses_freq() {
            (self.params.width as f32 * 0.05).max(200.0)
        } else {
            4.0
        }
    }

    fn slice(&self, y: f32) -> i32 {
        let n = self.params.modulation.levels() as i32;
        let span = self.lvl_hi - self.lvl_lo;
        if span < self.min_span() {
            return 0;
        }
        (((y - self.lvl_lo) / span * (n - 1) as f32).round() as i32).clamp(0, n - 1)
    }

    /// Like `slice`, but only changes level once y is 30 % of a level step past the
    /// threshold, so noise around a threshold doesn't count as transitions (clock recovery).
    fn slice_hyst(&mut self, y: f32) -> i32 {
        let n = self.params.modulation.levels() as i32;
        if self.lvl_hi - self.lvl_lo < self.min_span() {
            return self.held_bin;
        }
        let step = (self.lvl_hi - self.lvl_lo) / (n - 1) as f32;
        let pos = (y - self.lvl_lo) / step; // in level units
        let cur = self.held_bin as f32;
        if pos > cur + 0.8 || pos < cur - 0.8 {
            self.held_bin = (pos.round() as i32).clamp(0, n - 1);
        }
        self.held_bin
    }

    pub fn thresholds(&self) -> Vec<f32> {
        let n = self.params.modulation.levels();
        let step = (self.lvl_hi - self.lvl_lo) / (n - 1) as f32;
        (0..n - 1)
            .map(|i| self.lvl_lo + step * (i as f32 + 0.5))
            .collect()
    }

    /// Learns the outer level centres as the 5th / 95th percentiles of the last 256 good
    /// symbol-centre values: robust against the odd wild value at a burst edge.
    fn learn_levels(&mut self, y: f32) {
        self.sym_vals.push_back(y);
        if self.sym_vals.len() > 256 {
            self.sym_vals.pop_front();
        }
        if self.sym_vals.len() < 8 {
            return;
        }
        let mut v: Vec<f32> = self.sym_vals.iter().copied().collect();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        self.lvl_lo = v[v.len() / 20];
        self.lvl_hi = v[v.len() - 1 - v.len() / 20];
        self.lvl_init = true;
    }

    fn on_symbol(&mut self, y: f32) {
        let m = self.params.modulation;
        let n = m.levels();
        // learn the level range (OOK: the "off" level is the noise floor)
        let keyed_now = self.env_db > self.noise_db + 0.5 * (self.peak_db - self.noise_db).max(6.0);
        if m == LabMod::Ook {
            self.learn_levels(y.max(self.noise_db));
            self.lvl_lo = self.noise_db;
        } else if keyed_now
            && if m.uses_freq() {
                y.abs() < self.params.width as f32
            } else {
                y > self.noise_db + 0.5 * (self.peak_db - self.noise_db)
            }
        {
            self.learn_levels(y);
        }
        let _ = n;
        let idx = self.slice(y) as usize;
        // recent values per level; the median ignores the odd symbol hit by a PLL glitch
        // (only while the signal is present: the hang time after a burst would add fake values)
        if keyed_now || m == LabMod::Ook {
            let lv = &mut self.level_vals[idx];
            lv.push_back(y);
            if lv.len() > 128 {
                lv.pop_front();
            }
        }
        // histogram
        let (lo, hi) = self.hist_range();
        let b = (((y - lo) / (hi - lo)) * HIST_BINS as f32).floor() as i32;
        if (0..HIST_BINS as i32).contains(&b) {
            self.hist[b as usize] += 1;
        }
        if self.hist.iter().copied().max().unwrap_or(0) > 60000 {
            self.hist.iter_mut().for_each(|h| *h /= 2);
        }
        // eye trace: the last 2 symbols, resampled to EYE_POINTS
        if self.dvec.len() > 4 {
            let v: Vec<f32> = (0..EYE_POINTS)
                .map(|i| self.dvec[i * (self.dvec.len() - 1) / (EYE_POINTS - 1)])
                .collect();
            self.eye.push_back(v);
            if self.eye.len() > EYE_KEEP {
                self.eye.pop_front();
            }
        }
        self.symbols += 1;
        // bits: Gray dibits for 4 levels
        let bits: &[u8] = match (n, idx) {
            (2, i) => {
                if i == 1 {
                    &[1]
                } else {
                    &[0]
                }
            }
            (_, 0) => &[0, 0],
            (_, 1) => &[0, 1],
            (_, 2) => &[1, 1],
            _ => &[1, 0],
        };
        for &b in bits {
            self.bits.push_back(b);
            if self.bits.len() > 96 {
                self.bits.pop_front();
            }
            if let Some((bytes, ok)) = self.framer.bit(b) {
                let payload = &bytes[1..bytes.len().saturating_sub(2)];
                let text: String = payload
                    .iter()
                    .map(|&c| {
                        if (32..127).contains(&c) {
                            c as char
                        } else {
                            '·'
                        }
                    })
                    .collect();
                if ok {
                    self.frames_ok += 1
                } else {
                    self.frames_bad += 1
                }
                self.frames.push_back(LabFrame {
                    text,
                    bytes,
                    crc_ok: ok,
                    t: self.t,
                });
                if self.frames.len() > 50 {
                    self.frames.pop_front();
                }
            }
        }
    }

    fn update_baud_estimate(&mut self) {
        if self.intervals.len() < 30 {
            return;
        }
        let mut v: Vec<usize> = self.intervals.iter().copied().collect();
        v.sort_unstable();
        // The symbol length is the largest base whose multiples (1..8 symbols) explain nearly
        // all the received time. Weighting by run length keeps the short runs caused by PLL
        // re-lock glitches (or noise) from dragging the estimate to a fraction of a symbol.
        let fits = |b: f32, i: usize| {
            let k = (i as f32 / b).round();
            (1.0..=8.0).contains(&k) && (i as f32 / b - k).abs() < 0.2
        };
        let score = |b: f32| {
            v.iter()
                .filter(|&&i| fits(b, i))
                .map(|&i| i as f32)
                .sum::<f32>()
        };
        let mut cands: Vec<usize> = v.clone();
        cands.dedup();
        let scores: Vec<(f32, f32)> = cands.iter().map(|&c| (c as f32, score(c as f32))).collect();
        let best = scores.iter().map(|x| x.1).fold(0.0, f32::max);
        let base = scores
            .iter()
            .filter(|x| x.1 >= 0.9 * best)
            .map(|x| x.0)
            .fold(1.0, f32::max);
        // runs much shorter than a symbol (a 4-level signal passing through a middle level,
        // a glitch) belong to the neighbouring run: merge them, in time order, before refining
        let mut merged: Vec<usize> = Vec::with_capacity(self.intervals.len());
        let mut carry = 0usize;
        for &i in &self.intervals {
            if (i as f32) < 0.4 * base {
                carry += i;
            } else {
                merged.push(i + carry);
                carry = 0;
            }
        }
        let (mut num, mut den) = (0f32, 0f32);
        for &i in &merged {
            if fits(base, i) {
                num += i as f32;
                den += (i as f32 / base).round();
            }
        }
        if den <= 0.0 {
            return;
        }
        let t0 = (num / den) / self.rate; // coarse symbol time, s
        // Refine: transitions of one kind (from level a to level b) within one burst sit on a
        // grid of the symbol time, each kind with its own offset (an OOK rising edge crosses
        // the threshold earlier than a falling one). The symbol time is where the phases of
        // all edges of a kind line up. Searching 0.4..2.5 x the coarse value and taking the
        // longest time that lines up almost as well as the best avoids the T/2 alias.
        if self.t < self.baud_due || self.edges.len() < 30 {
            return;
        }
        self.baud_due = self.t + 0.5;
        let edges: Vec<(f64, i32, i32, u64)> = self.edges.iter().copied().collect();
        let coherence = |tsym: f64| -> f64 {
            let mut acc: std::collections::HashMap<(u64, i32, i32), (f64, f64)> =
                Default::default();
            for &(t, a, b, k) in &edges {
                let ph = 2.0 * std::f64::consts::PI * t / tsym;
                let e = acc.entry((k, a, b)).or_insert((0.0, 0.0));
                e.0 += ph.cos();
                e.1 += ph.sin();
            }
            acc.values()
                .map(|(c, s)| (c * c + s * s).sqrt())
                .sum::<f64>()
                / edges.len() as f64
        };
        let mut grid: Vec<(f64, f64)> = Vec::new();
        let mut ts = t0 as f64 * 0.4;
        while ts < t0 as f64 * 2.5 {
            grid.push((ts, coherence(ts)));
            ts *= 1.003;
        }
        let best = grid.iter().map(|g| g.1).fold(0.0, f64::max);
        if best < 0.3 {
            self.baud_est = 1.0 / t0;
            return;
        }
        let pick = grid
            .iter()
            .filter(|g| g.1 >= 0.85 * best)
            .map(|g| g.0)
            .fold(0.0, f64::max);
        // fine search around the pick
        let (mut bt, mut bc) = (pick, 0.0);
        let mut ts = pick * 0.994;
        while ts < pick * 1.006 {
            let c = coherence(ts);
            if c > bc {
                bc = c;
                bt = ts;
            }
            ts *= 1.0001;
        }
        self.baud_est = (1.0 / bt) as f32;
    }

    fn check_trigger(&mut self) {
        let Some(t) = self.trig_pending else { return };
        let win = (self.params.window_s * self.rate / TRACE_RATE_DIV as f32) as usize;
        let pre = win / 10;
        if self.hist_f.len() >= t + win - pre {
            let start = t.saturating_sub(pre);
            let end = (start + win).min(self.hist_f.len());
            let f: Vec<f32> = self.hist_f.range(start..end).copied().collect();
            let a: Vec<f32> = self.hist_a.range(start..end).copied().collect();
            self.frozen = Some((f, a, t - start));
            self.trig_pending = None;
        }
    }

    /// Copies everything the UI shows. `max_points` limits the trace length.
    pub fn status(&mut self, max_points: usize) -> LabStatus {
        self.serial += 1;
        let win = ((self.params.window_s * self.rate / TRACE_RATE_DIV as f32) as usize).max(2);
        let (f, a, trig) = if self.params.trigger {
            match &self.frozen {
                Some((f, a, t)) => (f.clone(), a.clone(), Some(*t)),
                None => (Vec::new(), Vec::new(), None),
            }
        } else {
            let n = self.hist_f.len();
            let s = n.saturating_sub(win);
            (
                self.hist_f.range(s..).copied().collect(),
                self.hist_a.range(s..).copied().collect(),
                None,
            )
        };
        // decimate to max_points with min/max preserved alternately so short spikes survive
        let step = (f.len() / max_points.max(1)).max(1);
        let pick = |v: &Vec<f32>| -> Vec<f32> {
            v.chunks(step)
                .enumerate()
                .map(|(i, c)| {
                    let mx = c.iter().copied().fold(f32::MIN, f32::max);
                    let mn = c.iter().copied().fold(f32::MAX, f32::min);
                    if i % 2 == 0 { mx } else { mn }
                })
                .collect()
        };
        let levels: Vec<f32> = (0..self.params.modulation.levels())
            .filter(|&i| self.level_vals[i].len() >= 3)
            .map(|i| {
                let mut v: Vec<f32> = self.level_vals[i].iter().copied().collect();
                v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                v[v.len() / 2]
            })
            .collect();
        let spacing = if self.params.modulation.uses_freq() && levels.len() >= 2 {
            (levels[levels.len() - 1] - levels[0]) / (levels.len() - 1) as f32
        } else {
            0.0
        };
        let (lo, hi) = self.hist_range();
        let bits: String = self
            .bits
            .iter()
            .map(|&b| if b == 1 { '1' } else { '0' })
            .collect();
        LabStatus {
            serial: self.serial,
            modulation: self.params.modulation,
            trace_f: pick(&f),
            trace_a: pick(&a),
            trace_dt: TRACE_RATE_DIV as f32 * step as f32 / self.rate,
            trace_trig: trig.map(|t| t / step),
            eye: self.eye.iter().cloned().collect(),
            thresholds: self.thresholds(),
            levels,
            unit: if self.params.modulation.uses_freq() {
                "Hz"
            } else {
                "dB"
            },
            hist: self.hist.clone(),
            hist_lo: lo,
            hist_hi: hi,
            frames: self.frames.iter().cloned().collect(),
            frames_ok: self.frames_ok,
            frames_bad: self.frames_bad,
            bursts: self.bursts,
            symbols: self.symbols,
            in_burst: self.in_burst,
            offset_hz: self.offset_hz,
            baud_est: self.baud_est,
            spacing_hz: spacing,
            signal_db: self.peak_db,
            noise_db: self.noise_db,
            last_burst_ms: self.last_burst_ms,
            bits,
            morse: self.morse.text.clone(),
            morse_wpm: if self.morse.dot > 0.0 {
                1.2 / self.morse.dot
            } else {
                0.0
            },
        }
    }
}

#[cfg(test)]
mod tests_support {
    use super::*;
    const RATE: f64 = 192_000.0;

    pub fn frame_bits(text: &str) -> Vec<u8> {
        let mut bytes = vec![0xAA, 0xAA, 0xAA, 0xAA, 0x2D, 0xD4, text.len() as u8];
        bytes.extend_from_slice(text.as_bytes());
        let c = crc16_ccitt_false(&bytes[6..]);
        bytes.push((c >> 8) as u8);
        bytes.push(c as u8);
        bytes
            .iter()
            .flat_map(|b| (0..8).rev().map(move |i| (b >> i) & 1))
            .collect()
    }

    /// Symbols → IQ with a little noise and a PLL-like first-order frequency glide.
    pub fn synth(
        symbols: &[u8],
        m: LabMod,
        baud: f64,
        spacing: f64,
        offset: f64,
        gap_s: f64,
    ) -> Vec<C32> {
        synth_n(symbols, m, baud, spacing, offset, gap_s, 0.02)
    }

    /// `nl`: peak-to-peak of the uniform noise added to I and Q (signal amplitude 1)
    pub fn synth_n(
        symbols: &[u8],
        m: LabMod,
        baud: f64,
        spacing: f64,
        offset: f64,
        gap_s: f64,
        nl: f32,
    ) -> Vec<C32> {
        synth_g(symbols, m, baud, spacing, offset, gap_s, nl, false)
    }

    /// `glitch`: model the ADF4351 losing lock at each FSK retune: for 0.5 ms the output
    /// jumps 20 kHz low at a third of the amplitude (what the bench shows)
    #[allow(clippy::too_many_arguments)]
    pub fn synth_g(
        symbols: &[u8],
        m: LabMod,
        baud: f64,
        spacing: f64,
        offset: f64,
        gap_s: f64,
        nl: f32,
        glitch: bool,
    ) -> Vec<C32> {
        let sps = RATE / baud;
        let mut out = Vec::new();
        let mut ph = 0f64;
        let mut seed = 12345u32;
        let mut noise = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            (seed as f32 / u32::MAX as f32 - 0.5) * nl
        };
        let gap = (gap_s * RATE) as usize;
        for _ in 0..gap {
            out.push(C32::new(noise(), noise()));
        }
        let mut f_now = offset;
        for (k, &s) in symbols.iter().enumerate() {
            let (f_target, amp) = match m {
                LabMod::Fsk2 => (
                    offset
                        + if s == 1 {
                            spacing / 2.0
                        } else {
                            -spacing / 2.0
                        },
                    1.0f32,
                ),
                LabMod::Fsk4 => (offset + [-1.5, -0.5, 0.5, 1.5][s as usize] * spacing, 1.0),
                LabMod::Ook => (offset, if s == 1 { 1.0 } else { 0.0 }),
                LabMod::Ask4 => (offset, [0.63f32, 0.89, 1.26, 1.78][s as usize] * 0.5),
                LabMod::Morse => (offset, if s == 1 { 1.0 } else { 0.0 }),
            };
            let n = ((k + 1) as f64 * sps) as usize - (k as f64 * sps) as usize;
            let retune = glitch && m.uses_freq() && k > 0 && symbols[k - 1] != s;
            for i in 0..n {
                f_now += 0.05 * (f_target - f_now); // glide like a PLL settling
                let (fg, ag) = if retune && i < (0.0005 * RATE) as usize {
                    (-20_000.0, 0.3f32)
                } else {
                    (0.0, 1.0)
                };
                ph += 2.0 * std::f64::consts::PI * (f_now + fg) / RATE;
                out.push(C32::new(
                    ag * amp * ph.cos() as f32 + noise(),
                    ag * amp * ph.sin() as f32 + noise(),
                ));
            }
        }
        for _ in 0..gap {
            out.push(C32::new(noise(), noise()));
        }
        out
    }

    pub fn symbols_for(bits: &[u8], m: LabMod) -> Vec<u8> {
        if m.levels() == 2 {
            return bits.to_vec();
        }
        bits.chunks(2)
            .map(|d| match (d[0], d[1]) {
                (0, 0) => 0,
                (0, 1) => 1,
                (1, 1) => 2,
                _ => 3,
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use super::tests_support::*;
    const RATE: f64 = 192_000.0;
    fn run(m: LabMod, baud: f32, spacing: f64, offset: f64, auto: bool) -> LabStatus {
        let p = LabParams {
            modulation: m,
            baud,
            baud_auto: auto,
            window_s: 0.05,
            trigger: false,
            width: 40_000,
        };
        let mut a = LabAnalyzer::new(RATE, p);
        let syms = symbols_for(&frame_bits("HELLO FROM ADF LAB"), m);
        let one = synth(&syms, m, baud as f64, spacing, offset, 0.05);
        for _ in 0..4 {
            for chunk in one.chunks(4096) {
                a.process(chunk);
            }
        }
        a.status(1000)
    }

    /// Like the bench: 100 Bd, 1 s between frames, carrier ~25 dB above the noise in the
    /// channel, at 192 kS/s.
    fn run_real(m: LabMod, spacing: f64) -> LabStatus {
        let p = LabParams {
            modulation: m,
            baud: 100.0,
            baud_auto: false,
            window_s: 0.2,
            trigger: true,
            width: 40_000,
        };
        let mut a = LabAnalyzer::new(RATE, p);
        let syms = symbols_for(&frame_bits("HELLO FROM ADF LAB"), m);
        let one = synth_g(&syms, m, 100.0, spacing, -150.0, 0.5, 0.3, true);
        for _ in 0..12 {
            for chunk in one.chunks(4096) {
                a.process(chunk);
            }
        }
        a.status(1000)
    }

    #[test]
    fn bench_like() {
        for (m, sp) in [
            (LabMod::Fsk2, 5000.0),
            (LabMod::Fsk4, 5000.0),
            (LabMod::Ook, 0.0),
            (LabMod::Ask4, 0.0),
        ] {
            let s = run_real(m, sp);
            eprintln!(
                "{m:?}: ok {} bad {} levels {:?} thr {:?} noise {:.1} peak {:.1} baud {:.1} sp {:.0}",
                s.frames_ok,
                s.frames_bad,
                s.levels,
                s.thresholds,
                s.noise_db,
                s.signal_db,
                s.baud_est,
                s.spacing_hz
            );
            assert!(
                s.frames_ok >= 10 && s.frames_bad == 0,
                "{m:?} ok {} bad {}",
                s.frames_ok,
                s.frames_bad
            );
            if sp > 0.0 {
                assert!(
                    (s.spacing_hz - sp as f32).abs() < 250.0,
                    "{m:?} spacing {}",
                    s.spacing_hz
                );
            }
            assert!(
                (s.baud_est - 100.0).abs() < 3.0,
                "{m:?} baud {}",
                s.baud_est
            );
        }
    }

    /// Real bench data: RF Analyzer's IQ recording converted to 192 kS/s complex64 at
    /// /tmp/bb.c64 (centred on the ADF Lab carrier). Run with --ignored --nocapture.
    #[test]
    #[ignore]
    fn recorded() {
        let Ok(raw) = std::fs::read("/tmp/bb.c64") else {
            return;
        };
        let iq: Vec<C32> = raw
            .chunks_exact(8)
            .map(|c| {
                C32::new(
                    f32::from_le_bytes(c[0..4].try_into().unwrap()),
                    f32::from_le_bytes(c[4..8].try_into().unwrap()),
                )
            })
            .collect();
        let m = match std::env::var("LABMOD").as_deref() {
            Ok("2fsk") => LabMod::Fsk2,
            Ok("ook") => LabMod::Ook,
            Ok("4ask") => LabMod::Ask4,
            _ => LabMod::Fsk4,
        };
        let p = LabParams {
            modulation: m,
            baud: 100.0,
            baud_auto: false,
            window_s: 0.2,
            trigger: false,
            width: 40_000,
        };
        let mut a = LabAnalyzer::new(RATE, p);
        for chunk in iq.chunks(4096) {
            a.process(chunk);
        }
        let s = a.status(1000);
        for f in &s.frames {
            eprintln!("{} {}", if f.crc_ok { "OK " } else { "BAD" }, f.text);
        }
        eprintln!(
            "ok {} bad {} levels {:?} thr {:?} baud {:.1} offset {:.0}",
            s.frames_ok, s.frames_bad, s.levels, s.thresholds, s.baud_est, s.offset_hz
        );
    }

    #[test]
    fn switch_fsk_to_ook() {
        let p = LabParams {
            modulation: LabMod::Fsk2,
            baud: 100.0,
            baud_auto: false,
            window_s: 0.2,
            trigger: true,
            width: 40_000,
        };
        let mut a = LabAnalyzer::new(RATE, p.clone());
        let fsk = synth_n(
            &symbols_for(&frame_bits("HELLO FROM ADF LAB"), LabMod::Fsk2),
            LabMod::Fsk2,
            100.0,
            5000.0,
            2500.0,
            0.5,
            0.3,
        );
        for chunk in fsk.chunks(4096) {
            a.process(chunk);
        }
        a.set_params(LabParams {
            modulation: LabMod::Ook,
            ..p
        });
        let ook = synth_n(
            &symbols_for(&frame_bits("HELLO FROM ADF LAB"), LabMod::Ook),
            LabMod::Ook,
            100.0,
            0.0,
            0.0,
            0.5,
            0.3,
        );
        for _ in 0..3 {
            for chunk in ook.chunks(4096) {
                a.process(chunk);
            }
        }
        let s = a.status(1000);
        assert!(
            s.frames_ok >= 2,
            "ok {} bad {} levels {:?}",
            s.frames_ok,
            s.frames_bad,
            s.levels
        );
    }

    #[test]
    fn crc_reference() {
        assert_eq!(crc16_ccitt_false(b"123456789"), 0x29B1);
    }

    #[test]
    fn decodes_2fsk() {
        let s = run(LabMod::Fsk2, 1000.0, 5000.0, 1200.0, false);
        assert!(
            s.frames_ok >= 3,
            "ok {} bad {} offset {}",
            s.frames_ok,
            s.frames_bad,
            s.offset_hz
        );
        assert_eq!(s.frames.last().unwrap().text, "HELLO FROM ADF LAB");
        assert!(
            (s.offset_hz - 1200.0).abs() < 400.0,
            "offset {}",
            s.offset_hz
        );
    }

    #[test]
    fn decodes_4fsk() {
        let s = run(LabMod::Fsk4, 500.0, 5000.0, -800.0, false);
        assert!(
            s.frames_ok >= 3,
            "ok {} bad {} levels {:?}",
            s.frames_ok,
            s.frames_bad,
            s.levels
        );
    }

    #[test]
    fn decodes_ook() {
        let s = run(LabMod::Ook, 500.0, 0.0, 0.0, false);
        assert!(
            s.frames_ok >= 3,
            "ok {} bad {} th {:?}",
            s.frames_ok,
            s.frames_bad,
            s.thresholds
        );
    }

    #[test]
    fn decodes_4ask() {
        let s = run(LabMod::Ask4, 500.0, 0.0, 0.0, false);
        assert!(
            s.frames_ok >= 3,
            "ok {} bad {} th {:?} lv {:?}",
            s.frames_ok,
            s.frames_bad,
            s.thresholds,
            s.levels
        );
    }

    #[test]
    fn auto_baud() {
        let s = run(LabMod::Fsk2, 1200.0, 6000.0, 0.0, true);
        assert!((s.baud_est - 1200.0).abs() < 30.0, "est {}", s.baud_est);
        assert!(s.frames_ok >= 2, "ok {} bad {}", s.frames_ok, s.frames_bad);
    }

    #[test]
    fn decodes_morse() {
        // "VVV DE ADF" at 20 WPM: unit 60 ms
        let text = "VVV DE ADF";
        let table = |c: char| match c {
            'V' => "...-",
            'D' => "-..",
            'E' => ".",
            'A' => ".-",
            'F' => "..-.",
            _ => "",
        };
        let mut units = Vec::new();
        for c in text.chars() {
            if c == ' ' {
                units.extend([0u8; 4]);
                continue;
            }
            for e in table(c).chars() {
                units.extend(std::iter::repeat(1u8).take(if e == '-' { 3 } else { 1 }));
                units.push(0);
            }
            units.extend([0u8; 2]);
        }
        let p = LabParams {
            modulation: LabMod::Morse,
            baud: 100.0,
            baud_auto: false,
            window_s: 0.05,
            trigger: false,
            width: 2000,
        };
        let mut a = LabAnalyzer::new(RATE, p);
        let iq = synth(&units, LabMod::Morse, 1.0 / 0.060, 0.0, 300.0, 0.3);
        for c in iq.chunks(4096) {
            a.process(c);
        }
        let s = a.status(100);
        assert!(
            s.morse.contains("VVV DE ADF"),
            "got {:?}, wpm {}",
            s.morse,
            s.morse_wpm
        );
        assert!((s.morse_wpm - 20.0).abs() < 3.0, "wpm {}", s.morse_wpm);
    }

    #[test]
    fn trigger_freezes_burst() {
        let p = LabParams {
            modulation: LabMod::Fsk2,
            baud: 1000.0,
            baud_auto: false,
            window_s: 0.02,
            trigger: true,
            width: 40_000,
        };
        let mut a = LabAnalyzer::new(RATE, p);
        let iq = synth(&frame_bits("X"), LabMod::Fsk2, 1000.0, 5000.0, 0.0, 0.05);
        for c in iq.chunks(2048) {
            a.process(c);
        }
        let s = a.status(500);
        assert!(!s.trace_f.is_empty() && s.trace_trig.is_some());
    }
}

#[cfg(test)]
mod debug_tests {
    use super::tests_support::*;
    use super::*;
    #[test]
    #[ignore]
    fn dump() {
        for m in [LabMod::Fsk2, LabMod::Ask4] {
            let p = LabParams {
                modulation: m,
                baud: if m == LabMod::Fsk2 { 1200.0 } else { 500.0 },
                baud_auto: m == LabMod::Fsk2,
                window_s: 0.05,
                trigger: false,
                width: 40_000,
            };
            let mut a = LabAnalyzer::new(192_000.0, p);
            let syms = symbols_for(&frame_bits("HELLO"), m);
            let one = synth(
                &syms,
                m,
                if m == LabMod::Fsk2 { 1200.0 } else { 500.0 },
                6000.0,
                1000.0,
                0.08,
            );
            for rep in 0..3 {
                for c in one.chunks(4096) {
                    a.process(c);
                }
                for f in &a.frames {
                    print!("[{} {}] ", f.crc_ok, f.text);
                }
                println!();
                let s = a.status(100);
                let mut iv: Vec<usize> = a.intervals.iter().copied().collect();
                iv.sort_unstable();
                println!(
                    "intervals n={} p05={:?} p10={:?} p25={:?} p50={:?}",
                    iv.len(),
                    iv.get(iv.len() / 20),
                    iv.get(iv.len() / 10),
                    iv.get(iv.len() / 4),
                    iv.get(iv.len() / 2)
                );
                println!("est {:.1}", a.baud_est);
                println!(
                    "{:?} rep{} noise {:.1} peak {:.1} bursts {} syms {} lo {:.1} hi {:.1} ok {} bad {} bits {}",
                    m,
                    rep,
                    s.noise_db,
                    s.signal_db,
                    s.bursts,
                    s.symbols,
                    a.lvl_lo,
                    a.lvl_hi,
                    s.frames_ok,
                    s.frames_bad,
                    s.bits
                );
            }
        }
    }
}
