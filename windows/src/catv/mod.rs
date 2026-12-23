//! CATV mode: explore a cable TV / DOCSIS downstream with the HackRF.
//!
//! ```text
//!  UI ──Cmd::Catv(Action)──▶ engine thread: Controller ──Job (moved Vec<C32>)──▶ "catv" thread
//!                            (owns the tuning: sweep          (QAM receiver, FEC, TS parser:
//!                             segments, probe and lock          qam.rs, fec.rs, ts.rs)
//!                             captures)                                │
//!                                 │                                    │
//!                                 └──────────── Status.catv ◀──────────┘  (UI copies it)
//! ```
//!
//! Three things to do, from the panel:
//! 1. **Sweep** 100–1000 MHz (`sweep.rs`): spectrum + carriers labelled by shape (QAM channel,
//!    OFDM block, narrow carrier).
//! 2. **Probe** every QAM channel: a 26 ms capture each, demodulated blind (symbol rate, QAM
//!    order, MER) and, when it decodes, a quick look at the transport stream: DVB-C or DOCSIS.
//! 3. **Lock** one channel: 0.4 s captures, one after the other, each fully demodulated and
//!    decoded: constellation, MER, RS statistics, PAT/SDT service names, NIT channel list.
//!
//! Captures are processed after they are taken (not as a stream), so the receiver can be thorough
//! without having to keep up with 20 MS/s; the gaps between captures don't matter for any of
//! this.

pub mod cli;
pub mod fec;
pub mod qam;
pub mod radio;
pub mod sweep;
pub mod ts;

use crate::dsp::C32;
use crate::engine::Status;
use crossbeam_channel::{Receiver, Sender, TrySendError, bounded};
use parking_lot::Mutex;
use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;
pub use sweep::{Carrier, CarrierKind, RATE};

/// Samples per probe capture (4 HackRF blocks, ~26 ms) and per lock capture (~0.4 s).
const PROBE_SAMPLES: usize = 4 * 131_072;
const LOCK_SAMPLES: usize = 61 * 131_072;
/// Blocks discarded after the tuning stamp matches (PLL + filter settling).
const SETTLE_BLOCKS: u32 = 2;

/// What the UI asks for.
#[derive(Clone, Debug, PartialEq)]
pub enum Action {
    /// Sweep start..stop Hz; `continuous` keeps sweeping (and averaging)
    Sweep { start: u64, stop: u64, continuous: bool },
    /// Probe these channel centres (Hz), one after the other
    Probe(Vec<u64>),
    /// Capture and decode this channel centre (Hz) over and over
    Lock(u64),
    /// Play radio service `sid` of the channel at `freq` (Hz); `name` for the panel
    Listen { freq: u64, sid: u16, name: String },
    /// Stop whatever runs; keep the results
    Stop,
    /// Forget all results
    Clear,
}

/// Probe / lock result for one channel.
#[derive(Clone, Debug, Default)]
pub struct ChannelReport {
    pub freq: u64,
    pub symbol_rate: f64,
    pub rate_line_db: f32,
    pub freq_offset: f64,
    pub clock_ppm: f64,
    /// 0 = no QAM lock
    pub order: u32,
    pub mer_db: f32,
    pub mer_by_order: Vec<(u32, f32)>,
    pub level_db: f32,
    pub points: Vec<C32>,
    /// FEC: sync found (mapping), RS statistics
    pub ts_sync: bool,
    pub mapping: String,
    pub fec: fec::FecStats,
    /// what it carries, from the transport stream
    pub ts: ts::TsInfo,
    pub notes: Vec<String>,
    /// processing time, ms
    pub took_ms: f32,
    /// number of captures merged into `ts` (lock)
    pub rounds: u32,
}

impl ChannelReport {
    /// Short verdict for tables: "DVB-C 256-QAM", "DOCSIS 256-QAM", "QAM?" …
    pub fn verdict(&self) -> String {
        if self.order == 0 {
            if self.rate_line_db < 8.0 {
                return "no QAM".into();
            }
            return format!("QAM, no lock ({:.3} MS/s)", self.symbol_rate / 1e6);
        }
        let what = if self.ts_sync {
            if self.ts.is_docsis() {
                "DOCSIS"
            } else {
                "DVB-C"
            }
        } else if (self.symbol_rate - 6.952e6).abs() < 20e3 {
            "DOCSIS?"
        } else if (self.symbol_rate - 6.875e6).abs() < 20e3 {
            "DVB-C?"
        } else {
            "QAM"
        };
        format!("{what} {}-QAM", self.order)
    }
}

/// Engine → UI snapshot.
#[derive(Clone, Debug, Default)]
pub struct CatvStatus {
    /// bumped on every change, so the UI only copies when needed
    pub serial: u64,
    /// "Sweeping 100–1000 MHz", "Probing 12/40", "Locked on 474 MHz" …
    pub task: String,
    pub busy: bool,
    pub progress: f32,
    /// last sweep: start Hz, bin width Hz, dB per bin (averaged over `sweeps` sweeps)
    pub sweep_start: f64,
    pub sweep_bin: f64,
    pub sweep_db: Vec<f32>,
    pub sweeps: u32,
    pub carriers: Vec<Carrier>,
    /// probe results by channel centre
    pub probes: HashMap<u64, ChannelReport>,
    /// the locked channel
    pub lock: Option<ChannelReport>,
    pub lock_freq: Option<u64>,
    /// a problem to show (wrong sample rate, no HackRF …)
    pub warning: Option<String>,
    /// the radio service being played
    pub radio: Option<radio::RadioStatus>,
}

// ------------------------------------------------------------------ analysis thread

enum JobKind {
    Probe,
    Lock,
}

struct Job {
    kind: JobKind,
    freq: u64,
    fs: f64,
    samples: Vec<C32>,
}

/// The analysis thread: demodulates and decodes captures, publishes into `Status.catv`.
struct Analyst {
    tx: Sender<Job>,
    busy: Arc<AtomicBool>,
}

impl Analyst {
    fn spawn(status: Arc<Mutex<Status>>) -> Self {
        let (tx, rx) = bounded::<Job>(3);
        let busy = Arc::new(AtomicBool::new(false));
        let b = busy.clone();
        std::thread::Builder::new()
            .name("catv".into())
            .spawn(move || analyst_loop(rx, status, b))
            .expect("catv thread");
        Self { tx, busy }
    }
}

/// Per-channel memory of the analysis thread: the mapping that worked last time and the TS
/// tables collected so far (lock only).
#[derive(Default)]
struct ChannelMemory {
    mapping: Option<(u32, fec::Mapping)>,
    parser: Option<ts::TsParser>,
    rounds: u32,
}

fn analyst_loop(rx: Receiver<Job>, status: Arc<Mutex<Status>>, busy: Arc<AtomicBool>) {
    let rs = fec::Rs::new();
    let mut memory: HashMap<u64, ChannelMemory> = HashMap::new();
    while let Ok(job) = rx.recv() {
        busy.store(true, Ordering::SeqCst);
        let lock = matches!(job.kind, JobKind::Lock);
        let mem = memory.entry(job.freq).or_default();
        if lock && mem.parser.is_none() {
            mem.parser = Some(ts::TsParser::new());
        }
        let mut probe_parser = ts::TsParser::new();
        let parser = if lock {
            mem.parser.as_mut().unwrap()
        } else {
            &mut probe_parser
        };
        let mut rep = analyse(&job.samples, job.fs, job.freq, &rs, &mut mem.mapping, parser);
        drop(job.samples);
        rep.ts = parser.info.clone();
        if lock {
            mem.rounds += 1;
            rep.rounds = mem.rounds;
        }
        crate::log_line(&format!(
            "CATV {} {:.3} MHz: {} | {}",
            if lock { "lock" } else { "probe" },
            job.freq as f64 / 1e6,
            rep.verdict(),
            rep.notes.join("; ")
        ));
        let mut st = status.lock();
        let c = st.catv.get_or_insert_with(CatvStatus::default);
        if lock {
            if c.lock_freq == Some(job.freq) {
                c.lock = Some(rep.clone());
            }
            // keep the probe table in step with what the lock found
            let mut short = rep;
            short.points.clear();
            c.probes.insert(job.freq, short);
        } else {
            c.probes.insert(job.freq, rep);
        }
        c.serial += 1;
        drop(st);
        busy.store(false, Ordering::SeqCst);
    }
}

/// Demodulate → find the FEC mapping → decode the TS. Shared by probe, lock and the CLI.
pub fn analyse(
    x: &[C32],
    fs: f64,
    freq: u64,
    rs: &fec::Rs,
    mapping: &mut Option<(u32, fec::Mapping)>,
    parser: &mut ts::TsParser,
) -> ChannelReport {
    let (rep, packets) = analyse_packets(x, fs, freq, rs, mapping, None);
    for p in &packets {
        parser.push(p);
    }
    rep
}

/// [`analyse`] without the TS parser: returns the transport stream packets in order
/// (uncorrectable ones with the transport_error_indicator set). `passes`: data-aided passes
/// after the first decode (None = the default of 4, or CATV_PASSES).
pub fn analyse_packets(
    x: &[C32],
    fs: f64,
    freq: u64,
    rs: &fec::Rs,
    mapping: &mut Option<(u32, fec::Mapping)>,
    passes: Option<usize>,
) -> (ChannelReport, Vec<[u8; 188]>) {
    let mut out_packets = Vec::new();
    let t0 = Instant::now();
    let q = qam::demodulate(x, fs, None, true);
    let mut rep = ChannelReport {
        freq,
        symbol_rate: q.symbol_rate,
        rate_line_db: q.rate_line_db,
        freq_offset: q.freq_offset,
        clock_ppm: q.clock_ppm,
        order: q.order,
        mer_db: q.mer_db,
        mer_by_order: q.mer_by_order.clone(),
        level_db: q.level_db,
        points: q.points,
        notes: q.notes,
        ..Default::default()
    };
    if q.order != 0 && q.decisions.len() > 20_000 {
        // the mapping that worked last time first (cheap), else search
        let mut map = mapping
            .filter(|(o, _)| *o == q.order)
            .map(|(_, m)| m);
        if let Some(m) = map {
            let (pk, st) = fec::decode_ts(q.order, m, &q.decisions[..q.decisions.len().min(40_000)], rs);
            drop(pk);
            if st.packets == 0 || st.clean + st.corrected < st.packets / 2 {
                map = None;
            }
        }
        let cached = mapping.filter(|(o, _)| *o == q.order).map(|(_, m)| m);
        if map.is_none() {
            if let Some(si) = fec::find_sync(q.order, &q.decisions, rs) {
                rep.notes.push(format!(
                    "TS sync: {}/{} codewords decodable, mapping {}",
                    si.clean,
                    si.tested,
                    si.map.describe()
                ));
                map = Some(si.map);
            } else if cached.is_some() {
                // the search needs a stretch of clean codewords; at a marginal MER the
                // mapping that worked before is still the best guess (it rarely changes)
                rep.notes.push("no TS sync found, using the previous mapping".into());
                map = cached;
            } else {
                rep.notes.push("no TS sync".into());
            }
        }
        let timing = std::env::var_os("CATV_TIMING").is_some();
        if timing {
            println!("timing: mapping check/search done at {:.0} ms", t0.elapsed().as_secs_f64() * 1000.0);
        }
        if let Some(m) = map {
            let mut known = Vec::new();
            let (mut packets, mut stats) = fec::decode_ts_known(q.order, m, &q.decisions, rs, Some(&mut known));
            // Further passes: the packets RS corrected tell which symbols were sent; re-estimate
            // the phase with those (±4 symbols, known symbols weighted 16×), decide again,
            // decode again, up to 4 times while fewer packets fail. On the Ziggo feed at
            // ~29 dB MER this took the failed packets from ~27 % to ~9 % (recordings).
            let passes = passes.unwrap_or(qam::knob("PASSES", 4.0) as usize);
            let w = qam::knob("RWIN", 4.0) as usize;
            let mut dec = q.decisions.clone();
            for pass in 0..passes {
                if q.order != 256 || stats.failed == 0 || q.symbols.len() != dec.len() {
                    break;
                }
                if timing {
                    println!("timing: decode {pass} done at {:.0} ms", t0.elapsed().as_secs_f64() * 1000.0);
                }
                let (mer2, dec2, _) = qam::refine_phase(&q.symbols, q.order, &known, w);
                if timing {
                    println!("timing: refine {pass} done at {:.0} ms", t0.elapsed().as_secs_f64() * 1000.0);
                }
                let mut known2 = Vec::new();
                let (p2, s2) = fec::decode_ts_known(q.order, m, &dec2, rs, Some(&mut known2));
                if s2.failed >= stats.failed {
                    break;
                }
                rep.notes.push(format!(
                    "second pass {}: failed packets {} → {} (MER vs known symbols {mer2:.1} dB)",
                    pass + 1,
                    stats.failed,
                    s2.failed
                ));
                packets = p2;
                stats = s2;
                known = known2;
                dec = dec2;
            }
            drop(dec);
            out_packets = packets;
            rep.ts_sync = stats.clean + stats.corrected > stats.packets / 2;
            rep.mapping = m.describe();
            rep.fec = stats;
            if rep.ts_sync {
                *mapping = Some((q.order, m));
            }
        }
    }
    rep.took_ms = t0.elapsed().as_secs_f32() * 1000.0;
    if std::env::var_os("CATV_TIMING").is_some() {
        println!("timing: FEC and second passes done at {:.0} ms", rep.took_ms);
    }
    (rep, out_packets)
}

// ------------------------------------------------------------------ engine-side controller

enum Task {
    Idle,
    Sweep { sweep: sweep::Sweep, continuous: bool },
    Probe { list: Vec<u64>, idx: usize, settle: u32, buf: Vec<C32> },
    Lock { freq: u64, settle: u32, buf: Vec<C32> },
    /// recording a channel without pause for the radio player
    Radio { player: radio::RadioPlayer, settle: u32 },
}

/// What the engine should do after a block.
pub struct Outcome {
    /// retune the hardware to this frequency (Hz, without converter offset)
    pub tune: Option<u64>,
    /// spectrum frames for the main display (sweep): (dB, centre, span, complete)
    pub frames: Vec<(Vec<f32>, f64, f64, bool)>,
    /// true while sweeping/probing: the engine skips its own spectrum (it would jump around)
    pub consumed: bool,
}

/// Lives in the engine thread while CATV mode is on.
pub struct Controller {
    status: Arc<Mutex<Status>>,
    audio: Arc<crate::audio::AudioShared>,
    analyst: Analyst,
    task: Task,
    /// the engine dropped blocks during the capture in progress
    pub gap: bool,
    last_partial: Instant,
}

impl Controller {
    pub fn new(status: Arc<Mutex<Status>>, audio: Arc<crate::audio::AudioShared>) -> Self {
        status.lock().catv.get_or_insert_with(CatvStatus::default);
        Self {
            audio,
            analyst: Analyst::spawn(status.clone()),
            status,
            task: Task::Idle,
            gap: false,
            last_partial: Instant::now(),
        }
    }

    fn publish(&self, f: impl FnOnce(&mut CatvStatus)) {
        let mut st = self.status.lock();
        let c = st.catv.get_or_insert_with(CatvStatus::default);
        f(c);
        c.serial += 1;
    }

    pub fn action(&mut self, a: Action) {
        match a {
            Action::Sweep {
                start,
                stop,
                continuous,
            } => {
                let sweep = sweep::Sweep::new(start as f64, stop as f64);
                // keep the averaged picture if the range is the same
                let keep = matches!(&self.task, Task::Sweep { sweep: s, .. } if s.start == sweep.start && s.stop == sweep.stop);
                if !keep {
                    self.task = Task::Sweep { sweep, continuous };
                } else if let Task::Sweep { continuous: c, .. } = &mut self.task {
                    *c = continuous;
                }
                self.publish(|c| {
                    c.task = format!(
                        "Sweeping {:.0}–{:.0} MHz",
                        start as f64 / 1e6,
                        stop as f64 / 1e6
                    );
                    c.busy = true;
                    c.progress = 0.0;
                    c.lock_freq = None;
                    c.radio = None;
                });
            }
            Action::Probe(list) => {
                let n = list.len();
                self.task = Task::Probe {
                    list,
                    idx: 0,
                    settle: SETTLE_BLOCKS,
                    buf: Vec::new(),
                };
                self.publish(|c| {
                    c.task = format!("Probing 0/{n}");
                    c.busy = true;
                    c.progress = 0.0;
                    c.lock_freq = None;
                    c.radio = None;
                });
            }
            Action::Lock(freq) => {
                self.task = Task::Lock {
                    freq,
                    settle: SETTLE_BLOCKS,
                    buf: Vec::new(),
                };
                self.gap = false;
                self.publish(|c| {
                    c.task = format!("Locked on {:.3} MHz", freq as f64 / 1e6);
                    c.busy = true;
                    c.progress = 0.0;
                    if c.lock_freq != Some(freq) {
                        c.lock = None;
                    }
                    c.radio = None;
                    c.lock_freq = Some(freq);
                });
            }
            Action::Listen { freq, sid, name } => {
                let player = radio::RadioPlayer::start(freq, sid, name.clone(), self.audio.clone(), self.status.clone());
                self.task = Task::Radio {
                    player,
                    settle: SETTLE_BLOCKS,
                };
                self.gap = false;
                self.publish(|c| {
                    c.task = format!("Radio: {name} ({:.3} MHz)", freq as f64 / 1e6);
                    c.busy = false;
                    c.radio = Some(radio::RadioStatus {
                        freq,
                        sid,
                        name,
                        state: format!("Recording the first {:.0} s…", radio::CHUNK_SECS),
                        ..Default::default()
                    });
                });
            }
            Action::Stop => {
                self.task = Task::Idle;
                self.publish(|c| {
                    c.task = "Idle".into();
                    c.busy = false;
                    c.lock_freq = None;
                    c.radio = None;
                });
            }
            Action::Clear => {
                self.task = Task::Idle;
                self.publish(|c| {
                    let serial = c.serial;
                    *c = CatvStatus::default();
                    c.serial = serial;
                    c.task = "Idle".into();
                });
            }
        }
    }

    /// Handles one block (hardware frequency `hw`, rate `rate`).
    pub fn process(&mut self, samples: &mut Vec<C32>, hw: u64, rate: u32) -> Outcome {
        let mut out = Outcome {
            tune: None,
            frames: Vec::new(),
            consumed: false,
        };
        if rate != RATE && !matches!(self.task, Task::Idle) {
            self.publish(|c| c.warning = Some("CATV needs 20 MS/s: set the sample rate to 20 MS/s.".into()));
            return out;
        }
        match &mut self.task {
            Task::Idle => {}
            Task::Sweep { sweep, continuous } => {
                out.consumed = true;
                let done = sweep.process(samples, hw);
                let want = sweep.tune();
                if hw != want {
                    out.tune = Some(want);
                }
                let center = (sweep.start + sweep.stop) / 2.0;
                let span = sweep.nbins as f64 * sweep::BIN_HZ;
                if done {
                    let db = sweep.db.clone();
                    let carriers = sweep::classify(&db, sweep.start);
                    let (start, sweeps) = (sweep.start, sweep.sweeps);
                    out.frames.push((sweep.live_db(), center, span, true));
                    let cont = *continuous;
                    let range = (sweep.start, sweep.stop);
                    if !cont {
                        // park on the start of the band
                        self.task = Task::Idle;
                    }
                    self.publish(|c| {
                        c.sweep_start = start;
                        c.sweep_bin = sweep::BIN_HZ;
                        c.sweep_db = db;
                        c.sweeps = sweeps;
                        c.carriers = carriers;
                        c.progress = 1.0;
                        if !cont {
                            c.busy = false;
                            c.task = format!(
                                "Sweep done: {:.0}–{:.0} MHz",
                                range.0 / 1e6,
                                range.1 / 1e6
                            );
                        }
                        c.warning = None;
                    });
                } else if self.last_partial.elapsed().as_millis() > 150 {
                    self.last_partial = Instant::now();
                    out.frames.push((sweep.live_db(), center, span, false));
                    let p = sweep.progress();
                    self.publish(|c| c.progress = p);
                }
            }
            Task::Probe {
                list,
                idx,
                settle,
                buf,
            } => {
                out.consumed = true;
                if *idx >= list.len() {
                    // wait for the analyst to finish the last ones
                    if !self.analyst.busy.load(Ordering::SeqCst) && self.analyst.tx.is_empty() {
                        let n = list.len();
                        self.task = Task::Idle;
                        self.publish(|c| {
                            c.busy = false;
                            c.progress = 1.0;
                            c.task = format!("Probe done: {n} channels");
                        });
                    }
                    return out;
                }
                let f = list[*idx];
                if hw != f {
                    out.tune = Some(f);
                    *settle = SETTLE_BLOCKS;
                    buf.clear();
                    return out;
                }
                if *settle > 0 {
                    *settle -= 1;
                    return out;
                }
                buf.extend_from_slice(samples);
                if buf.len() >= PROBE_SAMPLES {
                    let job = Job {
                        kind: JobKind::Probe,
                        freq: f,
                        fs: rate as f64,
                        samples: std::mem::take(buf),
                    };
                    match self.analyst.tx.try_send(job) {
                        Ok(()) => {
                            *idx += 1;
                            *settle = SETTLE_BLOCKS;
                            let (i, n) = (*idx, list.len());
                            if i < n {
                                out.tune = Some(list[i]);
                            }
                            self.publish(|c| {
                                c.task = format!("Probing {i}/{n}");
                                c.progress = i as f32 / n as f32;
                            });
                        }
                        Err(TrySendError::Full(j)) => {
                            // analyst busy: keep the capture and try again next block
                            *buf = j.samples;
                        }
                        Err(TrySendError::Disconnected(_)) => self.task = Task::Idle,
                    }
                }
            }
            Task::Radio { player, settle } => {
                let f = player.freq;
                if hw != f {
                    out.tune = Some(f);
                    *settle = SETTLE_BLOCKS;
                    return out;
                }
                if *settle > 0 {
                    *settle -= 1;
                    return out;
                }
                player.push(samples, std::mem::take(&mut self.gap));
                if player.dropped > 0 && self.last_partial.elapsed().as_millis() > 500 {
                    self.last_partial = Instant::now();
                    let d = player.dropped;
                    self.publish(|c| {
                        if let Some(r) = c.radio.as_mut() {
                            r.state = format!("Decoding is slower than real time: {d} chunks skipped");
                        }
                    });
                }
            }
            Task::Lock { freq, settle, buf } => {
                let f = *freq;
                if hw != f {
                    out.tune = Some(f);
                    *settle = SETTLE_BLOCKS;
                    buf.clear();
                    return out;
                }
                if *settle > 0 {
                    *settle -= 1;
                    return out;
                }
                // one capture at a time: wait until the previous one is analysed
                if buf.is_empty()
                    && (self.analyst.busy.load(Ordering::SeqCst) || !self.analyst.tx.is_empty())
                {
                    return out;
                }
                if buf.is_empty() {
                    self.gap = false;
                    buf.reserve(LOCK_SAMPLES + samples.len());
                }
                buf.extend_from_slice(samples);
                let p = buf.len() as f32 / LOCK_SAMPLES as f32;
                if buf.len() >= LOCK_SAMPLES {
                    if self.gap {
                        // blocks were dropped: the capture isn't contiguous, take another
                        buf.clear();
                        self.gap = false;
                        return out;
                    }
                    let job = Job {
                        kind: JobKind::Lock,
                        freq: f,
                        fs: rate as f64,
                        samples: std::mem::take(buf),
                    };
                    if let Err(TrySendError::Full(j)) = self.analyst.tx.try_send(job) {
                        *buf = j.samples;
                    }
                }
                if self.last_partial.elapsed().as_millis() > 200 {
                    self.last_partial = Instant::now();
                    self.publish(|c| c.progress = p.min(1.0));
                }
            }
        }
        out
    }
}
