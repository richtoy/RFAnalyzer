//! Headless CATV runs from the command line, for testing and for logging results to a file
//! (the same code paths as the panel):
//!
//! ```text
//! rfanalyzer --catv-sweep [start_MHz stop_MHz] [--probe]   sweep, list carriers, optionally probe
//! rfanalyzer --catv-lock <MHz> [rounds]                    lock and decode one channel
//! rfanalyzer --catv-capture <MHz> <file.cs8>               save one lock capture (20 MS/s, cs8)
//! rfanalyzer --catv-file <file.cs8|.cf32>                  analyse a saved capture
//! rfanalyzer --catv-amp-test <MHz> [--vga N]              HackRF gain check on a CW carrier
//!   gains: --amp (default off) --lna <dB, default 8> --vga <dB, default 12>
//! ```
//!
//! The release exe is a GUI program, so redirect its output to see it:
//! `rfanalyzer.exe --catv-sweep > sweep.txt`.

use super::*;
use crate::settings::{SourceConfig, SourceKind};
use crate::source::{self, IqBlock};
use std::io::Write;
use std::time::Duration;

/// Runs a CATV command if the arguments ask for one. Returns true if it did (the app then
/// exits instead of opening its window).
pub fn run(args: &[String]) -> bool {
    let Some(cmd) = args.iter().find(|a| a.starts_with("--catv-")) else {
        return false;
    };
    let pos: Vec<&str> = args
        .iter()
        .skip_while(|a| *a != cmd)
        .skip(1)
        .take_while(|a| !a.starts_with("--"))
        .map(|s| s.as_str())
        .collect();
    let flag = |name: &str| args.iter().any(|a| a == name);
    let value = |name: &str, def: u32| -> u32 {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .and_then(|v| v.parse().ok())
            .unwrap_or(def)
    };
    let mut cfg = SourceConfig {
        kind: SourceKind::HackRf,
        sample_rate: RATE,
        frequency: 474_000_000,
        hackrf_amp: flag("--amp"),
        hackrf_lna: value("--lna", 8),
        hackrf_vga: value("--vga", 12),
        ..SourceConfig::default()
    };
    let mhz = |s: Option<&&str>, d: f64| s.and_then(|v| v.parse::<f64>().ok()).unwrap_or(d);
    let res = match cmd.as_str() {
        "--catv-sweep" => {
            let start = (mhz(pos.first(), 100.0) * 1e6) as u64;
            let stop = (mhz(pos.get(1), 1000.0) * 1e6) as u64;
            sweep_cmd(&mut cfg, start, stop, flag("--probe"))
        }
        "--catv-lock" => {
            let f = (mhz(pos.first(), 474.0) * 1e6) as u64;
            let rounds = mhz(pos.get(1), 3.0) as u32;
            lock_cmd(&mut cfg, f, rounds)
        }
        "--catv-capture" => {
            let f = (mhz(pos.first(), 474.0) * 1e6) as u64;
            let path = pos.get(1).copied().unwrap_or("catv_capture.cs8");
            capture_cmd(&mut cfg, f, path)
        }
        "--catv-file" => file_cmd(pos.first().copied().unwrap_or("")),
        "--catv-amp-test" => {
            let f = (mhz(pos.first(), 350.0) * 1e6) as u64;
            amp_test(&mut cfg, f, value("--vga", 20))
        }
        _ => Err(format!("unknown command {cmd}")),
    };
    if let Err(e) = res {
        println!("ERROR: {e}");
    }
    let _ = std::io::stdout().flush();
    true
}

/// Opens the HackRF and returns it streaming.
fn open(cfg: &SourceConfig) -> Result<(Box<dyn source::Source>, crossbeam_channel::Receiver<IqBlock>), String> {
    let mut src = source::open(cfg)?;
    let (tx, rx) = crossbeam_channel::bounded::<IqBlock>(64);
    src.start(tx)?;
    println!(
        "{} | 20 MS/s | amp {} LNA {} dB VGA {} dB",
        src.description(),
        if cfg.hackrf_amp { "on" } else { "off" },
        cfg.hackrf_lna,
        cfg.hackrf_vga
    );
    Ok((src, rx))
}

/// Feeds blocks to a controller until `done` says so (or `timeout`).
fn drive(
    cfg: &mut SourceConfig,
    ctl: &mut Controller,
    status: &Arc<Mutex<Status>>,
    timeout: Duration,
    mut done: impl FnMut(&CatvStatus) -> bool,
) -> Result<(), String> {
    let (mut src, rx) = open(cfg)?;
    let t0 = Instant::now();
    let mut peak = 0f32;
    let mut clipped = 0usize;
    let mut total = 0usize;
    loop {
        let mut blk = rx
            .recv_timeout(Duration::from_secs(2))
            .map_err(|_| "no samples from the HackRF".to_string())?;
        if rx.len() > 30 {
            ctl.gap = true;
        }
        for s in blk.samples.iter().step_by(16) {
            let m = s.re.abs().max(s.im.abs());
            peak = peak.max(m);
            if m >= 0.99 {
                clipped += 1;
            }
            total += 1;
        }
        let o = ctl.process(&mut blk.samples, blk.frequency, blk.rate);
        if let Some(f) = o.tune {
            cfg.frequency = f;
            src.apply(cfg)?;
        }
        let st = status.lock();
        if let Some(c) = &st.catv {
            if done(c) {
                break;
            }
        }
        drop(st);
        if t0.elapsed() > timeout {
            println!("(timeout)");
            break;
        }
    }
    src.stop();
    println!(
        "input peak {:.2} of full scale, {:.3} % of samples clipped",
        peak,
        100.0 * clipped as f64 / total.max(1) as f64
    );
    Ok(())
}

fn print_report(r: &ChannelReport) {
    println!(
        "{:>9.3} MHz  {:<20} rate {:.4} MS/s (line {:.0} dB)  offset {:+.1} kHz  MER {:.1} dB  [{}]  level {:.1} dBFS  {:.0} ms",
        r.freq as f64 / 1e6,
        r.verdict(),
        r.symbol_rate / 1e6,
        r.rate_line_db,
        r.freq_offset / 1e3,
        r.mer_db,
        r.mer_by_order
            .iter()
            .map(|(o, m)| format!("{o}:{m:.1}"))
            .collect::<Vec<_>>()
            .join(" "),
        r.level_db,
        r.took_ms
    );
    if r.ts_sync || r.fec.packets > 0 {
        println!(
            "           FEC: {} packets, {} clean, {} corrected ({} bytes, {} via erasures), {} failed; mapping {}",
            r.fec.packets, r.fec.clean, r.fec.corrected, r.fec.bytes_fixed, r.fec.by_erasures, r.fec.failed, r.mapping
        );
    }
    for n in &r.notes {
        println!("           - {n}");
    }
}

fn print_ts(t: &ts::TsInfo) {
    println!(
        "TS: {} packets ({} errored, {} CC errors), sections {} ok / {} bad, ts_id {:?}, network {:?} \"{}\"{}",
        t.packets,
        t.errored,
        t.cc_errors,
        t.sections_ok,
        t.sections_bad,
        t.ts_id,
        t.network_id,
        t.network_name,
        if t.utc.is_empty() { String::new() } else { format!(", UTC {}", t.utc) }
    );
    let top: Vec<String> = {
        let mut v: Vec<_> = t.pids.iter().collect();
        v.sort_by(|a, b| b.1.cmp(a.1));
        v.iter().take(12).map(|(p, n)| format!("0x{p:04X}:{n}")).collect()
    };
    println!("PIDs (top): {}", top.join(" "));
    // PIDs seen only once or twice: in a real multiplex almost none, so their number is a
    // rough count of corrupted packets that got through without an error flag
    let rare: u64 = t.pids.values().filter(|&&n| n <= 2).sum();
    println!("PIDs: {} distinct, {} packets on PIDs seen at most twice", t.pids.len(), rare);
    let si: Vec<String> = [0x10u16, 0x11, 0x14]
        .iter()
        .map(|p| format!("0x{p:04X}:{}", t.pids.get(p).copied().unwrap_or(0)))
        .collect();
    println!("SI PIDs: {}", si.join(" "));
    let tabs: Vec<String> = t
        .tables
        .iter()
        .map(|((p, id), (ok, bad))| format!("pid 0x{p:04X} table 0x{id:02X}: {ok} ok/{bad} bad"))
        .collect();
    println!("sections: {}", tabs.join(", "));
    for s in t.services.values() {
        println!(
            "  service {:5}  {:<28} {:<16} {:<10} {}",
            s.id,
            s.name,
            s.provider,
            s.kind_name(),
            if s.scrambled { "scrambled" } else { "free" }
        );
    }
    if !t.other_services.is_empty() {
        println!("SDT other: {} services on other multiplexes", t.other_services.len());
        for ((ts, _), s) in t.other_services.iter().take(60) {
            println!("  ts {:5} service {:5}  {:<28} {:<16} {:<10} {}", ts, s.id, s.name, s.provider, s.kind_name(), if s.scrambled { "scrambled" } else { "free" });
        }
    }
    if !t.muxes.is_empty() {
        println!("NIT: {} multiplexes", t.muxes.len());
        for m in &t.muxes {
            println!(
                "  ts {:5}  {:8.3} MHz  {}-QAM  {:.3} MS/s",
                m.ts_id,
                m.frequency as f64 / 1e6,
                m.qam,
                m.symbol_rate as f64 / 1e6
            );
        }
    }
}

fn sweep_cmd(cfg: &mut SourceConfig, start: u64, stop: u64, probe: bool) -> Result<(), String> {
    let status = Arc::new(Mutex::new(Status::default()));
    let mut ctl = Controller::new(status.clone());
    cfg.frequency = start;
    ctl.action(Action::Sweep {
        start,
        stop,
        continuous: false,
    });
    let t0 = Instant::now();
    drive(cfg, &mut ctl, &status, Duration::from_secs(60), |c| c.sweeps > 0 && !c.busy)?;
    println!("sweep took {:.1} s", t0.elapsed().as_secs_f32());
    let c = status.lock().catv.clone().unwrap_or_default();
    // floor for reference
    let mut sorted: Vec<f32> = c.sweep_db.iter().copied().filter(|v| v.is_finite()).collect();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
    if !sorted.is_empty() {
        println!(
            "levels: floor (10 %) {:.1} dBFS, median {:.1}, max {:.1} (per 100 kHz)",
            sorted[sorted.len() / 10],
            sorted[sorted.len() / 2],
            sorted[sorted.len() - 1]
        );
    }
    println!("{} carriers:", c.carriers.len());
    for k in &c.carriers {
        println!(
            "  {:8.3}–{:8.3} MHz  centre {:8.3}  width {:6.2} MHz  {:6.1} dBFS  ripple {:.1} dB  {}",
            k.lo / 1e6,
            k.hi / 1e6,
            k.tune_freq() as f64 / 1e6,
            k.width() / 1e6,
            k.level_db,
            k.ripple_db,
            k.kind.name()
        );
    }
    // a coarse text spectrum, 2 MHz per line
    if std::env::var_os("CATV_DUMP").is_some() {
        for (i, chunk) in c.sweep_db.chunks(20).enumerate() {
            let m = chunk.iter().copied().fold(f32::MIN, f32::max);
            println!("{:7.1} {:6.1}", (c.sweep_start + i as f64 * 2e6) / 1e6, m);
        }
    }
    if probe {
        let list: Vec<u64> = c
            .carriers
            .iter()
            .filter(|k| k.kind == CarrierKind::Qam)
            .map(|k| k.tune_freq())
            .collect();
        println!("probing {} QAM channels…", list.len());
        let n = list.len();
        ctl.action(Action::Probe(list.clone()));
        drive(cfg, &mut ctl, &status, Duration::from_secs(30 + 3 * n as u64), |c| !c.busy)?;
        let c = status.lock().catv.clone().unwrap_or_default();
        for f in list {
            if let Some(r) = c.probes.get(&f) {
                print_report(r);
                if r.ts_sync {
                    let docsis = r.ts.pids.get(&ts::PID_DOCSIS).copied().unwrap_or(0);
                    println!(
                        "           TS: {} packets, ts_id {:?}, DOCSIS PID packets {}",
                        r.ts.packets, r.ts.ts_id, docsis
                    );
                }
            }
        }
    }
    Ok(())
}

fn lock_cmd(cfg: &mut SourceConfig, f: u64, rounds: u32) -> Result<(), String> {
    let status = Arc::new(Mutex::new(Status::default()));
    let mut ctl = Controller::new(status.clone());
    cfg.frequency = f;
    ctl.action(Action::Lock(f));
    let mut printed = 0;
    drive(cfg, &mut ctl, &status, Duration::from_secs(20 + 10 * rounds as u64), |c| {
        if let Some(r) = &c.lock {
            if r.rounds > printed {
                printed = r.rounds;
                println!("--- round {}", r.rounds);
                print_report(r);
            }
            return r.rounds >= rounds;
        }
        false
    })?;
    if let Some(r) = status.lock().catv.as_ref().and_then(|c| c.lock.clone()) {
        print_ts(&r.ts);
    }
    Ok(())
}

fn capture_cmd(cfg: &mut SourceConfig, f: u64, path: &str) -> Result<(), String> {
    cfg.frequency = f;
    let (mut src, rx) = open(cfg)?;
    let mut raw = Vec::new();
    let mut skip = 4;
    while raw.len() < LOCK_SAMPLES * 2 {
        let blk = rx
            .recv_timeout(Duration::from_secs(2))
            .map_err(|_| "no samples".to_string())?;
        if skip > 0 {
            skip -= 1;
            continue;
        }
        raw.extend_from_slice(&blk.raw);
    }
    src.stop();
    std::fs::write(path, &raw).map_err(|e| e.to_string())?;
    println!("wrote {} samples to {path}", raw.len() / 2);
    Ok(())
}

fn file_cmd(path: &str) -> Result<(), String> {
    let raw = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    let mut x = Vec::new();
    if path.ends_with(".cf32") {
        source::convert_f32(&raw, &mut x);
    } else {
        source::convert_i8(&raw, &mut x);
    }
    println!("{} samples from {path}", x.len());
    // spectrum of the capture in 1 MHz bands (median per band), to see the channel shape and
    // the floor beside it
    {
        use rustfft::num_complex::Complex;
        let n = 4096;
        let fft = rustfft::FftPlanner::<f32>::new().plan_fft_forward(n);
        let mut p = vec![0f32; n];
        for seg in x.chunks_exact(n).take(400) {
            let mut b: Vec<Complex<f32>> = seg
                .iter()
                .enumerate()
                .map(|(i, c)| {
                    let w = 0.5 - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / n as f32).cos();
                    Complex::new(c.re * w, c.im * w)
                })
                .collect();
            fft.process(&mut b);
            for (q, v) in p.iter_mut().zip(&b) {
                *q += v.norm_sqr();
            }
        }
        let mut line = String::new();
        for band in -10..10 {
            let mut v: Vec<f32> = (0..n)
                .filter(|&i| {
                    let k = (i + n / 2) % n; // shifted index
                    let f = (k as f64 - n as f64 / 2.0) * RATE as f64 / n as f64;
                    f >= band as f64 * 1e6 && f < (band + 1) as f64 * 1e6
                })
                .map(|i| 10.0 * p[i].max(1e-20).log10())
                .collect();
            v.sort_by(|a, b| a.partial_cmp(b).unwrap());
            line += &format!("{band:+}:{:.1} ", v[v.len() / 2]);
        }
        println!("PSD by MHz (relative dB): {line}");
    }
    let rs = fec::Rs::new();
    let mut parser = ts::TsParser::new();
    let mut map = None;
    let r = analyse(&x, RATE as f64, 0, &rs, &mut map, &mut parser);
    print_report(&r);
    print_ts(&parser.info);
    Ok(())
}

/// HackRF gain check with a CW carrier of known, constant level at `f` (for example ADF Lab
/// through an attenuator). Tunes 2 MHz below the carrier (away from the DC spike), steps through
/// amp off/on × LNA 0…40 dB at a fixed VGA, and for each setting prints the carrier level, the
/// noise floor and the clipping, both in dBFS. Every step of the LNA should add ~8 dB and the
/// amp ~11–14 dB to the carrier (as long as nothing clips). Then it reopens the HackRF with the
/// amp already on (so a lost on-the-fly command can't fool it) and measures once more.
/// If the amp adds ~0 dB in both cases the amp path is not switching or is damaged (the
/// HackRF's RF amp is the part that dies first from overload).
fn amp_test(cfg: &mut SourceConfig, f: u64, vga: u32) -> Result<(), String> {
    const OFFSET: f64 = 2e6;
    cfg.frequency = f - OFFSET as u64;
    cfg.hackrf_amp = false;
    cfg.hackrf_lna = 0;
    cfg.hackrf_vga = vga;
    let (mut src, rx) = open(cfg)?;
    let mut meter = ToneMeter::new(OFFSET);
    println!("carrier at {:.3} MHz, tuned {:.3} MHz, VGA {vga} dB", f as f64 / 1e6, cfg.frequency as f64 / 1e6);
    println!("  amp  LNA   carrier dBFS   noise dBFS/bin   SNR dB   clipped %");
    let mut results: Vec<(bool, u32, f32)> = Vec::new();
    for amp in [false, true] {
        for lna in [0u32, 8, 16, 24, 32, 40] {
            cfg.hackrf_amp = amp;
            cfg.hackrf_lna = lna;
            src.apply(cfg)?;
            let (t, n, c) = meter.measure(&rx)?;
            println!("  {:>3}  {:>3}   {:>10.1}     {:>12.1}   {:>6.1}   {:>8.3}", if amp { "on" } else { "off" }, lna, t, n, t - n, c);
            results.push((amp, lna, t));
        }
    }
    src.stop();
    drop(src);
    // amp gain: carrier difference amp on − off at the same LNA, where neither setting is near
    // full scale (carrier below −12 dBFS)
    let gains: Vec<f32> = results
        .iter()
        .filter(|r| !r.0)
        .filter_map(|off| {
            let on = results.iter().find(|r| r.0 && r.1 == off.1)?;
            (on.2 < -12.0 && off.2 > -70.0).then_some(on.2 - off.2)
        })
        .collect();
    let verdict = |g: f32| if g > 9.0 { "OK (spec ~11-14 dB)" } else if g > 3.0 { "LOW" } else { "NOT WORKING" };
    if gains.is_empty() {
        println!("amp gain (switched while streaming): no usable pair, try another --vga");
    } else {
        let g = gains.iter().sum::<f32>() / gains.len() as f32;
        println!("amp gain (switched while streaming): {:.1} dB from {} LNA settings -> {}", g, gains.len(), verdict(g));
    }
    // fresh opens at LNA 16: amp set before streaming starts
    let mut fresh = [0f32; 2];
    for (k, amp) in [false, true].into_iter().enumerate() {
        std::thread::sleep(Duration::from_millis(300));
        cfg.hackrf_amp = amp;
        cfg.hackrf_lna = 16;
        let (mut src, rx) = open(cfg)?;
        let (t, n, c) = meter.measure(&rx)?;
        println!("  fresh open, amp {:>3}, LNA 16: carrier {:.1} dBFS, noise {:.1} dBFS/bin, clipped {:.3} %", if amp { "on" } else { "off" }, t, n, c);
        fresh[k] = t;
        src.stop();
    }
    let g = fresh[1] - fresh[0];
    println!("amp gain (set at open): {:.1} dB -> {}", g, verdict(g));
    Ok(())
}

/// Measures a CW carrier `offset` Hz above the tuned frequency: averaged Hann-windowed FFTs,
/// carrier = power in ±4 bins, noise = median bin; both relative to a full-scale complex sine.
struct ToneMeter {
    fft: std::sync::Arc<dyn rustfft::Fft<f32>>,
    win: Vec<f32>,
    wsum: f32,
    bin: usize,
}

impl ToneMeter {
    const N: usize = 4096;
    const FRAMES: usize = 48;

    fn new(offset: f64) -> Self {
        let n = Self::N;
        let win: Vec<f32> = (0..n).map(|i| 0.5 - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / n as f32).cos()).collect();
        Self {
            fft: rustfft::FftPlanner::<f32>::new().plan_fft_forward(n),
            wsum: win.iter().map(|w| w * w).sum(),
            win,
            bin: (offset / RATE as f64 * n as f64).round() as usize,
        }
    }

    /// Returns (carrier dBFS, noise dBFS per bin, clipped %).
    fn measure(&mut self, rx: &crossbeam_channel::Receiver<IqBlock>) -> Result<(f32, f32, f64), String> {
        use rustfft::num_complex::Complex;
        let n = Self::N;
        let recv = || rx.recv_timeout(Duration::from_secs(2)).map_err(|_| "no samples from the HackRF".to_string());
        // let new gains settle: drop ~80 ms of samples and whatever is queued
        let t = Instant::now();
        while t.elapsed() < Duration::from_millis(80) {
            recv()?;
        }
        while rx.try_recv().is_ok() {}
        let mut acc = vec![0f32; n];
        let mut buf: Vec<Complex<f32>> = Vec::with_capacity(n);
        let (mut frames, mut clipped, mut total) = (0, 0usize, 0usize);
        while frames < Self::FRAMES {
            let blk = recv()?;
            for s in &blk.samples {
                if s.re.abs().max(s.im.abs()) >= 0.99 {
                    clipped += 1;
                }
                total += 1;
                buf.push(Complex::new(s.re, s.im) * self.win[buf.len()]);
                if buf.len() == n {
                    self.fft.process(&mut buf);
                    for (a, v) in acc.iter_mut().zip(&buf) {
                        *a += v.norm_sqr();
                    }
                    buf.clear();
                    frames += 1;
                    if frames == Self::FRAMES {
                        break;
                    }
                }
            }
        }
        let scale = 1.0 / (Self::FRAMES as f32 * self.wsum * n as f32);
        let p: Vec<f32> = acc.iter().map(|a| a * scale).collect();
        let tone: f32 = (self.bin - 4..=self.bin + 4).map(|i| p[i]).sum();
        let mut sorted = p.clone();
        sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
        Ok((10.0 * tone.log10(), 10.0 * sorted[n / 2].log10(), 100.0 * clipped as f64 / total.max(1) as f64))
    }
}
