//! Headless Wi-Fi survey: visits channels one by one and prints what the WIFI mode's own
//! decoder ([`crate::wireless::Worker`]) finds on each. Receive only.
//!
//! ```text
//! rfanalyzer --wifi-survey [--band 2|5] [--channels 1,6,11] [--dwell-ms N] [--threshold dB]
//!                          [--amp] [--lna dB] [--vga dB]
//! rfanalyzer --wifi-survey --amp-compare [--rounds N] ...   RF amplifier gain from beacons
//! rfanalyzer --wifi-survey --record file.cs8 --channels 120 --dwell-ms 10000 ...    raw IQ of one channel
//! ```
//!
//! Defaults: 2.4 GHz, all channels of the band, 2000 ms, threshold 8 dB, amp off, LNA 16, VGA 30.
//! `--amp-compare` listens to each channel with the amplifier off and on in turn, several times,
//! and compares the strength of the same access points' beacons in both states.
//!
//! The release exe is a GUI program, so redirect its output to see it:
//! `rfanalyzer.exe --wifi-survey --band 5 > survey.txt`. The output holds the names and addresses
//! of other people's networks: keep it private.

use crate::dsp::wifi;
use crate::settings::{SourceConfig, SourceKind};
use crate::source::{self, IqBlock, Source};
use crate::wireless::{ChanStat, Mode, RATE, Shared, WifiNetwork, WifiStatus, WirelessParams, Worker};
use crossbeam_channel::Receiver;
use parking_lot::Mutex;
use std::collections::BTreeMap;
use std::io::Write;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Samples thrown away after a retune or gain change, while the hardware settles.
const SETTLE: Duration = Duration::from_millis(30);

/// Command line options.
#[derive(Debug, PartialEq)]
struct Opts {
    channels: Vec<u8>,
    dwell: Duration,
    threshold_db: f32,
    amp: bool,
    lna: u32,
    vga: u32,
    /// off/on rounds per channel for `--amp-compare`; None = normal survey
    compare_rounds: Option<u32>,
    /// save the first channel's IQ to this file instead (to test the decoder with)
    record: Option<String>,
}

fn parse(args: &[String]) -> Result<Opts, String> {
    let flag = |name: &str| args.iter().any(|a| a == name);
    let value = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .map(|i| args.get(i + 1).map(|s| s.as_str()).unwrap_or(""))
    };
    let num = |name: &str, def: f32| match value(name) {
        None => Ok(def),
        Some(v) => v
            .parse::<f32>()
            .ok()
            .filter(|n| n.is_finite() && *n >= 0.0)
            .ok_or(format!("{name}: \"{v}\" is not a usable number")),
    };
    let band5 = match value("--band") {
        None | Some("2") => false,
        Some("5") => true,
        Some(v) => return Err(format!("--band must be 2 or 5, not \"{v}\"")),
    };
    // an explicit list may mix both bands; otherwise the whole band is visited
    let channels = match value("--channels") {
        None => wifi::band_channels(band5).to_vec(),
        Some(list) => list
            .split(',')
            .map(|s| {
                s.trim()
                    .parse::<u8>()
                    .ok()
                    .filter(|&c| wifi::channel_of(wifi::channel_freq(c)) == c)
                    .ok_or(format!("--channels: \"{s}\" is not a known channel"))
            })
            .collect::<Result<_, _>>()?,
    };
    Ok(Opts {
        channels,
        dwell: Duration::from_millis(num("--dwell-ms", 2000.0)?.max(100.0) as u64),
        threshold_db: num("--threshold", 8.0)?,
        amp: flag("--amp"),
        lna: num("--lna", 16.0)? as u32,
        vga: num("--vga", 30.0)? as u32,
        compare_rounds: flag("--amp-compare")
            .then(|| num("--rounds", 4.0).map(|n| n.max(1.0) as u32))
            .transpose()?,
        record: match value("--record") {
            Some(p) if p.is_empty() || p.starts_with("--") => {
                return Err("--record needs a file name".into());
            }
            p => p.map(|p| p.to_string()),
        },
    })
}

/// Runs the survey if the arguments ask for it. Returns true if so (the app then exits
/// instead of opening its window).
pub fn run(args: &[String]) -> bool {
    if !args.iter().any(|a| a == "--wifi-survey") {
        return false;
    }
    let res = parse(args).and_then(|o| match (&o.record, o.compare_rounds) {
        (Some(path), _) => record(&o, path),
        (_, Some(rounds)) => amp_compare(&o, rounds),
        _ => survey(&o),
    });
    if let Err(e) = res {
        println!("ERROR: {e}");
    }
    let _ = std::io::stdout().flush();
    true
}

/// The HackRF, streaming at 20 MS/s. Shared with the Bluetooth survey.
pub(crate) struct Radio {
    cfg: SourceConfig,
    src: Box<dyn Source>,
    rx: Receiver<IqBlock>,
}

/// What one visit to a channel gave.
struct Visit {
    status: WifiStatus,
    stat: ChanStat,
    clipped_pct: f32,
}

impl Radio {
    fn open(o: &Opts) -> Result<Self, String> {
        let radio = Self::open_at(wifi::channel_freq(o.channels[0]), o.amp, o.lna, o.vga)?;
        println!("threshold {} dB", o.threshold_db);
        Ok(radio)
    }

    /// Starts the HackRF at a frequency with the given gains.
    pub(crate) fn open_at(freq: u64, amp: bool, lna: u32, vga: u32) -> Result<Self, String> {
        let cfg = SourceConfig {
            kind: SourceKind::HackRf,
            sample_rate: RATE,
            frequency: freq,
            hackrf_amp: amp,
            hackrf_lna: lna,
            hackrf_vga: vga,
            ..SourceConfig::default()
        };
        let mut src = source::open(&cfg)?;
        let (tx, rx) = crossbeam_channel::bounded(64);
        src.start(tx)?;
        println!("{} | 20 MS/s", src.description());
        Ok(Self { cfg, src, rx })
    }

    /// Retunes and throws the samples away that arrive while the hardware settles.
    pub(crate) fn tune(&mut self, freq: u64, amp: bool) -> Result<(), String> {
        self.cfg.frequency = freq;
        self.cfg.hackrf_amp = amp;
        self.src.apply(&self.cfg)?;
        let t0 = Instant::now();
        while t0.elapsed() < SETTLE {
            self.next()?;
        }
        Ok(())
    }

    /// Saves the coming samples (signed 8-bit IQ, 40 MB per second). Returns the share of
    /// values that were clipped, in percent.
    pub(crate) fn save(&mut self, path: &str, dwell: Duration) -> Result<f64, String> {
        let err = |e: std::io::Error| format!("{path}: {e}");
        let mut f =
            std::io::BufWriter::with_capacity(1 << 22, std::fs::File::create(path).map_err(err)?);
        let want = (dwell.as_secs_f64() * RATE as f64) as usize;
        let (mut n, mut clipped) = (0usize, 0usize);
        while n < want {
            let b = self.next()?;
            f.write_all(&b.raw).map_err(err)?;
            n += b.samples.len();
            clipped += b.raw.iter().filter(|&&v| v == 0x7F || v == 0x80).count();
        }
        f.flush().map_err(err)?;
        Ok(50.0 * clipped as f64 / n as f64)
    }

    pub(crate) fn next(&self) -> Result<IqBlock, String> {
        self.rx
            .recv_timeout(Duration::from_secs(2))
            .map_err(|_| "no samples from the HackRF".to_string())
    }

    /// Listens to one channel for the dwell time. Each visit gets a new decoder, so its tables
    /// hold this channel (and these gains) only.
    fn visit(&mut self, ch: u8, amp: bool, o: &Opts) -> Result<Visit, String> {
        self.tune(wifi::channel_freq(ch), amp)?;

        let shared: Shared = Arc::new(Mutex::new(Default::default()));
        let worker = Worker::spawn(
            shared.clone(),
            WirelessParams {
                mode: Mode::Wifi,
                wifi_channel: ch,
                wifi_band5: ch > 14,
                wifi_scan: false,
                wifi_dwell_ms: 0,
                threshold_db: o.threshold_db,
                ble_channel: 37,
                ble_dwell_ms: 0,
            },
        );
        let (mut clipped, mut looked) = (0usize, 0usize);
        let t0 = Instant::now();
        while t0.elapsed() < o.dwell {
            let b = self.next()?;
            // the ADC's end codes are +127 and -128; every 4th sample is plenty
            for s in b.samples.iter().step_by(4) {
                clipped += (s.re.abs().max(s.im.abs()) >= 0.99) as usize;
                looked += 1;
            }
            worker.block(b.samples, b.frequency, b.rate);
        }

        // Let the decoder work off its queue: it is done when two publications in a row carry
        // the same signal time. Samples arriving meanwhile are discarded.
        let mut last: Option<WifiStatus> = None;
        let t0 = Instant::now();
        let status = loop {
            self.next()?;
            let now = shared.lock().wifi.clone();
            if let Some(n) = now {
                match &last {
                    Some(l) if n.serial > l.serial && n.now == l.now => break n,
                    Some(l) if n.serial == l.serial => {}
                    _ => last = Some(n),
                }
            }
            if t0.elapsed() > Duration::from_secs(10) {
                return Err(format!("channel {ch}: the decoder did not finish"));
            }
        };
        let stat = status
            .channels
            .iter()
            .find(|c| c.channel == ch)
            .cloned()
            .ok_or(format!("channel {ch}: no statistics"))?;
        Ok(Visit {
            status,
            stat,
            clipped_pct: 100.0 * clipped as f32 / looked.max(1) as f32,
        })
    }
}

impl Drop for Radio {
    fn drop(&mut self) {
        // libhackrf's callback may be waiting for room in the channel, and stop() waits for the
        // callback: keep emptying the channel until the source is closed
        let rx = self.rx.clone();
        let drain = std::thread::spawn(move || while rx.recv().is_ok() {});
        self.src.stop();
        let _ = drain.join();
    }
}

/// Beacons expected from an access point during `seconds` (its announced interval, or the usual
/// 102.4 ms when none was read).
fn expected_beacons(n: &WifiNetwork, seconds: f64) -> f64 {
    let ms = if n.nominal_ms > 0.0 {
        n.nominal_ms
    } else {
        102.4
    };
    seconds * 1000.0 / ms as f64
}

/// Signal alone, dBFS: the burst power minus the noise that was measured along with it.
fn signal_db(power_db: f32, noise_db: f32) -> f32 {
    let lin = |db: f32| 10f32.powf(db / 10.0);
    10.0 * (lin(power_db) - lin(noise_db)).max(1e-10).log10()
}

/// Network names come from strangers' transmitters: no control characters in the console.
pub(crate) fn show_name(s: &str) -> String {
    if s.is_empty() {
        return "(hidden)".into();
    }
    s.chars()
        .map(|c| if c.is_control() { '?' } else { c })
        .collect()
}

/// An access point as heard on its best channel.
struct Heard {
    net: WifiNetwork,
    noise_db: f32,
    seconds: f64,
    on: Vec<u8>,
}

/// Adds a visit's networks to the table. At 2.4 GHz the channels overlap, so one access point
/// can be decoded on its neighbours too: the visit with most beacons counts.
fn merge(table: &mut BTreeMap<[u8; 6], Heard>, v: &Visit) {
    for n in &v.status.networks {
        let mut on = table
            .get(&n.bssid)
            .map(|h| h.on.clone())
            .unwrap_or_default();
        on.push(v.stat.channel);
        match table.get_mut(&n.bssid) {
            Some(h) if h.net.beacons >= n.beacons => h.on = on,
            _ => {
                table.insert(
                    n.bssid,
                    Heard {
                        net: n.clone(),
                        noise_db: v.stat.noise_db,
                        seconds: v.stat.seconds,
                        on,
                    },
                );
            }
        }
    }
}

fn survey(o: &Opts) -> Result<(), String> {
    let mut radio = Radio::open(o)?;
    println!(
        "amp {} LNA {} dB VGA {} dB, {} ms per channel\n",
        if o.amp { "on" } else { "off" },
        o.lna,
        o.vga,
        o.dwell.as_millis()
    );
    println!(
        "  ch    MHz  noise  clip%  bursts  busy%   DSSS   OFDM  other |    a/g      n     ac     ax | FCS ok    bad  lost"
    );
    let mut table = BTreeMap::new();
    for &ch in &o.channels {
        let v = radio.visit(ch, o.amp, o)?;
        let s = &v.stat;
        println!(
            "{:>4}  {:>5}  {:>5.1}  {:>5.2}  {:>6}  {:>5.1}  {:>5}  {:>5}  {:>5} | {:>6} {:>6} {:>6} {:>6} | {:>6} {:>6}  {:>4}",
            ch,
            wifi::channel_freq(ch) / 1_000_000,
            s.noise_db,
            v.clipped_pct,
            s.bursts,
            s.busy_pct(),
            s.dsss,
            s.ofdm,
            s.other,
            s.gens[0],
            s.gens[1],
            s.gens[2],
            s.gens[3],
            s.frames_ok,
            s.fcs_bad,
            v.status.dropped_blocks
        );
        let _ = std::io::stdout().flush();
        merge(&mut table, &v);
    }
    let mut nets: Vec<_> = table.into_values().collect();
    nets.sort_by(|a, b| b.net.rssi_db.total_cmp(&a.net.rssi_db));
    println!("\n{} access points", nets.len());
    println!(
        "name                              address            ch  security   dBFS    SNR  beacons  of expected  rate Mbit/s  heard on"
    );
    for h in &nets {
        let n = &h.net;
        let want = expected_beacons(n, h.seconds);
        println!(
            "{:<32}  {}  {:>3}  {:<9} {:>5.1}  {:>5.1}  {:>7}  {:>5.0} ({:>3.0} %)  {:>11}  {}",
            show_name(&n.ssid),
            wifi::fmt_mac(&n.bssid),
            // 5 GHz beacons often leave their channel out
            if n.channel == 0 {
                "?".into()
            } else {
                n.channel.to_string()
            },
            n.security,
            n.rssi_db,
            n.rssi_db - h.noise_db,
            n.beacons,
            want,
            100.0 * n.beacons as f64 / want.max(1e-9),
            n.rate_kbps as f32 / 1000.0,
            h.on.iter()
                .map(|c| c.to_string())
                .collect::<Vec<_>>()
                .join(",")
        );
    }
    Ok(())
}

/// Saves the dwell time's samples of the first channel (signed 8-bit IQ, 40 MB per second).
fn record(o: &Opts, path: &str) -> Result<(), String> {
    let freq = wifi::channel_freq(o.channels[0]);
    let mut radio = Radio::open_at(freq, o.amp, o.lna, o.vga)?;
    radio.tune(freq, o.amp)?;
    let clipped = radio.save(path, o.dwell)?;
    println!(
        "channel {}: {:.1} s saved to {path}, {clipped:.2} % of values clipped",
        o.channels[0],
        o.dwell.as_secs_f64()
    );
    Ok(())
}

fn amp_compare(o: &Opts, rounds: u32) -> Result<(), String> {
    let mut radio = Radio::open(o)?;
    println!(
        "amp off/on, LNA {} dB VGA {} dB, {rounds} rounds of {} ms each\n",
        o.lna,
        o.vga,
        o.dwell.as_millis()
    );
    for &ch in &o.channels {
        // per access point: signal (dBFS) and beacons, amp off [0] and on [1]
        let mut aps: BTreeMap<[u8; 6], (String, [Vec<f32>; 2], [u64; 2])> = BTreeMap::new();
        let (mut noise, mut clip) = ([0f32; 2], [0f32; 2]);
        for _ in 0..rounds {
            for amp in [false, true] {
                let v = radio.visit(ch, amp, o)?;
                let k = amp as usize;
                noise[k] += v.stat.noise_db / rounds as f32;
                clip[k] += v.clipped_pct / rounds as f32;
                for n in v.status.networks.iter().filter(|n| n.beacons > 0) {
                    let e = aps.entry(n.bssid).or_default();
                    e.0 = show_name(&n.ssid);
                    e.1[k].push(signal_db(n.rssi_db, v.stat.noise_db));
                    e.2[k] += n.beacons;
                }
            }
        }
        println!(
            "channel {ch}: noise {:.1} -> {:.1} dBFS, clipped {:.2} -> {:.2} %",
            noise[0], noise[1], clip[0], clip[1]
        );
        for (mac, (name, sig, beacons)) in &aps {
            let mean = |v: &Vec<f32>| v.iter().sum::<f32>() / v.len() as f32;
            let show = |v: &Vec<f32>| {
                if v.is_empty() {
                    "-".into()
                } else {
                    format!("{:.1}", mean(v))
                }
            };
            let gain = if sig.iter().any(|s| s.is_empty()) {
                "only heard in one state".into()
            } else {
                format!("gain {:+.1} dB", mean(&sig[1]) - mean(&sig[0]))
            };
            println!(
                "  {:<32} {}  signal {:>5} -> {:>5} dBFS  beacons {:>3} -> {:>3}  {gain}",
                name,
                wifi::fmt_mac(mac),
                show(&sig[0]),
                show(&sig[1]),
                beacons[0],
                beacons[1]
            );
        }
        let _ = std::io::stdout().flush();
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(s: &str) -> Vec<String> {
        s.split_whitespace().map(|s| s.to_string()).collect()
    }

    #[test]
    fn options() {
        let o = parse(&args("--wifi-survey")).unwrap();
        assert_eq!(o.channels, wifi::CHANNELS_24);
        assert!(!o.amp && o.compare_rounds.is_none());
        let o = parse(&args("--wifi-survey --band 5 --amp --lna 32 --threshold 5")).unwrap();
        assert_eq!(o.channels, wifi::CHANNELS_5);
        assert_eq!((o.amp, o.lna, o.vga, o.threshold_db), (true, 32, 30, 5.0));
        let o = parse(&args("--wifi-survey --channels 1,44")).unwrap();
        assert_eq!(o.channels, [1, 44]);
        assert!(parse(&args("--channels 1,37")).is_err());
        assert!(parse(&args("--band 6")).is_err());
        assert!(parse(&args("--dwell-ms soon")).is_err());
    }

    #[test]
    fn signal_without_noise() {
        // equal signal and noise add up to 3 dB more than either
        assert!((signal_db(-37.0, -40.0) - -40.0).abs() < 0.05);
        assert!((signal_db(-10.0, -40.0) - -10.0).abs() < 0.01);
    }
}
