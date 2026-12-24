//! Headless Bluetooth survey: listens to the BLE advertising channels one by one and prints
//! what the BT mode's own decoder ([`crate::wireless::Worker`]) finds. Receive only.
//!
//! ```text
//! rfanalyzer --bt-survey [--channels 37,38,39] [--dwell-ms N] [--amp] [--lna dB] [--vga dB]
//! rfanalyzer --bt-survey --classic ...            classic Bluetooth instead, four ranges
//! rfanalyzer --bt-survey --record file.cs8 [--channels 37 | --mhz 2441] ...   raw IQ
//! ```
//!
//! Defaults: all three channels, 10 s each, amp off, LNA 16, VGA 30. `--mhz` records with the
//! hardware tuned to exactly that frequency; `--channels` tunes 5 MHz below the channel, as the
//! BT mode does.
//!
//! The output holds names and addresses of other people's devices: keep it private.

use crate::dsp::ble;
use crate::settings::Mode;
use crate::wifi_survey::{Radio, show_name};
use crate::wireless::{self, BleStatus, Shared, WirelessParams, Worker};
use parking_lot::Mutex;
use std::io::Write;
use std::sync::Arc;
use std::time::{Duration, Instant};

#[derive(Debug, PartialEq)]
struct Opts {
    channels: Vec<u8>,
    dwell: Duration,
    amp: bool,
    lna: u32,
    vga: u32,
    record: Option<String>,
    /// hardware frequency for a recording, Hz
    freq: Option<u64>,
}

fn parse(args: &[String]) -> Result<Opts, String> {
    let value = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .map(|i| args.get(i + 1).map(|s| s.as_str()).unwrap_or(""))
    };
    let num = |name: &str, def: u32| match value(name) {
        None => Ok(def),
        Some(v) => v
            .parse::<u32>()
            .map_err(|_| format!("{name}: \"{v}\" is not a usable number")),
    };
    let classic = args.iter().any(|a| a == "--classic");
    let channels = if classic {
        wireless::CLASSIC_RANGES.to_vec()
    } else {
        value("--channels")
            .unwrap_or("37,38,39")
            .split(',')
            .map(|s| {
                s.trim()
                    .parse::<u8>()
                    .ok()
                    .filter(|c| (37..=39).contains(c))
                    .ok_or(format!("--channels: \"{s}\" is not 37, 38 or 39"))
            })
            .collect::<Result<Vec<_>, _>>()?
    };
    Ok(Opts {
        channels,
        dwell: Duration::from_millis(num("--dwell-ms", 10_000)?.max(100) as u64),
        amp: args.iter().any(|a| a == "--amp"),
        lna: num("--lna", 16)?,
        vga: num("--vga", 30)?,
        record: match value("--record") {
            Some(p) if p.is_empty() || p.starts_with("--") => {
                return Err("--record needs a file name".into());
            }
            p => p.map(|p| p.to_string()),
        },
        freq: match value("--mhz") {
            None => None,
            Some(_) => Some(num("--mhz", 0)? as u64 * 1_000_000),
        },
    })
}

/// Runs the survey if the arguments ask for it. Returns true if so (the app then exits
/// instead of opening its window).
pub fn run(args: &[String]) -> bool {
    if !args.iter().any(|a| a == "--bt-survey") {
        return false;
    }
    let res = parse(args).and_then(|o| match &o.record {
        Some(path) => record(&o, path),
        None => survey(&o),
    });
    if let Err(e) = res {
        println!("ERROR: {e}");
    }
    let _ = std::io::stdout().flush();
    true
}

fn tune_freq(ch: u8) -> u64 {
    if wireless::is_classic(ch) {
        wireless::bt_freq(ch)
    } else {
        ble::adv_freq(ch) - ble::TUNE_OFFSET
    }
}

fn record(o: &Opts, path: &str) -> Result<(), String> {
    let freq = o.freq.unwrap_or(tune_freq(o.channels[0]));
    let mut radio = Radio::open_at(freq, o.amp, o.lna, o.vga)?;
    radio.tune(freq, o.amp)?;
    let clipped = radio.save(path, o.dwell)?;
    println!(
        "{} MHz: {:.1} s saved to {path}, {clipped:.2} % of values clipped",
        freq / 1_000_000,
        o.dwell.as_secs_f64()
    );
    Ok(())
}

fn survey(o: &Opts) -> Result<(), String> {
    let mut radio = Radio::open_at(tune_freq(o.channels[0]), o.amp, o.lna, o.vga)?;
    println!(
        "amp {} LNA {} dB VGA {} dB, {} ms per channel\n",
        if o.amp { "on" } else { "off" },
        o.lna,
        o.vga,
        o.dwell.as_millis()
    );
    // one decoder for all channels, so a device heard on several is one row
    let shared: Shared = Arc::new(Mutex::new(Default::default()));
    let worker = Worker::spawn(
        shared.clone(),
        WirelessParams {
            mode: Mode::Bt,
            wifi_channel: 1,
            wifi_band5: false,
            wifi_scan: false,
            wifi_dwell_ms: 0,
            threshold_db: 8.0,
            ble_channel: 0,
            ble_dwell_ms: 0,
        },
    );
    if !wireless::is_classic(o.channels[0]) {
        println!("  ch    MHz  noise  clip%  packets  /s      bad CRC");
    }
    let mut status = BleStatus::default();
    for &ch in &o.channels {
        radio.tune(tune_freq(ch), o.amp)?;
        let (mut clipped, mut looked) = (0usize, 0usize);
        let t0 = Instant::now();
        while t0.elapsed() < o.dwell {
            let b = radio.next()?;
            for s in b.samples.iter().step_by(4) {
                clipped += (s.re.abs().max(s.im.abs()) >= 0.99) as usize;
                looked += 1;
            }
            worker.block(b.samples, b.frequency, b.rate);
        }
        status = drain(&radio, &shared)?;
        if wireless::is_classic(ch) {
            println!(
                "{} MHz: {:.2} % clipped, {} piconets so far",
                wireless::bt_freq(ch) / 1_000_000,
                100.0 * clipped as f32 / looked.max(1) as f32,
                status.classic.len()
            );
            continue;
        }
        let (ok, bad, secs) = status.per_channel[(ch - 37) as usize];
        println!(
            "  {ch}   {}  {:>5.1}  {:>5.2}  {ok:>7}  {:>6.1}  {bad:>7}",
            ble::adv_freq(ch) / 1_000_000,
            status.noise_db,
            100.0 * clipped as f32 / looked.max(1) as f32,
            ok as f64 / secs.max(1e-9),
        );
        let _ = std::io::stdout().flush();
    }
    println!(
        "\ndecoder load {:.0} %, {} blocks lost",
        100.0 * status.load,
        status.dropped_blocks
    );
    if wireless::is_classic(o.channels[0]) {
        println!("\nLAP     UAP    dBFS  packets  channels  longest  state / packet types");
        for c in &status.classic {
            println!(
                "{:06X}  {}  {:>5.1}  {:>7}  {:>8}  {:>4.0} us  {} / {}",
                c.lap,
                c.uaps
                    .map_or("?    ".into(), |u| format!("{:02X}/{:02X}", u[0], u[1])),
                c.rssi_db,
                c.packets,
                c.channels,
                c.longest_us,
                c.state,
                c.kinds
                    .iter()
                    .map(|(k, n)| format!("{k}: {n}"))
                    .collect::<Vec<_>>()
                    .join(", ")
            );
        }
        return Ok(());
    }
    println!("{} devices", status.devices.len());
    println!(
        "address              k    dBFS  packets  37/38/39        interval  kinds / what / maker / services / name"
    );
    for d in &status.devices {
        println!(
            "{}  {}  {:>6.1}  {:>7}  {:<14}  {:>5.0} ms  {} / {} / {} / {} / {}",
            ble::fmt_addr(&d.addr),
            ble::addr_kind(&d.addr, d.random).0,
            d.rssi_db,
            d.count,
            format!("{}/{}/{}", d.per_ch[0], d.per_ch[1], d.per_ch[2]),
            d.interval_ms,
            d.kinds.join(" "),
            d.what.unwrap_or("-"),
            d.company.as_deref().unwrap_or("-"),
            if d.services.is_empty() {
                "-".into()
            } else {
                d.services.join(",")
            },
            d.name.as_deref().map(show_name).unwrap_or("-".into()),
        );
    }
    Ok(())
}

/// Lets the decoder work off its queue: it is done when two publications in a row carry the
/// same signal time. Samples arriving meanwhile are discarded.
fn drain(radio: &Radio, shared: &Shared) -> Result<BleStatus, String> {
    let mut last: Option<BleStatus> = None;
    let t0 = Instant::now();
    while t0.elapsed() < Duration::from_secs(10) {
        radio.next()?;
        if let Some(n) = shared.lock().ble.clone() {
            match &last {
                Some(l) if n.serial > l.serial && n.now == l.now => return Ok(n),
                Some(l) if n.serial == l.serial => {}
                _ => last = Some(n),
            }
        }
    }
    Err("the decoder did not finish".into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn options() {
        let args = |s: &str| -> Vec<String> { s.split(' ').map(|s| s.to_string()).collect() };
        let o = parse(&args("--bt-survey")).unwrap();
        assert_eq!(o.channels, [37, 38, 39]);
        assert!(!o.amp && o.record.is_none() && o.freq.is_none());
        let o = parse(&args(
            "--bt-survey --record a.cs8 --mhz 2441 --amp --lna 32",
        ))
        .unwrap();
        assert_eq!(o.freq, Some(2_441_000_000));
        assert_eq!((o.amp, o.lna, o.vga), (true, 32, 30));
        let o = parse(&args("--bt-survey --classic")).unwrap();
        assert_eq!(o.channels, wireless::CLASSIC_RANGES);
        assert!(parse(&args("--bt-survey --channels 5")).is_err());
        assert!(parse(&args("--bt-survey --mhz x")).is_err());
    }
}
