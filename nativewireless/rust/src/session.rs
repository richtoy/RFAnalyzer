//! What an app that can't use the Rust structures directly (the Android one) needs around the
//! [`Worker`]: settings and tables as JSON, and the channel scan's timing.
//!
//! ```text
//!  settings JSON ─▶ Session ─▶ Worker
//!  samples       ─▶    │
//!                      ├─▶ tune_freq()  where the radio should be now (steps while scanning)
//!                      └─▶ tables()     JSON, or None when nothing changed since the last call
//! ```
//!
//! The JSON holds what a phone screen shows: addresses and names already as text, times as
//! seconds ago, the long lists cut to their first rows.

use crate::ble::{addr_kind, fmt_addr};
use crate::wifi::{channel_freq, fmt_mac};
use crate::worker::{self, BleStatus, Mode, Shared, WifiStatus, WirelessParams, Worker, bt_freq};
use crate::C32;
use serde_json::{Value, json};
use std::time::Instant;

/// Rows sent of the long tables.
const MAX_DEVICES: usize = 80;
const MAX_PACKETS: usize = 40;

/// Reads the settings; anything missing or of the wrong type gets the Windows app's default.
pub fn params_from_json(text: &str) -> WirelessParams {
    let v: Value = serde_json::from_str(text).unwrap_or(Value::Null);
    let num = |k: &str, default: u64| v[k].as_u64().unwrap_or(default);
    WirelessParams {
        mode: if v["mode"] == "bt" { Mode::Bt } else { Mode::Wifi },
        wifi_channel: num("wifi_channel", 6).min(255) as u8,
        wifi_band5: v["wifi_band5"].as_bool().unwrap_or(false),
        wifi_scan: v["wifi_scan"].as_bool().unwrap_or(false),
        wifi_dwell_ms: num("wifi_dwell_ms", 400).clamp(100, 5000) as u32,
        threshold_db: (v["threshold_db"].as_f64().unwrap_or(8.0) as f32).clamp(3.0, 30.0),
        ble_channel: num("bt_channel", 37).min(255) as u8,
        ble_dwell_ms: num("bt_dwell_ms", 2000).clamp(200, 20_000) as u32,
    }
}

pub struct Session {
    worker: Worker,
    tables: Shared,
    params: WirelessParams,
    /// dwell periods since the scan started, and when the current one began
    step: usize,
    since: Instant,
    last_serial: u64,
}

impl Session {
    pub fn new(params: WirelessParams) -> Self {
        let tables = Shared::default();
        Self {
            worker: Worker::spawn(tables.clone(), params.clone()),
            tables,
            params,
            step: 0,
            since: Instant::now(),
            last_serial: 0,
        }
    }

    pub fn set_params(&mut self, p: WirelessParams) {
        let key = |p: &WirelessParams| {
            (p.mode, p.scanning(), p.wifi_band5, p.wifi_channel, p.ble_channel)
        };
        if key(&p) != key(&self.params) {
            self.step = 0;
            self.since = Instant::now();
        }
        self.params = p.clone();
        self.worker.params(p);
    }

    /// Clears the tables and counters.
    pub fn reset(&self) {
        self.worker.reset();
    }

    /// Interleaved I/Q received at `center`. Never waits: a decoder that is behind loses the block.
    pub fn feed(&self, iq: &[f32], center: u64, rate: u32) {
        let samples = iq.chunks_exact(2).map(|s| C32::new(s[0], s[1])).collect();
        self.worker.block(samples, center, rate);
    }

    /// Centre frequency the radio should be on now. While scanning, call it often enough for
    /// the dwell time: a step is taken when the time on the current channel is over.
    pub fn tune_freq(&mut self) -> u64 {
        if self.params.scanning() && self.since.elapsed() >= self.params.dwell() {
            self.step += 1;
            self.since = Instant::now();
        }
        self.params.tune_freq(self.params.channel_at(self.step))
    }

    /// The tables as JSON, or None if they are the ones returned last.
    pub fn tables(&mut self) -> Option<String> {
        let snap = self.tables.lock().clone();
        let (serial, v) = match (&snap.wifi, &snap.ble) {
            (Some(w), _) => (w.serial, wifi_json(w)),
            (_, Some(b)) => (b.serial, bt_json(b)),
            _ => return None,
        };
        if serial == self.last_serial {
            return None;
        }
        self.last_serial = serial;
        Some(v.to_string())
    }
}

/// Seconds since signal time `t`, with one decimal.
fn ago(now: f64, t: f64) -> f64 {
    ((now - t).max(0.0) * 10.0).round() / 10.0
}

fn opt_mac(a: &Option<[u8; 6]>) -> String {
    match a {
        Some([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]) => "broadcast".into(),
        Some(a) => fmt_mac(a),
        None => String::new(),
    }
}

fn wifi_json(s: &WifiStatus) -> Value {
    // the packet timing strip: the last second, as [µs before the newest burst's end, length µs,
    // kind, dB over the noise] one after the other
    let end = s
        .timeline
        .iter()
        .map(|m| m.t + m.dur_us as f64 * 1e-6)
        .fold(0.0, f64::max);
    let strip: Vec<i64> = s
        .timeline
        .iter()
        .filter(|m| m.t > end - 1.0)
        .flat_map(|m| {
            [
                ((end - m.t) * 1e6) as i64,
                m.dur_us as i64,
                m.kind as i64,
                (m.power_db - s.noise_db) as i64,
            ]
        })
        .collect();
    json!({
        "mode": "wifi",
        "channel": s.channel,
        "mhz": channel_freq(s.channel) / 1_000_000,
        "rate_ok": s.rate_ok,
        "scanning": s.scanning,
        "noise_db": s.noise_db,
        "bursts_per_s": s.bursts_per_s,
        "load": s.load,
        "reduced": s.reduced,
        "dropped": s.dropped_blocks,
        "ok": s.frames_ok + s.ofdm_ok,
        "bad": s.fcs_bad + s.ofdm_bad,
        "gens": s.gens,
        "strip": strip,
        "channels": s.channels.iter().map(|c| json!({
            "channel": c.channel, "seconds": c.seconds, "busy": c.busy_pct(), "bursts": c.bursts,
            "noise_db": c.noise_db, "ok": c.frames_ok, "bad": c.fcs_bad, "gens": c.gens,
        })).collect::<Vec<_>>(),
        "networks": s.networks.iter().take(MAX_DEVICES).map(|n| json!({
            "bssid": fmt_mac(&n.bssid), "ssid": n.ssid,
            "channel": if n.channel > 0 { n.channel } else { n.heard_on },
            "security": n.security, "snr": n.rssi_db - s.noise_db, "dbfs": n.rssi_db,
            "beacons": n.beacons + n.probe_responses, "nominal_ms": n.nominal_ms,
            "measured_ms": n.measured_ms, "rate_kbps": n.rate_kbps, "ago": ago(s.now, n.last_s),
        })).collect::<Vec<_>>(),
        "stations": s.stations.iter().take(MAX_DEVICES).map(|d| json!({
            "mac": fmt_mac(&d.mac), "bssid": fmt_mac(&d.bssid),
            "network": s.networks.iter().find(|n| n.bssid == d.bssid).map_or("", |n| &n.ssid),
            "frames": d.frames, "max_mbps": d.max_rate, "dbfs": d.rssi_db, "ago": ago(s.now, d.last_s),
        })).collect::<Vec<_>>(),
        "clients": s.clients.iter().take(MAX_DEVICES).map(|c| json!({
            "mac": fmt_mac(&c.mac), "random": c.mac[0] & 2 != 0, "probes": c.probes,
            "frames": c.frames, "dbfs": c.rssi_db, "ago": ago(s.now, c.last_s),
        })).collect::<Vec<_>>(),
        "packets": s.frames.iter().take(MAX_PACKETS).map(|f| json!({
            "ago": ago(s.now, f.t), "channel": f.channel, "type": f.name, "rate_kbps": f.rate_kbps,
            "from": opt_mac(&f.src), "to": opt_mac(&f.dst), "bytes": f.bytes, "us": f.dur_us,
            "gap_us": f.gap_us, "dbfs": f.rssi_db, "ok": f.fcs_ok, "ssid": f.ssid,
        })).collect::<Vec<_>>(),
    })
}

fn bt_json(s: &BleStatus) -> Value {
    // the last 10 s of good packets, as [ms ago, channel, dB over the noise] one after the other
    let strip: Vec<i64> = s
        .timeline
        .iter()
        .flat_map(|&(t, ch, rssi)| {
            [
                ((s.now - t).max(0.0) * 1e3) as i64,
                ch as i64,
                (rssi - s.noise_db) as i64,
            ]
        })
        .collect();
    json!({
        "mode": "bt",
        "channel": s.channel,
        "mhz": if s.channel == 0 { 0 } else { bt_freq(s.channel) / 1_000_000 },
        "is_classic": worker::is_classic(s.channel),
        "rate_ok": s.rate_ok,
        "scanning": s.cycling,
        "noise_db": s.noise_db,
        "load": s.load,
        "dropped": s.dropped_blocks,
        "classic_s": s.classic_s,
        "strip": strip,
        "per_channel": s.per_channel.iter().enumerate().map(|(i, c)| json!({
            "channel": 37 + i, "ok": c.0, "bad": c.1, "seconds": c.2,
        })).collect::<Vec<_>>(),
        "devices": s.devices.iter().take(MAX_DEVICES).map(|d| {
            let (letter, kind) = addr_kind(&d.addr, d.random);
            json!({
                "addr": fmt_addr(&d.addr), "letter": letter, "kind": kind,
                "name": d.name, "what": d.what, "company": d.company, "services": d.services,
                "pdus": d.kinds, "snr": d.rssi_db - s.noise_db, "count": d.count,
                "per_ch": d.per_ch, "interval_ms": d.interval_ms, "tx_power": d.tx_power,
                "cfo_khz": d.cfo_khz, "ago": ago(s.now, d.last_s),
            })
        }).collect::<Vec<_>>(),
        "classic": s.classic.iter().take(MAX_DEVICES).map(|c| {
            let [_, a, b, d] = c.lap.to_be_bytes();
            let uap = c.uap.map_or("??".into(), |u| format!("{u:02X}"));
            json!({
                "addr": format!("??:??:{uap}:{a:02X}:{b:02X}:{d:02X}"), "state": c.state,
                "packets": c.packets, "dbfs": c.rssi_db, "channels": c.channels,
                "longest_us": c.longest_us, "ago": ago(s.now, c.last_s),
                "types": c.kinds.iter().take(3).map(|(k, n)| format!("{k}: {n}")).collect::<Vec<_>>(),
            })
        }).collect::<Vec<_>>(),
        "packets": s.packets.iter().take(MAX_PACKETS).map(|p| json!({
            "ago": ago(s.now, p.t), "channel": p.channel,
            "type": match p.aux {
                Some(a) => format!("{} → ch {} ({})", p.pdu, a.channel, a.phy),
                None => p.pdu.to_string(),
            },
            "from": p.addr.map(|a| fmt_addr(&a)).unwrap_or_default(), "name": p.name,
            "bytes": p.bytes, "snr": p.rssi_db - s.noise_db, "ok": p.crc_ok, "fixed": p.fixed,
        })).collect::<Vec<_>>(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ble::tests::{adv_pdu, ble_signal};
    use crate::wifi::tests::{beacon_psdu, dsss_packet};
    use std::time::Duration;

    /// Feeds the signal and returns the tables once they contain `want`.
    fn run(params: &str, x: &[C32], want: &str) -> Value {
        let mut s = Session::new(params_from_json(params));
        let center = s.tune_freq();
        let iq: Vec<f32> = x.iter().flat_map(|s| [s.re, s.im]).collect();
        // the first blocks after tuning are skipped
        for _ in 0..worker::SETTLE_BLOCKS {
            s.feed(&vec![0.0; 262_144], center, worker::RATE);
        }
        for b in iq.chunks(262_144) {
            s.feed(b, center, worker::RATE);
        }
        let t0 = Instant::now();
        loop {
            assert!(t0.elapsed() < Duration::from_secs(20), "no {want} in the tables");
            std::thread::sleep(Duration::from_millis(50));
            if let Some(t) = s.tables().filter(|t| t.contains(want)) {
                // RFA_JSON=<directory>: writes the tables the Android app's unit tests read
                if let Ok(dir) = std::env::var("RFA_JSON") {
                    let name = if params.contains("\"bt\"") { "bt" } else { "wifi" };
                    std::fs::write(format!("{dir}/{name}.json"), &t).unwrap();
                }
                return serde_json::from_str(&t).unwrap();
            }
        }
    }

    #[test]
    fn wifi_tables_as_json() {
        let mut x = dsss_packet(
            &beacon_psdu("Say \"hi\"", [2, 0, 0, 0, 0, 0x1F], 6),
            false, 0.0, 20.0, 0.0, 1,
        );
        x.resize(600_000, C32::new(0.0, 0.0));
        let v = run(r#"{"mode":"wifi","wifi_channel":6}"#, &x, "Say");
        assert_eq!(v["channel"], 6);
        assert_eq!(v["networks"][0]["ssid"], "Say \"hi\"");
        assert_eq!(v["networks"][0]["bssid"], "02:00:00:00:00:1F");
        assert_eq!(v["channels"].as_array().unwrap().len(), 13);
        assert_eq!(v["strip"].as_array().unwrap().len() % 4, 0);
    }

    #[test]
    fn bt_tables_as_json() {
        let mut x = ble_signal(&adv_pdu([0xC0, 1, 2, 3, 4, 5], "Test tag"), 38, 0.0, 20.0, 3);
        x.resize(600_000, C32::new(0.0, 0.0));
        let v = run(r#"{"mode":"bt","bt_channel":38}"#, &x, "Test tag");
        assert_eq!(v["devices"][0]["name"], "Test tag");
        assert_eq!(v["channel"], 38);
        assert_eq!(v["strip"].as_array().unwrap().len(), 3);
    }

    #[test]
    fn scan_steps_through_the_band() {
        let mut s = Session::new(params_from_json(
            r#"{"mode":"wifi","wifi_band5":true,"wifi_scan":true,"wifi_dwell_ms":100}"#,
        ));
        assert_eq!(s.tune_freq(), channel_freq(36));
        assert_eq!(s.tune_freq(), channel_freq(36));
        std::thread::sleep(Duration::from_millis(110));
        assert_eq!(s.tune_freq(), channel_freq(40));
        // a fixed channel ends the scan; a bad one falls back to the band's first
        s.set_params(params_from_json(r#"{"mode":"wifi","wifi_channel":200}"#));
        assert_eq!(s.tune_freq(), channel_freq(1));
    }
}
