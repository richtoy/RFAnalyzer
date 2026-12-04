//! Link to an ADF Lab transmitter (ESP32 + ADF4351): a background thread fetches
//! `http://<host>/api/rf` about once a second and keeps the latest transmitter settings,
//! so LAB mode can follow the transmitter and compare what was sent with what was received.
//!
//! Plain HTTP/1.0 over `std::net` (no extra crates). `adflab.local` resolves through the
//! operating system's mDNS support; an IP address works too.

use parking_lot::Mutex;
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// What the transmitter reports (fields from ADF Lab's `/api/rf`).
#[derive(Clone, Debug, Default)]
pub struct TxState {
    /// "Carrier", "Morse", "Data", "Hopping", "Sweep"
    pub mode: String,
    /// ADF Lab mode number: 0 carrier, 1 Morse, 2 data, 3 hop, 4 sweep
    pub mode_id: i64,
    /// frequency the PLL actually produces
    pub f_out: f64,
    /// frequency being output right now (follows hops/sweeps)
    pub cur_f: f64,
    pub step: f64,
    /// 0 2-FSK, 1 4-FSK, 2 OOK, 3 4-ASK
    pub data_mod: i64,
    pub data_text: String,
    pub baud: f64,
    pub shift: f64,
    pub morse_text: String,
    pub wpm: f64,
    pub power_dbm: f64,
    pub locked: bool,
    pub rf_live: bool,
    pub rf_on: bool,
    pub hops: Vec<f64>,
    pub int_n: i64,
    pub frac: i64,
    pub modulus: i64,
    pub f_vco: f64,
    pub f_pfd: f64,
}

#[derive(Clone, Debug, Default)]
pub struct LinkStatus {
    pub enabled: bool,
    pub host: String,
    pub ok: bool,
    pub error: String,
    pub tx: Option<TxState>,
    /// seconds since the last good reply
    pub age_s: f32,
}

#[derive(Default)]
struct Shared {
    enabled: bool,
    host: String,
    status: LinkStatus,
    last_ok: Option<Instant>,
}

pub struct Link {
    shared: Arc<Mutex<Shared>>,
}

impl Link {
    pub fn spawn() -> Self {
        let shared = Arc::new(Mutex::new(Shared::default()));
        let sh = shared.clone();
        std::thread::Builder::new()
            .name("adflab-link".into())
            .spawn(move || {
                loop {
                    let (enabled, host) = {
                        let s = sh.lock();
                        (s.enabled, s.host.clone())
                    };
                    if enabled && !host.trim().is_empty() {
                        let r = fetch(&host);
                        let mut s = sh.lock();
                        match r {
                            Ok(tx) => {
                                s.status.ok = true;
                                s.status.error.clear();
                                s.status.tx = Some(tx);
                                s.last_ok = Some(Instant::now());
                            }
                            Err(e) => {
                                s.status.ok = false;
                                s.status.error = e;
                            }
                        }
                    }
                    std::thread::sleep(Duration::from_millis(if enabled { 1000 } else { 300 }));
                }
            })
            .expect("link thread");
        Self { shared }
    }

    pub fn configure(&self, enabled: bool, host: &str) {
        let mut s = self.shared.lock();
        if s.host != host || s.enabled != enabled {
            s.status = LinkStatus::default();
            s.last_ok = None;
        }
        s.enabled = enabled;
        s.host = host.to_string();
    }

    pub fn status(&self) -> LinkStatus {
        let s = self.shared.lock();
        let mut st = s.status.clone();
        st.enabled = s.enabled;
        st.host = s.host.clone();
        st.age_s = s
            .last_ok
            .map(|t| t.elapsed().as_secs_f32())
            .unwrap_or(f32::INFINITY);
        if st.age_s > 5.0 {
            st.ok = false;
        }
        st
    }
}

fn fetch(host: &str) -> Result<TxState, String> {
    let host = host
        .trim()
        .trim_start_matches("http://")
        .trim_end_matches('/');
    let (name, port) = match host.rsplit_once(':') {
        Some((h, p)) if p.parse::<u16>().is_ok() => (h, p.parse::<u16>().unwrap()),
        _ => (host, 80),
    };
    let addr = (name, port)
        .to_socket_addrs()
        .map_err(|e| format!("cannot resolve {name}: {e}"))?
        .next()
        .ok_or("no address")?;
    let mut s = TcpStream::connect_timeout(&addr, Duration::from_millis(1500))
        .map_err(|e| format!("cannot connect: {e}"))?;
    s.set_read_timeout(Some(Duration::from_millis(2000))).ok();
    s.set_write_timeout(Some(Duration::from_millis(1000))).ok();
    write!(
        s,
        "GET /api/rf HTTP/1.0\r\nHost: {name}\r\nConnection: close\r\n\r\n"
    )
    .map_err(|e| e.to_string())?;
    let mut buf = Vec::new();
    s.read_to_end(&mut buf).map_err(|e| format!("read: {e}"))?;
    let text = String::from_utf8_lossy(&buf);
    let body = text
        .split_once("\r\n\r\n")
        .map(|(_, b)| b)
        .ok_or("bad HTTP reply")?;
    if !text.starts_with("HTTP/1.1 200") && !text.starts_with("HTTP/1.0 200") {
        return Err(format!(
            "HTTP error ({}); update ADF Lab firmware for /api/rf",
            text.lines().next().unwrap_or("")
        ));
    }
    parse(body)
}

/// Parses ADF Lab's `/api/rf` JSON: `{"state":{"rf":{..},"pll":{..},"hops":[..]},"status":{..}}`.
pub fn parse(body: &str) -> Result<TxState, String> {
    let v: serde_json::Value = serde_json::from_str(body).map_err(|e| format!("bad JSON: {e}"))?;
    let rf = &v["state"]["rf"];
    let pll = &v["state"]["pll"];
    let st = &v["status"];
    let f = |x: &serde_json::Value| x.as_f64().unwrap_or(0.0);
    let i = |x: &serde_json::Value| x.as_i64().unwrap_or(0);
    let s = |x: &serde_json::Value| x.as_str().unwrap_or("").to_string();
    Ok(TxState {
        mode: s(&st["mode"]),
        mode_id: i(&rf["mode"]),
        f_out: f(&pll["fOut"]),
        cur_f: f(&st["curF"]),
        step: f(&pll["step"]),
        data_mod: i(&rf["dataMod"]),
        data_text: s(&rf["dataText"]),
        baud: f(&rf["baud"]),
        shift: f(&rf["shift"]),
        morse_text: s(&rf["morseText"]),
        wpm: f(&rf["wpm"]),
        power_dbm: f(&pll["dbm"]),
        locked: st["locked"].as_bool().unwrap_or(false),
        rf_live: st["rfLive"].as_bool().unwrap_or(false),
        rf_on: rf["rfOn"].as_bool().unwrap_or(false),
        hops: v["state"]["hops"]
            .as_array()
            .map(|a| a.iter().filter_map(|x| x.as_f64()).collect())
            .unwrap_or_default(),
        int_n: i(&pll["int"]),
        frac: i(&pll["frac"]),
        modulus: i(&pll["mod"]),
        f_vco: f(&pll["fVco"]),
        f_pfd: f(&pll["fPfd"]),
    })
}

#[cfg(test)]
mod tests {
    #[test]
    fn parses_adflab_reply() {
        let body = r#"{"state":{"t":"state","rf":{"freq":433920000,"mode":2,"dataMod":1,"dataText":"HI","baud":100,"shift":5000,"rfOn":true,"morseText":"VVV","wpm":15},
            "pll":{"fOut":433920177,"step":763.1,"dbm":-4,"int":138,"frac":3499,"mod":4095,"fVco":3471361416,"fPfd":25000000},"hops":[433050000,433150000]},
            "status":{"t":"status","locked":true,"rfLive":true,"curF":433920177,"mode":"4-FSK"}}"#;
        let t = super::parse(body).unwrap();
        assert_eq!(t.mode_id, 2);
        assert_eq!(t.data_mod, 1);
        assert_eq!(t.data_text, "HI");
        assert!((t.f_out - 433_920_177.0).abs() < 1.0);
        assert_eq!(t.hops.len(), 2);
        assert!(t.locked);
    }
}
