//! WIFI and BT modes: a decoder thread fed with the raw 20 MS/s stream, and the tables it
//! builds (networks, phones probing, channel occupancy, packet timing; BLE devices).
//!
//! ```text
//!  engine thread ──Msg::Block (moved Vec<C32>)──▶ "wireless" thread ──snapshot every 250 ms──▶ Status.wifi / .ble
//!  (also retunes for the channel scan)            WifiReceiver / BleReceiver
//! ```
//!
//! The engine owns the source, so it does the retuning when scanning Wi-Fi channels or cycling
//! the three BLE advertising channels; the decoder works out the channel from each block's
//! centre frequency and restarts its receiver whenever that changes.

use crate::dsp::ble::{self, BlePacket, BleReceiver};
use crate::dsp::wifi::{self, Burst, BurstKind, DsssResult, WifiReceiver};
use crate::dsp::C32;
use crate::settings::Mode;
use crossbeam_channel::{bounded, Receiver, Sender, TrySendError};
use parking_lot::Mutex;
use std::collections::{HashMap, VecDeque};
use std::sync::Arc;
use std::time::{Duration, Instant};

pub const RATE: u32 = 20_000_000;

/// Settings the UI sends (whole struct on every change).
#[derive(Clone, Debug, PartialEq)]
pub struct WirelessParams {
    pub mode: Mode,
    /// Wi-Fi channel 1–13 to listen on (when not scanning)
    pub wifi_channel: u8,
    pub wifi_scan: bool,
    /// time on each channel while scanning
    pub wifi_dwell_ms: u32,
    /// burst detector threshold above the noise floor
    pub threshold_db: f32,
    /// BLE advertising channel 37/38/39, or 0 to cycle through all three
    pub ble_channel: u8,
    pub ble_dwell_ms: u32,
}

impl WirelessParams {
    /// Channel to tune to now. `step` counts dwell periods since the scan started.
    pub fn channel_at(&self, step: usize) -> u8 {
        match self.mode {
            Mode::Wifi if self.wifi_scan => (step % 13) as u8 + 1,
            Mode::Wifi => self.wifi_channel.clamp(1, 13),
            _ if self.ble_channel == 0 => [37, 38, 39][step % 3],
            _ => self.ble_channel,
        }
    }
    pub fn scanning(&self) -> bool {
        match self.mode {
            Mode::Wifi => self.wifi_scan,
            _ => self.ble_channel == 0,
        }
    }
    pub fn dwell(&self) -> Duration {
        Duration::from_millis(match self.mode {
            Mode::Wifi => self.wifi_dwell_ms,
            _ => self.ble_dwell_ms,
        } as u64)
    }
    /// Hardware centre frequency (as displayed) for a channel.
    pub fn tune_freq(&self, ch: u8) -> u64 {
        match self.mode {
            Mode::Wifi => wifi::channel_freq(ch),
            _ => ble::adv_freq(ch) - ble::TUNE_OFFSET,
        }
    }
}

// ------------------------------------------------------------------ snapshots for the UI

#[derive(Clone, Debug, Default)]
pub struct WifiNetwork {
    pub bssid: [u8; 6],
    pub ssid: String,
    /// from the beacon's DS Parameter Set (0 = not given)
    pub channel: u8,
    /// channel the receiver was on
    pub heard_on: u8,
    pub security: String,
    pub rssi_db: f32,
    pub beacons: u64,
    pub probe_responses: u64,
    pub last_s: f64,
    /// interval announced in the beacon, ms
    pub nominal_ms: f32,
    /// interval measured between received beacons, ms (0 = not yet)
    pub measured_ms: f32,
    pub rate_kbps: u32,
    last_beacon_s: f64,
}

#[derive(Clone, Debug, Default)]
pub struct WifiClient {
    pub mac: [u8; 6],
    /// networks it asked for by name ("" = any network)
    pub probes: Vec<String>,
    pub rssi_db: f32,
    pub frames: u64,
    pub last_s: f64,
}

#[derive(Clone, Debug, Default)]
pub struct ChanStat {
    pub channel: u8,
    pub seconds: f64,
    pub busy_s: f64,
    pub bursts: u64,
    pub dsss: u64,
    pub ofdm: u64,
    pub other: u64,
    pub frames_ok: u64,
    pub fcs_bad: u64,
    pub noise_db: f32,
}
impl ChanStat {
    pub fn busy_pct(&self) -> f32 {
        if self.seconds > 0.0 { (100.0 * self.busy_s / self.seconds) as f32 } else { 0.0 }
    }
}

/// One burst on the timing strip.
#[derive(Clone, Copy, Debug)]
pub struct BurstMark {
    /// signal time, seconds
    pub t: f64,
    pub dur_us: f32,
    /// 0 decoded 802.11b frame, 1 other DSSS, 2 OFDM, 3 other
    pub kind: u8,
    pub power_db: f32,
}

#[derive(Clone, Debug)]
pub struct FrameRow {
    pub t: f64,
    pub channel: u8,
    pub rate_kbps: u32,
    pub name: &'static str,
    pub src: Option<[u8; 6]>,
    pub dst: Option<[u8; 6]>,
    pub bssid: Option<[u8; 6]>,
    pub bytes: usize,
    pub dur_us: f32,
    pub rssi_db: f32,
    pub fcs_ok: bool,
    pub ssid: Option<String>,
    /// silence before this burst, µs
    pub gap_us: f32,
}

#[derive(Clone, Debug, Default)]
pub struct WifiStatus {
    pub serial: u64,
    pub channel: u8,
    pub rate_ok: bool,
    pub scanning: bool,
    /// signal time, seconds since the decoder started
    pub now: f64,
    pub networks: Vec<WifiNetwork>,
    pub clients: Vec<WifiClient>,
    /// channels 1–13
    pub channels: Vec<ChanStat>,
    pub timeline: Vec<BurstMark>,
    /// newest first
    pub frames: Vec<FrameRow>,
    pub noise_db: f32,
    pub bursts_per_s: f32,
    pub dropped_blocks: u64,
    pub frames_ok: u64,
    pub fcs_bad: u64,
    pub load: f32,
}

#[derive(Clone, Debug, Default)]
pub struct BleDevice {
    pub addr: [u8; 6],
    pub random: bool,
    pub name: Option<String>,
    pub company: Option<String>,
    pub services: Vec<String>,
    /// PDU types seen
    pub kinds: Vec<&'static str>,
    pub rssi_db: f32,
    pub count: u64,
    /// packets per advertising channel 37, 38, 39
    pub per_ch: [u64; 3],
    pub last_s: f64,
    /// measured advertising interval on one channel, ms (0 = not yet)
    pub interval_ms: f32,
    pub tx_power: Option<i8>,
    pub cfo_khz: f32,
    last_on_ch: [f64; 3],
}

#[derive(Clone, Debug)]
pub struct BlePacketRow {
    pub t: f64,
    pub channel: u8,
    pub pdu: &'static str,
    pub addr: Option<[u8; 6]>,
    pub peer: Option<[u8; 6]>,
    pub name: Option<String>,
    pub rssi_db: f32,
    pub crc_ok: bool,
    pub bytes: usize,
}

#[derive(Clone, Debug, Default)]
pub struct BleStatus {
    pub serial: u64,
    pub channel: u8,
    pub cycling: bool,
    pub rate_ok: bool,
    pub now: f64,
    pub devices: Vec<BleDevice>,
    /// newest first
    pub packets: Vec<BlePacketRow>,
    /// per advertising channel 37/38/39: (good packets, CRC errors, seconds listened)
    pub per_channel: [(u64, u64, f64); 3],
    /// (time, channel, rssi) of good packets, last 10 s
    pub timeline: Vec<(f64, u8, f32)>,
    pub dropped_blocks: u64,
    pub load: f32,
}

// ------------------------------------------------------------------ the decoder thread

enum Msg {
    Block { samples: Vec<C32>, center: u64, rate: u32 },
    Params(WirelessParams),
    Reset,
}

/// Handle owned by the engine. Dropping it ends the thread.
pub struct Worker {
    tx: Sender<Msg>,
    dropped: Arc<Mutex<u64>>,
}

/// Where the thread publishes: the engine's shared status (fields `wifi` / `ble`).
pub type Shared = Arc<Mutex<crate::engine::Status>>;

impl Worker {
    pub fn spawn(status: Shared, params: WirelessParams) -> Worker {
        let (tx, rx) = bounded::<Msg>(12);
        let dropped = Arc::new(Mutex::new(0u64));
        let d2 = dropped.clone();
        std::thread::Builder::new()
            .name("wireless".into())
            .spawn(move || Decoder::new(status, params, d2).run(rx))
            .expect("wireless thread");
        Worker { tx, dropped }
    }
    /// Hands a block over without waiting; if the decoder is behind, the block is skipped.
    pub fn block(&self, samples: Vec<C32>, center: u64, rate: u32) {
        if let Err(TrySendError::Full(_)) = self.tx.try_send(Msg::Block { samples, center, rate }) {
            *self.dropped.lock() += 1;
        }
    }
    pub fn params(&self, p: WirelessParams) {
        let _ = self.tx.send(Msg::Params(p));
    }
    pub fn reset(&self) {
        let _ = self.tx.send(Msg::Reset);
    }
}

struct Decoder {
    status: Shared,
    params: WirelessParams,
    dropped: Arc<Mutex<u64>>,
    /// signal time at the start of the next block, seconds
    clock: f64,
    center: u64,
    rate: u32,
    /// skip the first block after a retune (it may be labelled with the new frequency but
    /// hold samples from before the change)
    skip: bool,
    channel: u8,
    wifi_rx: Option<WifiReceiver>,
    ble_rx: Option<BleReceiver>,
    bursts: Vec<Burst>,
    packets: Vec<BlePacket>,
    // Wi-Fi tables
    networks: HashMap<[u8; 6], WifiNetwork>,
    clients: HashMap<[u8; 6], WifiClient>,
    chans: Vec<ChanStat>,
    timeline: VecDeque<BurstMark>,
    frames: VecDeque<FrameRow>,
    last_burst_end: f64,
    frames_ok: u64,
    fcs_bad: u64,
    burst_count_window: VecDeque<f64>,
    // BLE tables
    devices: HashMap<([u8; 6], bool), BleDevice>,
    ble_rows: VecDeque<BlePacketRow>,
    ble_per_ch: [(u64, u64, f64); 3],
    ble_timeline: VecDeque<(f64, u8, f32)>,
    // publishing
    serial: u64,
    published: Instant,
    busy_acc: f64,
    sig_acc: f64,
    load: f32,
}

impl Decoder {
    fn new(status: Shared, params: WirelessParams, dropped: Arc<Mutex<u64>>) -> Self {
        Self {
            status,
            params,
            dropped,
            clock: 0.0,
            center: 0,
            rate: 0,
            skip: false,
            channel: 0,
            wifi_rx: None,
            ble_rx: None,
            bursts: Vec::new(),
            packets: Vec::new(),
            networks: HashMap::new(),
            clients: HashMap::new(),
            chans: (1..=13).map(|c| ChanStat { channel: c, noise_db: -100.0, ..Default::default() }).collect(),
            timeline: VecDeque::new(),
            frames: VecDeque::new(),
            last_burst_end: 0.0,
            frames_ok: 0,
            fcs_bad: 0,
            burst_count_window: VecDeque::new(),
            devices: HashMap::new(),
            ble_rows: VecDeque::new(),
            ble_per_ch: [(0, 0, 0.0); 3],
            ble_timeline: VecDeque::new(),
            serial: 0,
            published: Instant::now(),
            busy_acc: 0.0,
            sig_acc: 0.0,
            load: 0.0,
        }
    }

    fn run(mut self, rx: Receiver<Msg>) {
        loop {
            match rx.recv_timeout(Duration::from_millis(250)) {
                Ok(Msg::Block { samples, center, rate }) => {
                    let t0 = Instant::now();
                    self.block(&samples, center, rate);
                    self.busy_acc += t0.elapsed().as_secs_f64();
                    self.sig_acc += samples.len() as f64 / rate.max(1) as f64;
                }
                Ok(Msg::Params(p)) => {
                    if p.mode != self.params.mode || p.threshold_db != self.params.threshold_db {
                        self.wifi_rx = None;
                        self.ble_rx = None;
                    }
                    if p.mode != self.params.mode {
                        *self.dropped.lock() = 0;
                    }
                    self.params = p;
                }
                Ok(Msg::Reset) => self.reset(),
                Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
                Err(_) => return,
            }
            if self.published.elapsed() >= Duration::from_millis(250) {
                self.publish();
            }
        }
    }

    fn reset(&mut self) {
        self.networks.clear();
        self.clients.clear();
        for c in self.chans.iter_mut() {
            *c = ChanStat { channel: c.channel, noise_db: -100.0, ..Default::default() };
        }
        self.timeline.clear();
        self.frames.clear();
        self.frames_ok = 0;
        self.fcs_bad = 0;
        self.devices.clear();
        self.ble_rows.clear();
        self.ble_per_ch = [(0, 0, 0.0); 3];
        self.ble_timeline.clear();
        *self.dropped.lock() = 0;
    }

    fn block(&mut self, x: &[C32], center: u64, rate: u32) {
        let dt = x.len() as f64 / rate.max(1) as f64;
        if center != self.center || rate != self.rate {
            self.center = center;
            self.rate = rate;
            self.skip = true;
            self.wifi_rx = None;
            self.ble_rx = None;
        }
        if rate != RATE {
            self.clock += dt;
            return;
        }
        if self.skip {
            self.skip = false;
            self.clock += dt;
            return;
        }
        match self.params.mode {
            Mode::Wifi => self.wifi_block(x, center),
            Mode::Bt => self.ble_block(x, center),
            _ => {}
        }
        self.clock += dt;
    }

    // ---------------------------------------------------------------- Wi-Fi

    fn wifi_block(&mut self, x: &[C32], center: u64) {
        // channel from the centre frequency (0 = not a standard channel)
        let ch = (1..=13u8).find(|&c| wifi::channel_freq(c) == center).unwrap_or(0);
        self.channel = ch;
        let thr = self.params.threshold_db;
        let rx = self.wifi_rx.get_or_insert_with(|| WifiReceiver::new(thr));
        let t_block = rx.t;
        let busy0 = rx.busy;
        self.bursts.clear();
        rx.process(x, &mut self.bursts);
        let busy = (rx.busy - busy0) as f64 / wifi::FS;
        let noise = rx.noise_db();
        if ch >= 1 {
            let c = &mut self.chans[ch as usize - 1];
            c.seconds += x.len() as f64 / wifi::FS;
            c.busy_s += busy;
            c.noise_db = noise;
        }
        let bursts = std::mem::take(&mut self.bursts);
        for b in &bursts {
            let t = self.clock + (b.start as f64 - t_block as f64) / wifi::FS;
            let dur = b.len as f64 / wifi::FS;
            self.wifi_burst(b, t, dur, ch);
        }
        self.bursts = bursts;
    }

    fn wifi_burst(&mut self, b: &Burst, t: f64, dur: f64, ch: u8) {
        let gap_us = ((t - self.last_burst_end) * 1e6).max(0.0) as f32;
        self.last_burst_end = t + dur;
        self.burst_count_window.push_back(t);
        while self.burst_count_window.front().is_some_and(|&f| f < t - 1.0) {
            self.burst_count_window.pop_front();
        }
        let decoded = matches!(&b.dsss, DsssResult::Frame(f) if f.fcs_ok);
        let kind = match (b.kind, decoded) {
            (BurstKind::Dsss, true) => 0,
            (BurstKind::Dsss, false) => 1,
            (BurstKind::Ofdm, _) => 2,
            _ => 3,
        };
        if ch >= 1 {
            let c = &mut self.chans[ch as usize - 1];
            c.bursts += 1;
            match b.kind {
                BurstKind::Dsss => c.dsss += 1,
                BurstKind::Ofdm => c.ofdm += 1,
                BurstKind::Other => c.other += 1,
            }
        }
        self.timeline.push_back(BurstMark { t, dur_us: (dur * 1e6) as f32, kind, power_db: b.power_db });
        while self.timeline.len() > 4000 || self.timeline.front().is_some_and(|m| m.t < t - 2.0) {
            self.timeline.pop_front();
        }
        let mut row = FrameRow {
            t,
            channel: ch,
            rate_kbps: 0,
            name: match b.kind {
                BurstKind::Ofdm => "OFDM (802.11g/n)",
                BurstKind::Dsss => "DSSS (802.11b)",
                BurstKind::Other => "Other",
            },
            src: None,
            dst: None,
            bssid: None,
            bytes: 0,
            dur_us: (dur * 1e6) as f32,
            rssi_db: b.power_db,
            fcs_ok: false,
            ssid: None,
            gap_us,
        };
        if let DsssResult::Frame(f) = &b.dsss {
            row.rate_kbps = f.rate_kbps;
            row.bytes = f.psdu.len();
            row.fcs_ok = f.fcs_ok;
            if f.rate_kbps > 2000 {
                row.name = "802.11b CCK (not decoded)";
            } else if !f.fcs_ok {
                row.name = "802.11b (FCS error)";
                self.fcs_bad += 1;
                if ch >= 1 {
                    self.chans[ch as usize - 1].fcs_bad += 1;
                }
            }
            if f.fcs_ok {
                self.frames_ok += 1;
                if ch >= 1 {
                    self.chans[ch as usize - 1].frames_ok += 1;
                }
                if let Some(m) = wifi::parse_mac(&f.psdu) {
                    row.name = m.name;
                    row.src = m.addr2;
                    row.dst = m.addr1;
                    row.bssid = m.addr3;
                    row.ssid = m.ssid.clone();
                    self.wifi_mac(&m, b.power_db, t, ch, f.rate_kbps);
                }
            }
        }
        self.frames.push_front(row);
        self.frames.truncate(300);
    }

    fn wifi_mac(&mut self, m: &wifi::MacInfo, rssi: f32, t: f64, ch: u8, rate: u32) {
        match (m.ftype, m.subtype) {
            (0, 8) | (0, 5) => {
                let Some(bssid) = m.addr3 else { return };
                let n = self.networks.entry(bssid).or_insert_with(|| WifiNetwork { bssid, rssi_db: rssi, ..Default::default() });
                if let Some(s) = &m.ssid {
                    if !s.is_empty() || n.ssid.is_empty() {
                        n.ssid = s.clone();
                    }
                }
                if let Some(c) = m.channel {
                    n.channel = c;
                }
                n.heard_on = ch;
                if let Some(sec) = m.security {
                    n.security = sec.to_string();
                }
                n.rssi_db = n.rssi_db * 0.7 + rssi * 0.3;
                n.last_s = t;
                n.rate_kbps = rate;
                if m.subtype == 8 {
                    n.beacons += 1;
                    if let Some(tu) = m.interval_tu {
                        n.nominal_ms = tu as f32 * 1.024;
                    }
                    let d = (t - n.last_beacon_s) * 1000.0;
                    if n.last_beacon_s > 0.0 && d > 10.0 && d < 5000.0 {
                        // missed beacons make multiples of the interval: divide them out
                        let per = if n.nominal_ms > 0.0 { d / (d / n.nominal_ms as f64).round().max(1.0) } else { d };
                        n.measured_ms = if n.measured_ms == 0.0 { per as f32 } else { n.measured_ms * 0.8 + per as f32 * 0.2 };
                    }
                    n.last_beacon_s = t;
                } else {
                    n.probe_responses += 1;
                }
            }
            (0, 4) => {
                let Some(mac) = m.addr2 else { return };
                let c = self.clients.entry(mac).or_insert_with(|| WifiClient { mac, rssi_db: rssi, ..Default::default() });
                if let Some(s) = &m.ssid {
                    if !c.probes.contains(s) && c.probes.len() < 8 {
                        c.probes.push(s.clone());
                    }
                }
                c.rssi_db = c.rssi_db * 0.7 + rssi * 0.3;
                c.frames += 1;
                c.last_s = t;
            }
            _ => {}
        }
    }

    // ---------------------------------------------------------------- BLE

    fn ble_block(&mut self, x: &[C32], center: u64) {
        let ch = [37u8, 38, 39].into_iter().find(|&c| ble::adv_freq(c) - ble::TUNE_OFFSET == center).unwrap_or(0);
        self.channel = ch;
        if ch == 0 {
            return;
        }
        let i = (ch - 37) as usize;
        self.ble_per_ch[i].2 += x.len() as f64 / RATE as f64;
        let rx = self.ble_rx.get_or_insert_with(|| BleReceiver::new(ch));
        let rx_t0 = rx.t;
        self.packets.clear();
        rx.process(x, &mut self.packets);
        let packets = std::mem::take(&mut self.packets);
        for p in &packets {
            let t = self.clock + (p.t as f64 - rx_t0 as f64) / RATE as f64;
            self.ble_packet(p, t, i);
        }
        self.packets = packets;
    }

    fn ble_packet(&mut self, p: &BlePacket, t: f64, i: usize) {
        if !p.crc_ok {
            self.ble_per_ch[i].1 += 1;
            self.ble_rows.push_front(BlePacketRow { t, channel: p.channel, pdu: "CRC error", addr: None, peer: None, name: None, rssi_db: p.rssi_db, crc_ok: false, bytes: p.payload.len() });
            self.ble_rows.truncate(300);
            return;
        }
        self.ble_per_ch[i].0 += 1;
        let a = ble::parse_adv(p);
        let pdu = ble::pdu_name(p.pdu_type());
        self.ble_rows.push_front(BlePacketRow { t, channel: p.channel, pdu, addr: a.adv_addr, peer: a.peer_addr, name: a.name.clone(), rssi_db: p.rssi_db, crc_ok: true, bytes: p.payload.len() });
        self.ble_rows.truncate(300);
        self.ble_timeline.push_back((t, p.channel, p.rssi_db));
        while self.ble_timeline.front().is_some_and(|e| e.0 < t - 10.0) || self.ble_timeline.len() > 5000 {
            self.ble_timeline.pop_front();
        }
        // only the advertiser's own PDUs describe the device (SCAN_REQ/CONNECT_IND come from others)
        let own = matches!(p.pdu_type(), 0 | 1 | 2 | 4 | 6);
        let (Some(addr), true) = (a.adv_addr, own) else { return };
        let random = p.tx_random();
        let d = self.devices.entry((addr, random)).or_insert_with(|| BleDevice { addr, random, rssi_db: p.rssi_db, ..Default::default() });
        if let Some(n) = a.name {
            if !n.is_empty() {
                d.name = Some(n);
            }
        }
        if let Some(c) = a.company {
            d.company = Some(ble::company_name(c).map(|s| s.to_string()).unwrap_or(format!("0x{c:04X}")));
        }
        for u in a.uuids16 {
            let s = ble::service_name(u).map(|s| s.to_string()).unwrap_or(format!("{u:04X}"));
            if !d.services.contains(&s) && d.services.len() < 6 {
                d.services.push(s);
            }
        }
        if !d.kinds.contains(&pdu) {
            d.kinds.push(pdu);
        }
        if a.tx_power.is_some() {
            d.tx_power = a.tx_power;
        }
        d.rssi_db = d.rssi_db * 0.7 + p.rssi_db * 0.3;
        d.count += 1;
        d.per_ch[i] += 1;
        d.cfo_khz = p.cfo_hz / 1000.0;
        if p.pdu_type() != 4 {
            // advertising interval: time between advertising events on this channel
            let prev = d.last_on_ch[i];
            let gap = (t - prev) * 1000.0;
            if prev > 0.0 && gap > 15.0 && gap < 12_000.0 {
                d.interval_ms = if d.interval_ms == 0.0 || gap < d.interval_ms as f64 * 0.6 {
                    gap as f32
                } else if gap < d.interval_ms as f64 * 1.6 {
                    d.interval_ms * 0.8 + gap as f32 * 0.2
                } else {
                    d.interval_ms // a missed advert
                };
            }
            d.last_on_ch[i] = t;
        }
        d.last_s = t;
    }

    // ---------------------------------------------------------------- publish

    fn publish(&mut self) {
        self.published = Instant::now();
        self.serial += 1;
        if self.sig_acc > 0.0 {
            self.load = (self.busy_acc / self.sig_acc) as f32;
            self.busy_acc = 0.0;
            self.sig_acc = 0.0;
        }
        let dropped = *self.dropped.lock();
        let rate_ok = self.rate == RATE || self.rate == 0;
        match self.params.mode {
            Mode::Wifi => {
                let mut networks: Vec<_> = self.networks.values().cloned().collect();
                networks.sort_by(|a, b| b.rssi_db.total_cmp(&a.rssi_db));
                let mut clients: Vec<_> = self.clients.values().cloned().collect();
                clients.sort_by(|a, b| b.last_s.total_cmp(&a.last_s));
                let st = WifiStatus {
                    serial: self.serial,
                    channel: self.channel,
                    rate_ok,
                    scanning: self.params.wifi_scan,
                    now: self.clock,
                    networks,
                    clients,
                    channels: self.chans.clone(),
                    timeline: self.timeline.iter().copied().collect(),
                    frames: self.frames.iter().take(200).cloned().collect(),
                    noise_db: self.wifi_rx.as_ref().map(|r| r.noise_db()).unwrap_or(-100.0),
                    bursts_per_s: self.burst_count_window.len() as f32,
                    dropped_blocks: dropped,
                    frames_ok: self.frames_ok,
                    fcs_bad: self.fcs_bad,
                    load: self.load,
                };
                let mut s = self.status.lock();
                s.wifi = Some(st);
                s.ble = None;
            }
            Mode::Bt => {
                let mut devices: Vec<_> = self.devices.values().cloned().collect();
                devices.sort_by(|a, b| b.rssi_db.total_cmp(&a.rssi_db));
                let st = BleStatus {
                    serial: self.serial,
                    channel: self.channel,
                    cycling: self.params.ble_channel == 0,
                    rate_ok,
                    now: self.clock,
                    devices,
                    packets: self.ble_rows.iter().take(200).cloned().collect(),
                    per_channel: self.ble_per_ch,
                    timeline: self.ble_timeline.iter().copied().collect(),
                    dropped_blocks: dropped,
                    load: self.load,
                };
                let mut s = self.status.lock();
                s.ble = Some(st);
                s.wifi = None;
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::wifi::tests::{beacon_psdu, dsss_packet};

    fn params(mode: Mode) -> WirelessParams {
        WirelessParams { mode, wifi_channel: 6, wifi_scan: false, wifi_dwell_ms: 400, threshold_db: 8.0, ble_channel: 37, ble_dwell_ms: 2000 }
    }

    #[test]
    fn wifi_tables_from_beacons() {
        let status: Shared = Arc::new(Mutex::new(crate::engine::Status::default()));
        let mut d = Decoder::new(status.clone(), params(Mode::Wifi), Arc::new(Mutex::new(0)));
        let mut x = Vec::new();
        // two networks, beacons every ~102 ms (padded with noise-only samples)
        for k in 0..6 {
            let (name, b) = if k % 2 == 0 { ("Home", [2, 1, 1, 1, 1, 1]) } else { ("Garden", [2, 2, 2, 2, 2, 2]) };
            let pk = dsss_packet(&beacon_psdu(name, b, 6), false, 0.0, 15.0, 0.0, k as u64);
            x.extend_from_slice(&pk);
            let pad = 1_024_000 - pk.len();
            let tail = pk[pk.len() - 1000..].to_vec();
            for i in 0..pad {
                x.push(tail[i % 1000]);
            }
        }
        let center = crate::dsp::wifi::channel_freq(6);
        // first block after a (re)tune is skipped: send a quiet one first
        d.block(&vec![C32::new(0.0, 0.0); 131_072], center, RATE);
        for blk in x.chunks(131_072) {
            d.block(blk, center, RATE);
        }
        d.publish();
        let st = status.lock();
        let w = st.wifi.as_ref().unwrap();
        assert_eq!(w.channel, 6);
        assert_eq!(w.networks.len(), 2, "{:?}", w.networks);
        let home = w.networks.iter().find(|n| n.ssid == "Home").unwrap();
        assert_eq!(home.beacons, 3);
        assert_eq!(home.security, "WPA2");
        assert!((home.measured_ms - 102.4).abs() < 3.0, "measured {}", home.measured_ms);
        assert_eq!(w.frames_ok, 6);
        let c6 = &w.channels[5];
        assert!(c6.busy_pct() > 1.0 && c6.busy_pct() < 10.0, "busy {}", c6.busy_pct());
        assert_eq!(c6.dsss, 6);
    }

    #[test]
    fn ble_tables_from_adverts() {
        use crate::dsp::ble::tests::{adv_pdu, ble_signal};
        let status: Shared = Arc::new(Mutex::new(crate::engine::Status::default()));
        let mut d = Decoder::new(status.clone(), params(Mode::Bt), Arc::new(Mutex::new(0)));
        let center = crate::dsp::ble::adv_freq(37) - crate::dsp::ble::TUNE_OFFSET;
        d.block(&vec![C32::new(0.0, 0.0); 131_072], center, RATE);
        let one = ble_signal(&adv_pdu([0xC0, 1, 2, 3, 4, 5], "ESP32"), 37, 20_000.0, 20.0, 1);
        let mut x = Vec::new();
        for _ in 0..4 {
            x.extend_from_slice(&one);
            x.extend(std::iter::repeat(C32::new(0.0, 0.0)).take(2_000_000 - one.len()));
        }
        for blk in x.chunks(131_072) {
            d.block(blk, center, RATE);
        }
        d.publish();
        let st = status.lock();
        let b = st.ble.as_ref().unwrap();
        assert_eq!(b.channel, 37);
        assert_eq!(b.devices.len(), 1);
        let dev = &b.devices[0];
        assert_eq!(dev.name.as_deref(), Some("ESP32"));
        assert_eq!(dev.company.as_deref(), Some("Espressif"));
        assert!(dev.random);
        assert!(dev.count >= 3);
        assert!((dev.interval_ms - 100.0).abs() < 2.0, "interval {}", dev.interval_ms);
    }
}

#[cfg(test)]
mod recorded {
    use super::*;
    fn load(env: &str) -> Option<Vec<C32>> {
        let p = std::env::var(env).ok()?;
        let b = std::fs::read(p).ok()?;
        Some(b.chunks_exact(2).map(|c| C32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0)).collect())
    }
    /// RFA_WIFI=path.cs8 cargo test --release recorded -- --ignored --nocapture
    #[test]
    #[ignore]
    fn wifi_recording() {
        let Some(x) = load("RFA_WIFI") else { return };
        let mut rx = WifiReceiver::new(8.0);
        let mut out = Vec::new();
        let t = Instant::now();
        for b in x.chunks(131_072) {
            rx.process(b, &mut out);
        }
        eprintln!("{} s of signal in {:?}, noise {:.1} dBFS, busy {:.1} %", x.len() as f64 / 20e6, t.elapsed(), rx.noise_db(), 100.0 * rx.busy as f64 / x.len() as f64);
        let mut kinds = HashMap::new();
        for b in &out {
            let k = match &b.dsss {
                DsssResult::Frame(f) if f.fcs_ok => format!("DSSS ok {}k", f.rate_kbps),
                DsssResult::Frame(f) => format!("DSSS FCS bad {}k short={}", f.rate_kbps, f.short_preamble),
                DsssResult::NoSfd => "DSSS no SFD".into(),
                DsssResult::BadHeader => "DSSS bad header".into(),
                DsssResult::None => format!("{:?}", b.kind),
            };
            *kinds.entry(k).or_insert(0) += 1;
        }
        let mut v: Vec<_> = kinds.into_iter().collect();
        v.sort();
        for (k, n) in v {
            eprintln!("{n:6}  {k}");
        }
        if let Ok(w) = std::env::var("RFA_AROUND") {
            for t0 in w.split(',').map(|v| v.parse::<f64>().unwrap()) {
                for b in out.iter().filter(|b| (b.start as f64 / 20e6 - t0).abs() < 0.004) {
                    eprintln!("  near {t0}: t {:8.5} {:6.0} µs {:6.1} dB {:?} stf {:.2}", b.start as f64 / 20e6, b.len as f64 / 20.0, b.power_db, b.kind, 0.0);
                }
            }
        }
        for b in out.iter().filter(|b| b.kind == BurstKind::Dsss).take(40) {
            let desc = match &b.dsss {
                DsssResult::Frame(f) => format!("{}k len {} fcs {} {:?}", f.rate_kbps, f.psdu.len(), f.fcs_ok, wifi::parse_mac(&f.psdu).map(|m| (m.name, m.ssid))),
                r => format!("{r:?}"),
            };
            eprintln!("t {:8.4}  {:6.0} µs  {:6.1} dB  {desc}", b.start as f64 / 20e6, b.len as f64 / 20.0, b.power_db);
        }
    }
    #[test]
    #[ignore]
    fn ble_recording() {
        let Some(x) = load("RFA_BLE") else { return };
        let mut rx = BleReceiver::new(37);
        let mut out = Vec::new();
        for b in x.chunks(131_072) {
            rx.process(b, &mut out);
        }
        let good = out.iter().filter(|p| p.crc_ok).count();
        eprintln!("packets {} good {} bad {}", out.len(), good, out.len() - good);
        for p in out.iter().take(60) {
            let a = ble::parse_adv(p);
            eprintln!("t {:8.4} ok {} {:16} len {:2} rssi {:6.1} cfo {:7.0} {:?} {:?}", p.t as f64 / 20e6, p.crc_ok, ble::pdu_name(p.pdu_type()), p.payload.len(), p.rssi_db, p.cfo_hz, a.adv_addr.map(|a| ble::fmt_addr(&a)), a.name);
        }
    }
}
