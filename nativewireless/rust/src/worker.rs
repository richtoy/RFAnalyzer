//! WIFI and BT modes: a decoder thread fed with the raw 20 MS/s stream, and the tables it
//! builds (networks, phones probing, channel occupancy, packet timing; BLE devices).
//!
//! ```text
//!  app's sample thread ──Msg::Block (moved Vec<C32>)──▶ "wireless" thread ──every 250 ms──▶ Snapshot
//!  (also retunes for the channel scan)            WifiReceiver / BleReceiver
//! ```
//!
//! The app owns the source, so it does the retuning when scanning Wi-Fi channels or cycling
//! the three BLE advertising channels; the decoder works out the channel from each block's
//! centre frequency and restarts its receiver whenever that changes.

use crate::C32;
use crate::ble::{self, BlePacket, BleReceiver};
use crate::btclassic::{self, ClassicPacket, ClassicReceiver, Piconet};
use crate::wifi::{self, Burst, BurstKind, DsssResult, WifiReceiver};
use crossbeam_channel::{Receiver, Sender, TrySendError, bounded};
use parking_lot::Mutex;
use std::collections::{HashMap, VecDeque};
use std::sync::Arc;
use std::time::{Duration, Instant};

pub const RATE: u32 = 20_000_000;

/// Blocks ignored after a retune: libhackrf keeps four transfers in flight, and what they hold
/// was received before the change although the app labels it with the new frequency.
pub const SETTLE_BLOCKS: u32 = 4;

/// "Channel" numbers above the BLE ones stand for classic Bluetooth: 100 cycles through the four
/// ranges 101–104, which together cover its 79 channels, 19 MHz at a time.
pub const CLASSIC_CYCLE: u8 = 100;
pub const CLASSIC_RANGES: [u8; 4] = [101, 102, 103, 104];

pub fn is_classic(ch: u8) -> bool {
    ch >= CLASSIC_CYCLE
}
/// The channels of the same kind (BLE advertising or classic ranges) as `ch`.
pub fn bt_channels(ch: u8) -> &'static [u8] {
    if is_classic(ch) {
        &CLASSIC_RANGES
    } else {
        &[37, 38, 39]
    }
}
/// Centre frequency of a BLE advertising channel or classic range.
pub fn bt_freq(ch: u8) -> u64 {
    match ch {
        101..=104 => 2_411_000_000 + (ch - 101) as u64 * 20_000_000,
        CLASSIC_CYCLE => 2_411_000_000,
        _ => ble::adv_freq(ch),
    }
}

/// What to receive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Wi-Fi, 2.4 or 5 GHz
    Wifi,
    /// Bluetooth: Low Energy advertising or classic connections
    Bt,
}

/// Settings the UI sends (whole struct on every change).
#[derive(Clone, Debug, PartialEq)]
pub struct WirelessParams {
    pub mode: Mode,
    /// Wi-Fi channel to listen on (when not scanning): 1–13, or 36–165 on 5 GHz
    pub wifi_channel: u8,
    /// 5 GHz band (otherwise 2.4 GHz)
    pub wifi_band5: bool,
    pub wifi_scan: bool,
    /// time on each channel while scanning
    pub wifi_dwell_ms: u32,
    /// burst detector threshold above the noise floor
    pub threshold_db: f32,
    /// BLE advertising channel 37/38/39, or 0 to cycle through all three; for classic Bluetooth
    /// one of [`CLASSIC_RANGES`], or [`CLASSIC_CYCLE`]
    pub ble_channel: u8,
    pub ble_dwell_ms: u32,
}

impl WirelessParams {
    /// Channel to tune to now. `step` counts dwell periods since the scan started.
    pub fn channel_at(&self, step: usize) -> u8 {
        match self.mode {
            Mode::Wifi => {
                let list = wifi::band_channels(self.wifi_band5);
                if self.wifi_scan {
                    list[step % list.len()]
                } else if list.contains(&self.wifi_channel) {
                    self.wifi_channel
                } else {
                    list[0]
                }
            }
            _ if self.scanning() => {
                let list = bt_channels(self.ble_channel);
                list[step % list.len()]
            }
            _ => self.ble_channel,
        }
    }
    pub fn scanning(&self) -> bool {
        match self.mode {
            Mode::Wifi => self.wifi_scan,
            _ => matches!(self.ble_channel, 0 | CLASSIC_CYCLE),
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
            _ if is_classic(ch) => bt_freq(ch),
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

/// A device sending data frames to an access point.
#[derive(Clone, Debug, Default)]
pub struct WifiStation {
    pub mac: [u8; 6],
    pub bssid: [u8; 6],
    pub frames: u64,
    pub rssi_db: f32,
    pub last_s: f64,
    /// highest data rate seen, Mbit/s
    pub max_rate: u32,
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
    /// OFDM packets by generation: 802.11a/g, n, ac, ax
    pub gens: [u64; 4],
}
impl ChanStat {
    pub fn busy_pct(&self) -> f32 {
        if self.seconds > 0.0 {
            (100.0 * self.busy_s / self.seconds) as f32
        } else {
            0.0
        }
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
    pub stations: Vec<WifiStation>,
    /// channels of the current band
    pub channels: Vec<ChanStat>,
    /// OFDM packets by generation (802.11a/g, n, ac, ax), all channels
    pub gens: [u64; 4],
    /// OFDM legacy frames with a good FCS / bad FCS or unreadable L-SIG
    pub ofdm_ok: u64,
    pub ofdm_bad: u64,
    pub timeline: Vec<BurstMark>,
    /// newest first
    pub frames: Vec<FrameRow>,
    pub noise_db: f32,
    pub bursts_per_s: f32,
    pub dropped_blocks: u64,
    pub frames_ok: u64,
    pub fcs_bad: u64,
    pub load: f32,
    /// decoder behind: OFDM packets are only being timed, not read
    pub reduced: bool,
}

#[derive(Clone, Debug, Default)]
pub struct BleDevice {
    pub addr: [u8; 6],
    pub random: bool,
    pub name: Option<String>,
    pub company: Option<String>,
    /// kind of device, where its data tells
    pub what: Option<&'static str>,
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
    /// extended advertising: where the data is sent
    pub aux: Option<ble::AuxPtr>,
    pub rssi_db: f32,
    pub crc_ok: bool,
    /// bits corrected
    pub fixed: u8,
    pub bytes: usize,
}

/// A classic Bluetooth connection, or attempts to make one.
#[derive(Clone, Debug)]
pub struct ClassicNet {
    /// lower 24 address bits of the master (or, when calling, of the device called)
    pub lap: u32,
    /// address bits 24–31, once known
    pub uap: Option<u8>,
    pub state: &'static str,
    pub packets: u64,
    pub rssi_db: f32,
    pub last_s: f64,
    /// how many of the 79 channels it was heard on
    pub channels: u32,
    /// longest packet, µs: about 70 for calls, up to 2900 for busy connections
    pub longest_us: f32,
    /// packet types seen, most frequent first
    pub kinds: Vec<(&'static str, u64)>,
}

/// Running record behind a [`ClassicNet`].
struct ClassicTrack {
    net: Piconet,
    with_header: u64,
    rssi_db: f32,
    last_s: f64,
    kinds: [u64; 16],
    /// one bit per MHz from 2400 up
    channels: u128,
    longest_us: f32,
}

impl ClassicTrack {
    fn new() -> Self {
        Self {
            net: Piconet::new(),
            with_header: 0,
            rssi_db: 0.0,
            last_s: 0.0,
            kinds: [0; 16],
            channels: 0,
            longest_us: 0.0,
        }
    }

    /// `mhz`: the packet's frequency; `t`: its time, seconds.
    fn add(&mut self, p: &ClassicPacket, mhz: i32, t: f64) {
        self.channels |= 1 << (mhz - 2400).clamp(0, 127);
        self.longest_us = self.longest_us.max(p.dur_us);
        self.rssi_db = if self.net.packets == 0 {
            p.rssi_db
        } else {
            self.rssi_db * 0.9 + p.rssi_db * 0.1
        };
        self.last_s = t;
        self.with_header += p.header.is_some() as u64;
        if let Some(k) = self.net.add(p) {
            self.kinds[k as usize & 15] += 1;
        }
    }

    fn snapshot(&self, lap: u32) -> ClassicNet {
        let mut kinds: Vec<_> = self
            .kinds
            .iter()
            .enumerate()
            .filter(|k| *k.1 > 0)
            .map(|(k, &n)| (btclassic::type_name(k as u8), n))
            .collect();
        kinds.sort_by_key(|k| std::cmp::Reverse(k.1));
        ClassicNet {
            lap,
            uap: self.net.uap(),
            state: match lap {
                btclassic::LAP_INQUIRY | btclassic::LAP_INQUIRY_LIMITED => "Looking for devices",
                _ if self.with_header * 5 < self.net.packets => "Calling this device",
                _ => "Connection",
            },
            packets: self.net.packets,
            rssi_db: self.rssi_db,
            last_s: self.last_s,
            channels: self.channels.count_ones(),
            longest_us: self.longest_us,
            kinds,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct BleStatus {
    pub serial: u64,
    pub channel: u8,
    pub cycling: bool,
    pub rate_ok: bool,
    pub now: f64,
    /// classic Bluetooth, heard at least twice
    pub classic: Vec<ClassicNet>,
    /// time listened for classic Bluetooth, s
    pub classic_s: f64,
    pub devices: Vec<BleDevice>,
    /// newest first
    pub packets: Vec<BlePacketRow>,
    /// noise floor in a packet's bandwidth on the current channel, dBFS
    pub noise_db: f32,
    /// per advertising channel 37/38/39: (good packets, CRC errors, seconds listened)
    pub per_channel: [(u64, u64, f64); 3],
    /// (time, channel, rssi) of good packets, last 10 s
    pub timeline: Vec<(f64, u8, f32)>,
    pub dropped_blocks: u64,
    pub load: f32,
}

// ------------------------------------------------------------------ the decoder thread

fn fresh_chans() -> std::collections::BTreeMap<u8, ChanStat> {
    wifi::CHANNELS_24
        .iter()
        .chain(wifi::CHANNELS_5.iter())
        .map(|&c| {
            (
                c,
                ChanStat {
                    channel: c,
                    noise_db: -100.0,
                    ..Default::default()
                },
            )
        })
        .collect()
}

enum Msg {
    Block {
        samples: Vec<C32>,
        center: u64,
        rate: u32,
    },
    Params(WirelessParams),
    Reset,
}

/// Handle owned by the app. Dropping it ends the thread.
pub struct Worker {
    tx: Sender<Msg>,
    dropped: Arc<Mutex<u64>>,
}

/// The newest tables of the mode that is running; the other one is `None`.
#[derive(Clone, Debug, Default)]
pub struct Snapshot {
    pub wifi: Option<WifiStatus>,
    pub ble: Option<BleStatus>,
}

/// Where the thread publishes.
pub type Shared = Arc<Mutex<Snapshot>>;

impl Worker {
    pub fn spawn(status: Shared, params: WirelessParams) -> Worker {
        // 48 blocks ≈ 310 ms at 20 Msps: room for bursts of heavy decoding
        let (tx, rx) = bounded::<Msg>(48);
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
        if let Err(TrySendError::Full(_)) = self.tx.try_send(Msg::Block {
            samples,
            center,
            rate,
        }) {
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
    /// blocks still to ignore after a retune, see [`SETTLE_BLOCKS`]
    skip: u32,
    channel: u8,
    wifi_rx: Option<WifiReceiver>,
    ble_rx: Option<BleReceiver>,
    classic_rx: Option<ClassicReceiver>,
    bursts: Vec<Burst>,
    packets: Vec<BlePacket>,
    // Wi-Fi tables
    networks: HashMap<[u8; 6], WifiNetwork>,
    clients: HashMap<[u8; 6], WifiClient>,
    stations: HashMap<[u8; 6], WifiStation>,
    chans: std::collections::BTreeMap<u8, ChanStat>,
    gens: [u64; 4],
    ofdm_ok: u64,
    ofdm_bad: u64,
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
    classic: HashMap<u32, ClassicTrack>,
    classic_s: f64,
    /// signal time at which `classic_rx` started
    classic_t0: f64,
    // publishing
    serial: u64,
    published: Instant,
    busy_acc: f64,
    sig_acc: f64,
    load: f32,
    /// OFDM payloads skipped because the decoder is behind
    reduced: bool,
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
            skip: 0,
            channel: 0,
            wifi_rx: None,
            ble_rx: None,
            classic_rx: None,
            bursts: Vec::new(),
            packets: Vec::new(),
            networks: HashMap::new(),
            clients: HashMap::new(),
            stations: HashMap::new(),
            chans: fresh_chans(),
            gens: [0; 4],
            ofdm_ok: 0,
            ofdm_bad: 0,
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
            classic: HashMap::new(),
            classic_s: 0.0,
            classic_t0: 0.0,
            serial: 0,
            published: Instant::now(),
            busy_acc: 0.0,
            sig_acc: 0.0,
            load: 0.0,
            reduced: false,
        }
    }

    fn run(mut self, rx: Receiver<Msg>) {
        loop {
            match rx.recv_timeout(Duration::from_millis(250)) {
                Ok(Msg::Block {
                    samples,
                    center,
                    rate,
                }) => {
                    // falling behind: read only packet headers until the queue has drained
                    let backlog = rx.len();
                    if backlog > 24 {
                        self.reduced = true;
                    } else if backlog < 4 {
                        self.reduced = false;
                    }
                    if let Some(w) = self.wifi_rx.as_mut() {
                        w.ofdm_payload = !self.reduced;
                    }
                    let t0 = Instant::now();
                    self.block(&samples, center, rate);
                    self.busy_acc += t0.elapsed().as_secs_f64();
                    self.sig_acc += samples.len() as f64 / rate.max(1) as f64;
                }
                Ok(Msg::Params(p)) => {
                    if p.mode != self.params.mode || p.threshold_db != self.params.threshold_db {
                        self.wifi_rx = None;
                        self.ble_rx = None;
                        self.classic_rx = None;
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
        self.stations.clear();
        self.chans = fresh_chans();
        self.gens = [0; 4];
        self.ofdm_ok = 0;
        self.ofdm_bad = 0;
        self.timeline.clear();
        self.frames.clear();
        self.frames_ok = 0;
        self.fcs_bad = 0;
        self.devices.clear();
        self.ble_rows.clear();
        self.ble_per_ch = [(0, 0, 0.0); 3];
        self.ble_timeline.clear();
        self.classic.clear();
        self.classic_s = 0.0;
        *self.dropped.lock() = 0;
    }

    fn block(&mut self, x: &[C32], center: u64, rate: u32) {
        let dt = x.len() as f64 / rate.max(1) as f64;
        if center != self.center || rate != self.rate {
            self.center = center;
            self.rate = rate;
            self.skip = SETTLE_BLOCKS;
            self.wifi_rx = None;
            self.ble_rx = None;
            self.classic_rx = None;
        }
        if rate != RATE {
            self.clock += dt;
            return;
        }
        if self.skip > 0 {
            self.skip -= 1;
            self.clock += dt;
            return;
        }
        match self.params.mode {
            Mode::Wifi => self.wifi_block(x, center),
            Mode::Bt => self.ble_block(x, center),
        }
        self.clock += dt;
    }

    // ---------------------------------------------------------------- Wi-Fi

    fn wifi_block(&mut self, x: &[C32], center: u64) {
        // channel from the centre frequency (0 = not a standard channel)
        let ch = wifi::channel_of(center);
        self.channel = ch;
        let thr = self.params.threshold_db;
        let rx = self.wifi_rx.get_or_insert_with(|| WifiReceiver::new(thr));
        let t_block = rx.t;
        let busy0 = rx.busy;
        self.bursts.clear();
        rx.process(x, &mut self.bursts);
        let busy = (rx.busy - busy0) as f64 / wifi::FS;
        let noise = rx.noise_db();
        if let Some(c) = self.chans.get_mut(&ch) {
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
        use crate::ofdm::{OfdmKind, OfdmResult};
        let gap_us = ((t - self.last_burst_end) * 1e6).max(0.0) as f32;
        // (packets found by their preamble arrive a little late, so not always in order)
        self.last_burst_end = self.last_burst_end.max(t + dur);
        self.burst_count_window.push_back(t);
        while self
            .burst_count_window
            .front()
            .is_some_and(|&f| f < t - 1.0)
        {
            self.burst_count_window.pop_front();
        }
        let ofdm = match &b.ofdm {
            Some(OfdmResult::Frame(f)) => Some(f),
            _ => None,
        };
        let decoded = matches!(&b.dsss, DsssResult::Frame(f) if f.fcs_ok)
            || ofdm.is_some_and(|f| f.fcs_ok || f.partial);
        let kind = match (b.kind, decoded) {
            (_, true) => 0,
            (BurstKind::Dsss, false) => 1,
            (BurstKind::Ofdm, _) => 2,
            _ => 3,
        };
        if let Some(c) = self.chans.get_mut(&ch) {
            c.bursts += 1;
            match b.kind {
                BurstKind::Dsss => c.dsss += 1,
                BurstKind::Ofdm => c.ofdm += 1,
                BurstKind::Other => c.other += 1,
            }
        }
        self.timeline.push_back(BurstMark {
            t,
            dur_us: (dur * 1e6) as f32,
            kind,
            power_db: b.power_db,
        });
        while self.timeline.len() > 4000 || self.timeline.front().is_some_and(|m| m.t < t - 2.0) {
            self.timeline.pop_front();
        }
        let mut row = FrameRow {
            t,
            channel: ch,
            rate_kbps: 0,
            name: match b.kind {
                BurstKind::Ofdm => "OFDM",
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
        let mut good: Option<(Vec<u8>, bool, u32)> = None; // (MAC bytes, FCS included, rate kb/s)
        if let DsssResult::Frame(f) = &b.dsss {
            row.rate_kbps = f.rate_kbps;
            row.bytes = f.psdu.len();
            row.fcs_ok = f.fcs_ok;
            if f.rate_kbps > 2000 {
                row.name = "802.11b CCK (not decoded)";
            } else if !f.fcs_ok {
                row.name = "802.11b (FCS error)";
                self.fcs_bad += 1;
                if let Some(c) = self.chans.get_mut(&ch) {
                    c.fcs_bad += 1;
                }
            } else {
                self.frames_ok += 1;
                if let Some(c) = self.chans.get_mut(&ch) {
                    c.frames_ok += 1;
                }
                good = Some((f.psdu.clone(), true, f.rate_kbps));
            }
        }
        match &b.ofdm {
            Some(OfdmResult::Frame(f)) => {
                let g = match f.kind {
                    OfdmKind::Legacy => 0,
                    OfdmKind::Ht => 1,
                    OfdmKind::Vht => 2,
                    OfdmKind::He => 3,
                };
                self.gens[g] += 1;
                if let Some(c) = self.chans.get_mut(&ch) {
                    c.gens[g] += 1;
                }
                row.bytes = f.length as usize;
                if f.kind == OfdmKind::Legacy && !f.payload_read {
                    row.rate_kbps = f.rate_mbps as u32 * 1000;
                    row.name = "802.11a/g (not read: busy)";
                } else if f.kind == OfdmKind::Legacy {
                    row.rate_kbps = f.rate_mbps as u32 * 1000;
                    row.fcs_ok = f.fcs_ok;
                    if f.fcs_ok || f.partial {
                        if f.fcs_ok {
                            self.ofdm_ok += 1;
                            if let Some(c) = self.chans.get_mut(&ch) {
                                c.frames_ok += 1;
                            }
                        }
                        good = Some((f.psdu.clone(), f.fcs_ok, row.rate_kbps));
                    } else {
                        row.name = "802.11a/g (FCS error)";
                        self.ofdm_bad += 1;
                        if let Some(c) = self.chans.get_mut(&ch) {
                            c.fcs_bad += 1;
                        }
                    }
                } else {
                    row.name = match f.kind {
                        OfdmKind::Ht => "802.11n packet",
                        OfdmKind::Vht => "802.11ac packet",
                        _ => "802.11ax packet",
                    };
                }
            }
            Some(_) => {
                row.name = "OFDM (header unreadable)";
                self.ofdm_bad += 1;
            }
            None => {}
        }
        if let Some((bytes, with_fcs, rate)) = good {
            let m = if with_fcs {
                wifi::parse_mac(&bytes)
            } else {
                wifi::parse_mac_header(&bytes)
            };
            if let Some(m) = m {
                row.name = m.name;
                row.src = m.addr2;
                row.dst = m.addr1;
                row.bssid = m.addr3;
                row.ssid = m.ssid.clone();
                // a header from a partly decoded frame has no FCS check: only use its addresses
                if with_fcs {
                    self.wifi_mac(&m, b.power_db, t, ch, rate);
                }
                self.wifi_station(&m, b.power_db, t, rate);
            }
        }
        self.frames.push_front(row);
        self.frames.truncate(300);
    }

    /// Devices sending data to an access point (to-DS data frames: transmitter = station,
    /// receiver = BSSID).
    fn wifi_station(&mut self, m: &wifi::MacInfo, rssi: f32, t: f64, rate: u32) {
        if m.ftype != 2 || !m.to_ds || m.from_ds {
            return;
        }
        let (Some(sta), Some(bssid)) = (m.addr2, m.addr1) else {
            return;
        };
        if sta[0] & 1 != 0 {
            return; // group address: not a transmitter
        }
        let s = self.stations.entry(sta).or_insert_with(|| WifiStation {
            mac: sta,
            bssid,
            rssi_db: rssi,
            ..Default::default()
        });
        s.bssid = bssid;
        s.frames += 1;
        s.rssi_db = s.rssi_db * 0.8 + rssi * 0.2;
        s.last_s = t;
        s.max_rate = s.max_rate.max(rate / 1000);
    }

    fn wifi_mac(&mut self, m: &wifi::MacInfo, rssi: f32, t: f64, ch: u8, rate: u32) {
        match (m.ftype, m.subtype) {
            (0, 8) | (0, 5) => {
                let Some(bssid) = m.addr3 else { return };
                let n = self.networks.entry(bssid).or_insert_with(|| WifiNetwork {
                    bssid,
                    rssi_db: rssi,
                    ..Default::default()
                });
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
                        let per = if n.nominal_ms > 0.0 {
                            d / (d / n.nominal_ms as f64).round().max(1.0)
                        } else {
                            d
                        };
                        n.measured_ms = if n.measured_ms == 0.0 {
                            per as f32
                        } else {
                            n.measured_ms * 0.8 + per as f32 * 0.2
                        };
                    }
                    n.last_beacon_s = t;
                } else {
                    n.probe_responses += 1;
                }
            }
            (0, 4) => {
                let Some(mac) = m.addr2 else { return };
                let c = self.clients.entry(mac).or_insert_with(|| WifiClient {
                    mac,
                    rssi_db: rssi,
                    ..Default::default()
                });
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

    fn classic_block(&mut self, x: &[C32]) {
        self.classic_s += x.len() as f64 / RATE as f64;
        let mut found: Vec<ClassicPacket> = Vec::new();
        self.classic_rx
            .get_or_insert_with(ClassicReceiver::new)
            .process(x, &mut found);
        for mut p in found {
            // on this thread's clock, so that a piconet can be followed from range to range
            p.t_us += self.classic_t0 * 1e6;
            let t = p.t_us / 1e6;
            let mhz = (self.center / 1_000_000) as i32 + ClassicReceiver::offset_mhz(p.channel);
            self.classic
                .entry(p.lap)
                .or_insert_with(ClassicTrack::new)
                .add(&p, mhz, t);
        }
        // chance finds: one packet, never again
        let now = self.clock;
        self.classic
            .retain(|_, c| c.net.packets > 1 || now - c.last_s < 60.0);
    }

    fn ble_block(&mut self, x: &[C32], center: u64) {
        if let Some(ch) = CLASSIC_RANGES.into_iter().find(|&c| bt_freq(c) == center) {
            self.channel = ch;
            if self.classic_rx.is_none() {
                self.classic_t0 = self.clock;
            }
            self.classic_block(x);
            return;
        }
        let ch = [37u8, 38, 39]
            .into_iter()
            .find(|&c| ble::adv_freq(c) - ble::TUNE_OFFSET == center)
            .unwrap_or(0);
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
            self.ble_rows.push_front(BlePacketRow {
                t,
                channel: p.channel,
                pdu: "CRC error",
                addr: None,
                peer: None,
                name: None,
                aux: None,
                rssi_db: p.rssi_db,
                crc_ok: false,
                fixed: 0,
                bytes: p.payload.len(),
            });
            self.ble_rows.truncate(300);
            return;
        }
        self.ble_per_ch[i].0 += 1;
        let a = ble::parse_adv(p);
        let pdu = ble::pdu_name(p.pdu_type());
        self.ble_rows.push_front(BlePacketRow {
            t,
            channel: p.channel,
            pdu,
            addr: a.adv_addr,
            peer: a.peer_addr,
            name: a.name.clone(),
            aux: a.aux,
            rssi_db: p.rssi_db,
            crc_ok: true,
            fixed: p.fixed,
            bytes: p.payload.len(),
        });
        self.ble_rows.truncate(300);
        self.ble_timeline.push_back((t, p.channel, p.rssi_db));
        while self.ble_timeline.front().is_some_and(|e| e.0 < t - 10.0)
            || self.ble_timeline.len() > 5000
        {
            self.ble_timeline.pop_front();
        }
        // only the advertiser's own PDUs describe the device (SCAN_REQ/CONNECT_IND come from others)
        let own = matches!(p.pdu_type(), 0 | 1 | 2 | 4 | 6);
        let (Some(addr), true) = (a.adv_addr, own) else {
            return;
        };
        let random = p.tx_random();
        let d = self
            .devices
            .entry((addr, random))
            .or_insert_with(|| BleDevice {
                addr,
                random,
                rssi_db: p.rssi_db,
                ..Default::default()
            });
        if let Some(n) = a.name {
            if !n.is_empty() {
                d.name = Some(n);
            }
        }
        if let Some(c) = a.company {
            d.company = Some(
                ble::company_name(c)
                    .map(|s| s.to_string())
                    .unwrap_or(format!("0x{c:04X}")),
            );
        }
        if a.what.is_some() {
            d.what = a.what;
        }
        for u in a.uuids16 {
            let s = ble::service_name(u)
                .map(|s| s.to_string())
                .unwrap_or(format!("{u:04X}"));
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
                let mut stations: Vec<_> = self.stations.values().cloned().collect();
                stations.sort_by(|a, b| b.frames.cmp(&a.frames));
                let band5 = self.params.wifi_band5;
                let st = WifiStatus {
                    stations,
                    gens: self.gens,
                    ofdm_ok: self.ofdm_ok,
                    ofdm_bad: self.ofdm_bad,
                    serial: self.serial,
                    channel: self.channel,
                    rate_ok,
                    scanning: self.params.wifi_scan,
                    now: self.clock,
                    networks,
                    clients,
                    channels: wifi::band_channels(band5)
                        .iter()
                        .filter_map(|c| self.chans.get(c).cloned())
                        .collect(),
                    timeline: self.timeline.iter().copied().collect(),
                    frames: self.frames.iter().take(200).cloned().collect(),
                    noise_db: self
                        .wifi_rx
                        .as_ref()
                        .map(|r| r.noise_db())
                        .unwrap_or(-100.0),
                    bursts_per_s: self.burst_count_window.len() as f32,
                    dropped_blocks: dropped,
                    frames_ok: self.frames_ok,
                    fcs_bad: self.fcs_bad,
                    load: self.load,
                    reduced: self.reduced,
                };
                let mut s = self.status.lock();
                s.wifi = Some(st);
                s.ble = None;
            }
            Mode::Bt => {
                let mut devices: Vec<_> = self.devices.values().cloned().collect();
                devices.sort_by(|a, b| b.rssi_db.total_cmp(&a.rssi_db));
                let mut classic: Vec<_> = self
                    .classic
                    .iter()
                    .filter(|c| c.1.net.packets > 1)
                    .map(|(&lap, c)| c.snapshot(lap))
                    .collect();
                classic.sort_by_key(|c| std::cmp::Reverse(c.packets));
                let st = BleStatus {
                    serial: self.serial,
                    channel: self.channel,
                    cycling: self.params.scanning(),
                    classic,
                    classic_s: self.classic_s,
                    rate_ok,
                    now: self.clock,
                    devices,
                    packets: self.ble_rows.iter().take(200).cloned().collect(),
                    noise_db: self.ble_rx.as_ref().map(|r| r.noise_db()).unwrap_or(-100.0),
                    per_channel: self.ble_per_ch,
                    timeline: self.ble_timeline.iter().copied().collect(),
                    dropped_blocks: dropped,
                    load: self.load,
                };
                let mut s = self.status.lock();
                s.ble = Some(st);
                s.wifi = None;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::tests::{beacon_psdu, dsss_packet};

    /// The quiet blocks a decoder ignores after a retune.
    fn settle(d: &mut Decoder, center: u64) {
        for _ in 0..SETTLE_BLOCKS {
            d.block(&vec![C32::new(0.0, 0.0); 131_072], center, RATE);
        }
    }

    fn params(mode: Mode) -> WirelessParams {
        WirelessParams {
            mode,
            wifi_channel: 6,
            wifi_band5: false,
            wifi_scan: false,
            wifi_dwell_ms: 400,
            threshold_db: 8.0,
            ble_channel: 37,
            ble_dwell_ms: 2000,
        }
    }

    #[test]
    fn wifi_tables_from_beacons() {
        let status: Shared = Arc::new(Mutex::new(Snapshot::default()));
        let mut d = Decoder::new(status.clone(), params(Mode::Wifi), Arc::new(Mutex::new(0)));
        let mut x = Vec::new();
        // two networks, beacons every ~102 ms (padded with noise-only samples)
        for k in 0..6 {
            let (name, b) = if k % 2 == 0 {
                ("Home", [2, 1, 1, 1, 1, 1])
            } else {
                ("Garden", [2, 2, 2, 2, 2, 2])
            };
            let pk = dsss_packet(&beacon_psdu(name, b, 6), false, 0.0, 15.0, 0.0, k as u64);
            x.extend_from_slice(&pk);
            let pad = 1_024_000 - pk.len();
            let tail = pk[pk.len() - 1000..].to_vec();
            for i in 0..pad {
                x.push(tail[i % 1000]);
            }
        }
        let center = crate::wifi::channel_freq(6);
        settle(&mut d, center);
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
        assert!(
            (home.measured_ms - 102.4).abs() < 3.0,
            "measured {}",
            home.measured_ms
        );
        assert_eq!(w.frames_ok, 6);
        let c6 = &w.channels[5];
        assert!(
            c6.busy_pct() > 1.0 && c6.busy_pct() < 10.0,
            "busy {}",
            c6.busy_pct()
        );
        assert_eq!(c6.dsss, 6);
    }

    #[test]
    fn five_ghz_ofdm_beacons() {
        use crate::ofdm::tests::{channel, ofdm_packet};
        let status: Shared = Arc::new(Mutex::new(Snapshot::default()));
        let mut p = params(Mode::Wifi);
        p.wifi_band5 = true;
        p.wifi_channel = 44;
        let mut d = Decoder::new(status.clone(), p, Arc::new(Mutex::new(0)));
        let center = crate::wifi::channel_freq(44);
        assert_eq!(center, 5_220_000_000);
        settle(&mut d, center);
        let mut x = Vec::new();
        for k in 0..3 {
            let pk = channel(
                &ofdm_packet(&beacon_psdu("Home-5G", [2, 5, 5, 5, 5, 5], 44), 6),
                52_000.0,
                22.0,
                k + 1,
            );
            x.extend_from_slice(&pk);
            let tail = pk[..800].to_vec();
            for i in 0..(2_048_000 - pk.len()) {
                x.push(tail[i % 800]);
            }
        }
        for blk in x.chunks(131_072) {
            d.block(blk, center, RATE);
        }
        d.publish();
        let st = status.lock();
        let w = st.wifi.as_ref().unwrap();
        assert_eq!(w.channel, 44);
        assert_eq!(w.channels.len(), 24);
        let n = w
            .networks
            .iter()
            .find(|n| n.ssid == "Home-5G")
            .expect("network");
        assert_eq!(n.channel, 44);
        assert_eq!(n.rate_kbps, 6000);
        assert_eq!(n.beacons, 3);
        assert_eq!(w.ofdm_ok, 3);
        assert_eq!(w.gens[0], 3);
    }

    #[test]
    fn classic_channels() {
        let mut p = params(Mode::Bt);
        p.ble_channel = CLASSIC_CYCLE;
        assert!(p.scanning());
        assert_eq!((p.channel_at(0), p.channel_at(5)), (101, 102));
        assert_eq!(p.tune_freq(104), 2_471_000_000);
        p.ble_channel = 0;
        assert_eq!((p.channel_at(1), p.tune_freq(38)), (38, 2_421_000_000));
        p.ble_channel = 103;
        assert!(!p.scanning());
        assert_eq!(p.channel_at(7), 103);
    }

    #[test]
    fn classic_table() {
        use crate::btclassic::tests::piconet_signal;
        let status: Shared = Arc::new(Mutex::new(Default::default()));
        let mut d = Decoder::new(status.clone(), params(Mode::Bt), Arc::new(Mutex::new(0)));
        let f = bt_freq(102);
        settle(&mut d, f);
        for b in piconet_signal(0x3A5C71, 0x5E, 23, 40, 8.0).chunks(131_072) {
            d.block(b, f, RATE);
        }
        d.publish();
        let b = status.lock().ble.clone().unwrap();
        assert_eq!(b.classic.len(), 1);
        let c = &b.classic[0];
        assert_eq!((c.lap, c.state), (0x3A5C71, "Connection"));
        assert!(c.uap == Some(0x5E) && c.channels > 5 && c.kinds.len() == 2);
        assert_eq!(b.channel, 102);
    }

    #[test]
    fn ble_tables_from_adverts() {
        use crate::ble::tests::{adv_pdu, ble_signal};
        let status: Shared = Arc::new(Mutex::new(Snapshot::default()));
        let mut d = Decoder::new(status.clone(), params(Mode::Bt), Arc::new(Mutex::new(0)));
        let center = crate::ble::adv_freq(37) - crate::ble::TUNE_OFFSET;
        settle(&mut d, center);
        let one = ble_signal(
            &adv_pdu([0xC0, 1, 2, 3, 4, 5], "ESP32"),
            37,
            20_000.0,
            20.0,
            1,
        );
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
        assert_eq!(dev.company.as_deref(), Some("Espressif Systems (Shanghai)"));
        assert!(dev.random);
        assert!(dev.count >= 3);
        assert!(
            (dev.interval_ms - 100.0).abs() < 2.0,
            "interval {}",
            dev.interval_ms
        );
    }
}

#[cfg(test)]
mod recorded {
    use super::*;
    fn load(env: &str) -> Option<Vec<C32>> {
        let p = std::env::var(env).ok()?;
        let b = std::fs::read(p).ok()?;
        Some(
            b.chunks_exact(2)
                .map(|c| C32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
                .collect(),
        )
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
        eprintln!(
            "{} s of signal in {:?}, noise {:.1} dBFS, busy {:.1} %",
            x.len() as f64 / 20e6,
            t.elapsed(),
            rx.noise_db(),
            100.0 * rx.busy as f64 / x.len() as f64
        );
        let mut kinds = HashMap::new();
        for b in &out {
            let k = match &b.dsss {
                DsssResult::Frame(f) if f.fcs_ok => format!("DSSS ok {}k", f.rate_kbps),
                DsssResult::Frame(f) => {
                    format!("DSSS FCS bad {}k short={}", f.rate_kbps, f.short_preamble)
                }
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
                for b in out
                    .iter()
                    .filter(|b| (b.start as f64 / 20e6 - t0).abs() < 0.004)
                {
                    eprintln!(
                        "  near {t0}: t {:8.5} {:6.0} µs {:6.1} dB {:?} stf {:.2}",
                        b.start as f64 / 20e6,
                        b.len as f64 / 20.0,
                        b.power_db,
                        b.kind,
                        0.0
                    );
                }
            }
        }
        // OFDM summary
        let mut ok = HashMap::new();
        for b in &out {
            if let Some(r) = &b.ofdm {
                let k = match r {
                    crate::ofdm::OfdmResult::Frame(f)
                        if f.kind == crate::ofdm::OfdmKind::Legacy =>
                    {
                        format!(
                            "OFDM legacy {} Mb/s fcs {} partial {} {:?}",
                            f.rate_mbps,
                            f.fcs_ok,
                            f.partial,
                            if f.fcs_ok || f.partial {
                                wifi::parse_mac_header(&f.psdu).map(|m| m.name)
                            } else {
                                None
                            }
                        )
                    }
                    crate::ofdm::OfdmResult::Frame(f) => format!("OFDM {:?}", f.kind),
                    r => format!("{r:?}"),
                };
                *ok.entry(k).or_insert(0) += 1;
            }
        }
        if std::env::var("RFA_LIST").is_ok() {
            for b in &out {
                if let Some(crate::ofdm::OfdmResult::Frame(f)) = &b.ofdm {
                    if f.kind == crate::ofdm::OfdmKind::Legacy && f.rate_mbps == 6 {
                        let m = if f.fcs_ok || f.partial {
                            wifi::parse_mac(&f.psdu).map(|m| {
                                format!(
                                    "{} {:?} {:?}",
                                    m.name,
                                    m.ssid,
                                    m.addr2.map(|a| wifi::fmt_mac(&a))
                                )
                            })
                        } else {
                            None
                        };
                        eprintln!(
                            "  t {:8.4} {:6.0} µs {:6.1} dB len {:4} fcs {} snr {:.0} {:?}",
                            b.start as f64 / 20e6,
                            b.len as f64 / 20.0,
                            b.power_db,
                            f.length,
                            f.fcs_ok,
                            f.snr_db,
                            m
                        );
                    }
                }
            }
        }
        let mut v: Vec<_> = ok.into_iter().collect();
        v.sort();
        for (k, n) in v {
            eprintln!("{n:6}  {k}");
        }
        for b in out.iter().filter(|b| b.kind == BurstKind::Dsss).take(0) {
            let desc = match &b.dsss {
                DsssResult::Frame(f) => format!(
                    "{}k len {} fcs {} {:?}",
                    f.rate_kbps,
                    f.psdu.len(),
                    f.fcs_ok,
                    wifi::parse_mac(&f.psdu).map(|m| (m.name, m.ssid))
                ),
                r => format!("{r:?}"),
            };
            eprintln!(
                "t {:8.4}  {:6.0} µs  {:6.1} dB  {desc}",
                b.start as f64 / 20e6,
                b.len as f64 / 20.0,
                b.power_db
            );
        }
    }
    /// RFA_BLE=file.cs8 [RFA_CH=38] cargo test --release ble_recording -- --ignored --nocapture
    /// Counts what a recording holds; no names or addresses.
    #[test]
    #[ignore]
    fn ble_recording() {
        let Some(x) = load("RFA_BLE") else { return };
        let ch = std::env::var("RFA_CH")
            .ok()
            .and_then(|c| c.parse().ok())
            .unwrap_or(37);
        let mut rx = BleReceiver::new(ch);
        let mut out = Vec::new();
        for b in x.chunks(131_072) {
            rx.process(b, &mut out);
        }
        let good: Vec<_> = out.iter().filter(|p| p.crc_ok).collect();
        let mut devices = std::collections::HashMap::<_, u32>::new();
        let mut kinds = std::collections::BTreeMap::<_, u32>::new();
        for p in &good {
            *kinds.entry(ble::pdu_name(p.pdu_type())).or_default() += 1;
            if let (Some(a), 0 | 1 | 2 | 4 | 6) = (ble::parse_adv(p).adv_addr, p.pdu_type()) {
                *devices.entry(a).or_default() += 1;
            }
        }
        eprintln!(
            "{:.1} s, noise {:.1} dBFS: {} good ({} corrected), {} bad, {} devices ({} heard once)",
            x.len() as f64 / RATE as f64,
            rx.noise_db(),
            good.len(),
            good.iter().filter(|p| p.fixed > 0).count(),
            out.len() - good.len(),
            devices.len(),
            devices.values().filter(|&&n| n == 1).count(),
        );
        eprintln!("{kinds:?}");
        // packets by signal over noise, 3 dB steps
        let mut snr = std::collections::BTreeMap::<i32, [u32; 2]>::new();
        for p in &out {
            let step = ((p.rssi_db - rx.noise_db()) / 3.0).floor() as i32 * 3;
            snr.entry(step).or_default()[p.crc_ok as usize] += 1;
        }
        for (s, [bad, good]) in snr {
            eprintln!("  {s:3} dB: {good:5} good {bad:5} bad");
        }
    }
}

#[cfg(test)]
mod profile {
    use super::*;
    /// RFA_WIFI=... cargo test --release profile_wifi -- --ignored --nocapture
    #[test]
    #[ignore]
    fn profile_wifi() {
        let Some(p) = std::env::var("RFA_WIFI").ok() else {
            return;
        };
        let b = std::fs::read(p).unwrap();
        let x: Vec<C32> = b
            .chunks_exact(2)
            .map(|c| C32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
            .collect();
        // detector only
        let mut rx = WifiReceiver::new(8.0);
        let t = Instant::now();
        let mut n = 0;
        // classify off: hack by timing classify separately below
        let mut out = Vec::new();
        for blk in x.chunks(131_072) {
            rx.process(blk, &mut out);
        }
        let total = t.elapsed();
        n += out.len();
        // time each stage on the collected bursts again
        let bursts;
        {
            // re-run detection capturing raw bursts via a tiny copy of the detector state machine
            let mut r2 = WifiReceiver::new(8.0);
            r2.capture = true;
            let mut o2 = Vec::new();
            for blk in x.chunks(131_072) {
                r2.process(blk, &mut o2);
            }
            bursts = std::mem::take(&mut r2.captured);
        }
        let t1 = Instant::now();
        for b in &bursts {
            std::hint::black_box(wifi::dsss_demod(b));
        }
        let td = t1.elapsed();
        let t2 = Instant::now();
        for b in &bursts {
            std::hint::black_box(wifi::ofdm_stf_score(b));
        }
        let ts = t2.elapsed();
        let t3 = Instant::now();
        for b in &bursts {
            if wifi::ofdm_stf_score(b) > 0.7 {
                std::hint::black_box(crate::ofdm::ofdm_demod_opts(b, true));
            }
        }
        let to = t3.elapsed();
        let t4 = Instant::now();
        for b in &bursts {
            if wifi::ofdm_stf_score(b) > 0.7 {
                std::hint::black_box(crate::ofdm::ofdm_demod_opts(b, false));
            }
        }
        let tl = t4.elapsed();
        eprintln!(
            "{n} bursts; total {total:?}; dsss {td:?}; stf {ts:?}; ofdm full {to:?}; ofdm L-SIG only {tl:?}"
        );
    }
}
