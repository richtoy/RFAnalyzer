//! WIFI and BT panels (right side).
//!
//! WIFI: channel / scan controls, channel occupancy bars (1–13), a packet timing strip, the
//! networks heard (from beacons and probe responses), devices probing for networks, and the
//! latest frames with their gaps. BT: channel / cycle controls, a timeline of advertising
//! packets per channel, the devices heard and the latest packets.
//!
//! Everything shown comes from the snapshots the wireless thread publishes (`self.wifi`,
//! `self.ble`); only the controls write to the settings.

use crate::app::RfaApp;
use crate::dsp::ble::{addr_kind, fmt_addr};
use crate::dsp::wifi::{band_channels, channel_freq, fmt_mac};
use crate::settings::SourceKind;
use crate::wireless::{BleStatus, CLASSIC_CYCLE, WifiStatus, bt_freq, is_classic};
use eframe::egui::{self, Color32, RichText, Sense, Stroke, pos2, vec2};

const GOOD: Color32 = Color32::from_rgb(46, 157, 87);
const WARN: Color32 = Color32::from_rgb(208, 138, 0);
const BAD: Color32 = Color32::from_rgb(192, 57, 43);
const GRID: Color32 = Color32::from_gray(45);
/// burst kinds on the timing strip: decoded 802.11b, other DSSS, OFDM, other
const KIND_COL: [Color32; 4] = [
    Color32::from_rgb(70, 200, 110),
    Color32::from_rgb(230, 190, 60),
    Color32::from_rgb(90, 160, 255),
    Color32::from_gray(140),
];
const KIND_NAME: [&str; 4] = [
    "decoded",
    "802.11b, not decoded",
    "OFDM, not decoded",
    "other",
];
const BLE_COL: [Color32; 3] = [
    Color32::from_rgb(90, 160, 255),
    Color32::from_rgb(70, 200, 110),
    Color32::from_rgb(230, 150, 60),
];

fn ago(now: f64, t: f64) -> String {
    let d = (now - t).max(0.0);
    if d < 1.0 {
        "now".into()
    } else if d < 120.0 {
        format!("{d:.0} s")
    } else {
        format!("{:.0} min", d / 60.0)
    }
}

fn hdr(ui: &mut egui::Ui, cols: &[&str]) {
    for c in cols {
        ui.label(RichText::new(*c).weak().small());
    }
    ui.end_row();
}

fn mono(s: impl Into<String>) -> RichText {
    RichText::new(s.into()).monospace()
}

/// Cuts a text to `max` characters, the last one an ellipsis.
fn shorten(s: &str, max: usize) -> String {
    if s.chars().count() <= max {
        return s.into();
    }
    s.chars().take(max - 1).chain(['…']).collect()
}

impl RfaApp {
    fn wireless_warnings(&self, ui: &mut egui::Ui, rate_ok: bool, dropped: u64, load: f32) {
        if self.s.source.kind != SourceKind::HackRf && self.s.source.kind != SourceKind::File {
            ui.label(RichText::new("Needs the HackRF: choose it on the Source tab.").color(BAD));
        }
        if !self.running {
            ui.label(RichText::new("Press Start to listen.").color(WARN));
        } else if !rate_ok {
            ui.label(
                RichText::new(
                    "Needs 20 Msps (the sample rate is set automatically for a live HackRF).",
                )
                .color(BAD),
            );
        }
        if dropped > 0 {
            ui.label(
                RichText::new(format!(
                    "Decoder fell behind: {dropped} blocks skipped (load {:.0} %)",
                    load * 100.0
                ))
                .color(WARN),
            );
        }
    }

    // ------------------------------------------------------------------ Wi-Fi

    pub fn wifi_panel(&mut self, ui: &mut egui::Ui) {
        ui.add_space(6.0);
        let s = self.wifi.clone().unwrap_or_default();
        let ch = self.wifi_channel_now();
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(format!("Channel {ch}")).size(18.0).strong());
            ui.label(RichText::new(format!("{:.0} MHz", channel_freq(ch) as f64 / 1e6)).weak());
            if s.scanning {
                ui.label(RichText::new("scanning").color(WARN));
            }
            ui.label(
                RichText::new(format!(
                    "noise {:.0} dBFS · {:.0} bursts/s · load {:.0} %",
                    s.noise_db,
                    s.bursts_per_s,
                    s.load * 100.0
                ))
                .weak(),
            );
        });
        ui.label(RichText::new(format!(
            "Decoded: {} 802.11b + {} OFDM frames, {} failed · {} networks · {} devices",
            s.frames_ok,
            s.ofdm_ok,
            s.fcs_bad + s.ofdm_bad,
            s.networks.len(),
            s.stations.len() + s.clients.len()
        ))
        .weak())
        .on_hover_text("Failed: checksum errors plus packets whose header could not be read (weak, colliding or partly outside the channel). OFDM frames longer than 800 bytes (data) are decoded only as far as their addresses, without a checksum.");
        let g = s.gens;
        if g.iter().sum::<u64>() > 0 {
            ui.label(RichText::new(format!("OFDM packets by generation: 802.11a/g {} · 802.11n {} · 802.11ac {} · 802.11ax {}", g[0], g[1], g[2], g[3])).weak());
        }
        self.wireless_warnings(ui, s.rate_ok, s.dropped_blocks, s.load);
        if s.reduced {
            ui.label(
                RichText::new(
                    "Busy channel: reading packet headers only until the decoder catches up",
                )
                .color(WARN),
            );
        }
        ui.separator();

        // ---- controls
        let mut reset = false;
        {
            let w = &mut self.s.wireless;
            ui.horizontal_wrapped(|ui| {
                ui.selectable_value(&mut w.wifi_band5, false, "2.4 GHz");
                ui.selectable_value(&mut w.wifi_band5, true, "5 GHz").on_hover_text("Channels 36–64, 100–140 and 149–165. Beacons there are OFDM. Wide (40/80/160 MHz) networks send their beacons on their primary 20 MHz channel.");
                ui.separator();
                ui.label("Channel");
                let list = band_channels(w.wifi_band5);
                let ch = if w.wifi_band5 { &mut w.wifi_channel5 } else { &mut w.wifi_channel };
                if !list.contains(ch) {
                    *ch = list[0];
                }
                egui::ComboBox::from_id_salt("wifich").selected_text(format!("{ch}")).width(52.0).height(400.0).show_ui(ui, |ui| {
                    for &c in list {
                        ui.selectable_value(ch, c, format!("{c}  ({} MHz)", channel_freq(c) / 1_000_000));
                    }
                });
                let scan_label = if w.wifi_band5 { "Scan all" } else { "Scan 1–13" };
                ui.checkbox(&mut w.wifi_scan, scan_label).on_hover_text("Step through all channels of the band to measure how busy each one is and find every network");
                if w.wifi_scan {
                    ui.add(egui::DragValue::new(&mut w.wifi_dwell_ms).range(100..=5000).speed(10.0).suffix(" ms")).on_hover_text("Time on each channel. Beacons come about every 100 ms, so 300 ms or more catches each network.");
                }
                ui.separator();
                ui.label("Threshold");
                ui.add(egui::DragValue::new(&mut w.threshold_db).range(3.0..=30.0).speed(0.2).suffix(" dB")).on_hover_text("How far above the noise floor a burst must rise to count as a packet. Lower (5 dB) finds weak 5 GHz networks; higher ignores noise on a busy, strong channel.");
                if ui.small_button("Reset").on_hover_text("Clear the tables and counters").clicked() {
                    reset = true;
                }
            });
        }
        if reset {
            self.engine.send(crate::engine::Cmd::WirelessReset);
        }
        ui.add_space(4.0);

        // ---- occupancy
        ui.label(RichText::new("Channel occupancy").strong()).on_hover_text("Share of time each channel carries packets, measured while listening on it. Scan to fill in every channel.");
        occupancy_chart(ui, &s, ch);
        ui.add_space(4.0);

        // ---- timing strip
        ui.horizontal(|ui| {
            ui.label(RichText::new("Packet timing").strong());
            let w = &mut self.s.wireless;
            for ms in [20u32, 100, 1000] {
                ui.selectable_value(&mut w.timing_ms, ms, format!("{ms} ms"));
            }
        });
        timing_strip(ui, &s, self.s.wireless.timing_ms);
        ui.horizontal_wrapped(|ui| {
            for k in 0..4 {
                ui.label(RichText::new("■").color(KIND_COL[k]));
                ui.label(RichText::new(KIND_NAME[k]).small());
            }
        });
        ui.separator();

        // ---- networks
        ui.label(RichText::new(format!("Networks ({})", s.networks.len())).strong()).on_hover_text("From beacons and probe responses, 802.11b (1–2 Mbit/s) or OFDM (usually 6 Mbit/s; always OFDM on 5 GHz).");
        if s.networks.is_empty() {
            ui.label(
                RichText::new("None yet. Beacons arrive about 10 times a second per network.")
                    .weak(),
            );
        } else {
            egui::Grid::new("wifinets")
                .striped(true)
                .num_columns(9)
                .spacing([10.0, 2.0])
                .show(ui, |ui| {
                    hdr(
                        ui,
                        &[
                            "Name (SSID)",
                            "BSSID",
                            "Ch",
                            "Security",
                            "Signal",
                            "Beacons",
                            "Interval",
                            "Rate",
                            "Seen",
                        ],
                    );
                    for n in &s.networks {
                        let name = if n.ssid.is_empty() {
                            RichText::new("(hidden)").italics().weak()
                        } else {
                            RichText::new(&n.ssid).strong()
                        };
                        ui.label(name);
                        ui.label(mono(fmt_mac(&n.bssid)));
                        ui.label(if n.channel > 0 {
                            n.channel.to_string()
                        } else {
                            n.heard_on.to_string()
                        });
                        let sec_col = match n.security.as_str() {
                            "Open" | "WEP" => BAD,
                            "WPA" => WARN,
                            _ => GOOD,
                        };
                        ui.label(RichText::new(&n.security).color(sec_col));
                        ui.label(format!("{:.0} dB", n.rssi_db));
                        ui.label(format!("{}", n.beacons + n.probe_responses));
                        let iv = match (n.nominal_ms > 0.0, n.measured_ms > 0.0) {
                            (true, true) => {
                                format!("{:.0} / {:.0} ms", n.nominal_ms, n.measured_ms)
                            }
                            (true, false) => format!("{:.0} ms", n.nominal_ms),
                            _ => "—".into(),
                        };
                        ui.label(iv).on_hover_text(
                            "Announced beacon interval / measured between beacons heard",
                        );
                        ui.label(format!("{} M", n.rate_kbps as f32 / 1000.0))
                            .on_hover_text(
                                "Rate of its beacons: 1 or 2 = 802.11b, 6 and up = OFDM",
                            );
                        ui.label(ago(s.now, n.last_s));
                        ui.end_row();
                    }
                });
        }
        ui.add_space(4.0);

        // ---- probing devices
        if !s.clients.is_empty() {
            ui.label(RichText::new(format!("Devices looking for networks ({})", s.clients.len())).strong()).on_hover_text("Phones and laptops send probe requests to find networks. Most use a random address that changes.");
            egui::Grid::new("wificlients")
                .striped(true)
                .num_columns(5)
                .spacing([10.0, 2.0])
                .show(ui, |ui| {
                    hdr(ui, &["Address", "Asked for", "Signal", "Probes", "Seen"]);
                    for c in s.clients.iter().take(40) {
                        let random = c.mac[0] & 0x02 != 0;
                        ui.label(mono(fmt_mac(&c.mac))).on_hover_text(if random {
                            "Locally administered (random) address"
                        } else {
                            "Manufacturer address"
                        });
                        let asked: Vec<String> = c
                            .probes
                            .iter()
                            .map(|p| {
                                if p.is_empty() {
                                    "any".to_string()
                                } else {
                                    p.clone()
                                }
                            })
                            .collect();
                        ui.label(asked.join(", "));
                        ui.label(format!("{:.0} dB", c.rssi_db));
                        ui.label(c.frames.to_string());
                        ui.label(ago(s.now, c.last_s));
                        ui.end_row();
                    }
                });
            ui.add_space(4.0);
        }

        // ---- stations
        if !s.stations.is_empty() {
            ui.label(RichText::new(format!("Devices sending data ({})", s.stations.len())).strong()).on_hover_text("Stations seen sending data frames to an access point, from frame headers (the data itself is encrypted). Only 802.11b and 802.11a/g frames can be read; 802.11n/ac/ax devices show up when they send legacy frames.");
            let names: std::collections::HashMap<[u8; 6], String> = s
                .networks
                .iter()
                .map(|n| (n.bssid, n.ssid.clone()))
                .collect();
            egui::Grid::new("wifista")
                .striped(true)
                .num_columns(6)
                .spacing([10.0, 2.0])
                .show(ui, |ui| {
                    hdr(
                        ui,
                        &["Address", "Network", "Frames", "Max rate", "Signal", "Seen"],
                    );
                    for st in s.stations.iter().take(40) {
                        ui.label(mono(fmt_mac(&st.mac)));
                        match names.get(&st.bssid) {
                            Some(n) if !n.is_empty() => ui.label(n.as_str()),
                            _ => ui.label(mono(fmt_mac(&st.bssid)).weak()),
                        };
                        ui.label(st.frames.to_string());
                        ui.label(format!("{} M", st.max_rate));
                        ui.label(format!("{:.0} dB", st.rssi_db));
                        ui.label(ago(s.now, st.last_s));
                        ui.end_row();
                    }
                });
            ui.add_space(4.0);
        }

        // ---- frames
        ui.label(RichText::new("Latest packets").strong());
        egui::Grid::new("wififrames")
            .striped(true)
            .num_columns(9)
            .spacing([8.0, 1.0])
            .show(ui, |ui| {
                hdr(
                    ui,
                    &[
                        "Time", "Ch", "Type", "Rate", "From", "To", "Length", "Gap", "Signal",
                    ],
                );
                for f in s.frames.iter().take(60) {
                    ui.label(mono(format!("{:9.3}", f.t)));
                    ui.label(f.channel.to_string());
                    let mut ty = RichText::new(f.name);
                    if !f.fcs_ok && f.rate_kbps > 0 && f.rate_kbps <= 2000 {
                        ty = ty.color(BAD);
                    }
                    let r = ui.label(ty);
                    if let Some(ss) = &f.ssid {
                        r.on_hover_text(if ss.is_empty() {
                            "network: any / hidden".to_string()
                        } else {
                            format!("network: {ss}")
                        });
                    }
                    ui.label(if f.rate_kbps > 0 {
                        format!("{} M", f.rate_kbps as f32 / 1000.0)
                    } else {
                        "".into()
                    });
                    ui.label(mono(f.src.map(|a| fmt_mac(&a)).unwrap_or_default()));
                    ui.label(mono(
                        f.dst
                            .map(|a| {
                                if a == [0xFF; 6] {
                                    "broadcast".to_string()
                                } else {
                                    fmt_mac(&a)
                                }
                            })
                            .unwrap_or_default(),
                    ));
                    ui.label(if f.bytes > 0 {
                        format!("{} B, {:.0} µs", f.bytes, f.dur_us)
                    } else {
                        format!("{:.0} µs", f.dur_us)
                    });
                    ui.label(if f.gap_us < 1e6 {
                        format!("{:.0} µs", f.gap_us)
                    } else {
                        "".into()
                    });
                    ui.label(format!("{:.0} dB", f.rssi_db));
                    ui.end_row();
                }
            });
    }

    // ------------------------------------------------------------------ BLE

    pub fn ble_panel(&mut self, ui: &mut egui::Ui) {
        ui.add_space(6.0);
        let s = self.ble.clone().unwrap_or_default();
        let ch = self.ble_channel_now();
        let classic = is_classic(ch);
        ui.horizontal_wrapped(|ui| {
            let mhz = bt_freq(ch) / 1_000_000;
            let (title, freq) = if classic {
                ("Classic".into(), format!("{}–{} MHz", mhz - 9, mhz + 9))
            } else {
                (format!("Channel {ch}"), format!("{mhz} MHz"))
            };
            ui.label(RichText::new(title).size(18.0).strong());
            ui.label(RichText::new(freq).weak());
            if s.cycling {
                ui.label(RichText::new("cycling").color(WARN));
            }
            ui.label(RichText::new(format!("load {:.0} %", s.load * 100.0)).weak());
        });
        let good: u64 = s.per_channel.iter().map(|c| c.0).sum();
        let bad: u64 = s.per_channel.iter().map(|c| c.1).sum();
        let summary = if classic {
            format!("{} piconets in {:.0} s", s.classic.len(), s.classic_s)
        } else {
            let n = s.devices.len();
            format!("{good} packets, {bad} CRC errors · {n} devices")
        };
        ui.label(RichText::new(summary).weak());
        self.wireless_warnings(ui, s.rate_ok, s.dropped_blocks, s.load);
        ui.separator();

        let mut reset = false;
        {
            let w = &mut self.s.wireless;
            ui.horizontal_wrapped(|ui| {
                ui.selectable_label(!classic, "Low Energy")
                    .on_hover_text(
                        "Devices announcing themselves: phones, watches, trackers, sensors",
                    )
                    .clicked()
                    .then(|| w.ble_channel = if classic { 37 } else { w.ble_channel });
                ui.selectable_label(classic, "Classic")
                    .on_hover_text("Connections of headphones, car kits and the like")
                    .clicked()
                    .then(|| {
                        w.ble_channel = if classic {
                            w.ble_channel
                        } else {
                            CLASSIC_CYCLE
                        }
                    });
            });
            ui.horizontal_wrapped(|ui| {
                let list: &[(u8, &str)] = if classic {
                    ui.label("Range (MHz)");
                    &[
                        (101, "2402–2420"),
                        (102, "2422–2440"),
                        (103, "2442–2460"),
                        (104, "2462–2480"),
                        (CLASSIC_CYCLE, "Cycle"),
                    ]
                } else {
                    ui.label("Advertising channel");
                    &[(37, "37"), (38, "38"), (39, "39"), (0, "Cycle")]
                };
                for &(c, name) in list {
                    ui.selectable_value(&mut w.ble_channel, c, name);
                }
                if matches!(w.ble_channel, 0 | CLASSIC_CYCLE) {
                    ui.add(
                        egui::DragValue::new(&mut w.ble_dwell_ms)
                            .range(200..=20_000)
                            .speed(20.0)
                            .suffix(" ms"),
                    )
                    .on_hover_text("Time on each channel or range");
                }
                if ui
                    .small_button("Reset")
                    .on_hover_text("Clear the tables and counters")
                    .clicked()
                {
                    reset = true;
                }
            });
        }
        if reset {
            self.engine.send(crate::engine::Cmd::WirelessReset);
        }
        if classic {
            classic_table(ui, &s);
            return;
        }
        ui.label(RichText::new("Devices advertise on all three channels in turn (37 → 38 → 39) within a few milliseconds, so one channel already shows every device. The HackRF covers one channel at a time.").weak().small());
        ui.add_space(4.0);

        // per channel
        egui::Grid::new("blech")
            .num_columns(4)
            .spacing([14.0, 2.0])
            .show(ui, |ui| {
                hdr(ui, &["Channel", "Packets", "CRC errors", "Packets/s"]);
                for (i, c) in s.per_channel.iter().enumerate() {
                    ui.label(
                        RichText::new(format!(
                            "{} ({} MHz)",
                            37 + i,
                            crate::dsp::ble::adv_freq(37 + i as u8) / 1_000_000
                        ))
                        .color(BLE_COL[i]),
                    );
                    ui.label(c.0.to_string());
                    ui.label(c.1.to_string());
                    ui.label(if c.2 > 0.5 {
                        format!("{:.1}", c.0 as f64 / c.2)
                    } else {
                        "—".into()
                    });
                    ui.end_row();
                }
            });
        ui.add_space(4.0);
        ui.label(RichText::new("Packets over the last 10 s").strong()).on_hover_text("One mark per packet, in the row of its channel; brighter = stronger. Regular rows of marks are devices advertising at a fixed interval.");
        ble_timeline(ui, &s);
        ui.separator();

        ui.label(RichText::new(format!("Devices ({})", s.devices.len())).strong()).on_hover_text("From ADV_IND, ADV_NONCONN_IND, ADV_SCAN_IND and SCAN_RSP packets. The letter after the address: P = public, S = static random, R and N = private, changing every 15 minutes or so, so one phone can appear more than once. SNR: signal over the noise in the packet's bandwidth.");
        if s.devices.is_empty() {
            ui.label(RichText::new("None yet.").weak());
        } else {
            egui::Grid::new("bledev")
                .striped(true)
                .num_columns(6)
                .spacing([10.0, 2.0])
                .show(ui, |ui| {
                    hdr(
                        ui,
                        &["Address", "Device", "SNR", "Packets", "Interval", "Seen"],
                    );
                    for d in s.devices.iter().take(80) {
                        let (letter, kind) = addr_kind(&d.addr, d.random);
                        ui.label(mono(format!("{} {letter}", fmt_addr(&d.addr))))
                            .on_hover_text(format!(
                                "{kind}\npackets: {}\nfrequency error {:+.1} kHz{}{}",
                                d.kinds.join(", "),
                                d.cfo_khz,
                                d.tx_power
                                    .map(|p| format!("\nTX power {p} dBm"))
                                    .unwrap_or_default(),
                                if d.services.is_empty() {
                                    String::new()
                                } else {
                                    format!("\nservices: {}", d.services.join(", "))
                                }
                            ));
                        // name, what it is and maker share a column, so that the table fits
                        let about: Vec<&str> = [d.name.as_deref(), d.what, d.company.as_deref()]
                            .into_iter()
                            .flatten()
                            .filter(|t| !t.is_empty())
                            .collect();
                        if about.is_empty() {
                            ui.label(RichText::new("—").weak());
                        } else {
                            let all = about.join(" · ");
                            ui.label(shorten(&all, 26)).on_hover_text(&all);
                        }
                        ui.label(format!("{:.0} dB", d.rssi_db - s.noise_db))
                            .on_hover_text(format!("{:.0} dBFS", d.rssi_db));
                        ui.label(d.count.to_string()).on_hover_text(format!(
                            "37: {}  38: {}  39: {}",
                            d.per_ch[0], d.per_ch[1], d.per_ch[2]
                        ));
                        ui.label(if d.interval_ms > 0.0 {
                            format!("{:.0} ms", d.interval_ms)
                        } else {
                            "—".into()
                        });
                        ui.label(ago(s.now, d.last_s));
                        ui.end_row();
                    }
                });
        }
        ui.add_space(4.0);
        ui.label(RichText::new("Latest packets").strong());
        egui::Grid::new("blepk")
            .striped(true)
            .num_columns(7)
            .spacing([8.0, 1.0])
            .show(ui, |ui| {
                hdr(
                    ui,
                    &["Time", "Ch", "Type", "Address", "Name", "Length", "SNR"],
                );
                for p in s.packets.iter().take(60) {
                    ui.label(mono(format!("{:9.3}", p.t)));
                    ui.label(p.channel.to_string());
                    ui.label(if p.crc_ok {
                        RichText::new(match p.aux {
                            Some(a) => format!("{} → ch {} ({})", p.pdu, a.channel, a.phy),
                            None => p.pdu.to_string(),
                        })
                    } else {
                        RichText::new(p.pdu).color(BAD)
                    });
                    let addr = p.addr.map(|a| fmt_addr(&a)).unwrap_or_default();
                    let r = ui.label(mono(addr));
                    if let Some(peer) = p.peer {
                        r.on_hover_text(format!("from/to {}", fmt_addr(&peer)));
                    }
                    ui.label(shorten(p.name.as_deref().unwrap_or_default(), 20));
                    let len = ui.label(format!("{} B", p.bytes));
                    if p.fixed > 0 {
                        len.on_hover_text(format!("{} uncertain bit(s) corrected", p.fixed));
                    }
                    ui.label(format!("{:.0} dB", p.rssi_db - s.noise_db));
                    ui.end_row();
                }
            });
    }
}

/// Bars for channels 1–13: share of time busy, the current channel outlined.
fn occupancy_chart(ui: &mut egui::Ui, s: &WifiStatus, current: u8) {
    let w = ui.available_width().max(200.0);
    let h = 110.0;
    let (rect, resp) = ui.allocate_exact_size(vec2(w, h), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 3.0, Color32::from_gray(22));
    let plot = egui::Rect::from_min_max(
        pos2(rect.left() + 34.0, rect.top() + 6.0),
        pos2(rect.right() - 6.0, rect.bottom() - 18.0),
    );
    let max = s
        .channels
        .iter()
        .map(|c| c.busy_pct())
        .fold(10.0f32, f32::max)
        .min(100.0);
    let top = if max <= 10.0 {
        10.0
    } else if max <= 25.0 {
        25.0
    } else if max <= 50.0 {
        50.0
    } else {
        100.0
    };
    for k in 0..=4 {
        let y = plot.bottom() - plot.height() * k as f32 / 4.0;
        p.line_segment(
            [pos2(plot.left(), y), pos2(plot.right(), y)],
            Stroke::new(1.0, GRID),
        );
        p.text(
            pos2(plot.left() - 4.0, y),
            egui::Align2::RIGHT_CENTER,
            format!("{:.0}%", top * k as f32 / 4.0),
            egui::FontId::proportional(10.0),
            Color32::GRAY,
        );
    }
    let nch = s.channels.len().max(1) as f32;
    let bw = plot.width() / nch;
    let mut hover = None;
    for (ci, c) in s.channels.iter().enumerate() {
        let i = ci as f32;
        let x0 = plot.left() + i * bw + bw * 0.15;
        let x1 = plot.left() + (i + 1.0) * bw - bw * 0.15;
        let frac = (c.busy_pct() / top).clamp(0.0, 1.0);
        let col = if c.seconds == 0.0 {
            Color32::from_gray(60)
        } else if c.busy_pct() > 30.0 {
            BAD
        } else if c.busy_pct() > 10.0 {
            WARN
        } else {
            GOOD
        };
        let bar = egui::Rect::from_min_max(
            pos2(x0, plot.bottom() - frac * plot.height()),
            pos2(x1, plot.bottom()),
        );
        p.rect_filled(bar, 2.0, col);
        if c.channel == current {
            p.rect_stroke(
                egui::Rect::from_min_max(pos2(x0 - 2.0, plot.top()), pos2(x1 + 2.0, plot.bottom())),
                2.0,
                Stroke::new(1.0, Color32::WHITE),
                egui::StrokeKind::Outside,
            );
        }
        p.text(
            pos2((x0 + x1) / 2.0, rect.bottom() - 9.0),
            egui::Align2::CENTER_CENTER,
            c.channel.to_string(),
            egui::FontId::proportional(11.0),
            if c.channel == current {
                Color32::WHITE
            } else {
                Color32::GRAY
            },
        );
        if let Some(hp) = resp.hover_pos() {
            if hp.x >= x0 - bw * 0.15 && hp.x < x1 + bw * 0.15 {
                hover = Some(c.clone());
            }
        }
    }
    if let Some(c) = hover {
        resp.on_hover_text(format!(
            "Channel {} ({} MHz)\nbusy {:.1} % of {:.1} s listened\n{} bursts: {} 802.11b, {} OFDM, {} other\nOFDM: a/g {} · n {} · ac {} · ax {}\nframes decoded: {} good, {} checksum errors\nnoise {:.0} dBFS",
            c.channel,
            channel_freq(c.channel) / 1_000_000,
            c.busy_pct(),
            c.seconds,
            c.bursts,
            c.dsss,
            c.ofdm,
            c.other,
            c.gens[0],
            c.gens[1],
            c.gens[2],
            c.gens[3],
            c.frames_ok,
            c.fcs_bad,
            c.noise_db
        ));
    }
}

/// Bursts in the last `ms` milliseconds, as bars along time; height follows power.
fn timing_strip(ui: &mut egui::Ui, s: &WifiStatus, ms: u32) {
    let w = ui.available_width().max(200.0);
    let h = 70.0;
    let (rect, _) = ui.allocate_exact_size(vec2(w, h), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 3.0, Color32::from_gray(22));
    let plot = egui::Rect::from_min_max(
        pos2(rect.left() + 4.0, rect.top() + 4.0),
        pos2(rect.right() - 4.0, rect.bottom() - 16.0),
    );
    let span = ms as f64 / 1000.0;
    let t1 = s
        .timeline
        .last()
        .map(|m| m.t + m.dur_us as f64 * 1e-6)
        .unwrap_or(s.now);
    let t0 = t1 - span;
    for k in 0..=10 {
        let x = plot.left() + plot.width() * k as f32 / 10.0;
        p.line_segment(
            [pos2(x, plot.top()), pos2(x, plot.bottom())],
            Stroke::new(1.0, GRID),
        );
    }
    let noise = s.noise_db;
    for m in s
        .timeline
        .iter()
        .filter(|m| m.t + m.dur_us as f64 * 1e-6 >= t0)
    {
        let xa = plot.left() + ((m.t - t0) / span) as f32 * plot.width();
        let xb = plot.left() + ((m.t + m.dur_us as f64 * 1e-6 - t0) / span) as f32 * plot.width();
        let frac = ((m.power_db - noise) / 40.0).clamp(0.15, 1.0);
        let r = egui::Rect::from_min_max(
            pos2(xa.max(plot.left()), plot.bottom() - frac * plot.height()),
            pos2(xb.max(xa + 1.0).min(plot.right()), plot.bottom()),
        );
        p.rect_filled(r, 0.0, KIND_COL[m.kind as usize & 3]);
    }
    p.text(
        pos2(plot.left(), rect.bottom() - 7.0),
        egui::Align2::LEFT_CENTER,
        format!("−{ms} ms"),
        egui::FontId::proportional(10.0),
        Color32::GRAY,
    );
    p.text(
        pos2(plot.right(), rect.bottom() - 7.0),
        egui::Align2::RIGHT_CENTER,
        "now",
        egui::FontId::proportional(10.0),
        Color32::GRAY,
    );
}

/// Classic Bluetooth connections, from the access codes their packets start with.
fn classic_table(ui: &mut egui::Ui, s: &BleStatus) {
    ui.label(RichText::new("Classic connections hop over 79 channels, 1600 times a second. The HackRF hears 19 of them at a time, so about a quarter of the packets. Shown is part of the address of the device in charge; names and contents are not sent in the clear.").weak().small());
    ui.add_space(4.0);
    if s.classic.is_empty() {
        ui.label(RichText::new("None yet.").weak());
        return;
    }
    egui::Grid::new("btclassic")
        .striped(true)
        .num_columns(6)
        .spacing([10.0, 2.0])
        .show(ui, |ui| {
            hdr(
                ui,
                &["Address part", "State", "Signal", "Packets", "Seen", "Packet types"],
            );
            for c in s.classic.iter().take(60) {
                let (hi, lo) = (c.lap >> 16, c.lap & 0xFFFF);
                let lap = format!("{hi:02X}:{:02X}:{:02X}", lo >> 8, lo & 0xFF);
                let uap = c.uap.map_or("??".into(), |u| format!("{u:02X}"));
                ui.label(mono(format!("??:??:{uap}:{lap}")))
                    .on_hover_text("The first two bytes are never sent in the clear.");
                ui.label(c.state).on_hover_text("Connection: packets with a header, so two devices are linked.\nIdle connection: linked, but hardly any packet carries data.\nCalling this device: only bare access codes. Another device is trying to reach the one with this address.\nLooking for devices: a search for anything nearby.");
                ui.label(format!("{:.0} dB", c.rssi_db));
                ui.label(c.packets.to_string()).on_hover_text(format!(
                    "heard on {} of 79 channels\nlongest packet {:.0} µs",
                    c.channels, c.longest_us
                ));
                ui.label(ago(s.now, c.last_s));
                let kinds: Vec<_> = c.kinds.iter().take(3).map(|(k, n)| format!("{k}: {n}")).collect();
                ui.label(RichText::new(kinds.join("  ")).small())
                    .on_hover_text("2-DH5 and 3-DH5 usually carry music or files, EV3 and 2-EV3 a call. NULL and POLL keep an idle connection alive.");
                ui.end_row();
            }
        });
}

/// Good BLE packets over the last 10 s: one row per advertising channel.
fn ble_timeline(ui: &mut egui::Ui, s: &BleStatus) {
    let w = ui.available_width().max(200.0);
    let h = 76.0;
    let (rect, _) = ui.allocate_exact_size(vec2(w, h), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 3.0, Color32::from_gray(22));
    let plot = egui::Rect::from_min_max(
        pos2(rect.left() + 30.0, rect.top() + 4.0),
        pos2(rect.right() - 4.0, rect.bottom() - 16.0),
    );
    let t1 = s.now;
    let span = 10.0;
    for k in 0..=10 {
        let x = plot.left() + plot.width() * k as f32 / 10.0;
        p.line_segment(
            [pos2(x, plot.top()), pos2(x, plot.bottom())],
            Stroke::new(1.0, GRID),
        );
    }
    let row_h = plot.height() / 3.0;
    for i in 0..3 {
        let y = plot.top() + row_h * (i as f32 + 0.5);
        p.text(
            pos2(rect.left() + 4.0, y),
            egui::Align2::LEFT_CENTER,
            format!("{}", 37 + i),
            egui::FontId::proportional(10.0),
            BLE_COL[i],
        );
    }
    let max = s.timeline.iter().map(|e| e.2).fold(-200.0f32, f32::max);
    for &(t, ch, rssi) in &s.timeline {
        if t < t1 - span {
            continue;
        }
        let i = (ch.clamp(37, 39) - 37) as usize;
        let x = plot.left() + ((t - (t1 - span)) / span) as f32 * plot.width();
        let y = plot.top() + row_h * (i as f32 + 0.5);
        let a = (255.0 * (1.0 - ((max - rssi) / 30.0).clamp(0.0, 0.8))) as u8;
        let c = BLE_COL[i];
        p.line_segment(
            [pos2(x, y - row_h * 0.35), pos2(x, y + row_h * 0.35)],
            Stroke::new(1.5, Color32::from_rgba_unmultiplied(c.r(), c.g(), c.b(), a)),
        );
    }
    p.text(
        pos2(plot.left(), rect.bottom() - 7.0),
        egui::Align2::LEFT_CENTER,
        "−10 s",
        egui::FontId::proportional(10.0),
        Color32::GRAY,
    );
    p.text(
        pos2(plot.right(), rect.bottom() - 7.0),
        egui::Align2::RIGHT_CENTER,
        "now",
        egui::FontId::proportional(10.0),
        Color32::GRAY,
    );
}
