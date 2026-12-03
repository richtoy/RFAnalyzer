# RF Analyzer for Windows (x64)

A desktop port of this RFAnalyzer fork, written in Rust (egui). Same feature set as the Android fork:
spectrum + waterfall, AM / NFM / WFM / LSB / USB / CW demodulation, squelch, raw IQ recording and
playback, FM stereo + RDS (with a full details window), and DAB/DAB+ with scanning, slideshow, DLS
and technical screens (services, ensemble/CU map, signal/constellation, now playing).

Windows-only additions for RF teaching (see below): a **LAB** mode that decodes test signals, a
**Measure** tab, a link to the [ADF Lab](https://github.com/richtoy/esp32-adf4351-lab)
transmitter (ESP32 + ADF4351), and **WIFI** and **BT** modes for the 2.4 GHz band (HackRF).

## Running

`rfanalyzer.exe` is self-contained (no extra DLLs). Settings live in `%APPDATA%\RFAnalyzer`,
recordings go to `%USERPROFILE%\RFAnalyzer recordings` by default.

### SDR drivers
- **RTL-SDR (incl. Blog V4)**: install the WinUSB driver once with [Zadig](https://zadig.akeo.ie/)
  (Options > List all devices, pick "Bulk-In, Interface (Interface 0)", WinUSB, Replace driver).
- **HackRF**: works with the standard WinUSB driver the HackRF installer / Zadig provides.
- **rtl_tcp**: any rtl_tcp server, host:port in the Source tab.
- **File**: cu8 / cs8 / cs16 / cf32 IQ files; frequency and rate are read from names like
  `..._97000000Hz_2304000sps.cu8`.

Good DAB settings: RTL-SDR AGC off, gain 30-40 dB; HackRF amp on, LNA 24, VGA 40.

### LAB mode (test signals)
![LAB mode decoding 4-FSK from ADF Lab](docs/rfa-lab-4fsk.jpg)

192 kS/s channel, 1–90 kHz wide. Decodes 2-FSK, 4-FSK, OOK, 4-ASK and Morse:
- frequency-vs-time and amplitude-vs-time traces (optionally frozen at each burst), eye diagram
  and symbol-level histogram;
- carrier offset, tone spacing, measured symbol rate, SNR;
- frames `AA AA AA AA | 2D D4 | len | payload | CRC-16/CCITT-FALSE` (MSB first; 4-level schemes
  Gray-coded 00, 01, 11, 10) shown as text with the CRC result, frames OK/bad and error rate.

**Link to ADF Lab** reads `http://adflab.local/api/rf` once a second. With **follow** ticked, LAB
copies the transmitter's modulation, rate and frequency, and counts the frames that match what was
sent. It also shows the PLL settings and the frequency error between receiver and transmitter.

![LAB mode decoding Morse, following ADF Lab](docs/rfa-lab-morse.jpg)

### Measure tab
<img src="docs/rfa-measure-hop.jpg" alt="Measure tab tracking ADF Lab hop channels" width="420">

Strongest signal (interpolated frequency and level), other peaks in dBc, noise floor, SNR, 99 %
occupied bandwidth, phase noise at 1 k/10 k/100 k/1 MHz offsets, optional 1 s max hold, and a
peak-frequency history that finds hop channels, spacing, dwell and hop rate (time resolution is one
spectrum frame). A step-by-step guide with the transmitter is in the
[ADF Lab user manual](https://github.com/richtoy/esp32-adf4351-lab/blob/main/docs/USER_MANUAL.md).

### WIFI mode (HackRF)
![WIFI mode scanning channels 1-13](docs/rfa-wifi-scan.jpg)

Listens to one 2.4 GHz Wi-Fi channel at 20 Msps (set automatically), or scans channels 1–13.
- **Networks** from beacons and probe responses sent at 1 or 2 Mbit/s (802.11b DSSS, which most
  routers still use for beacons in 2.4 GHz): name, BSSID, channel, security (Open / WEP / WPA /
  WPA2 / WPA3), signal, beacon interval announced and measured.
- **Devices looking for networks**: phones and laptops sending probe requests, with the names they
  ask for.
- **Channel occupancy**: share of time each channel carries packets, with burst counts split into
  802.11b and OFDM (802.11g/n/ax, recognised from its preamble but not decoded).
- **Packet timing**: every burst over the last 20 ms, 100 ms or 1 s, and the latest packets with
  type, rate, addresses, length, duration and the gap before each one.

Decoding: power-detected bursts → OFDM short-training-field check → Barker despreading (resampled to
22 Msps) → DBPSK/DQPSK → descrambler → PLCP header (CRC-16) → PSDU → FCS (CRC-32) → MAC header and
information elements. 5.5/11 Mbit/s CCK frames are recognised from their header only.

Tested live (HackRF, antenna, LNA 16 dB, VGA 30 dB): the home router's beacons decode with name,
channel, WPA2 and a measured 100 ms interval; about 80–85 % of beacons on a busy channel pass the
FCS, the rest overlap other transmissions. Keep the VGA gain up (about 30 dB): at very low gain the
signal sinks into the HackRF's 8-bit quantisation and fewer packets decode.

### BT mode (HackRF)
![BT mode on advertising channel 37](docs/rfa-ble.jpg)

Bluetooth Low Energy advertising on channel 37, 38 or 39, or cycling through them. The HackRF is
tuned 5 MHz below the channel to keep its DC spike off the signal. Shows each device's address
(public or random), name, manufacturer, services, signal, packet count per channel, measured
advertising interval and frequency error, a 10-second timeline of packets per channel, and the
latest packets (ADV_IND, SCAN_REQ, SCAN_RSP, CONNECT_IND...).

Decoding: fs/4 mix → low-pass and decimate to 4 Msps → FM discriminator → preamble + access address
0x8E89BED6 search on four sample phases → frequency-offset correction from the 40 known bits →
dewhitening → PDU → CRC-24.

Tested live: 11 devices on channel 37 within a minute (phones, laptops, Apple and Microsoft
devices), about 30 packets a second, advertising intervals from 100 ms to about 2 s; about 75–80 %
of synchronised packets pass the CRC (the rest are weak, clipped or colliding).

Both modes play IQ recordings too: record at 20 Msps in WIFI or BT mode, then open the file.
Developers: `RFA_WIFI=file.cs8 cargo test --release wifi_recording -- --ignored --nocapture`
(or `RFA_BLE=` / `ble_recording`) prints what the decoders find in a recording.

### Command line
`rfanalyzer.exe [file] [--file F] [--mode am|nfm|wfm|lsb|usb|cw|dab|lab|wifi|bt] [--freq 97.3M] [--dab-channel 12C] [--start]`

Testing helpers: `--fm-scan` (scan the FM band into the presets, log in `%APPDATA%\RFAnalyzer\fm_scan_log.txt`), `--scan N [--scan-lna-step D]` (DAB scans, log in `dab_scan_log.txt`), `--quit-after-scan`.

Shortcuts: F5/Space start/stop, arrows step, PgUp/PgDn big steps, M mute.

## Building

Cross-compiled from Linux (mingw-w64, posix threads):

    rustup target add x86_64-pc-windows-gnu
    apt install mingw-w64
    cargo build --release --target x86_64-pc-windows-gnu

build.rs compiles the DAB decoder (`../nativedab`), librtlsdr and libhackrf (from this repo) and
vendored libusb statically. Features: `dab`, `static-sdr` (both default).

Native build on Windows: MSVC does not work (libhackrf needs pthreads), use the GNU toolchain with
WinLibs MinGW-w64 (POSIX/UCRT): `rustup target add x86_64-pc-windows-gnu`, put WinLibs `bin` first
on PATH, set `CC_x86_64_pc_windows_gnu=gcc`, `CXX_x86_64_pc_windows_gnu=g++`,
`AR_x86_64_pc_windows_gnu=ar`, `CARGO_TARGET_X86_64_PC_WINDOWS_GNU_LINKER=gcc`, then
`cargo build --release --target x86_64-pc-windows-gnu`. `cargo test` runs the DSP/RDS/DAB-model unit tests.
