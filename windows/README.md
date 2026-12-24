# RF Analyzer for Windows (x64)

A desktop port of this RFAnalyzer fork, written in Rust (egui). Same feature set as the Android fork:
spectrum + waterfall, AM / NFM / WFM / LSB / USB / CW demodulation, squelch, raw IQ recording and
playback, FM stereo + RDS (with a full details window), and DAB/DAB+ with scanning, slideshow, DLS
and technical screens (services, ensemble/CU map, signal/constellation, now playing).

Windows-only additions for RF teaching (see below): a **LAB** mode that decodes test signals, a
**Measure** tab, a link to the [ADF Lab](https://github.com/richtoy/esp32-adf4351-lab)
transmitter (ESP32 + ADF4351), an **SA** spectrum analyser mode, and **WIFI** and **BT** modes
for 2.4 and 5 GHz (HackRF).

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
Steady carriers inside the block and signals beside it are filtered out before decoding
(`dab/condition.rs`), so a clock spur in a channel no longer stops it from locking.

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

### SA mode (spectrum analyser)
![SA mode: ADF Lab carrier in a 20 kHz span with three traces, markers, channel power and a limit line](docs/rfa-sa.jpg)

The other modes always show the whole band the SDR receives (the sample rate); zooming only
magnifies it. SA mode works like a bench spectrum analyser: you set what to look at, and the
analyser picks how to measure it.

| Span | How it is measured |
|---|---|
| ≤ 75 % of the sample rate | One tuning. Narrow spans are shifted to 0 Hz and decimated first (**zoom FFT**), so the resolution follows the span: a 10 kHz span gets about 6 Hz RBW instead of 500 Hz. When there is room, the radio is tuned beside the span so the DC spike is outside it (LO offset). |
| wider | **Swept**: the span is cut into segments; for each one the radio retunes, discards the first two blocks (PLL settling), averages and copies its bins into the sweep. With *Hide the DC spike* on (the default) each segment is tuned so the DC spike falls just beside it (segments of about 36 % of the sample rate); off, segments are 75 % wide with DC in the middle. The trace updates as the sweep goes; the waterfall gets one row per sweep. In SA mode the RTL-SDR uses short USB transfers (~8 ms) so each retune shows up quickly. |
| 0 (zero span) | Power against time at the centre frequency through an RBW-wide filter: trace time 0.1 ms – 10 s, optional video trigger (rising through a level). |

Controls (right panel):
- **Frequency**: centre, span, start, stop (type `433.92M`, `100k`, `2.4G` or plain MHz and press
  Enter); span buttons (one tuning, 100 MHz … 1 kHz, zero span, the SDR's full range, ×2, ÷2).
  On the spectrum: Ctrl+wheel changes the span around the pointer, drag moves the centre, the
  wheel steps the centre by a tenth of the span.
- **Auto sample rate** (on by default): the lowest rate whose usable band holds the span, the
  fastest for sweeps (RTL-SDR at most 2.4 Msps). Narrow spans then cost little CPU: a 20 kHz span
  on the HackRF runs at 2 Msps instead of 20.
- **Bandwidth**: RBW automatic (about span/600) or chosen; the real RBW, bin width, FFT size and
  sweep time are shown at the top. VBW as RBW/1…/300 = averaging that many spectra (in power).
  Detector (peak, sample, average, negative peak) decides how the points under one pixel column
  become one plotted point. *Hide the DC spike* interpolates across the receiver's DC spike.
- **Amplitude**: reference level and dB/div (10 divisions), Auto, and **dBm calibration**: put
  marker 1 on a signal of known level (e.g. ADF Lab at −4 dBm through a 20 dB attenuator = −24 dBm),
  enter the generator level and attenuation, press *Calibrate on marker 1*. The offset is only valid
  at the gain it was measured at; the panel warns when the gain has changed.
- **Traces**: three traces, each clear/write, max hold, min hold, average (power) or view (frozen).
  Trace 3 can also show **T1 − T2** around the middle graticule line (= 0 dB): freeze a reference
  in trace 2 and watch what changes in trace 1 (a filter's response, a tuning adjustment).
- **Markers**: four markers, normal, delta (to marker 1) or noise (dB/Hz, corrected for the window's
  noise bandwidth). Peak, next peak, next peak left/right, marker → centre, marker → reference
  level, track peak, and **Count**: a frequency counter that interpolates the signal's peak between
  bins (to a few % of a bin, e.g. ±5 Hz in a 100 kHz span). A click on the spectrum places the
  active marker; markers can be dragged.
- **Measurements**: channel power in a set bandwidth around the centre, with ACPR (adjacent
  channels at a set spacing, in dBc); a limit line or a **limit mask** with PASS/FAIL and the worst
  margin. A mask is a list of points `offset kHz : dB` relative to the centre (the same offset
  twice makes a step), in absolute units or in dBc relative to the highest peak, e.g.
  `-50:-60, -12.5:-60, -12.5:-25, -6.25:-25, -6.25:0, 6.25:0, 6.25:-25, 12.5:-25, 12.5:-60, 50:-60`.

Measured with an RTL-SDR (R828D, gain 15.7 dB) and ADF Lab at 350 MHz through 20 dB: the noise
floor drops from −80 dBFS (full band) to −100 dBFS in a 10 kHz span (5.8 Hz RBW); a 100 MHz sweep
takes 3.1 s (56 segments); after calibration the carrier reads −24.2 dBm on a marker and −24.3 dBm
as channel power in 25 kHz. With the HackRF (amp off, LNA 32, VGA 30; offset +17.8 dB) a 100 MHz
sweep takes 0.32 s (14 segments at 20 Msps) and zero span reads −24 dBm. The HackRF shows its own
clock spurs, strongest at 20 Msps (e.g. 320 MHz = 16 × 20 MHz at −17 dBm); the automatic rate keeps
narrow spans at lower rates where they are weaker.

What an SDR can't do like a real analyser: there is no input attenuator (only the SDR's gains),
and the RTL-SDR's 8-bit converter limits how far below a strong signal a weak one can be seen. At
low gain the floor is set by the converter, not the antenna: raise the gain for weak signals and
recalibrate.

### WIFI mode (HackRF)
![WIFI mode scanning 2.4 GHz channels 1-13](docs/rfa-wifi-scan.jpg)

Listens to one Wi-Fi channel at 20 Msps (set automatically) in the **2.4 GHz** band (channels 1–13)
or the **5 GHz** band (36–64, 100–140, 149–165), or scans the whole band.
- **Networks** from beacons and probe responses, both the old 802.11b kind (1/2 Mbit/s) and OFDM
  (6 Mbit/s and up, the only kind on 5 GHz): name, BSSID, channel, security (Open / WEP / WPA /
  WPA2 / WPA3), signal, beacon interval announced and measured, beacon rate.
- **Devices sending data** (addresses from data frames to an access point, their network and
  highest rate) and **devices looking for networks** (probe requests, with the names they ask for).
- **OFDM packets by generation**: 802.11a/g, 802.11n, 802.11ac, 802.11ax.
- **Channel occupancy**: share of time each channel carries energy, Wi-Fi or not, of at least 8 dB
  above the noise (whatever the detection threshold).
- **Packet timing**: every burst over the last 20 ms, 100 ms or 1 s, and the latest packets with
  type, rate, addresses, length, duration and the gap before each one.

Decoding, 802.11b: power-detected bursts → Barker despreading (resampled to 22 Msps) →
DBPSK/DQPSK → descrambler → PLCP header (CRC-16) → PSDU → FCS (CRC-32). 5.5/11 Mbit/s CCK frames
are recognised from their header only.

Decoding, OFDM: frequency offset from the short and long training fields → LTF timing → channel
estimate → per symbol: 64-point FFT, equaliser, pilot phase tracking, soft demapping (BPSK to
64-QAM) → de-interleaver → de-puncturing → Viterbi (K = 7) → descrambler → FCS. Legacy (802.11a/g)
packets are decoded in full up to 800 bytes, longer ones as far as their MAC header; 802.11n/ac/ax
packets give their length from the L-SIG and their generation from the next symbols.

Where the power detector leads to nothing, a second search looks for the preambles themselves (the
Barker code's 1 µs comb, the short training field's 0.8 µs period). It finds 802.11b beacons near
the noise level and packets that run together; only frames with a good FCS are kept. On six 2.4 GHz
recordings this raised the number of good frames by two thirds, for about a quarter to a third of one
CPU core.

![WIFI mode on 5 GHz channel 100](docs/rfa-wifi-5ghz.jpg)

Tested live (network names and addresses blurred above):
- 2.4 GHz, original antenna, LNA 16 dB, VGA 30 dB: the home router's 802.11b beacons with WPA2 and a
  measured 100 ms interval (80–85 % pass the FCS on a busy channel); OFDM decoding added a
  neighbour's network that beacons only at 6 Mbit/s, about 190 OFDM frames a second, and the
  devices sending data at up to 54 Mbit/s.
- 5 GHz, channel 100, RF amplifier on, LNA 32 dB, VGA 30 dB, threshold 5 dB: two access points of
  the home network, about 8 of every 10 beacons decoded with a 5 GHz antenna; RTS, CTS and Block
  Acks decode with good FCS, and 802.11ac data is recognised.

Tips: keep the VGA gain around 30 dB (at very low gain the signal sinks into the HackRF's 8-bit
quantisation); on 5 GHz switch the RF amplifier on and use an antenna made for 5 GHz. A 2.4 GHz
antenna was about 13 dB weaker there, and the 5 GHz antenna about 14 dB weaker at 2.4 GHz. On 5 GHz
lower the threshold to 5 dB for weak networks; at 2.4 GHz keep it at 8 dB, weak beacons are found
anyway. Good gains with the amplifier on: LNA 32 dB, VGA 20 dB in both bands.

**Survey from the command line.** `rfanalyzer.exe --wifi-survey --band 5 --amp --lna 32 --vga 20
--threshold 5 > survey.txt` visits every channel of a band (or `--channels 1,6,11`) for
`--dwell-ms` (default 2000) with the same decoder and prints, per channel, the noise floor, clipping,
occupancy, packets by generation and FCS results, then a table of the access points with the share of
their beacons that was decoded. `--amp-compare` listens with the RF amplifier off and on in turn and
gives its gain from the beacons of the same access points. Receive only. The output holds other
people's network names: keep it private. `--record file.cs8 --channels 11` saves one channel's IQ
instead, to test the decoder with.

### BT mode (HackRF)
![BT mode on advertising channel 37](docs/rfa-ble.jpg)

**Low Energy**: advertising on channel 37, 38 or 39, or cycling through them. The HackRF is tuned
5 MHz below the channel to keep its DC spike off the signal. Shows each device's address and its
kind (public, static, private), name, maker (the Bluetooth SIG's full list), what it is where its
data tells (Windows laptop, iPhone, Find My tag, SmartTag, Fast Pair accessory...), services, signal
over noise, packet count per channel, measured advertising interval and frequency error, a 10-second
timeline of packets per channel, and the latest packets (ADV_IND, SCAN_REQ, SCAN_RSP,
CONNECT_IND...). ADV_EXT_IND packets show on which channel the data follows; that data itself is not
received.

Decoding (`ble.rs`): fs/4 mix → ±650 kHz low-pass and decimate to 4 Msps → correlation with the
preamble + access address 0x8E89BED6 → frequency error from those 40 known bits → each bit decided by
comparing five bits of signal with all 32 ideal GFSK waveforms → dewhitening → PDU → CRC-24. If the
CRC fails, the six least certain bits are tried flipped, one or two at a time. Half the packets are
decoded at 6.5 dB signal to noise in 1 MHz; the first version (a frequency discriminator) needed 12.

**Classic** (`btclassic.rs`): connections of headphones, car kits and so on hop over 79 channels
1600 times a second, which a HackRF can't follow. Every packet does start with an access code made
from the lower 24 address bits of the device in charge. A filter bank watches 19 of the channels at
once (one of four ranges, or cycling), about a quarter of the packets. The table lists the
connections with their address part, 8 more address bits (from the header
checksum) and the packet types, which hint at music, calls or an idle link. "Calling this device"
means bare access codes only: some device is trying to reach the one with this address. Names, the
rest of the address and the contents are not available: they are never sent in the clear.

Gains with a 2.4 GHz antenna: amp on, LNA 32, VGA 20.

**Survey from the command line.** `rfanalyzer.exe --bt-survey --amp --lna 32 --vga 20 > survey.txt`
listens 10 s (`--dwell-ms`) on each advertising channel and prints packets, CRC errors, clipping and
the devices; `--classic` does the four classic ranges instead. `--record file.cs8 --channels 38` or
`--record file.cs8 --mhz 2471` saves the IQ. The output holds other people's device names and
addresses: keep it private.

Both modes play IQ recordings too: record at 20 Msps in WIFI or BT mode, then open the file.
The decoders of both modes are in [`nativewireless/rust`](../nativewireless/rust/src/lib.rs), shared with
the Android app. In that folder, `RFA_WIFI=file.cs8 cargo test --release wifi_recording -- --ignored --nocapture`
(or `RFA_BLE=` / `ble_recording`, `classic_recording`) prints what the decoders find in a recording.

### CATV mode (HackRF, cable TV)
Explores a cable TV feed (tested on Ziggo, the Netherlands). The HackRF is connected to the
cable outlet; check the levels first (a cable carries strong signals) and start with the amp off.

- **Sweep** 100–1000 MHz (20 Msps, 10 MHz per tuning, 100 kHz bins, about 1 s per sweep, can
  repeat and average). Carriers are classified by shape: 8 MHz single-carrier QAM (DVB-C or
  EuroDOCSIS 3.0), wide flat blocks (DOCSIS 3.1 OFDM), narrow carriers. Click the overview or a
  table row to select one.
- **Probe N QAM**: a quick blind demodulation of every QAM channel: symbol rate (6.900 MS/s =
  DVB-C, 6.952 MS/s = EuroDOCSIS downstream), QAM order, MER, and whether an MPEG-TS comes out.
- **Lock**: decodes one channel continuously and shows the constellation, MER, QAM order, symbol
  clock offset, Reed-Solomon counters, and what the transport stream carries: services from the
  SDT (this multiplex and, via SDT-other, the rest of the network), the operator's channel list
  from the NIT (with a Lock button per multiplex), the network time (TDT) and the PIDs. A stream
  dominated by PID 0x1FFE is reported as DOCSIS.

The receiver is blind (no knowledge of the channel needed): DC and I/Q imbalance correction,
symbol rate from the cyclic line of |x|², RRC filter (α = 0.15), carrier offset from the x⁴ line,
Gardner timing, a 64-tap fractionally spaced widely-linear equalizer (CMA, then decision-directed
with a PLL), the best of 16/64/256-QAM by MER. Then J.83 Annex A: differential quadrant decoding,
byte packing, sync search (0x47 / inverted 0xB8), Forney deinterleaver (I = 12), RS(204,188) and
energy-dispersal descrambling. The bit mapping is found once per channel and remembered.

After Reed-Solomon the decoder makes up to four more passes: the packets it could correct
say which symbols were sent, and with those as known symbols the phase is tracked again through
the bursts of HackRF phase noise that broke the other packets, which are then decoded again.

Measured on the Ziggo feed (458 MHz, 256-QAM): the HackRF's MER tops out at about 29 dB
(phase noise and the 8-bit ADC); 256-QAM wants about 30 dB for error-free reception. Without
the extra passes about a third of the packets fail; with them about 1 in 10. Best gains depend
on what is in front of the HackRF: without an amplifier LNA 40, VGA 10; with ~+18 dB of external
gain LNA 32, VGA 4. Too much gain anywhere in front (a single broadband amplifier straight on
the cable) overloads it with the whole cable spectrum, and the MER drops to ~21 dB whatever the
HackRF's own gains. `--catv-amp-test MHz` checks the HackRF's own amplifier with a CW carrier.

**Radio.** Once a channel is locked and its PMTs have arrived, each free service with MPEG
Layer II (MP2) or AAC-LATM sound gets a **▶ Listen** button. The player records 6.4 s at a
time and decodes it on all cores (16 pieces of 0.5 s in parallel) while the next 6.4 s
records, then plays it through the normal audio output: the sound starts ~12 s after the click
and stays that far behind. MP2 goes through symphonia, AAC-LATM through the faad2 that DAB+
uses. Gaps (packets Reed-Solomon couldn't repair, frames the decoder rejects) become silence,
placed by the PES time stamps. On Ziggo the Dutch stations are MP2 (434 and 322 MHz), the
German public ones AAC-LATM (434 MHz). At ~28 dB MER about a third of the TS packets fail:
MP2 loses ~10–20 % of its frames, AAC (which doesn't tolerate bit errors) ~60 %.

Headless (prints to the console): `--catv-sweep [startMHz stopMHz] [--probe]`,
`--catv-lock MHz [rounds]`, `--catv-capture MHz file.cs8`, `--catv-file file.cs8`, `--catv-amp-test MHz`,
`--catv-radio MHz service_id [seconds] [out.wav]` (record, decode, write the sound to a WAV),
`--catv-listen MHz service_id [seconds]` (the live player without sound output), each with
`--amp --lna N --vga N` (default amp off, LNA 8, VGA 12). Example:
`rfanalyzer.exe --catv-lock 458 12 --amp --lna 40 --vga 10`.

### Command line
`rfanalyzer.exe [file] [--file F] [--mode am|nfm|wfm|lsb|usb|cw|dab|lab|wifi|bt|catv] [--freq 97.3M] [--dab-channel 12C] [--start]`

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
