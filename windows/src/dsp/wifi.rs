//! 802.11 receiver for one 2.4 GHz Wi-Fi channel, sampled at 20 MS/s (HackRF).
//!
//! What happens to the IQ stream:
//! 1. the DC offset is removed (the HackRF's centre spike sits in the middle of the channel);
//! 2. bursts (packets) are found with a power detector against a tracked noise floor;
//! 3. each burst is classified: OFDM (802.11g/n, recognised by the 0.8 µs periodicity of its
//!    short training field), DSSS (802.11b, recognised by Barker-code correlation) or unknown;
//! 4. DSSS bursts are demodulated at 1 and 2 Mbit/s: Barker despreading, DBPSK/DQPSK,
//!    descrambling, PLCP header (CRC-16 checked), PSDU and frame check sequence (CRC-32).
//!    5.5 and 11 Mbit/s (CCK) frames are recognised from their header but not decoded.
//! 5. the [`Scanner`] goes over the air time in which step 2-4 read nothing and looks for the
//!    packets' preambles themselves: 802.11b can be read at about the noise level, where no
//!    power detector sees it, and packets that run together form one burst.
//!
//! [`parse_mac`] reads the MAC header and, for beacons and probes, the network name, channel
//! and security. Beacons and probe requests are normally sent at 1 Mbit/s, which is what
//! makes networks and phones visible here.

use super::C32;

pub const FS: f64 = 20e6;
/// Samples kept from before the detected start of a burst (2 µs).
const PRE: usize = 40;
/// Power averaging window (1 µs).
const AVG: usize = 20;
/// Detector step: groups of 4 samples (0.2 µs).
const G: usize = 4;
/// Groups in the averaging window.
const NG: usize = AVG / G;
/// Bursts shorter than 10 µs are ignored (spikes, interference).
const MIN_BURST: usize = 200;
/// A burst is cut after 25 ms (longest 802.11b frame at 1 Mbit/s is about 19 ms).
const MAX_BURST: usize = 25 * 20_000;
/// Lowest noise floor used: 8-bit quantisation noise, 2·(1/128)²/12 ≈ -50 dBFS.
const NOISE_MIN: f32 = 1.0e-5;
/// The channel counts as occupied from this level above the noise floor (dB), and until the
/// power is 3 dB below that. Fixed, whatever the detection threshold: a low threshold (to find
/// weak networks) would otherwise turn noise peaks into load.
const BUSY_DB: f32 = 8.0;
/// 802.11 Barker sequence, first chip first.
const BARKER: [f32; 11] = [1., -1., 1., 1., -1., 1., 1., 1., -1., -1., -1.];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BurstKind {
    /// 802.11b: Barker/CCK direct sequence
    Dsss,
    /// 802.11g/n/ax: OFDM
    Ofdm,
    /// energy that is neither (Bluetooth, microwave oven, a partial packet...)
    Other,
}

/// One packet's worth of energy on the channel.
#[derive(Clone, Debug)]
pub struct Burst {
    /// sample index (20 MS/s) of the start, counted from the receiver's creation
    pub start: u64,
    /// length in samples
    pub len: usize,
    /// mean power over the burst, dBFS
    pub power_db: f32,
    pub kind: BurstKind,
    pub dsss: DsssResult,
    /// OFDM decode (OFDM bursts only)
    pub ofdm: Option<super::ofdm::OfdmResult>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum DsssResult {
    /// not a DSSS burst (or too short to tell)
    None,
    /// Barker correlation found, but no start-of-frame delimiter
    NoSfd,
    /// header CRC failed
    BadHeader,
    Frame(DsssFrame),
}

#[derive(Clone, Debug, PartialEq)]
pub struct DsssFrame {
    /// 1000, 2000, 5500 or 11000
    pub rate_kbps: u32,
    pub short_preamble: bool,
    /// PLCP LENGTH field: microseconds of PSDU
    pub length_us: u16,
    /// PSDU bytes including the 4-byte FCS (empty for CCK rates, which are not decoded)
    pub psdu: Vec<u8>,
    pub fcs_ok: bool,
}
impl DsssFrame {
    /// Duration on the air, in samples: preamble, header and PSDU.
    fn samples(&self) -> u64 {
        20 * (self.length_us as u64 + if self.short_preamble { 96 } else { 192 })
    }
}

/// Noise floor tracking, one step per group of samples: follows quickly downwards, slowly
/// upwards and ignores bursts. Never below the quantisation noise of an 8-bit SDR (LSB 1/128:
/// about -50 dBFS): with low gain the true noise is smaller than one step, and quantisation
/// flicker would otherwise count as packets.
fn track_noise(noise: f32, pavg: f32) -> f32 {
    let n = if pavg < noise {
        noise + (pavg - noise) * (1e-3 * G as f32)
    } else if pavg < noise * 3.0 {
        noise + (pavg - noise) * (2e-5 * G as f32)
    } else {
        noise
    };
    n.max(NOISE_MIN)
}

/// Measures how long the channel carries energy, of any kind, with a detector of its own that
/// works like the packet detector but always at [`BUSY_DB`].
#[derive(Default)]
struct Occupancy {
    noise: f32,
    above: usize,
    below: usize,
    /// groups since the burst began (0 = quiet) and the sum of their powers
    groups: usize,
    sum: f64,
}
impl Occupancy {
    /// Takes the 1 µs mean power of the next group; returns the samples to count as busy, when a
    /// burst has just ended.
    fn step(&mut self, pavg: f32) -> u64 {
        const ON: f32 = 6.309_573; // BUSY_DB as a ratio
        const OFF: f32 = 3.162_278; // 3 dB less
        debug_assert!((10.0 * ON.log10() - BUSY_DB).abs() < 0.01);
        if self.groups == 0 {
            self.noise = track_noise(self.noise, pavg);
            self.above = if pavg > self.noise * ON {
                self.above + 1
            } else {
                0
            };
            if self.above >= 3 {
                (self.above, self.below) = (0, 0);
                (self.groups, self.sum) = (1, pavg as f64);
            }
            return 0;
        }
        self.groups += 1;
        self.sum += pavg as f64;
        self.below = if pavg < self.noise * OFF {
            self.below + 1
        } else {
            0
        };
        let full = self.groups * G >= MAX_BURST;
        if self.below < 15 && !full {
            return 0;
        }
        if full {
            // continuous for 25 ms: a new noise level (gain change) or steady interference;
            // from now on only what rises above it counts
            self.noise = self.noise.max((self.sum / self.groups as f64) as f32);
        }
        let len = ((self.groups - self.below) * G).saturating_sub(AVG / 2);
        self.groups = 0;
        if len >= MIN_BURST { len as u64 } else { 0 }
    }
}

/// Streaming receiver: feed it consecutive blocks with [`WifiReceiver::process`].
pub struct WifiReceiver {
    /// a burst starts when the 1 µs power rises this far above the noise floor
    pub threshold_db: f32,
    /// decode OFDM payloads (off = L-SIG and generation only, for when the decoder is behind)
    pub ofdm_payload: bool,
    dc: C32,
    ring: [f32; NG],
    ring_i: usize,
    psum: f32,
    pre: [C32; PRE],
    pre_i: usize,
    pre_n: usize,
    noise: f32,
    filled: usize,
    above: usize,
    below: usize,
    active: bool,
    burst: Vec<C32>,
    burst_noise: f32,
    /// 1 µs power every 20 samples during a burst (for the interference floor)
    levels: Vec<f32>,
    /// samples processed so far
    pub t: u64,
    /// (profiling) keep a copy of every burst's samples
    #[cfg(test)]
    pub capture: bool,
    #[cfg(test)]
    pub captured: Vec<Vec<C32>>,
    /// samples with energy on the channel (for channel occupancy), see [`Occupancy`]
    pub busy: u64,
    occupancy: Occupancy,
    scanner: Scanner,
    since_resum: usize,
}

impl WifiReceiver {
    pub fn new(threshold_db: f32) -> Self {
        Self {
            threshold_db,
            ofdm_payload: true,
            dc: C32::new(0.0, 0.0),
            ring: [0.0; NG],
            ring_i: 0,
            psum: 0.0,
            pre: [C32::new(0.0, 0.0); PRE],
            pre_i: 0,
            pre_n: 0,
            noise: 1e-6,
            filled: 0,
            above: 0,
            below: 0,
            active: false,
            burst: Vec::with_capacity(1 << 16),
            burst_noise: 1e-6,
            levels: Vec::with_capacity(32_000),
            t: 0,
            #[cfg(test)]
            capture: false,
            #[cfg(test)]
            captured: Vec::new(),
            busy: 0,
            occupancy: Occupancy::default(),
            scanner: Scanner::default(),
            since_resum: 0,
        }
    }

    /// Noise floor in dBFS.
    pub fn noise_db(&self) -> f32 {
        10.0 * self.noise.max(1e-20).log10()
    }

    /// Processes one block; completed bursts are appended to `out`.
    pub fn process(&mut self, x: &[C32], out: &mut Vec<Burst>) {
        let on = 10f32.powf(self.threshold_db / 10.0);
        let off = 10f32.powf((self.threshold_db - 3.0) / 10.0);
        if x.is_empty() {
            return;
        }
        // DC removal: the HackRF's offset drifts slowly, so one value per block (smoothed over
        // blocks) is enough, and the power can then be computed for the whole block at once
        let mean = x.iter().fold(C32::new(0.0, 0.0), |a, &v| a + v) / x.len() as f32;
        if self.t == 0 {
            self.dc = mean;
        } else {
            self.dc += (mean - self.dc) * 0.3;
        }
        let dc = self.dc;
        // the detector runs on groups of G samples (0.2 µs): 1 µs averages from the last
        // AVG/G group sums. Starting and ending a burst to within 0.2 µs is plenty (PRE
        // samples of history are kept), and the noise tracking runs a quarter as often.
        let n = x.len();
        let ng = n / G;
        let gs: Vec<f32> = (0..ng)
            .map(|j| {
                x[j * G..j * G + G]
                    .iter()
                    .map(|&v| (v - dc).norm_sqr())
                    .sum()
            })
            .collect();
        let mut psum = self.psum;
        let mut ring_i = self.ring_i;
        let mut noise = self.noise;
        let mut above = self.above;
        let mut below = self.below;
        let mut active = self.active;
        let mut since = self.since_resum;
        for j in 0..ng {
            let p = gs[j];
            psum += p - self.ring[ring_i];
            self.ring[ring_i] = p;
            ring_i += 1;
            if ring_i == NG {
                ring_i = 0;
            }
            since += 1;
            if since >= 1 << 18 {
                // the running sum drifts with float rounding; recompute it now and then
                psum = self.ring.iter().sum();
                since = 0;
            }
            let pavg = (psum * (1.0 / AVG as f32)).max(0.0);
            let i = j * G; // first sample of this group
            if self.filled < NG {
                self.filled += 1;
                noise = pavg.max(1e-12);
                self.occupancy.noise = noise;
                continue;
            }
            self.busy += self.occupancy.step(pavg);
            if !active {
                noise = track_noise(noise, pavg);
                if pavg > noise * on {
                    above += 1;
                    if above >= 3 {
                        active = true;
                        below = 0;
                        self.burst.clear();
                        // PRE samples before the end of this group, oldest first: from this
                        // block, or the end of the previous one
                        let e = i + G; // one past this group
                        for k in (1..=PRE).rev() {
                            let v = if e >= k {
                                x[e - k] - dc
                            } else {
                                self.pre[(self.pre_i + PRE - (k - e)) % PRE]
                            };
                            self.burst.push(v);
                        }
                        self.burst_noise = noise;
                        self.levels.clear();
                    }
                } else {
                    above = 0;
                }
            } else {
                for &v in &x[i..i + G] {
                    self.burst.push(v - dc);
                }
                if self.burst.len() % 20 < G {
                    self.levels.push(pavg);
                }
                if pavg < self.burst_noise * off {
                    below += 1;
                } else {
                    below = 0;
                }
                if below >= 15 || self.burst.len() >= MAX_BURST {
                    self.t += (i + G - 1) as u64; // finish() needs the current sample index
                    self.below = below * G;
                    self.noise = noise;
                    self.finish(out);
                    self.t -= (i + G - 1) as u64;
                    noise = self.noise;
                    active = false;
                    above = 0;
                    below = 0;
                }
            }
        }
        // remember the last PRE samples for a burst that starts early in the next block
        let used = ng * G;
        for k in 0..PRE.min(used) {
            self.pre[self.pre_i] = x[used - PRE.min(used) + k] - dc;
            self.pre_i = (self.pre_i + 1) % PRE;
        }
        // (blocks are multiples of G in practice; a remainder is simply skipped)
        self.t += n as u64;
        self.psum = psum;
        self.ring_i = ring_i;
        self.noise = noise;
        self.above = above;
        self.below = below;
        self.active = active;
        self.since_resum = since;
        // look for missed packets up to the burst in progress, which is judged when it ends
        self.scanner.buf.extend(x.iter().map(|&v| v - dc));
        let until = if active {
            // (a step looks at the samples of the next one, too)
            self.t
                .saturating_sub((self.burst.len() + SCAN_STEP + STF_WIN) as u64)
        } else {
            self.t
        };
        self.scanner.run(until, self.ofdm_payload, out);
    }

    fn finish(&mut self, out: &mut Vec<Burst>) {
        self.active = false;
        self.above = 0;
        self.pre_n = 0;
        let total = self.burst.len();
        if total >= MAX_BURST && !self.levels.is_empty() {
            // no Wi-Fi frame lasts 25 ms: this is continuous interference (a video link, a
            // microwave oven, another system). Judge packets against its level from now on,
            // so the ones that rise above it are still found; the floor falls back quickly
            // when it stops.
            let mid = self.levels.len() / 2;
            let (_, med, _) = self
                .levels
                .select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
            self.noise = self.noise.max(*med);
        }
        // the start is where the power crossed the threshold (PRE samples of history before it,
        // minus the 10 samples it took to confirm); the end is where it fell below
        let lead = PRE.min(total);
        let core_end = total.saturating_sub(self.below + AVG / 2);
        let core_len = core_end.saturating_sub(lead);
        let start = self.t + 1 - total as u64 + lead as u64;
        self.below = 0;
        if core_len < MIN_BURST {
            return;
        }
        let p: f32 = self.burst[lead..core_end]
            .iter()
            .map(|c| c.norm_sqr())
            .sum::<f32>()
            / core_len as f32;
        let x = &self.burst[..core_end.min(total)];
        #[cfg(test)]
        if self.capture {
            self.captured.push(x.to_vec());
        }
        let (mut kind, dsss) = classify(x);
        let payload = self.ofdm_payload;
        let mut ofdm = (kind == BurstKind::Ofdm).then(|| super::ofdm::ofdm_demod_opts(x, payload));
        if ofdm == Some(super::ofdm::OfdmResult::NoSync) {
            // the 0.8 µs periodicity alone proves little: narrow-band signals have it too.
            // Without the long training field it is not (readably) an OFDM packet.
            kind = BurstKind::Other;
            ofdm = None;
        }
        // what was read here need not be looked for again
        let read = match (&dsss, &ofdm) {
            (DsssResult::Frame(f), _) if f.fcs_ok => f.samples(),
            (_, Some(super::ofdm::OfdmResult::Frame(f))) if f.fcs_ok || !f.payload_read => {
                f.samples()
            }
            (_, Some(super::ofdm::OfdmResult::Frame(f))) if f.partial => f.samples(),
            _ => 0,
        };
        if read > 0 {
            self.scanner.done.push_back((start, start + read));
        }
        let frame = match (&dsss, &ofdm) {
            (DsssResult::Frame(f), _) if f.fcs_ok => Some(&f.psdu),
            (_, Some(super::ofdm::OfdmResult::Frame(f))) if f.fcs_ok => Some(&f.psdu),
            _ => None,
        };
        if frame.is_some_and(|f| !self.scanner.first_time(start, read, f)) {
            return;
        }
        out.push(Burst {
            start,
            len: core_len,
            power_db: 10.0 * p.max(1e-20).log10(),
            kind,
            dsss,
            ofdm,
        });
    }
}

// ------------------------------------------------------------------ packets without a burst

/// Samples per step of the scan (60 µs: less than half of a long 802.11b preamble).
const SCAN_STEP: usize = 1200;
/// Samples that must be there to read an 802.11b header from anywhere in its preamble (400 µs).
const SCAN_HEAD: usize = 8000;
/// Window of the short training field search.
const STF_WIN: usize = 96;

/// Finds packets by their preambles in the air time where the burst detector led to nothing.
/// Only frames with a good FCS are reported, so noise cannot add anything to the tables.
#[derive(Default)]
struct Scanner {
    /// samples from index `base` on (DC removed)
    buf: Vec<C32>,
    base: u64,
    /// next sample to look at
    pos: u64,
    /// stretches already read by the burst detector, in order
    done: std::collections::VecDeque<(u64, u64)>,
    /// an 802.11b header was read at `pos`: wait for this sample, the end of its frame
    wait: u64,
    /// start and FCS of the latest frames reported, by the burst detector or from here
    reported: std::collections::VecDeque<(u64, [u8; 4])>,
}

impl Scanner {
    /// Is this frame new? A weak packet can cross the burst detector's threshold only halfway its
    /// preamble, after it was found here; both then read it. Repeated frames (acknowledgements
    /// are all alike) cannot overlap, the same one read twice does.
    fn first_time(&mut self, start: u64, samples: u64, psdu: &[u8]) -> bool {
        let Some(&fcs) = psdu.last_chunk::<4>() else {
            return true;
        };
        if (self.reported.iter()).any(|r| r.1 == fcs && r.0.abs_diff(start) < samples) {
            return false;
        }
        self.reported.push_back((start, fcs));
        if self.reported.len() > 32 {
            self.reported.pop_front();
        }
        true
    }

    /// Scans up to sample `until`; with `on` false only skips ahead (decoder behind).
    fn run(&mut self, until: u64, on: bool, out: &mut Vec<Burst>) {
        let have = self.base + self.buf.len() as u64;
        if !on {
            self.pos = self.pos.max(until);
            self.wait = 0;
        }
        while self.pos < until && self.pos + (SCAN_STEP + SCAN_HEAD) as u64 <= have {
            while self.done.front().is_some_and(|d| d.1 <= self.pos) {
                self.done.pop_front();
            }
            // inside a stretch that was read, or so close to it that the 802.11b test, which
            // looks at half a step, would see the same packet again
            if let Some(d) =
                (self.done.front()).filter(|d| d.0 <= self.pos + SCAN_STEP as u64 / 2 + 100)
            {
                self.pos = d.1;
                self.wait = 0;
                continue;
            }
            if self.wait > have {
                break;
            }
            match self.step() {
                Step::Frame(b, next) => {
                    let psdu = match (&b.dsss, &b.ofdm) {
                        (DsssResult::Frame(f), _) => &f.psdu[..],
                        (_, Some(super::ofdm::OfdmResult::Frame(f))) => &f.psdu[..],
                        _ => &[],
                    };
                    if self.first_time(b.start, b.len as u64, psdu) {
                        out.push(*b);
                    }
                    self.pos = next;
                }
                Step::Nothing => self.pos += SCAN_STEP as u64,
                Step::Wait(end) if end > have => {
                    self.wait = end;
                    break;
                }
                Step::Wait(_) => self.pos += SCAN_STEP as u64,
            }
            self.wait = 0;
        }
        let drop = (self.pos.saturating_sub(self.base + 400) as usize).min(self.buf.len());
        self.buf.drain(..drop);
        self.base += drop as u64;
    }

    fn step(&self) -> Step {
        use super::ofdm::{OfdmKind, OfdmResult, ofdm_demod_opts};
        let at = (self.pos - self.base) as usize;
        let x = &self.buf[at..];
        // ---- OFDM
        let mut from = 0;
        while let Some(s) = find_stf(x, from) {
            // the short training field begins some way into the first window that fits: 80 samples
            // for a strong packet, 0 for one at the limit (the decoder allows for ±60)
            let stf = at + s + 50;
            from = s + STF_WIN;
            if stf < PRE {
                continue;
            }
            if (self.done.front()).is_some_and(|d| d.0 < self.base + stf as u64 + 200) {
                break; // already read
            }
            let y = &self.buf[stf - PRE..];
            let y = &y[..y.len().min(60_000)];
            if let OfdmResult::Frame(f) = ofdm_demod_opts(y, true) {
                if f.fcs_ok && f.kind == OfdmKind::Legacy {
                    let len = f.samples() as usize;
                    let start = self.base + stf as u64;
                    let b = burst(start, &y[PRE..], len, DsssResult::None, Some(f));
                    return Step::Frame(Box::new(b), start + len as u64);
                }
            }
        }
        // ---- 802.11b: the header first, then the whole frame once it is there
        if !barker_comb(&x[..SCAN_STEP / 2]) {
            return Step::Nothing;
        }
        let DsssResult::Frame(h) = dsss_demod(&x[..SCAN_HEAD]) else {
            return Step::Nothing;
        };
        if h.rate_kbps > 2000 {
            return Step::Nothing; // CCK: not decoded
        }
        let need = SCAN_HEAD + h.length_us as usize * 20;
        if need > x.len() {
            return Step::Wait(self.pos + need as u64);
        }
        match dsss_demod(&x[..need]) {
            DsssResult::Frame(f) if f.fcs_ok => {
                // how much of the preamble was still to come is not known: at least the header
                let len = (f.length_us as usize + 100) * 20;
                let b = burst(self.pos, x, len, DsssResult::Frame(f), None);
                Step::Frame(Box::new(b), self.pos + len as u64)
            }
            _ => Step::Nothing,
        }
    }
}

enum Step {
    Nothing,
    /// a frame, and where to go on
    Frame(Box<Burst>, u64),
    /// nothing can be said before this sample has arrived
    Wait(u64),
}

/// A burst for a packet found by its preamble; `x` starts with the packet.
fn burst(
    start: u64,
    x: &[C32],
    len: usize,
    dsss: DsssResult,
    ofdm: Option<super::ofdm::OfdmFrame>,
) -> Burst {
    let len = len.min(x.len());
    let p = x[..len].iter().map(|v| v.norm_sqr()).sum::<f32>() / len.max(1) as f32;
    Burst {
        start,
        len,
        power_db: 10.0 * p.max(1e-20).log10(),
        kind: if ofdm.is_some() {
            BurstKind::Ofdm
        } else {
            BurstKind::Dsss
        },
        dsss,
        ofdm: ofdm.map(super::ofdm::OfdmResult::Frame),
    }
}

/// Where, from `from` on and within the scan step, a signal that repeats every 0.8 µs (the
/// short training field) begins.
fn find_stf(x: &[C32], from: usize) -> Option<usize> {
    const N: usize = STF_WIN / G;
    let end = SCAN_STEP + STF_WIN;
    if from + STF_WIN >= end {
        return None;
    }
    // correlation with the signal 16 samples later, and energy, per group of G samples; every
    // other sample is enough
    let x = &x[from..end + 16];
    let g: Vec<(C32, f32)> = (x[..end - from].chunks_exact(G))
        .zip(x[16..].chunks_exact(G))
        .map(|(a, b)| {
            let (a0, a1, b0, b1) = (a[0], a[2], b[0], b[2]);
            (
                a0 * b0.conj() + a1 * b1.conj(),
                0.5 * (a0.norm_sqr() + a1.norm_sqr() + b0.norm_sqr() + b1.norm_sqr()),
            )
        })
        .collect();
    if g.len() <= N {
        return None;
    }
    let (mut c, mut e) = (C32::new(0.0, 0.0), 0f32);
    let mut before = true; // the signal must begin here, not be there from the start
    for j in 0..g.len() {
        c += g[j].0;
        e += g[j].1;
        if j >= N {
            c -= g[j - N].0;
            e -= g[j - N].1;
        }
        if j + 1 >= N {
            let hit = c.norm_sqr() > 0.36 * e * e;
            if hit && !before {
                return Some(from + (j + 1 - N) * G);
            }
            before = hit;
        }
    }
    None
}

/// Does the Barker correlation repeat every 1 µs over the first 24 symbols (an 802.11b
/// preamble)? A cheap version of [`acquire`].
fn barker_comb(x: &[C32]) -> bool {
    const SYMS: usize = 24;
    const N: usize = 22 * SYMS;
    // chip sums at 22 MS/s, real and imaginary parts apart so that the loops below vectorise;
    // the 20 → 22 MS/s interpolation repeats every 10 samples in, 11 out
    let (mut re, mut im) = ([0f32; N + 33], [0f32; N + 33]);
    for (j, w) in x.windows(11).step_by(10).take((N + 33) / 11).enumerate() {
        for m in 0..11 {
            let i = (m * 10) / 11;
            let f = (m * 10 % 11) as f32 / 11.0;
            let v = w[i] * (1.0 - f) + w[(i + 1).min(10)] * f;
            re[11 * j + m] = v.re;
            im[11 * j + m] = v.im;
        }
    }
    for v in [&mut re, &mut im] {
        for i in 0..N + 32 {
            v[i] += v[i + 1];
        }
    }
    // Barker correlation at every sample
    let (mut cr, mut ci) = ([0f32; N], [0f32; N]);
    for (k, &b) in BARKER.iter().enumerate() {
        for ((o, v), (p, w)) in
            (cr.iter_mut().zip(&re[2 * k..])).zip(ci.iter_mut().zip(&im[2 * k..]))
        {
            *o += b * v;
            *p += b * w;
        }
    }
    let mut acc = [0f32; 22];
    for (r, i) in cr.chunks_exact(22).zip(ci.chunks_exact(22)) {
        for ph in 0..22 {
            acc[ph] += (r[ph] * r[ph] + i[ph] * i[ph]).sqrt();
        }
    }
    let peak = acc.iter().fold(0f32, |a, &b| a.max(b));
    peak >= 1.8 * acc.iter().sum::<f32>() / 22.0
}

/// OFDM or DSSS? `x` starts PRE samples before the detected start.
pub fn classify(x: &[C32]) -> (BurstKind, DsssResult) {
    // Barker first: when a beacon collides with an OFDM packet that started just before it,
    // the OFDM preamble can still be visible at the start while the beacon dominates
    match dsss_demod(x) {
        DsssResult::None => {}
        r => return (BurstKind::Dsss, r),
    }
    if ofdm_stf_score(x) > 0.7 {
        (BurstKind::Ofdm, DsssResult::None)
    } else {
        (BurstKind::Other, DsssResult::None)
    }
}

/// Normalised autocorrelation at 16 samples (0.8 µs, the short training field's period) over
/// the first few microseconds: about 1 for an OFDM preamble, low for DSSS and noise.
pub fn ofdm_stf_score(x: &[C32]) -> f32 {
    let a = PRE;
    let n = 112;
    if x.len() < a + n + 16 {
        return 0.0;
    }
    let mut c = C32::new(0.0, 0.0);
    let (mut e0, mut e1) = (0f32, 0f32);
    for i in a..a + n {
        c += x[i] * x[i + 16].conj();
        e0 += x[i].norm_sqr();
        e1 += x[i + 16].norm_sqr();
    }
    c.norm() / (e0 * e1).sqrt().max(1e-20)
}

// ------------------------------------------------------------------ DSSS demodulator

/// Descrambler for the 802.11b scrambler (x^7 + x^4 + 1, self-synchronising).
#[derive(Clone, Copy, Default)]
struct Descrambler(u8);
impl Descrambler {
    fn bit(&mut self, b: u8) -> u8 {
        let out = b ^ ((self.0 >> 3) & 1) ^ ((self.0 >> 6) & 1);
        self.0 = ((self.0 << 1) | b) & 0x7F;
        out
    }
}

/// Reads bits from despread symbols (differential: each symbol against the previous one).
struct BitSrc<'a> {
    syms: &'a [C32],
    pos: usize,
    ds: Descrambler,
    mirror: bool,
}
impl BitSrc<'_> {
    fn dbpsk(&mut self) -> Option<u8> {
        if self.pos >= self.syms.len() || self.pos == 0 {
            return None;
        }
        let d = self.syms[self.pos] * self.syms[self.pos - 1].conj();
        self.pos += 1;
        Some(self.ds.bit((d.re < 0.0) as u8))
    }
    /// DQPSK: phase change 0, +90, 180, -90 degrees → dibits 00, 01, 11, 10 (first bit first)
    fn dqpsk(&mut self) -> Option<(u8, u8)> {
        if self.pos >= self.syms.len() || self.pos == 0 {
            return None;
        }
        let d = self.syms[self.pos] * self.syms[self.pos - 1].conj();
        self.pos += 1;
        let a = d.im.atan2(d.re);
        let mut k = (((a + std::f32::consts::FRAC_PI_4).rem_euclid(std::f32::consts::TAU))
            / std::f32::consts::FRAC_PI_2) as u8
            % 4;
        if self.mirror {
            k = (4 - k) % 4;
        }
        let (b0, b1) = match k {
            0 => (0, 0),
            1 => (0, 1),
            2 => (1, 1),
            _ => (1, 0),
        };
        Some((self.ds.bit(b0), self.ds.bit(b1)))
    }
    fn byte(&mut self, two_bits_per_symbol: bool) -> Option<u8> {
        let mut v = 0u8;
        if two_bits_per_symbol {
            for k in 0..4 {
                let (a, b) = self.dqpsk()?;
                v |= a << (2 * k);
                v |= b << (2 * k + 1);
            }
        } else {
            for k in 0..8 {
                v |= self.dbpsk()? << k;
            }
        }
        Some(v)
    }
}

/// CRC-16 of the PLCP header (CCITT, preset ones, complemented, sent x^15 first).
fn header_crc_ok(bits: &[u8]) -> bool {
    let mut reg: u16 = 0xFFFF;
    for &b in &bits[..32] {
        let fb = ((reg >> 15) as u8 & 1) ^ b;
        reg <<= 1;
        if fb != 0 {
            reg ^= 0x1021;
        }
    }
    let crc = !reg;
    (0..16).all(|i| ((crc >> (15 - i)) & 1) as u8 == bits[32 + i])
}

/// IEEE CRC-32 (the 802.11 FCS).
pub fn crc32(data: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in data {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

fn fcs_ok(psdu: &[u8]) -> bool {
    if psdu.len() < 5 {
        return false;
    }
    let n = psdu.len() - 4;
    crc32(&psdu[..n]) == u32::from_le_bytes([psdu[n], psdu[n + 1], psdu[n + 2], psdu[n + 3]])
}

/// 20 → 22 MS/s (2 samples per chip) by linear interpolation.
fn resample_22(x: &[C32]) -> Vec<C32> {
    let n_out = ((x.len().saturating_sub(1)) as f64 * 1.1) as usize;
    let mut y = Vec::with_capacity(n_out);
    for m in 0..n_out {
        let t = m as f64 / 1.1;
        let i = t as usize;
        let f = (t - i as f64) as f32;
        y.push(x[i] * (1.0 - f) + x[i + 1] * f);
    }
    y
}

/// Barker correlation at sample `m` of the chip sums `c` (two samples per chip).
fn barker_corr(c: &[C32], m: usize) -> C32 {
    let mut s = C32::new(0.0, 0.0);
    for (k, &b) in BARKER.iter().enumerate() {
        s += c[m + 2 * k] * b;
    }
    s
}

/// Finds the symbol timing (sample phase 0..22) from 44 symbols starting 4 µs in, or None if
/// the Barker correlation shows no clear peak (not DSSS).
fn acquire(y: &[C32]) -> Option<usize> {
    let c: Vec<C32> = y.windows(2).map(|w| w[0] + w[1]).collect();
    let a0 = 88;
    if a0 + 22 * 45 + 22 >= c.len().saturating_sub(22) {
        return None;
    }
    let mut acc = [0f32; 22];
    for i in 0..44 {
        for (ph, a) in acc.iter_mut().enumerate() {
            *a += barker_corr(&c, a0 + ph + 22 * i).norm();
        }
    }
    let (ph, &peak) = acc
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .unwrap();
    let mean = acc.iter().sum::<f32>() / 22.0;
    (peak >= 2.0 * mean).then_some(ph)
}

/// Despreads a burst and decodes the PLCP and (at 1/2 Mbit/s) the PSDU.
/// `x` is the burst at 20 MS/s, starting about 2 µs before the packet.
pub fn dsss_demod(x: &[C32]) -> DsssResult {
    if x.len() < 1200 {
        return DsssResult::None;
    }
    // acquisition on the first ~75 µs only, so long bursts that are not DSSS cost little
    let head = &x[..x.len().min(1500)];
    let Some(ph) = acquire(&resample_22(head)) else {
        return DsssResult::None;
    };
    // a DSSS burst: resample the whole of it
    let y = resample_22(x);
    let c: Vec<C32> = y.windows(2).map(|w| w[0] + w[1]).collect();
    let corr = |m: usize| barker_corr(&c, m);
    let last = c.len().saturating_sub(22);
    let a0 = 88;
    // symbols, with slow early/late timing tracking
    let mut syms = Vec::with_capacity((last - a0) / 22 + 1);
    let mut m = a0 + ph;
    let mut track = [0f32; 3];
    let mut cnt = 0;
    while m + 1 < last {
        let (e, o, l) = (corr(m.max(1) - 1), corr(m), corr(m + 1));
        syms.push(o);
        track[0] += e.norm();
        track[1] += o.norm();
        track[2] += l.norm();
        cnt += 1;
        if cnt == 16 {
            if track[0] > track[1] * 1.05 && track[0] > track[2] {
                m -= 1;
            } else if track[2] > track[1] * 1.05 && track[2] > track[0] {
                m += 1;
            }
            track = [0.0; 3];
            cnt = 0;
        }
        m += 22;
    }
    // start-of-frame delimiter: long (after 1s) or short (after 0s), both sent at 1 Mbit/s
    let mut src = BitSrc {
        syms: &syms,
        pos: 1,
        ds: Descrambler::default(),
        mirror: false,
    };
    let mut w: u16 = 0;
    let mut hist: u64 = 0;
    let mut n = 0;
    let mut found: Option<(usize, Descrambler, bool)> = None;
    while let Some(d) = src.dbpsk() {
        w = (w >> 1) | ((d as u16) << 15);
        hist = (hist << 1) | d as u64;
        n += 1;
        if n >= 32 {
            let before = (hist >> 16) & 0xFFFF;
            if w == 0xF3A0 && before == 0xFFFF {
                found = Some((src.pos, src.ds, false));
                break;
            }
            if w == 0x05CF && before == 0 {
                found = Some((src.pos, src.ds, true));
                break;
            }
        }
    }
    let Some((pos, ds, short)) = found else {
        return DsssResult::NoSfd;
    };
    let first = after_sfd(&syms, pos, ds, short, false);
    let retry = match &first {
        DsssResult::Frame(f) => !f.fcs_ok && (short || f.rate_kbps == 2000),
        DsssResult::BadHeader => short,
        _ => false,
    };
    if retry {
        // DQPSK with the opposite sense of rotation (I/Q swapped somewhere in the chain)
        let second = after_sfd(&syms, pos, ds, short, true);
        if matches!(&second, DsssResult::Frame(f) if f.fcs_ok) {
            return second;
        }
    }
    first
}

fn after_sfd(syms: &[C32], pos: usize, ds: Descrambler, short: bool, mirror: bool) -> DsssResult {
    let mut src = BitSrc {
        syms,
        pos,
        ds,
        mirror,
    };
    let mut bits = [0u8; 48];
    if short {
        for k in 0..24 {
            let Some((a, b)) = src.dqpsk() else {
                return DsssResult::BadHeader;
            };
            bits[2 * k] = a;
            bits[2 * k + 1] = b;
        }
    } else {
        for b in bits.iter_mut() {
            let Some(v) = src.dbpsk() else {
                return DsssResult::BadHeader;
            };
            *b = v;
        }
    }
    if !header_crc_ok(&bits) {
        return DsssResult::BadHeader;
    }
    let field = |a: usize, n: usize| (0..n).fold(0u32, |v, k| v | ((bits[a + k] as u32) << k));
    let signal = field(0, 8);
    let service = field(8, 8);
    let length_us = field(16, 16);
    let (rate_kbps, nbytes) = match signal {
        0x0A => (1000, length_us / 8),
        0x14 => (2000, length_us / 4),
        0x37 => (5500, length_us * 11 / 16),
        0x6E => (
            11000,
            (length_us * 11 / 8).saturating_sub((service >> 7) & 1),
        ),
        _ => return DsssResult::BadHeader,
    };
    if !(10..=2400).contains(&nbytes) {
        return DsssResult::BadHeader;
    }
    let mut psdu = Vec::new();
    if rate_kbps <= 2000 {
        psdu.reserve(nbytes as usize);
        for _ in 0..nbytes {
            match src.byte(rate_kbps == 2000) {
                Some(b) => psdu.push(b),
                None => break,
            }
        }
    }
    let fcs = psdu.len() == nbytes as usize && fcs_ok(&psdu);
    DsssResult::Frame(DsssFrame {
        rate_kbps,
        short_preamble: short,
        length_us: length_us as u16,
        psdu,
        fcs_ok: fcs,
    })
}

// ------------------------------------------------------------------ MAC layer

/// What the MAC header (and for management frames, the body) says.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MacInfo {
    pub ftype: u8,
    pub subtype: u8,
    pub name: &'static str,
    pub to_ds: bool,
    pub from_ds: bool,
    pub retry: bool,
    pub protected: bool,
    /// receiver, transmitter, third address (BSSID for management frames)
    pub addr1: Option<[u8; 6]>,
    pub addr2: Option<[u8; 6]>,
    pub addr3: Option<[u8; 6]>,
    /// network name; Some("") = hidden network or wildcard probe
    pub ssid: Option<String>,
    /// channel from the DS Parameter Set element, or else (5 GHz) the primary channel from the
    /// HT Operation element
    pub channel: Option<u8>,
    /// beacon interval, time units of 1024 µs
    pub interval_tu: Option<u16>,
    pub security: Option<&'static str>,
}

fn frame_name(t: u8, s: u8) -> &'static str {
    match (t, s) {
        (0, 0) => "Assoc request",
        (0, 1) => "Assoc response",
        (0, 2) => "Reassoc request",
        (0, 3) => "Reassoc response",
        (0, 4) => "Probe request",
        (0, 5) => "Probe response",
        (0, 8) => "Beacon",
        (0, 9) => "ATIM",
        (0, 10) => "Disassociation",
        (0, 11) => "Authentication",
        (0, 12) => "Deauthentication",
        (0, 13) => "Action",
        (0, _) => "Management",
        (1, 8) => "Block Ack request",
        (1, 9) => "Block Ack",
        (1, 10) => "PS-Poll",
        (1, 11) => "RTS",
        (1, 12) => "CTS",
        (1, 13) => "ACK",
        (1, 14) => "CF-End",
        (1, _) => "Control",
        (2, 0) => "Data",
        (2, 4) => "Null",
        (2, 8) => "QoS Data",
        (2, 12) => "QoS Null",
        (2, _) => "Data",
        _ => "Unknown",
    }
}

fn addr(b: &[u8], at: usize) -> Option<[u8; 6]> {
    b.get(at..at + 6).map(|s| s.try_into().unwrap())
}

/// Parses a PSDU (FCS included).
pub fn parse_mac(psdu: &[u8]) -> Option<MacInfo> {
    if psdu.len() < 14 {
        return None;
    }
    parse_mac_header(&psdu[..psdu.len() - 4])
}

/// Parses MAC bytes without an FCS at the end (also the start of a longer frame).
pub fn parse_mac_header(b: &[u8]) -> Option<MacInfo> {
    if b.len() < 10 {
        return None;
    }
    let fc0 = b[0];
    let fc1 = b[1];
    let ftype = (fc0 >> 2) & 3;
    let subtype = fc0 >> 4;
    if fc0 & 3 != 0 {
        return None; // protocol version must be 0
    }
    let mut m = MacInfo {
        ftype,
        subtype,
        name: frame_name(ftype, subtype),
        to_ds: fc1 & 1 != 0,
        from_ds: fc1 & 2 != 0,
        retry: fc1 & 8 != 0,
        protected: fc1 & 0x40 != 0,
        ..Default::default()
    };
    m.addr1 = addr(b, 4);
    let short_control = ftype == 1 && matches!(subtype, 12 | 13);
    if !short_control {
        m.addr2 = addr(b, 10);
        if ftype != 1 {
            m.addr3 = addr(b, 16);
        }
    }
    if ftype == 0 && (subtype == 8 || subtype == 5 || subtype == 4) && !m.protected {
        let (ies_at, fixed) = if subtype == 4 {
            (24, false)
        } else {
            (36, true)
        };
        let mut privacy = false;
        if fixed && b.len() >= 36 {
            m.interval_tu = Some(u16::from_le_bytes([b[32], b[33]]));
            privacy = u16::from_le_bytes([b[34], b[35]]) & 0x0010 != 0;
        }
        let mut rsn: Option<&'static str> = None;
        let mut wpa = false;
        let mut ht_primary = None;
        let mut i = ies_at;
        while i + 2 <= b.len() {
            let id = b[i];
            let len = b[i + 1] as usize;
            let Some(v) = b.get(i + 2..i + 2 + len) else {
                break;
            };
            match id {
                0 => {
                    let name = if v.iter().all(|&c| c == 0) {
                        String::new()
                    } else {
                        String::from_utf8_lossy(v).into_owned()
                    };
                    m.ssid = Some(name);
                }
                3 if len == 1 => m.channel = Some(v[0]),
                48 => rsn = Some(rsn_kind(v)),
                61 if len >= 1 => ht_primary = Some(v[0]),
                221 if len >= 4 && v[..4] == [0x00, 0x50, 0xF2, 0x01] => wpa = true,
                _ => {}
            }
            i += 2 + len;
        }
        m.channel = m.channel.or(ht_primary);
        if fixed {
            m.security = Some(match (rsn, wpa, privacy) {
                (Some(k), _, _) => k,
                (None, true, _) => "WPA",
                (None, false, true) => "WEP",
                _ => "Open",
            });
        }
    }
    Some(m)
}

/// WPA2 / WPA3 / mixed, from the RSN element's key-management suites.
fn rsn_kind(v: &[u8]) -> &'static str {
    // version(2) group(4) pairwise count(2) + 4n, AKM count(2) + 4m
    let get = |i: usize| {
        v.get(i..i + 2)
            .map(|s| u16::from_le_bytes([s[0], s[1]]) as usize)
    };
    let Some(np) = get(6) else { return "WPA2" };
    let akm_at = 8 + 4 * np;
    let Some(na) = get(akm_at) else { return "WPA2" };
    let (mut psk, mut sae) = (false, false);
    for k in 0..na {
        let a = akm_at + 2 + 4 * k;
        if let Some(s) = v.get(a..a + 4) {
            if s[..3] == [0x00, 0x0F, 0xAC] {
                match s[3] {
                    8 | 9 | 24 | 25 => sae = true,
                    _ => psk = true,
                }
            }
        }
    }
    match (psk, sae) {
        (true, true) => "WPA2/WPA3",
        (false, true) => "WPA3",
        _ => "WPA2",
    }
}

pub fn fmt_mac(a: &[u8; 6]) -> String {
    format!(
        "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
        a[0], a[1], a[2], a[3], a[4], a[5]
    )
}

/// Channel centre: 2.4 GHz channels 1–13 (14 is Japan's 2484 MHz), 5 GHz channels 32–177.
pub fn channel_freq(ch: u8) -> u64 {
    match ch {
        14 => 2_484_000_000,
        1..=13 => 2_407_000_000 + 5_000_000 * ch as u64,
        c => 5_000_000_000 + 5_000_000 * c.max(32) as u64,
    }
}

/// 2.4 GHz channels.
pub const CHANNELS_24: [u8; 13] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13];
/// 5 GHz 20 MHz channels allowed in Europe: U-NII-1/2 (36–64, indoor; 52–64 with radar
/// detection), U-NII-2C (100–140, radar detection) and 149–165 (short-range devices, 25 mW in
/// many countries).
pub const CHANNELS_5: [u8; 24] = [
    36, 40, 44, 48, 52, 56, 60, 64, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 149,
    153, 157, 161, 165,
];

pub fn band_channels(band5: bool) -> &'static [u8] {
    if band5 { &CHANNELS_5 } else { &CHANNELS_24 }
}

/// Channel number whose centre is `f` (0 if none).
pub fn channel_of(f: u64) -> u8 {
    CHANNELS_24
        .iter()
        .chain(CHANNELS_5.iter())
        .copied()
        .find(|&c| channel_freq(c) == f)
        .unwrap_or(0)
}

// ------------------------------------------------------------------ tests

#[cfg(test)]
pub mod tests {
    use super::*;

    /// Scrambler matching [`Descrambler`].
    struct Scrambler(u8);
    impl Scrambler {
        fn bit(&mut self, b: u8) -> u8 {
            let out = b ^ ((self.0 >> 3) & 1) ^ ((self.0 >> 6) & 1);
            self.0 = ((self.0 << 1) | out) & 0x7F;
            out
        }
    }

    pub fn beacon_psdu(ssid: &str, bssid: [u8; 6], channel: u8) -> Vec<u8> {
        let mut f = vec![0x80, 0x00, 0x00, 0x00];
        f.extend_from_slice(&[0xFF; 6]);
        f.extend_from_slice(&bssid);
        f.extend_from_slice(&bssid);
        f.extend_from_slice(&[0x10, 0x00]); // sequence
        f.extend_from_slice(&[0; 8]); // timestamp
        f.extend_from_slice(&100u16.to_le_bytes());
        f.extend_from_slice(&0x0411u16.to_le_bytes()); // ESS + privacy
        f.push(0);
        f.push(ssid.len() as u8);
        f.extend_from_slice(ssid.as_bytes());
        f.extend_from_slice(&[1, 4, 0x82, 0x84, 0x8B, 0x96]);
        f.extend_from_slice(&[3, 1, channel]);
        // RSN: WPA2-PSK
        f.extend_from_slice(&[
            48, 20, 1, 0, 0x00, 0x0F, 0xAC, 4, 1, 0, 0x00, 0x0F, 0xAC, 4, 1, 0, 0x00, 0x0F, 0xAC,
            2, 0, 0,
        ]);
        let crc = crc32(&f);
        f.extend_from_slice(&crc.to_le_bytes());
        f
    }

    fn header_bits(signal: u8, service: u8, length: u16) -> Vec<u8> {
        let mut b: Vec<u8> = (0..8).map(|k| (signal >> k) & 1).collect();
        b.extend((0..8).map(|k| (service >> k) & 1));
        b.extend((0..16).map(|k| ((length >> k) & 1) as u8));
        let mut reg: u16 = 0xFFFF;
        for &x in &b {
            let fb = ((reg >> 15) as u8 & 1) ^ x;
            reg <<= 1;
            if fb != 0 {
                reg ^= 0x1021;
            }
        }
        let crc = !reg;
        b.extend((0..16).map(|i| ((crc >> (15 - i)) & 1) as u8));
        b
    }

    /// A 1 or 2 Mbit/s long-preamble DSSS packet at 20 MS/s, with carrier offset `cfo_hz`,
    /// a fractional start delay, noise at `snr_db` (per sample, over 20 MHz) and silence around.
    pub fn dsss_packet(
        psdu: &[u8],
        rate2: bool,
        cfo_hz: f64,
        snr_db: f64,
        delay: f64,
        seed: u64,
    ) -> Vec<C32> {
        let mut bits: Vec<u8> = vec![1; 128];
        bits.extend((0..16).map(|k| ((0xF3A0u16 >> k) & 1) as u8));
        let signal = if rate2 { 0x14 } else { 0x0A };
        let len_us = if rate2 {
            psdu.len() * 4
        } else {
            psdu.len() * 8
        } as u16;
        bits.extend(header_bits(signal, 0, len_us));
        let hdr_end = bits.len();
        for &byte in psdu {
            bits.extend((0..8).map(|k| (byte >> k) & 1));
        }
        let mut s = Scrambler(0x6C);
        let sb: Vec<u8> = bits.iter().map(|&b| s.bit(b)).collect();
        // symbols: DBPSK for preamble+header, then DBPSK or DQPSK
        let mut phase = 0.0f64;
        let mut sym_phase = Vec::new();
        let mut i = 0;
        while i < sb.len() {
            if i >= hdr_end && rate2 {
                let (a, b) = (sb[i], sb[i + 1]);
                phase += match (a, b) {
                    (0, 0) => 0.0,
                    (0, 1) => std::f64::consts::FRAC_PI_2,
                    (1, 1) => std::f64::consts::PI,
                    _ => -std::f64::consts::FRAC_PI_2,
                };
                i += 2;
            } else {
                if sb[i] == 1 {
                    phase += std::f64::consts::PI;
                }
                i += 1;
            }
            sym_phase.push(phase);
        }
        let mut rng = seed;
        let mut noise = || {
            // Box-Muller from a small LCG
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let u1 = ((rng >> 11) as f64 / (1u64 << 53) as f64).max(1e-12);
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let u2 = (rng >> 11) as f64 / (1u64 << 53) as f64;
            let r = (-2.0 * u1.ln()).sqrt();
            (
                r * (std::f64::consts::TAU * u2).cos(),
                r * (std::f64::consts::TAU * u2).sin(),
            )
        };
        let amp = 0.3;
        let sigma = amp * 10f64.powf(-snr_db / 20.0) / std::f64::consts::SQRT_2;
        let lead = 2000;
        let dur = sym_phase.len() as f64 * 1e-6;
        let total = lead + (dur * FS) as usize + 2000;
        let mut out = Vec::with_capacity(total);
        for n in 0..total {
            let t = (n as f64 - lead as f64 - delay) / FS;
            let mut v = C32::new(0.0, 0.0);
            if t >= 0.0 && t < dur {
                let sym = (t * 1e6) as usize;
                let chip = ((t * 11e6) as usize) % 11;
                let ph = sym_phase[sym] + std::f64::consts::TAU * cfo_hz * t;
                let a = amp * BARKER[chip] as f64;
                v = C32::new((a * ph.cos()) as f32, (a * ph.sin()) as f32);
            }
            let (nr, ni) = noise();
            out.push(v + C32::new((nr * sigma) as f32, (ni * sigma) as f32));
        }
        out
    }

    fn run(x: &[C32]) -> Vec<Burst> {
        let mut rx = WifiReceiver::new(8.0);
        let mut out = Vec::new();
        for blk in x.chunks(131_072) {
            rx.process(blk, &mut out);
        }
        out
    }

    #[test]
    fn crc32_check_value() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn decodes_1mbps_beacon() {
        let psdu = beacon_psdu("ADF-LAB-TEST", [0x02, 0x11, 0x22, 0x33, 0x44, 0x55], 6);
        let x = dsss_packet(&psdu, false, 30_000.0, 15.0, 0.37, 1);
        let b = run(&x);
        assert_eq!(b.len(), 1, "{b:?}");
        assert_eq!(b[0].kind, BurstKind::Dsss);
        let DsssResult::Frame(f) = &b[0].dsss else {
            panic!("{:?}", b[0].dsss)
        };
        assert!(f.fcs_ok);
        assert_eq!(f.rate_kbps, 1000);
        assert_eq!(f.psdu, psdu);
        let m = parse_mac(&f.psdu).unwrap();
        assert_eq!(m.name, "Beacon");
        assert_eq!(m.ssid.as_deref(), Some("ADF-LAB-TEST"));
        assert_eq!(m.channel, Some(6));
        assert_eq!(m.security, Some("WPA2"));
        assert_eq!(m.interval_tu, Some(100));
        assert_eq!(m.addr2, Some([0x02, 0x11, 0x22, 0x33, 0x44, 0x55]));
        // timing: starts at the 2000-sample lead, lasts (192 µs + 8 µs/byte)
        assert!(
            (b[0].start as i64 - 2000).abs() < 30,
            "start {}",
            b[0].start
        );
        let want = (192 + 8 * psdu.len()) as f64 * 20.0;
        assert!(
            (b[0].len as f64 - want).abs() < 60.0,
            "len {} want {want}",
            b[0].len
        );
    }

    #[test]
    fn decodes_2mbps_frame() {
        let psdu = beacon_psdu("two-meg", [0x0A, 1, 2, 3, 4, 5], 11);
        let x = dsss_packet(&psdu, true, -45_000.0, 18.0, 0.81, 7);
        let b = run(&x);
        assert_eq!(b.len(), 1);
        let DsssResult::Frame(f) = &b[0].dsss else {
            panic!("{:?}", b[0].dsss)
        };
        assert_eq!(f.rate_kbps, 2000);
        assert!(f.fcs_ok);
        assert_eq!(parse_mac(&f.psdu).unwrap().ssid.as_deref(), Some("two-meg"));
    }

    #[test]
    fn several_packets_and_noise_floor() {
        let mut x = Vec::new();
        for k in 0..5 {
            let psdu = beacon_psdu(&format!("net{k}"), [2, 0, 0, 0, 0, k as u8], 1);
            x.extend(dsss_packet(
                &psdu,
                false,
                10_000.0 * k as f64,
                12.0,
                0.2 * k as f64,
                100 + k as u64,
            ));
        }
        let b = run(&x);
        let ok = b
            .iter()
            .filter(|b| matches!(&b.dsss, DsssResult::Frame(f) if f.fcs_ok))
            .count();
        assert_eq!(ok, 5, "{:?}", b.iter().map(|b| &b.dsss).collect::<Vec<_>>());
    }

    /// Adds faint noise so that the receiver has a floor to measure from.
    fn with_noise(mut x: Vec<C32>, level: f32) -> Vec<C32> {
        let mut t = 99u32;
        for v in x.iter_mut() {
            t = t.wrapping_mul(1103515245).wrapping_add(12345);
            let a = (t >> 8) as f32 / (1 << 24) as f32 * 6.283;
            *v += C32::from_polar(level, a);
        }
        x
    }

    fn frames(b: &[Burst]) -> Vec<String> {
        let mut v: Vec<_> = b
            .iter()
            .filter_map(|b| match (&b.dsss, &b.ofdm) {
                (DsssResult::Frame(f), _) if f.fcs_ok => parse_mac(&f.psdu)?.ssid,
                (_, Some(crate::dsp::ofdm::OfdmResult::Frame(f))) if f.fcs_ok => {
                    parse_mac(&f.psdu)?.ssid
                }
                _ => None,
            })
            .collect();
        v.sort();
        v
    }

    #[test]
    fn beacon_below_the_threshold_is_read_once() {
        // 4 dB above the noise, detector at 8 dB: found by its preamble; at 5 dB maybe by both
        let psdu = beacon_psdu("weak", [2, 0, 0, 0, 0, 7], 6);
        let mut x = dsss_packet(&psdu, false, 20_000.0, 4.0, 0.3, 11);
        // the scanner needs some samples after the packet
        let tail: Vec<C32> = x[..1500].iter().cycle().take(20_000).copied().collect();
        x.extend(tail);
        for threshold in [8.0, 5.0] {
            let mut rx = WifiReceiver::new(threshold);
            let mut out = Vec::new();
            for b in x.chunks(4096) {
                rx.process(b, &mut out);
            }
            assert_eq!(frames(&out), ["weak"], "threshold {threshold}");
        }
    }

    #[test]
    fn packets_that_run_together_are_both_read() {
        use crate::dsp::ofdm::tests::{channel, ofdm_packet};
        // a weak OFDM packet with a stronger one starting before it ends: one burst
        let a = ofdm_packet(&beacon_psdu("first", [2, 0, 0, 0, 0, 1], 6), 6);
        let b = ofdm_packet(&beacon_psdu("second", [2, 0, 0, 0, 0, 2], 6), 6);
        let at = a.len() - 400;
        let mut s: Vec<C32> = a.iter().map(|v| v * 0.1).collect();
        s.resize(at + b.len() + 12_000, C32::new(0.0, 0.0));
        for (k, v) in b.iter().enumerate() {
            s[at + k] += v;
        }
        let out = run(&channel(&s, 20_000.0, 30.0, 8));
        assert!(
            frames(&out).contains(&"second".to_string()),
            "{:?}",
            frames(&out)
        );
    }

    #[test]
    fn ofdm_packet_is_recognised() {
        use crate::dsp::ofdm::tests::{channel, ofdm_packet};
        let psdu = beacon_psdu("ofdm", [2, 0, 0, 0, 0, 9], 36);
        let b = run(&channel(&ofdm_packet(&psdu, 6), 30_000.0, 20.0, 4));
        assert_eq!(b.len(), 1);
        assert_eq!(b[0].kind, BurstKind::Ofdm);
    }

    #[test]
    fn narrow_band_signal_is_not_ofdm() {
        // 400 µs of an almost pure carrier: it repeats every 0.8 µs like the short training
        // field, but no long training field follows
        let mut x = vec![C32::new(0.0, 0.0); 2000];
        x.extend((0..8000).map(|n| C32::from_polar(0.3, 0.3 * n as f32)));
        x.extend(vec![C32::new(0.0, 0.0); 2000]);
        let b = run(&with_noise(x, 0.01));
        assert_eq!(b.len(), 1);
        assert_eq!(b[0].kind, BurstKind::Other);
        assert!(b[0].ofdm.is_none());
    }

    #[test]
    fn occupancy_does_not_depend_on_the_threshold() {
        // two bursts of a carrier, 6 and 20 dB above the noise: at a 5 dB threshold both are
        // detected, at 8 dB one; the strong one alone occupies the channel in both cases
        let mut x = vec![C32::new(0.0, 0.0); 20_000];
        for level in [0.017f32, 0.1] {
            x.extend((0..8000).map(|n| C32::from_polar(level, 0.3 * n as f32)));
            x.extend(vec![C32::new(0.0, 0.0); 20_000]);
        }
        let x = with_noise(x, 0.01);
        for (threshold, bursts) in [(5.0, 2), (8.0, 1)] {
            let mut rx = WifiReceiver::new(threshold);
            let mut out = Vec::new();
            rx.process(&x, &mut out);
            assert_eq!(out.len(), bursts);
            assert!((rx.busy as i64 - 8000).abs() < 200, "busy {}", rx.busy);
        }
    }

    #[test]
    fn channel_from_ht_operation() {
        // a 5 GHz beacon: HT Operation (61) instead of the DS Parameter Set (3)
        let mut f = beacon_psdu("five", [2, 0, 0, 0, 0, 5], 7);
        f.truncate(f.len() - 4);
        let ds = f.windows(3).position(|w| w == [3, 1, 7]).unwrap();
        let mut ht = vec![61, 22, 120];
        ht.extend([0; 21]);
        let mut five = f.clone();
        five.splice(ds..ds + 3, ht.iter().copied());
        assert_eq!(parse_mac_header(&five).unwrap().channel, Some(120));
        // with both, the DS Parameter Set wins, whichever comes first
        let mut both = f.clone();
        both.splice(ds..ds, ht);
        assert_eq!(parse_mac_header(&both).unwrap().channel, Some(7));
        // neither: unknown
        f.drain(ds..ds + 3);
        assert_eq!(parse_mac_header(&f).unwrap().channel, None);
    }
}

#[cfg(test)]
mod micro {
    use super::*;
    #[test]
    #[ignore]
    fn detector_parts() {
        let mut s = 1u32;
        let x: Vec<C32> = (0..20_000_000)
            .map(|_| {
                s = s.wrapping_mul(1103515245).wrapping_add(12345);
                C32::new(
                    ((s >> 9) & 0xFF) as f32 / 1280.0 - 0.1,
                    ((s >> 17) & 0xFF) as f32 / 1280.0 - 0.1,
                )
            })
            .collect();
        let t = std::time::Instant::now();
        let mut acc = 0f32;
        for blk in x.chunks(131_072) {
            let pw: Vec<f32> = blk.iter().map(|v| v.norm_sqr()).collect();
            acc += pw[7];
        }
        eprintln!("power only: {:?} {acc}", t.elapsed());
        let t = std::time::Instant::now();
        let mut rx = WifiReceiver::new(8.0);
        let mut out = Vec::new();
        for blk in x.chunks(131_072) {
            rx.process(blk, &mut out);
        }
        eprintln!("receiver: {:?}, {} bursts", t.elapsed(), out.len());
        let t = std::time::Instant::now();
        let v: Vec<C32> = x.iter().map(|c| *c).collect();
        eprintln!("copy: {:?} {}", t.elapsed(), v.len());
    }

    /// What the receiver makes of a recording at three thresholds, and what the bursts are that
    /// have the short training field's periodicity but no readable header.
    ///
    /// RFA_WIFI=file.cs8 cargo test --release burst_anatomy -- --ignored --nocapture
    #[test]
    #[ignore]
    fn burst_anatomy() {
        use crate::dsp::ofdm::OfdmResult;
        let Ok(p) = std::env::var("RFA_WIFI") else {
            return;
        };
        let x: Vec<C32> = std::fs::read(p)
            .unwrap()
            .chunks_exact(2)
            .map(|c| C32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
            .collect();
        for thr in [4.0, 5.0, 8.0] {
            let mut rx = WifiReceiver::new(thr);
            rx.capture = true;
            let mut out = Vec::new();
            let t = std::time::Instant::now();
            for b in x.chunks(131_072) {
                rx.process(b, &mut out);
            }
            let load = t.elapsed().as_secs_f64() / (x.len() as f64 / FS);
            let pct = |n: f64| 100.0 * n / x.len() as f64;
            let count = |k: BurstKind| out.iter().filter(|b| b.kind == k).count();
            let ok = out
                .iter()
                .filter(|b| {
                    matches!(&b.dsss, DsssResult::Frame(f) if f.fcs_ok)
                        || matches!(&b.ofdm, Some(OfdmResult::Frame(f)) if f.fcs_ok)
                })
                .count();
            let headers = out
                .iter()
                .filter(|b| matches!(&b.ofdm, Some(OfdmResult::Frame(_))))
                .count();
            eprintln!(
                "threshold {thr}: occupancy {:.1} % (all bursts: {:.1} %), DSSS {} OFDM {} ({headers} headers) other {}, FCS ok {ok}, CPU {:.0} % of real time",
                pct(rx.busy as f64),
                pct(out.iter().map(|b| b.len as f64).sum()),
                count(BurstKind::Dsss),
                count(BurstKind::Ofdm),
                count(BurstKind::Other),
                100.0 * load
            );
            if thr != 8.0 {
                continue;
            }
            // periodic like an STF, but not confirmed: duration, centre and width
            let mut v: Vec<(f32, f32, f32, f32)> = out
                .iter()
                .zip(&rx.captured)
                .filter(|(b, c)| b.kind == BurstKind::Other && ofdm_stf_score(c) > 0.7)
                .map(|(b, c)| {
                    let c = &c[PRE..];
                    let r: C32 = c.windows(2).map(|w| w[1] * w[0].conj()).sum();
                    let e: f32 = c.iter().map(|v| v.norm_sqr()).sum();
                    let centre = r.arg() / std::f32::consts::TAU * 20.0;
                    // rms width from the lag-1 correlation (Gaussian spectrum assumed)
                    let rho = (r.norm() / e).clamp(1e-3, 0.99999);
                    let width = (-2.0 * rho.ln()).sqrt() / std::f32::consts::TAU * 20.0;
                    (b.len as f32 / 20.0, centre, width, b.power_db)
                })
                .collect();
            eprintln!("{} periodic bursts without a long training field", v.len());
            if v.is_empty() {
                continue;
            }
            let mut q = |name: &str, f: fn(&(f32, f32, f32, f32)) -> f32| {
                v.sort_by(|a, b| f(a).total_cmp(&f(b)));
                let at = |p: usize| f(&v[(v.len() - 1) * p / 100]);
                eprintln!(
                    "  {name}: 5 % {:.2}, 25 % {:.2}, median {:.2}, 75 % {:.2}, 95 % {:.2}",
                    at(5),
                    at(25),
                    at(50),
                    at(75),
                    at(95)
                );
            };
            q("duration µs", |v| v.0);
            q("centre MHz", |v| v.1);
            q("rms width MHz", |v| v.2);
            q("level dBFS", |v| v.3);
        }
    }

    /// Every 802.11b packet with a readable header in a recording, whatever its level: tries to
    /// decode from each 40 µs step where the Barker correlation shows a symbol comb. Lists the
    /// beacons per access point, next to what the receiver finds.
    ///
    /// RFA_WIFI=file.cs8 cargo test --release dsss_search -- --ignored --nocapture
    #[test]
    #[ignore]
    fn dsss_search() {
        use crate::dsp::ofdm::OfdmResult;
        use std::collections::BTreeMap;
        let Ok(p) = std::env::var("RFA_WIFI") else {
            return;
        };
        let mut x: Vec<C32> = std::fs::read(p)
            .unwrap()
            .chunks_exact(2)
            .map(|c| C32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
            .collect();
        let seconds = x.len() as f64 / FS;
        // access point → beacons found by: receiver at 8 dB, at 5 dB, search
        let mut table: BTreeMap<[u8; 6], (String, [u32; 3])> = BTreeMap::new();
        let mut note = |psdu: &[u8], who: usize| {
            if let Some(m) = parse_mac(psdu).filter(|m| m.name == "Beacon") {
                let e = table.entry(m.addr2.unwrap()).or_default();
                e.0 = m.ssid.unwrap_or_default();
                e.1[who] += 1;
            }
        };
        let mut good = [0; 3];
        for (who, thr) in [8.0, 5.0].into_iter().enumerate() {
            let mut rx = WifiReceiver::new(thr);
            let mut out = Vec::new();
            for b in x.chunks(131_072) {
                rx.process(b, &mut out);
            }
            let mut seen = std::collections::HashSet::new();
            for b in &out {
                let psdu = match (&b.dsss, &b.ofdm) {
                    (DsssResult::Frame(f), _) if f.fcs_ok => {
                        good[who] += 1;
                        &f.psdu
                    }
                    (_, Some(OfdmResult::Frame(f))) if f.fcs_ok => &f.psdu,
                    _ => continue,
                };
                // beacons carry a timestamp, so no two are alike
                let beacon = parse_mac(psdu).is_some_and(|m| m.name == "Beacon");
                assert!(
                    !beacon || seen.insert(psdu.clone()),
                    "beacon reported twice"
                );
                note(psdu, who);
            }
        }
        for b in x.chunks_mut(131_072) {
            let m = b.iter().fold(C32::new(0.0, 0.0), |a, v| a + v) / b.len() as f32;
            b.iter_mut().for_each(|v| *v -= m);
        }
        let (x, nt) = (&x, 12);
        let part = x.len().div_ceil(nt);
        let found: Vec<(usize, DsssFrame)> = std::thread::scope(|s| {
            let hs: Vec<_> = (0..nt)
                .map(|k| {
                    s.spawn(move || {
                        let (mut at, end) = (k * part, ((k + 1) * part).min(x.len()));
                        let mut out = Vec::new();
                        while at < end {
                            let w = &x[at..(at + 400_000).min(x.len())];
                            match dsss_demod(&w[..w.len().min(8_000)]) {
                                DsssResult::Frame(_) => match dsss_demod(w) {
                                    DsssResult::Frame(f) => {
                                        let step = if f.fcs_ok {
                                            f.length_us as usize * 20
                                        } else {
                                            1_000
                                        };
                                        out.push((at, f));
                                        at += step.max(1_000);
                                    }
                                    _ => at += 800,
                                },
                                _ => at += 800,
                            }
                        }
                        out
                    })
                })
                .collect();
            hs.into_iter().flat_map(|h| h.join().unwrap()).collect()
        });
        let mut seen: Vec<Vec<u8>> = Vec::new();
        for (_, f) in found.iter().filter(|f| f.1.fcs_ok) {
            if !seen.contains(&f.psdu) || f.psdu.len() < 20 {
                good[2] += 1;
                note(&f.psdu, 2);
                seen.push(f.psdu.clone());
            }
        }
        eprintln!(
            "good 802.11b frames: receiver 8 dB {}, 5 dB {}, search {}",
            good[0], good[1], good[2]
        );
        for (mac, (name, n)) in &table {
            eprintln!(
                "  {} {name:32} beacons {:3} {:3} {:3} of about {:.0}",
                fmt_mac(mac),
                n[0],
                n[1],
                n[2],
                seconds / 0.1024
            );
        }
    }
}
