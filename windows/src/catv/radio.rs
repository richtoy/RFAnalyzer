//! Cable radio: pull one audio stream out of the transport stream and decode it to PCM.
//!
//! ```text
//! TS packets ─▶ PesAssembler (one PID) ─▶ PES payload + PTS ─▶ framer ─▶ decoder ─▶ PCM
//!                                                           MP2: MPEG-1/2 Layer II frames → symphonia
//!                                                           AAC: LOAS/LATM frames → faad2 (as for DAB+)
//! ```
//!
//! On the Ziggo feed (434 MHz) the Dutch stations are MPEG-1 Layer II ("MP2") and the German
//! public ones AAC in LATM (stream_type 0x11). The receiver can't keep up with the 20 MS/s
//! stream in real time, so the audio is decoded from a recording (see `cli::radio_cmd`). Gaps
//! (packets Reed-Solomon couldn't repair, or a frame the decoder rejects) are filled with
//! silence, placed by the PES time stamps (PTS), so the timing stays right.

use super::ts::EsInfo;

/// Output sample rate.
pub const OUT_RATE: u32 = 48_000;

/// Reassembles the PES packets of one PID.
pub struct PesAssembler {
    pid: u16,
    buf: Vec<u8>,
    active: bool,
    damaged: bool,
    cc: Option<u8>,
    /// use the payload of packets RS couldn't repair (most of their bytes are right; a decoder
    /// copes better with a few bit errors than with a missing frame)
    pub use_errored: bool,
    pub packets: u64,
    pub errored: u64,
    pub cc_gaps: u64,
}

/// One PES packet's payload.
pub struct Pes {
    /// presentation time stamp, 90 kHz units, if present
    pub pts: Option<u64>,
    pub data: Vec<u8>,
    /// a TS packet of it was missing or flagged as errored
    pub damaged: bool,
}

impl PesAssembler {
    pub fn new(pid: u16) -> Self {
        Self {
            pid,
            buf: Vec::new(),
            active: false,
            damaged: false,
            cc: None,
            use_errored: std::env::var("CATV_USE_ERRORED").map(|v| v != "0").unwrap_or(true),
            packets: 0,
            errored: 0,
            cc_gaps: 0,
        }
    }

    /// Feeds one TS packet; returns the previous PES when this one starts a new one.
    pub fn push(&mut self, pkt: &[u8; 188]) -> Option<Pes> {
        let pid = (((pkt[1] & 0x1F) as u16) << 8) | pkt[2] as u16;
        if pid != self.pid {
            return None;
        }
        self.packets += 1;
        let tei = pkt[1] & 0x80 != 0;
        if tei {
            self.errored += 1;
            // the continuity counter of an errored packet can't be trusted: resync after it
            self.cc = None;
            if !self.use_errored {
                self.damaged = true;
                return None;
            }
        }
        let pusi = pkt[1] & 0x40 != 0;
        let afc = (pkt[3] >> 4) & 3;
        let cc = pkt[3] & 0x0F;
        if afc & 1 == 0 {
            return None;
        }
        if !tei {
            if let Some(prev) = self.cc {
                if cc == prev {
                    return None; // duplicate
                }
                if cc != (prev + 1) & 0x0F {
                    self.cc_gaps += 1;
                    self.damaged = true;
                }
            }
            self.cc = Some(cc);
        }
        let mut p = 4;
        if afc & 2 != 0 {
            p += 1 + pkt[4] as usize;
        }
        if p >= 188 {
            return None;
        }
        let mut out = None;
        if pusi {
            if self.active {
                out = parse_pes(&self.buf, self.damaged);
            }
            self.buf.clear();
            self.active = true;
            self.damaged = tei;
        } else if tei {
            self.damaged = true;
        }
        if self.active {
            self.buf.extend_from_slice(&pkt[p..]);
        }
        out
    }
}

/// Splits a PES packet into header fields and payload.
fn parse_pes(b: &[u8], damaged: bool) -> Option<Pes> {
    if b.len() < 9 || b[0] != 0 || b[1] != 0 || b[2] != 1 {
        return None;
    }
    let hlen = b[8] as usize;
    if 9 + hlen > b.len() {
        return None;
    }
    let pts = if b[7] & 0x80 != 0 && hlen >= 5 {
        let t = &b[9..14];
        Some(
            (((t[0] >> 1) & 0x07) as u64) << 30
                | (t[1] as u64) << 22
                | ((t[2] >> 1) as u64) << 15
                | (t[3] as u64) << 7
                | (t[4] >> 1) as u64,
        )
    } else {
        None
    };
    // PES_packet_length (0 = unbounded) can cut off stuffing at the end
    let plen = u16::from_be_bytes([b[4], b[5]]) as usize;
    let end = if plen > 0 { (6 + plen).min(b.len()) } else { b.len() };
    Some(Pes {
        pts,
        data: b[9 + hlen..end.max(9 + hlen)].to_vec(),
        damaged,
    })
}

// ------------------------------------------------------------------ decoders

/// Decoded audio: interleaved stereo frames at `rate`.
pub struct Pcm {
    pub rate: u32,
    pub frames: Vec<[f32; 2]>,
}

trait Decoder {
    /// Decodes one PES payload; appends stereo frames and returns the sample rate.
    fn decode(&mut self, es: &[u8], out: &mut Vec<[f32; 2]>) -> Option<u32>;
    /// frames decoded fine / rejected
    fn counts(&self) -> (u64, u64);
}

/// MPEG-1/2 Layer II, frame by frame through symphonia.
struct Mp2 {
    dec: symphonia::default::codecs::MpaDecoder,
    pending: Vec<u8>,
    ok: u64,
    bad: u64,
}

/// Length in bytes of the Layer II frame starting with header `h`, and its sample rate.
fn mp2_frame(h: &[u8]) -> Option<(usize, u32)> {
    if h.len() < 4 || h[0] != 0xFF || h[1] & 0xE0 != 0xE0 {
        return None;
    }
    let version = (h[1] >> 3) & 3; // 3 MPEG-1, 2 MPEG-2, 0 MPEG-2.5
    let layer = (h[1] >> 1) & 3; // 2 = Layer II
    if layer != 2 || version == 1 {
        return None;
    }
    let bi = (h[2] >> 4) as usize;
    let si = ((h[2] >> 2) & 3) as usize;
    let pad = ((h[2] >> 1) & 1) as usize;
    if bi == 0 || bi == 15 || si == 3 {
        return None;
    }
    const BR1: [u32; 15] = [0, 32, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384];
    const BR2: [u32; 15] = [0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160];
    let (br, sr) = match version {
        3 => (BR1[bi], [44_100, 48_000, 32_000][si]),
        2 => (BR2[bi], [22_050, 24_000, 16_000][si]),
        _ => (BR2[bi], [11_025, 12_000, 8_000][si]),
    };
    Some(((144 * br * 1000 / sr) as usize + pad, sr))
}

impl Mp2 {
    fn new() -> Option<Self> {
        use symphonia::core::codecs::audio::well_known::CODEC_ID_MP2;
        use symphonia::core::codecs::audio::{AudioCodecParameters, AudioDecoderOptions};
        let mut params = AudioCodecParameters::new();
        params.for_codec(CODEC_ID_MP2);
        let dec = symphonia::default::codecs::MpaDecoder::try_new(&params, &AudioDecoderOptions::default()).ok()?;
        Some(Self {
            dec,
            pending: Vec::new(),
            ok: 0,
            bad: 0,
        })
    }
}

impl Decoder for Mp2 {
    fn decode(&mut self, es: &[u8], out: &mut Vec<[f32; 2]>) -> Option<u32> {
        use symphonia::core::codecs::audio::AudioDecoder;
        use symphonia::core::packet::PacketRef;
        use symphonia::core::units::{Duration, Timestamp};
        self.pending.extend_from_slice(es);
        let mut rate = None;
        let mut i = 0;
        let mut pcm: Vec<f32> = Vec::new();
        while i + 4 <= self.pending.len() {
            let Some((len, sr)) = mp2_frame(&self.pending[i..]) else {
                i += 1;
                continue;
            };
            if i + len > self.pending.len() {
                break;
            }
            let frame = &self.pending[i..i + len];
            let pkt = PacketRef::new(0, Timestamp::ZERO, Duration::ZERO, frame);
            match self.dec.decode_ref(&pkt) {
                Ok(buf) => {
                    let ch = buf.spec().channels().count().max(1);
                    pcm.clear();
                    buf.copy_to_vec_interleaved(&mut pcm);
                    for f in pcm.chunks_exact(ch) {
                        let l = f[0];
                        let r = if ch > 1 { f[1] } else { f[0] };
                        out.push([l, r]);
                    }
                    self.ok += 1;
                }
                Err(_) => {
                    // keep the timing: one frame of silence
                    out.extend(std::iter::repeat_n([0.0f32; 2], 1152));
                    self.bad += 1;
                    self.dec.reset();
                }
            }
            rate = Some(sr);
            i += len;
        }
        self.pending.drain(..i);
        rate
    }
    fn counts(&self) -> (u64, u64) {
        (self.ok, self.bad)
    }
}

// --- AAC in LOAS/LATM through faad2 (linked for DAB+ already)

#[repr(C)]
struct FrameInfo {
    bytesconsumed: std::os::raw::c_ulong,
    samples: std::os::raw::c_ulong,
    channels: u8,
    error: u8,
    samplerate: std::os::raw::c_ulong,
    sbr: u8,
    object_type: u8,
    header_type: u8,
    num_front_channels: u8,
    num_side_channels: u8,
    num_back_channels: u8,
    num_lfe_channels: u8,
    channel_position: [u8; 64],
    ps: u8,
}

unsafe extern "C" {
    fn NeAACDecOpen() -> *mut std::ffi::c_void;
    fn NeAACDecInit2(
        h: *mut std::ffi::c_void,
        asc: *mut u8,
        size: std::os::raw::c_ulong,
        samplerate: *mut std::os::raw::c_ulong,
        channels: *mut u8,
    ) -> std::os::raw::c_char;
    fn NeAACDecDecode(h: *mut std::ffi::c_void, info: *mut FrameInfo, buf: *mut u8, size: std::os::raw::c_ulong) -> *mut std::ffi::c_void;
    fn NeAACDecClose(h: *mut std::ffi::c_void);
}

/// MSB-first bit reader.
struct Bits<'a> {
    b: &'a [u8],
    pos: usize,
}

impl Bits<'_> {
    fn get(&mut self, n: u32) -> Option<u32> {
        let mut v = 0u32;
        for _ in 0..n {
            let byte = *self.b.get(self.pos / 8)?;
            v = (v << 1) | ((byte >> (7 - self.pos % 8)) & 1) as u32;
            self.pos += 1;
        }
        Some(v)
    }
    fn left(&self) -> usize {
        (self.b.len() * 8).saturating_sub(self.pos)
    }
}

/// LatmGetValue(): a variable-length number.
fn latm_value(r: &mut Bits) -> Option<u32> {
    let n = r.get(2)? + 1;
    let mut v = 0;
    for _ in 0..n {
        v = (v << 8) | r.get(8)?;
    }
    Some(v)
}

/// Reads an AudioSpecificConfig and returns it as whole bytes (faad2 wants it that way).
/// Handles the plain (AAC-LC) and explicitly signalled HE-AAC (object type 5 / 29) forms
/// DVB uses.
fn read_asc(r: &mut Bits) -> Option<Vec<u8>> {
    let start = r.pos;
    let aot = |r: &mut Bits| -> Option<u32> {
        let a = r.get(5)?;
        Some(if a == 31 { 32 + r.get(6)? } else { a })
    };
    let sfi = |r: &mut Bits| -> Option<()> {
        if r.get(4)? == 15 {
            r.get(24)?;
        }
        Some(())
    };
    let mut ot = aot(r)?;
    sfi(r)?;
    let chan = r.get(4)?;
    if ot == 5 || ot == 29 {
        sfi(r)?;
        ot = aot(r)?;
    }
    if matches!(ot, 1 | 2 | 3 | 4 | 6 | 7) {
        // GASpecificConfig
        r.get(1)?; // frameLengthFlag
        if r.get(1)? == 1 {
            r.get(14)?; // coreCoderDelay
        }
        let ext = r.get(1)?;
        if chan == 0 {
            return None; // program_config_element: not used on DVB
        }
        if ext == 1 && (ot == 6 || ot == 20) {
            r.get(3)?;
        }
    } else {
        return None;
    }
    // copy the bits start..pos into bytes
    let nbits = r.pos - start;
    let mut c = Bits { b: r.b, pos: start };
    let mut out = Vec::with_capacity(nbits.div_ceil(8));
    let mut left = nbits;
    while left > 0 {
        let n = left.min(8) as u32;
        out.push((c.get(n)? << (8 - n)) as u8);
        left -= n as usize;
    }
    Some(out)
}

struct Latm {
    h: *mut std::ffi::c_void,
    asc: Vec<u8>,
    ready: bool,
    rate: u32,
    pending: Vec<u8>,
    ok: u64,
    bad: u64,
    /// bytes of one AudioMuxElement's payload, reused
    payload: Vec<u8>,
}

// the faad2 handle is only used from the thread that owns the decoder
unsafe impl Send for Latm {}

impl Latm {
    fn new() -> Self {
        Self {
            h: unsafe { NeAACDecOpen() },
            asc: Vec::new(),
            ready: false,
            rate: 0,
            pending: Vec::new(),
            ok: 0,
            bad: 0,
            payload: Vec::new(),
        }
    }

    /// Parses one AudioMuxElement (muxConfigPresent = 1) into `self.payload`; updates the
    /// AudioSpecificConfig when the element carries a new one.
    fn mux_element(&mut self, b: &[u8]) -> Option<()> {
        let mut r = Bits { b, pos: 0 };
        let same = r.get(1)?;
        if same == 0 {
            // StreamMuxConfig
            let version = r.get(1)?;
            let version_a = if version == 1 { r.get(1)? } else { 0 };
            if version_a != 0 {
                return None;
            }
            if version == 1 {
                latm_value(&mut r)?; // taraBufferFullness
            }
            r.get(1)?; // allStreamsSameTimeFraming
            r.get(6)?; // numSubFrames
            if r.get(4)? != 0 || r.get(3)? != 0 {
                return None; // more than one program / layer
            }
            let asc = if version == 0 {
                read_asc(&mut r)?
            } else {
                let len = latm_value(&mut r)? as usize;
                let p0 = r.pos;
                let a = read_asc(&mut r)?;
                r.pos = p0 + len; // skip any fill
                a
            };
            if r.get(3)? != 0 {
                return None; // frameLengthType other than 0
            }
            r.get(8)?; // latmBufferFullness
            if r.get(1)? == 1 {
                // otherDataPresent
                if version == 1 {
                    latm_value(&mut r)?;
                } else {
                    loop {
                        let esc = r.get(1)?;
                        r.get(8)?;
                        if esc == 0 {
                            break;
                        }
                    }
                }
            }
            if r.get(1)? == 1 {
                r.get(8)?; // crcCheckSum
            }
            if asc != self.asc {
                self.asc = asc;
                self.ready = false;
            }
        }
        if self.asc.is_empty() {
            return None;
        }
        // PayloadLengthInfo (frameLengthType 0)
        let mut len = 0usize;
        loop {
            let t = r.get(8)? as usize;
            len += t;
            if t != 255 {
                break;
            }
        }
        if len * 8 > r.left() {
            return None;
        }
        self.payload.clear();
        for _ in 0..len {
            self.payload.push(r.get(8)? as u8);
        }
        Some(())
    }
}

impl Drop for Latm {
    fn drop(&mut self) {
        unsafe { NeAACDecClose(self.h) };
    }
}

impl Decoder for Latm {
    fn decode(&mut self, es: &[u8], out: &mut Vec<[f32; 2]>) -> Option<u32> {
        self.pending.extend_from_slice(es);
        let mut i = 0;
        let mut rate = None;
        // LOAS AudioSyncStream: 0x2B7 (11 bits), audioMuxLengthBytes (13 bits), element
        while i + 3 <= self.pending.len() {
            let p = &self.pending[i..];
            if p[0] != 0x56 || p[1] & 0xE0 != 0xE0 {
                i += 1;
                continue;
            }
            let len = (((p[1] & 0x1F) as usize) << 8) | p[2] as usize;
            if i + 3 + len > self.pending.len() {
                break;
            }
            let elem = self.pending[i + 3..i + 3 + len].to_vec();
            i += 3 + len;
            if self.mux_element(&elem).is_none() {
                if std::env::var_os("CATV_DIAG").is_some() && self.bad < 3 {
                    let hex: Vec<String> = elem.iter().take(24).map(|b| format!("{b:02X}")).collect();
                    println!("diag: LATM element rejected ({} bytes): {}", elem.len(), hex.join(" "));
                }
                self.bad += 1;
                continue;
            }
            if !self.ready {
                let (mut sr, mut ch) = (0 as std::os::raw::c_ulong, 0u8);
                let mut asc = self.asc.clone();
                let r = unsafe { NeAACDecInit2(self.h, asc.as_mut_ptr(), asc.len() as _, &mut sr, &mut ch) };
                if std::env::var_os("CATV_DIAG").is_some() {
                    println!("diag: faad init {r}, ASC {:02X?}, {sr} Hz, {ch} ch", self.asc);
                }
                if r < 0 {
                    self.bad += 1;
                    continue;
                }
                self.ready = true;
                self.rate = sr as u32;
            }
            let mut info: FrameInfo = unsafe { std::mem::zeroed() };
            let pcm = unsafe { NeAACDecDecode(self.h, &mut info, self.payload.as_mut_ptr(), self.payload.len() as _) };
            if info.error == 0 && info.samples == 0 {
                // faad2 holds back the first frame after (re)initialising: no output yet
                continue;
            }
            if info.error != 0 || pcm.is_null() {
                if std::env::var_os("CATV_DIAG").is_some() && self.bad < 5 {
                    println!(
                        "diag: faad error {} ({} payload bytes, first {:02X?})",
                        info.error,
                        self.payload.len(),
                        &self.payload[..self.payload.len().min(8)]
                    );
                }
                self.bad += 1;
                // a damaged frame can leave faad2 with a wrong idea of the channel layout
                // (every later frame then fails with "unexpected channel configuration
                // change"), so start a fresh decoder
                if info.error == 21 {
                    unsafe {
                        NeAACDecClose(self.h);
                        self.h = NeAACDecOpen();
                    }
                    self.ready = false;
                }
                // one frame of silence (1024 samples, or 2048 with SBR)
                let n = if info.sbr != 0 || self.rate >= 44_100 && self.asc.first().map(|a| a >> 3) == Some(5) { 2048 } else { 1024 };
                out.extend(std::iter::repeat_n([0.0f32; 2], n));
                continue;
            }
            let ch = info.channels.max(1) as usize;
            let s = unsafe { std::slice::from_raw_parts(pcm as *const i16, info.samples as usize) };
            for f in s.chunks_exact(ch) {
                let l = f[0] as f32 / 32768.0;
                let r = if ch > 1 { f[1] as f32 / 32768.0 } else { l };
                out.push([l, r]);
            }
            self.ok += 1;
            self.rate = info.samplerate as u32;
            rate = Some(self.rate);
        }
        self.pending.drain(..i);
        rate
    }
    fn counts(&self) -> (u64, u64) {
        (self.ok, self.bad)
    }
}

// ------------------------------------------------------------------ the whole chain

/// Decodes the audio stream `es` from a run of TS packets.
pub struct RadioDecoder {
    pes: PesAssembler,
    dec: Box<dyn Decoder>,
    /// output so far at the source rate, with silence filled in for gaps by PTS
    out: Vec<[f32; 2]>,
    rate: u32,
    pts0: Option<u64>,
    /// frames already handed out by `take_pcm` (at the source rate), so PTS positions stay
    /// comparable after the buffer was emptied
    taken: usize,
    pub pes_count: u64,
    pub pes_damaged: u64,
    tmp: Vec<[f32; 2]>,
}

impl RadioDecoder {
    pub fn new(es: &EsInfo) -> Option<Self> {
        let dec: Box<dyn Decoder> = match (es.stream_type, es.private_kind) {
            (0x03 | 0x04, _) => Box::new(Mp2::new()?),
            (0x11, _) => Box::new(Latm::new()),
            _ => return None,
        };
        Some(Self {
            pes: PesAssembler::new(es.pid),
            dec,
            out: Vec::new(),
            rate: 0,
            pts0: None,
            taken: 0,
            pes_count: 0,
            pes_damaged: 0,
            tmp: Vec::new(),
        })
    }

    pub fn push(&mut self, pkt: &[u8; 188]) {
        let Some(pes) = self.pes.push(pkt) else {
            return;
        };
        self.pes_count += 1;
        if pes.damaged {
            self.pes_damaged += 1;
        }
        self.tmp.clear();
        let r = self.dec.decode(&pes.data, &mut self.tmp);
        if let Some(r) = r {
            self.rate = r;
        }
        if self.rate == 0 {
            return;
        }
        // place by PTS: fill a gap (lost PES packets) with silence
        if let Some(pts) = pes.pts {
            let p0 = *self.pts0.get_or_insert(pts);
            let at = (pts.wrapping_sub(p0) & ((1 << 33) - 1)) as f64 * self.rate as f64 / 90_000.0;
            let at = at as usize;
            let now = self.taken + self.out.len();
            // only fill forward gaps of a sane size (≤ 2 s); small jitter is ignored
            if at > now + 256 && at - now < 2 * self.rate as usize {
                self.out.resize(self.out.len() + (at - now), [0.0; 2]);
            }
        }
        self.out.extend_from_slice(&self.tmp);
    }

    /// Frames decoded fine / rejected, TS packets / errored / continuity gaps on the PID.
    pub fn stats(&self) -> String {
        let (ok, bad) = self.dec.counts();
        format!(
            "{} audio frames ok, {} bad; {} PES ({} damaged); {} TS packets ({} errored, {} CC gaps)",
            ok, bad, self.pes_count, self.pes_damaged, self.pes.packets, self.pes.errored, self.pes.cc_gaps
        )
    }

    /// The decoded audio, resampled to [`OUT_RATE`].
    pub fn take_pcm(&mut self) -> Pcm {
        let frames = std::mem::take(&mut self.out);
        self.taken += frames.len();
        if self.rate == 0 || self.rate == OUT_RATE {
            return Pcm { rate: OUT_RATE, frames };
        }
        // linear interpolation is fine for listening tests
        let step = self.rate as f64 / OUT_RATE as f64;
        let n = (frames.len() as f64 / step) as usize;
        let mut out = Vec::with_capacity(n);
        for k in 0..n {
            let t = k as f64 * step;
            let i = t as usize;
            let f = (t - i as f64) as f32;
            let a = frames[i];
            let b = *frames.get(i + 1).unwrap_or(&a);
            out.push([a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f]);
        }
        Pcm { rate: OUT_RATE, frames: out }
    }
}

/// Writes 16-bit stereo PCM as a WAV file.
pub fn write_wav(path: &str, pcm: &Pcm) -> std::io::Result<()> {
    let mut b = Vec::with_capacity(44 + pcm.frames.len() * 4);
    let data_len = (pcm.frames.len() * 4) as u32;
    b.extend_from_slice(b"RIFF");
    b.extend_from_slice(&(36 + data_len).to_le_bytes());
    b.extend_from_slice(b"WAVEfmt ");
    b.extend_from_slice(&16u32.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes()); // PCM
    b.extend_from_slice(&2u16.to_le_bytes());
    b.extend_from_slice(&pcm.rate.to_le_bytes());
    b.extend_from_slice(&(pcm.rate * 4).to_le_bytes());
    b.extend_from_slice(&4u16.to_le_bytes());
    b.extend_from_slice(&16u16.to_le_bytes());
    b.extend_from_slice(b"data");
    b.extend_from_slice(&data_len.to_le_bytes());
    for f in &pcm.frames {
        for s in f {
            b.extend_from_slice(&((s.clamp(-1.0, 1.0) * 32767.0) as i16).to_le_bytes());
        }
    }
    std::fs::write(path, b)
}

/// Joins the packet runs of overlapping captures: finds where the start of `next` lies in the
/// end of `all` (by matching intact, non-null packets) and merges the overlap, keeping an
/// intact packet over an errored one. Without a match `next` is appended as it is (a gap in
/// the stream). Returns whether it matched.
pub fn stitch(all: &mut Vec<[u8; 188]>, next: Vec<[u8; 188]>) -> bool {
    let intact = |p: &[u8; 188]| p[1] & 0x80 == 0;
    let good = |p: &[u8; 188]| intact(p) && ((((p[1] & 0x1F) as u16) << 8) | p[2] as u16) != 0x1FFF;
    // the first intact packets of `next` that aren't null packets
    let probes: Vec<usize> = (0..next.len()).filter(|&i| good(&next[i])).take(24).collect();
    if probes.len() >= 6 {
        let a = probes[0];
        let tail = all.len().saturating_sub(20_000);
        for j in (tail..all.len()).rev() {
            if j < a || all[j] != next[a] {
                continue;
            }
            let base = j - a; // next[0] ↔ all[base]
            // compare where both copies are intact: they must all agree
            let (mut agree, mut differ) = (0, 0);
            for &i in &probes {
                if base + i >= all.len() || !intact(&all[base + i]) {
                    continue;
                }
                if all[base + i] == next[i] { agree += 1 } else { differ += 1 }
            }
            if agree >= 4 && differ == 0 {
                for (k, p) in next.into_iter().enumerate() {
                    let at = base + k;
                    if at < all.len() {
                        if intact(&p) || !intact(&all[at]) {
                            all[at] = p;
                        }
                    } else {
                        all.push(p);
                    }
                }
                return true;
            }
        }
    }
    all.extend(next);
    false
}

// ------------------------------------------------------------------ recording → transport stream

/// Piece length and step for [`decode_recording`]: 0.5 s pieces that overlap by 0.1 s, so
/// every packet lies wholly inside at least one piece (the receiver needs a few thousand
/// symbols to settle at the start of each piece).
const PIECE: usize = RATE as usize / 2;
const HOP: usize = RATE as usize * 2 / 5;

use super::{RATE, fec};
use crate::dsp::C32;

/// What [`decode_recording`] found.
pub struct Decoded {
    pub packets: Vec<[u8; 188]>,
    /// TS packets RS couldn't repair / all, over the pieces
    pub failed: u64,
    pub total: u64,
    /// mean MER of the pieces, dB
    pub mer_db: f32,
    /// pieces that wouldn't join their neighbour (a short gap in the stream)
    pub breaks: u32,
}

/// Demodulates a contiguous recording (int8 I/Q pairs, as the HackRF delivers them) in
/// overlapping pieces on `threads` threads and joins the pieces' transport streams.
/// `mapping` carries the FEC mapping from one call to the next (it is found on the first
/// piece and then reused).
pub fn decode_recording(
    raw: &[u8],
    freq: u64,
    mapping: &mut Option<(u32, fec::Mapping)>,
    threads: usize,
    passes: Option<usize>,
) -> Decoded {
    let total = raw.len() / 2;
    let mut starts = Vec::new();
    let mut s = 0;
    while s + PIECE / 2 < total || s == 0 {
        starts.push(s);
        s += HOP;
        if s >= total {
            break;
        }
    }
    let rs = fec::Rs::new();
    let piece = |start: usize, map: &mut Option<(u32, fec::Mapping)>| {
        let end = (start + PIECE).min(total);
        let x: Vec<C32> = raw[start * 2..end * 2]
            .chunks_exact(2)
            .map(|c| C32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
            .collect();
        super::analyse_packets(&x, RATE as f64, freq, &rs, map, passes)
    };
    let mut results: Vec<Option<(super::ChannelReport, Vec<[u8; 188]>)>> = (0..starts.len()).map(|_| None).collect();
    // while the mapping isn't known, pieces one at a time until one finds it (the search
    // needs a run of clean codewords, which a piece doesn't always have); the rest then
    // reuse it in parallel
    let mut first = 0;
    while mapping.is_none() && first < starts.len() {
        results[first] = Some(piece(starts[first], mapping));
        first += 1;
    }
    let shared = *mapping;
    let next = std::sync::atomic::AtomicUsize::new(first);
    let slots: Vec<Mutex<Option<(super::ChannelReport, Vec<[u8; 188]>)>>> = (0..starts.len()).map(|_| Mutex::new(None)).collect();
    std::thread::scope(|sc| {
        for _ in 0..threads.max(1).min(starts.len()) {
            sc.spawn(|| {
                super::qam::single_threaded();
                let mut map = shared;
                loop {
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                    if i >= starts.len() {
                        break;
                    }
                    *slots[i].lock() = Some(piece(starts[i], &mut map));
                }
            });
        }
    });
    for (i, s) in slots.into_iter().enumerate() {
        if let Some(r) = s.into_inner() {
            results[i] = Some(r);
        }
    }
    let mut out = Decoded {
        packets: Vec::new(),
        failed: 0,
        total: 0,
        mer_db: 0.0,
        breaks: 0,
    };
    let mut n = 0;
    for (rep, pk) in results.into_iter().flatten() {
        if std::env::var_os("CATV_DIAG").is_some() {
            println!("diag: piece MER {:.1}, {} packets, {} failed: {}", rep.mer_db, pk.len(), rep.fec.failed, rep.notes.join("; "));
        }
        out.failed += rep.fec.failed as u64;
        out.total += rep.fec.packets as u64;
        out.mer_db += rep.mer_db;
        n += 1;
        if pk.is_empty() {
            out.breaks += 1;
            continue;
        }
        if out.packets.is_empty() {
            out.packets = pk;
        } else if !stitch(&mut out.packets, pk) {
            out.breaks += 1;
        }
    }
    if n > 0 {
        out.mer_db /= n as f32;
    }
    out
}

/// Threads to decode with: all cores but a few for the UI, the USB driver and the engine.
pub fn decode_threads() -> usize {
    if let Some(n) = std::env::var("CATV_THREADS").ok().and_then(|v| v.parse().ok()) {
        return n;
    }
    std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4).saturating_sub(3).clamp(1, 16)
}

// ------------------------------------------------------------------ live player

use crate::audio::AudioShared;
use crossbeam_channel::{Receiver, Sender, TrySendError, bounded};
use parking_lot::Mutex;
use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

/// Seconds of radio recorded per chunk. Each chunk is decoded while the next one records,
/// so this is also roughly the delay before the sound starts.
/// 6.4 s gives 16 pieces of 0.5 s: one per decoding thread. On the 16-core i9-12900T that
/// decodes in ~5.4 s, just inside real time.
pub const CHUNK_SECS: f64 = 6.4;
/// Data-aided passes per piece in the live player (see `analyse_packets`).
const LIVE_PASSES: usize = 2;
/// Overlap carried from one chunk into the next, so the packets at the boundary decode.
const CARRY: usize = RATE as usize / 8;

/// Radio state for the panel.
#[derive(Clone, Debug, Default)]
pub struct RadioStatus {
    pub freq: u64,
    pub sid: u16,
    pub name: String,
    /// "Recording the first 3 s…", "Playing", "Decoder can't keep up…"
    pub state: String,
    pub detail: String,
    /// decoded audio waiting to be played, s
    pub buffered_s: f32,
    /// decode time per chunk / chunk length (below 1 keeps up)
    pub load: f32,
    /// share of audio frames lost (bad or missing), last chunk
    pub loss: f32,
}

/// Feeds a recording, chunk by chunk, through the decoder to the audio output. Owned by the
/// CATV controller; dropping it stops everything.
pub struct RadioPlayer {
    pub freq: u64,
    tx: Option<Sender<Vec<u8>>>,
    stop: Arc<AtomicBool>,
    /// int8 I/Q being recorded for the next chunk
    rec: Vec<u8>,
    /// chunks dropped because the decoder was still busy
    pub dropped: u32,
}

impl RadioPlayer {
    pub fn start(freq: u64, sid: u16, name: String, audio: Arc<AudioShared>, status: Arc<Mutex<crate::engine::Status>>) -> Self {
        let (tx, rx) = bounded::<Vec<u8>>(1);
        let stop = Arc::new(AtomicBool::new(false));
        let pcm: Arc<Mutex<VecDeque<[f32; 2]>>> = Arc::new(Mutex::new(VecDeque::new()));
        {
            // decoder thread: chunk → TS → audio frames
            let (stop, pcm, status) = (stop.clone(), pcm.clone(), status.clone());
            std::thread::Builder::new()
                .name("catv-radio".into())
                .spawn(move || decode_loop(rx, freq, sid, name, pcm, status, stop))
                .expect("radio thread");
        }
        {
            // feeder: hands the decoded audio to the output at the pace it plays
            let (stop, pcm) = (stop.clone(), pcm.clone());
            std::thread::Builder::new()
                .name("catv-audio".into())
                .spawn(move || feed_loop(audio, pcm, stop))
                .expect("feeder thread");
        }
        Self {
            freq,
            tx: Some(tx),
            stop,
            rec: Vec::new(),
            dropped: 0,
        }
    }

    /// Adds one block of samples (already tuned to `freq`). `gap`: blocks were lost before
    /// this one. Sends a chunk to the decoder when one is full.
    pub fn push(&mut self, samples: &[C32], gap: bool) {
        // a gap (blocks lost before this one) needs nothing here: the decoder's stitching
        // finds the pieces that don't join and leaves a hole in the sound there
        let _ = gap;
        self.rec.reserve(samples.len() * 2);
        for s in samples {
            self.rec.push((s.re * 128.0).round().clamp(-128.0, 127.0) as i8 as u8);
            self.rec.push((s.im * 128.0).round().clamp(-128.0, 127.0) as i8 as u8);
        }
        if self.rec.len() >= (CHUNK_SECS * RATE as f64) as usize * 2 {
            let carry = self.rec[self.rec.len() - CARRY * 2..].to_vec();
            let chunk = std::mem::replace(&mut self.rec, carry);
            if let Some(tx) = &self.tx {
                match tx.try_send(chunk) {
                    Ok(()) => {}
                    Err(TrySendError::Full(_)) => self.dropped += 1,
                    Err(TrySendError::Disconnected(_)) => self.tx = None,
                }
            }
        }
    }
}

impl Drop for RadioPlayer {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        self.tx = None;
    }
}

fn set_status(status: &Arc<Mutex<crate::engine::Status>>, f: impl FnOnce(&mut RadioStatus)) {
    let mut st = status.lock();
    let c = st.catv.get_or_insert_with(Default::default);
    if let Some(r) = c.radio.as_mut() {
        f(r);
        c.serial += 1;
    }
}

fn decode_loop(
    rx: Receiver<Vec<u8>>,
    freq: u64,
    sid: u16,
    name: String,
    pcm: Arc<Mutex<VecDeque<[f32; 2]>>>,
    status: Arc<Mutex<crate::engine::Status>>,
    stop: Arc<AtomicBool>,
) {
    let threads = decode_threads();
    let mut mapping = None;
    let mut parser = super::ts::TsParser::new();
    let mut dec: Option<RadioDecoder> = None;
    // joined TS: packets before `fed` have gone to the decoder; the tail is kept so the
    // next chunk (which starts CARRY samples earlier) can be joined onto it
    let mut all: Vec<[u8; 188]> = Vec::new();
    let mut fed = 0usize;
    let mut chunks = 0u32;
    while let Ok(chunk) = rx.recv() {
        if stop.load(Ordering::SeqCst) {
            break;
        }
        chunks += 1;
        let t0 = std::time::Instant::now();
        // two data-aided passes instead of four: most of the gain, and the live player has
        // to keep up with real time (CATV_PASSES overrides)
        let passes = std::env::var("CATV_PASSES").ok().and_then(|v| v.parse().ok()).unwrap_or(LIVE_PASSES);
        let d = decode_recording(&chunk, freq, &mut mapping, threads, Some(passes));
        drop(chunk);
        let took = t0.elapsed().as_secs_f32();
        let fail = if d.total > 0 { d.failed as f32 / d.total as f32 } else { 1.0 };
        if all.is_empty() {
            all = d.packets;
        } else {
            stitch(&mut all, d.packets);
        }
        // hold back the packets the next chunk's overlap may still improve
        let hold = (CARRY as f64 / RATE as f64 * 6.9e6 * 8.0 / 204.0 / 8.0) as usize + 500;
        let upto = all.len().saturating_sub(hold);
        if upto > fed {
            for p in &all[fed..upto] {
                if dec.is_none() {
                    parser.push(p);
                }
            }
            if dec.is_none() {
                if let Some(es) = parser.info.services.get(&sid).and_then(|s| s.streams.iter().find(|e| e.playable())) {
                    dec = RadioDecoder::new(es);
                }
            }
            if let Some(dec) = dec.as_mut() {
                let before = dec.dec.counts();
                for p in &all[fed..upto] {
                    dec.push(p);
                }
                let (ok, bad) = dec.dec.counts();
                let frames = (ok + bad) - (before.0 + before.1);
                let lost = bad - before.1;
                let out = dec.take_pcm();
                pcm.lock().extend(out.frames);
                let buffered = pcm.lock().len() as f32 / OUT_RATE as f32;
                let detail = format!(
                    "{}; MER {:.1} dB, {:.0} % of TS packets unrepairable, {} joins missed",
                    dec.stats(),
                    d.mer_db,
                    fail * 100.0,
                    d.breaks
                );
                let load = took / CHUNK_SECS as f32;
                set_status(&status, |r| {
                    r.state = if load > 1.0 {
                        format!("Playing (decoding is {:.1}× slower than real time: expect gaps)", load)
                    } else {
                        "Playing".into()
                    };
                    r.detail = detail;
                    r.buffered_s = buffered;
                    r.load = load;
                    r.loss = if frames > 0 { lost as f32 / frames as f32 } else { 0.0 };
                });
            }
            fed = upto;
            // drop what can't be joined onto any more
            if fed > 40_000 {
                all.drain(..fed - 20_000);
                fed = 20_000;
            }
        }
        if dec.is_none() {
            let st = if parser.info.services.contains_key(&sid) {
                format!("Waiting for the PMT of {name} ({chunks} chunks, {:.0} % unrepairable)", fail * 100.0)
            } else {
                format!("Looking for service {sid} ({chunks} chunks, {:.0} % unrepairable)", fail * 100.0)
            };
            set_status(&status, |r| r.state = st);
        }
    }
}

fn feed_loop(audio: Arc<AudioShared>, pcm: Arc<Mutex<VecDeque<[f32; 2]>>>, stop: Arc<AtomicBool>) {
    audio.clear();
    let mut started = false;
    let mut buf: Vec<[f32; 2]> = Vec::with_capacity(4800);
    while !stop.load(Ordering::SeqCst) {
        std::thread::sleep(std::time::Duration::from_millis(20));
        let mut q = pcm.lock();
        // start once two seconds are ready: chunks arrive every CHUNK_SECS, a little late
        // now and then
        if !started {
            if q.len() < OUT_RATE as usize * 2 {
                continue;
            }
            started = true;
        }
        // keep the output queue around its 0.1 s target (audio.rs trims its resampling rate
        // to hold that; it drops anything above 0.5 s). 0.12 s here: it drains by ~0.02 s
        // between two visits.
        let want = (OUT_RATE as usize * 12 / 100).saturating_sub(audio.queued());
        let n = want.min(q.len());
        if n == 0 {
            continue;
        }
        buf.clear();
        buf.extend(q.drain(..n));
        drop(q);
        audio.push(&buf);
    }
    audio.clear();
}
