//! DVB-C / ITU-T J.83 Annex A channel coding, receive side (ETSI EN 300 429).
//!
//! What the transmitter does, and what this file undoes, in order:
//!
//! ```text
//!  MPEG-TS packets (188 bytes, sync 0x47)
//!   → energy dispersal: XOR with a PRBS (1 + x^14 + x^15), restarted every 8 packets;
//!     the first sync byte of each group of 8 is inverted to 0xB8 to mark the restart
//!   → Reed-Solomon RS(204,188, t=8): 16 parity bytes per packet
//!   → convolutional (Forney) interleaver, I = 12 branches, M = 17 bytes per delay cell
//!   → byte → m-tuple: the byte stream, MSB first, is cut into m-bit symbols (m = log2 QAM order)
//!   → differential coding of the two MSBs of each symbol (they pick the quadrant), so a
//!     receiver locked 90°/180°/270° off still decodes; the other m−2 bits pick the point
//!     inside the quadrant and are rotated with it
//!   → QAM mapper
//! ```
//!
//! The standard defines the point-inside-the-quadrant labels with a figure. Instead of hard-coding
//! one reading of that figure, [`find_sync`] tries a family of plausible labellings (Gray code per
//! axis, bits inverted or not, axes swapped, interleaved or concatenated, rotation or mirror
//! between quadrants, both differential conventions, spectrum inverted or not) and keeps the one
//! whose bytes show the 0x47/0xB8 sync bytes every 204 bytes *and* pass the Reed-Solomon check.
//! That also copes with I/Q swapped receivers, and the winner is reported for the record.

use super::qam::Decision;

/// Bytes per RS codeword (one TS packet + 16 parity bytes).
pub const RS_N: usize = 204;
/// Bytes of the TS packet inside a codeword.
pub const RS_K: usize = 188;
/// Interleaver branches (I) and bytes per delay cell (M).
const IL_I: usize = 12;
const IL_M: usize = 17;
/// Total deinterleaver delay = 11 × 17 × 12 = 2244 bytes = exactly 11 codewords.
const IL_DELAY: usize = (IL_I - 1) * IL_M * IL_I;

// ------------------------------------------------------------------ Reed-Solomon RS(204,188)

/// GF(256) arithmetic with the DVB field polynomial x^8 + x^4 + x^3 + x^2 + 1 (0x11D), and the
/// RS(204,188) decoder (a shortened RS(255,239) whose generator has roots α^0 … α^15).
pub struct Rs {
    exp: [u8; 512],
    log: [u8; 256],
}

impl Rs {
    pub fn new() -> Self {
        let mut exp = [0u8; 512];
        let mut log = [0u8; 256];
        let mut x: u16 = 1;
        for i in 0..255 {
            exp[i] = x as u8;
            log[x as usize] = i as u8;
            x <<= 1;
            if x & 0x100 != 0 {
                x ^= 0x11D;
            }
        }
        // second copy so exp[a + b] never needs a modulo
        for i in 255..512 {
            exp[i] = exp[i - 255];
        }
        Self { exp, log }
    }
    #[inline]
    fn mul(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[self.log[a as usize] as usize + self.log[b as usize] as usize]
        }
    }
    #[inline]
    fn div(&self, a: u8, b: u8) -> u8 {
        if a == 0 {
            0
        } else {
            self.exp[(self.log[a as usize] as usize + 255 - self.log[b as usize] as usize) % 255]
        }
    }
    /// α^e for any e ≥ 0
    #[inline]
    fn pow_a(&self, e: usize) -> u8 {
        self.exp[e % 255]
    }

    /// The 16 syndromes S_j = c(α^j). Byte 0 of the codeword is the highest power of x.
    fn syndromes(&self, cw: &[u8]) -> [u8; 16] {
        let mut s = [0u8; 16];
        for (j, sj) in s.iter_mut().enumerate() {
            // Horner: ((c0·a + c1)·a + c2)… with a = α^j
            let a = self.pow_a(j);
            let mut acc = 0u8;
            for &c in cw {
                acc = self.mul(acc, a) ^ c;
            }
            *sj = acc;
        }
        s
    }

    /// True when the codeword has no errors (all syndromes zero). Much cheaper than `decode`.
    pub fn check(&self, cw: &[u8]) -> bool {
        self.syndromes(cw).iter().all(|&s| s == 0)
    }

    /// Corrects up to 8 byte errors in place. Returns the number of bytes corrected, or None if
    /// the codeword can't be corrected (it is then left as received).
    ///
    /// Standard chain: syndromes → Berlekamp-Massey (error locator Λ) → Chien search (roots of
    /// Λ = error positions) → Forney (error values).
    pub fn decode(&self, cw: &mut [u8]) -> Option<usize> {
        debug_assert_eq!(cw.len(), RS_N);
        let s = self.syndromes(cw);
        if s.iter().all(|&x| x == 0) {
            return Some(0);
        }
        // --- Berlekamp-Massey
        let mut lambda = [0u8; 17];
        let mut b = [0u8; 17];
        lambda[0] = 1;
        b[0] = 1;
        let mut l = 0usize; // current number of errors assumed
        let mut m = 1usize; // steps since b was last updated
        let mut bb = 1u8; // discrepancy when b was last updated
        for n in 0..16 {
            // discrepancy d = S_n + Σ Λ_i S_{n−i}
            let mut d = s[n];
            for i in 1..=l {
                d ^= self.mul(lambda[i], s[n - i]);
            }
            if d == 0 {
                m += 1;
            } else if 2 * l <= n {
                let t = lambda;
                let coef = self.div(d, bb);
                for i in 0..17 - m {
                    lambda[i + m] ^= self.mul(coef, b[i]);
                }
                l = n + 1 - l;
                b = t;
                bb = d;
                m = 1;
            } else {
                let coef = self.div(d, bb);
                for i in 0..17 - m {
                    lambda[i + m] ^= self.mul(coef, b[i]);
                }
                m += 1;
            }
        }
        if l > 8 {
            return None;
        }
        // --- Chien search over the 204 real positions. Position p (0 = first byte) holds the
        // coefficient of x^(203−p); its locator is X = α^(203−p), a root of Λ is X⁻¹.
        let mut positions = Vec::with_capacity(l);
        for p in 0..RS_N {
            let e = RS_N - 1 - p;
            let xinv = self.pow_a(255 - (e % 255));
            let mut v = 0u8;
            let mut xp = 1u8;
            for &li in lambda.iter().take(l + 1) {
                v ^= self.mul(li, xp);
                xp = self.mul(xp, xinv);
            }
            if v == 0 {
                positions.push(p);
            }
        }
        if positions.len() != l {
            // roots outside the shortened block (or repeated): uncorrectable
            return None;
        }
        // --- Forney. Ω(x) = S(x)·Λ(x) mod x^16; with first consecutive root α^0 the error
        // value is e = X · Ω(X⁻¹) / Λ'(X⁻¹).
        let mut omega = [0u8; 16];
        for i in 0..16 {
            let mut v = 0u8;
            for j in 0..=i.min(l) {
                v ^= self.mul(lambda[j], s[i - j]);
            }
            omega[i] = v;
        }
        for &p in &positions {
            let e = RS_N - 1 - p;
            let x = self.pow_a(e);
            let xinv = self.pow_a(255 - (e % 255));
            // Ω(X⁻¹)
            let mut om = 0u8;
            let mut xp = 1u8;
            for &o in &omega {
                om ^= self.mul(o, xp);
                xp = self.mul(xp, xinv);
            }
            // Λ'(X⁻¹): in GF(2^m) the derivative keeps only the odd powers
            let mut dl = 0u8;
            let mut i = 1;
            while i <= l {
                // term Λ_i · x^(i−1)
                let mut t = lambda[i];
                for _ in 0..i - 1 {
                    t = self.mul(t, xinv);
                }
                dl ^= t;
                i += 2;
            }
            if dl == 0 {
                return None;
            }
            let val = self.mul(x, self.div(om, dl));
            cw[p] ^= val;
        }
        // make sure the result is really a codeword
        if self.check(cw) { Some(l) } else { None }
    }

    /// Systematic encoder (only used by the tests): 188 bytes → 204-byte codeword.
    #[cfg(test)]
    pub fn encode(&self, msg: &[u8]) -> Vec<u8> {
        // generator g(x) = Π (x − α^i), i = 0..15, highest coefficient first
        let mut g = vec![1u8];
        for i in 0..16 {
            let a = self.pow_a(i);
            let mut ng = vec![0u8; g.len() + 1];
            for (k, &c) in g.iter().enumerate() {
                ng[k] ^= c;
                ng[k + 1] ^= self.mul(c, a);
            }
            g = ng;
        }
        let mut rem = vec![0u8; 16];
        for &m in msg {
            let f = m ^ rem[0];
            rem.remove(0);
            rem.push(0);
            for k in 0..16 {
                rem[k] ^= self.mul(f, g[k + 1]);
            }
        }
        let mut out = msg.to_vec();
        out.extend_from_slice(&rem);
        out
    }
}

// ------------------------------------------------------------------ energy dispersal PRBS

/// The 1503-byte PRBS sequence that follows each inverted sync byte (8 packets × 188 bytes,
/// minus that sync byte). The generator 1 + x^14 + x^15 is loaded with 100101010000000 at
/// every 0xB8; it keeps running through the next seven sync bytes, but isn't applied to them.
pub fn prbs_sequence() -> Vec<u8> {
    // register bit 1 is the LSB here; taps at stages 14 and 15
    let mut sr: u16 = 0b000_0000_1010_1001; // "100101010000000" read with stage 1 first
    let mut out = Vec::with_capacity(8 * RS_K - 1);
    for _ in 0..8 * RS_K - 1 {
        let mut byte = 0u8;
        for _ in 0..8 {
            let bit = ((sr >> 13) ^ (sr >> 14)) & 1;
            sr = ((sr << 1) | bit) & 0x7FFF;
            byte = (byte << 1) | bit as u8;
        }
        out.push(byte);
    }
    out
}

// ------------------------------------------------------------------ symbol → byte mapping

/// One reading of the constellation labelling (see the module comment). The UI shows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Mapping {
    /// spectrum inverted (decisions mirrored: y → −y)
    pub conj: bool,
    /// the quadrant-2/3/4 points are the quadrant-1 points mirrored rather than rotated
    pub mirror: bool,
    /// differential code: quadrant step +1 means AB = 10 (false) or 01 (true)
    pub diff_alt: bool,
    /// the axis read first is Q instead of I
    pub swap: bool,
    /// bits taken alternately from the two axes (true) or all of one axis then the other
    pub interleave: bool,
    /// per-axis Gray bits inverted (bit masks)
    pub inv_a: u8,
    pub inv_b: u8,
    /// for 16/64-QAM: symbol phase of the byte boundary (symbols are 4 or 6 bits)
    pub phase: u8,
}

impl Mapping {
    pub fn describe(&self) -> String {
        format!(
            "{}{}{}{}{} inv {:x}/{:x}",
            if self.conj { "inverted spectrum, " } else { "" },
            if self.mirror { "mirror" } else { "rotate" },
            if self.diff_alt { ", diff B" } else { ", diff A" },
            if self.swap { ", Q first" } else { ", I first" },
            if self.interleave { ", interleaved" } else { ", concatenated" },
            self.inv_a,
            self.inv_b
        )
    }
}

/// Bits per symbol for a QAM order (16 → 4, 64 → 6, 256 → 8).
pub fn bits_per_symbol(order: u32) -> u32 {
    order.trailing_zeros()
}

/// Turns symbol decisions into m-bit symbol values for one mapping.
pub struct Mapper {
    m: u32,
    /// levels per axis inside a quadrant (2, 4 or 8)
    half: usize,
    /// lower-bit label for (a, b) level indices in quadrant 1, index a * half + b
    lut: Vec<u8>,
    /// quadrant step (0..3) → the two MSBs
    diff: [u8; 4],
    map: Mapping,
}

impl Mapper {
    pub fn new(order: u32, map: Mapping) -> Self {
        let m = bits_per_symbol(order);
        let h = (m - 2) / 2; // Gray bits per axis
        let half = 1usize << h;
        let gray = |i: usize| (i ^ (i >> 1)) as u8;
        let mut lut = vec![0u8; half * half];
        for a in 0..half {
            for b in 0..half {
                let (mut ga, mut gb) = (gray(a) ^ map.inv_a, gray(b) ^ map.inv_b);
                if map.swap {
                    std::mem::swap(&mut ga, &mut gb);
                }
                let v = if map.interleave {
                    // MSB of the first axis, MSB of the second, next bit of the first, …
                    let mut v = 0u8;
                    for k in (0..h).rev() {
                        v = (v << 1) | ((ga >> k) & 1);
                        v = (v << 1) | ((gb >> k) & 1);
                    }
                    v
                } else {
                    (ga << h) | gb
                };
                lut[a * half + b] = v;
            }
        }
        let diff = if map.diff_alt {
            [0b00, 0b01, 0b11, 0b10]
        } else {
            [0b00, 0b10, 0b11, 0b01]
        };
        Self {
            m,
            half,
            lut,
            diff,
            map,
        }
    }

    /// Symbol values (m bits each) for a run of decisions. The first symbol has no
    /// predecessor, so its MSBs are wrong; callers skip a few symbols anyway.
    pub fn symbols(&self, dec: &[Decision], out: &mut Vec<u8>) {
        out.clear();
        out.reserve(dec.len());
        let mut q_prev = 0u8;
        for d in dec {
            let (x, y) = if self.map.conj {
                (d.x as i32, -(d.y as i32))
            } else {
                (d.x as i32, d.y as i32)
            };
            // quadrant index counter-clockwise: Q1 (+,+)=0, Q2 (−,+)=1, Q3 (−,−)=2, Q4 (+,−)=3
            let q: u8 = match (x < 0, y < 0) {
                (false, false) => 0,
                (true, false) => 1,
                (true, true) => 2,
                (false, true) => 3,
            };
            // bring the point back into quadrant 1
            let (a, b) = if self.map.mirror {
                (x.abs(), y.abs())
            } else {
                match q {
                    0 => (x, y),
                    1 => (y, -x),
                    2 => (-x, -y),
                    _ => (-y, x),
                }
            };
            // odd coordinates 1,3,5… → level index 0,1,2…
            let ia = (((a - 1) / 2) as usize).min(self.half - 1);
            let ib = (((b - 1) / 2) as usize).min(self.half - 1);
            let step = (q + 4 - q_prev) & 3;
            q_prev = q;
            let msb = self.diff[step as usize];
            out.push((msb << (self.m - 2)) | self.lut[ia * self.half + ib]);
        }
    }
}

/// Packs m-bit symbols into bytes, MSB first, starting `phase` symbols in.
pub fn pack_bytes(sym: &[u8], m: u32, phase: usize, out: &mut Vec<u8>) {
    out.clear();
    if m == 8 {
        out.extend_from_slice(&sym[phase.min(sym.len())..]);
        return;
    }
    let mut acc: u32 = 0;
    let mut nbits = 0;
    for &s in &sym[phase.min(sym.len())..] {
        acc = (acc << m) | s as u32;
        nbits += m;
        if nbits >= 8 {
            nbits -= 8;
            out.push((acc >> nbits) as u8);
            acc &= (1 << nbits) - 1;
        }
    }
}

// ------------------------------------------------------------------ sync search

/// Where the sync bytes are: the offset of a sync byte in the interleaved byte stream (all sync
/// bytes travel on interleaver branch 0, which has no delay, so they stay 204 bytes apart).
fn sync_offset(bytes: &[u8]) -> Option<(usize, usize, usize)> {
    let periods = bytes.len() / RS_N;
    if periods < 4 {
        return None;
    }
    let mut best = (0usize, 0usize);
    for o in 0..RS_N {
        let mut hits = 0;
        for j in 0..periods {
            let b = bytes[o + j * RS_N];
            if b == 0x47 || b == 0xB8 {
                hits += 1;
            }
        }
        if hits > best.1 {
            best = (o, hits);
        }
    }
    Some((best.0, best.1, periods))
}

/// Result of [`find_sync`].
#[derive(Clone, Debug)]
pub struct SyncInfo {
    pub map: Mapping,
    /// RS codewords tested / decodable (≤ 8 byte errors) in the test window
    pub tested: usize,
    pub clean: usize,
}

/// Tries the candidate labellings on the first symbols and returns the one that gives sync
/// bytes every 204 bytes and Reed-Solomon codewords that check. `dec` should hold at least
/// ~8 000 symbols (more for 16/64-QAM).
pub fn find_sync(order: u32, dec: &[Decision], rs: &Rs) -> Option<SyncInfo> {
    let m = bits_per_symbol(order);
    if !(m == 4 || m == 6 || m == 8) {
        return None;
    }
    let h = (m - 2) / 2;
    // symbols per byte boundary period: 16-QAM 2 symbols = 1 byte, 64-QAM 4 = 3, 256-QAM 1 = 1
    let phases = match m {
        4 => 2,
        6 => 4,
        _ => 1,
    };
    // sync test window: ~12 codewords; RS test window: the deinterleaver delay + 16 codewords
    let sync_syms = ((14 * RS_N * 8) as u32 / m) as usize;
    let rs_syms = (((IL_DELAY + 20 * RS_N) * 8) as u32 / m) as usize + 8;
    if dec.len() < rs_syms + 16 {
        return None;
    }
    let mut sym = Vec::new();
    let mut bytes = Vec::new();
    let mut best: Option<SyncInfo> = None;
    if m == 8 && std::env::var_os("CATV_DIAG").is_some() {
        // mapping-free check: at the sync symbols the quadrant step is ±90° (AB = 01 or 10)
        let q = |d: &Decision| match (d.x < 0, d.y < 0) {
            (false, false) => 0u8,
            (true, false) => 1,
            (true, true) => 2,
            (false, true) => 3,
        };
        let n = 204 * 40;
        let mut best = (0, 0);
        for o in 0..204 {
            let mut hits = 0;
            for j in 0..40 {
                let k = 1 + o + j * 204;
                let step = (q(&dec[k]) + 4 - q(&dec[k - 1])) & 3;
                if step & 1 == 1 {
                    hits += 1;
                }
            }
            if hits > best.1 {
                best = (o, hits);
            }
        }
        println!("diag: odd quadrant steps every 204 symbols: best offset {} with {}/40 (n {n})", best.0, best.1);
    }
    let mut best_hits = 0f32;
    for bits in 0..(1u32 << 5) {
        for inv_a in 0..(1u8 << h) {
            for inv_b in 0..(1u8 << h) {
                let base = Mapping {
                    conj: bits & 1 != 0,
                    mirror: bits & 2 != 0,
                    diff_alt: bits & 4 != 0,
                    swap: bits & 8 != 0,
                    interleave: bits & 16 != 0,
                    inv_a,
                    inv_b,
                    phase: 0,
                };
                // h == 1 (16-QAM): interleaved and concatenated are the same; skip duplicates
                if h == 1 && base.interleave {
                    continue;
                }
                let mapper = Mapper::new(order, base);
                // skip the first symbol (no differential reference)
                mapper.symbols(&dec[1..1 + sync_syms + 8], &mut sym);
                for phase in 0..phases {
                    pack_bytes(&sym, m, phase, &mut bytes);
                    let Some((o, hits, periods)) = sync_offset(&bytes) else {
                        continue;
                    };
                    best_hits = best_hits.max(hits as f32 / periods as f32);
                    if hits * 10 < periods * 9 {
                        continue;
                    }
                    // promising: decode a longer stretch and count clean RS codewords
                    let map = Mapping {
                        phase: phase as u8,
                        ..base
                    };
                    let (tested, clean) = rs_test(order, map, &dec[1..1 + rs_syms], o, rs);
                    if best.as_ref().map(|b| clean > b.clean).unwrap_or(clean > 0) {
                        best = Some(SyncInfo { map, tested, clean });
                    }
                }
            }
        }
    }
    if std::env::var_os("CATV_DIAG").is_some() {
        println!("diag: best sync-byte hit rate over all mappings {best_hits:.2}");
    }
    best
}

/// Deinterleaves `bytes` (sync byte of some packet at `off`) and counts decodable codewords.
fn rs_test(order: u32, map: Mapping, dec: &[Decision], off_hint: usize, rs: &Rs) -> (usize, usize) {
    let m = bits_per_symbol(order);
    let mut sym = Vec::new();
    let mut bytes = Vec::new();
    Mapper::new(order, map).symbols(dec, &mut sym);
    pack_bytes(&sym, m, map.phase as usize, &mut bytes);
    let Some((off, _, _)) = sync_offset(&bytes) else {
        return (0, 0);
    };
    let _ = off_hint;
    let mut tested = 0;
    let mut clean = 0;
    let mut cw = [0u8; RS_N];
    let mut p = 0;
    loop {
        let start = off + IL_DELAY + p * RS_N;
        if start + RS_N > bytes.len() {
            break;
        }
        for (i, c) in cw.iter_mut().enumerate() {
            *c = deint_byte(&bytes, off, start + i);
        }
        tested += 1;
        // decodable, not just clean: at a 256-QAM MER of ~26 dB few codewords are error-free
        if rs.decode(&mut cw).is_some() {
            clean += 1;
        }
        p += 1;
    }
    (tested, clean)
}

/// Deinterleaved byte at stream position `k` (k ≥ off + IL_DELAY). Branch j = (k − off) mod 12
/// is delayed by (11 − j) × 17 visits of that branch, i.e. (11 − j) × 204 bytes.
#[inline]
fn deint_byte(bytes: &[u8], off: usize, k: usize) -> u8 {
    let j = (k - off) % IL_I;
    bytes[k - (IL_I - 1 - j) * IL_M * IL_I]
}

// ------------------------------------------------------------------ full decode

/// Output of [`decode_ts`].
#[derive(Clone, Debug, Default)]
pub struct FecStats {
    pub packets: usize,
    /// codewords that were already clean / needed correction / were beyond repair
    pub clean: usize,
    pub corrected: usize,
    pub failed: usize,
    /// bytes corrected in total (a rough pre-RS byte error count)
    pub bytes_fixed: usize,
}

/// Decodes all the decisions with a known mapping into TS packets (188 bytes, sync 0x47).
/// Packets RS could not correct are returned too, with the transport_error_indicator set,
/// which is what a real demodulator does; the TS parser skips them.
pub fn decode_ts(order: u32, map: Mapping, dec: &[Decision], rs: &Rs) -> (Vec<[u8; RS_K]>, FecStats) {
    let m = bits_per_symbol(order);
    let mut sym = Vec::new();
    let mut bytes = Vec::new();
    Mapper::new(order, map).symbols(dec, &mut sym);
    // the first symbol of `dec` has a wrong differential reference: drop it
    pack_bytes(&sym[1.min(sym.len())..], m, map.phase as usize, &mut bytes);
    let mut stats = FecStats::default();
    let mut out = Vec::new();
    let Some((off, _, _)) = sync_offset(&bytes) else {
        return (out, stats);
    };
    let prbs = prbs_sequence();
    let mut cw = [0u8; RS_N];
    // index of the current packet inside its 8-packet energy-dispersal group (None until the
    // first inverted sync byte)
    let mut group_pos: Option<usize> = None;
    let mut p = 0;
    loop {
        let start = off + IL_DELAY + p * RS_N;
        if start + RS_N > bytes.len() {
            break;
        }
        p += 1;
        for (i, c) in cw.iter_mut().enumerate() {
            *c = deint_byte(&bytes, off, start + i);
        }
        stats.packets += 1;
        let ok = match rs.decode(&mut cw) {
            Some(0) => {
                stats.clean += 1;
                true
            }
            Some(n) => {
                stats.corrected += 1;
                stats.bytes_fixed += n;
                true
            }
            None => {
                stats.failed += 1;
                false
            }
        };
        // energy dispersal: 0xB8 starts a group
        if ok && cw[0] == 0xB8 {
            group_pos = Some(0);
        } else if let Some(g) = group_pos.as_mut() {
            *g = (*g + 1) % 8;
        }
        let Some(g) = group_pos else {
            continue;
        };
        let mut pkt = [0u8; RS_K];
        pkt[0] = 0x47;
        for i in 1..RS_K {
            pkt[i] = cw[i] ^ prbs[g * RS_K + i - 1];
        }
        if !ok {
            pkt[1] |= 0x80; // transport_error_indicator
        }
        out.push(pkt);
    }
    (out, stats)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rs_corrects_up_to_8() {
        let rs = Rs::new();
        let msg: Vec<u8> = (0..188).map(|i| (i * 37 + 11) as u8).collect();
        let cw = rs.encode(&msg);
        assert!(rs.check(&cw));
        for nerr in 0..=8 {
            let mut bad = cw.clone();
            for k in 0..nerr {
                bad[(k * 23 + 5) % 204] ^= (k as u8).wrapping_mul(29) | 1;
            }
            assert_eq!(rs.decode(&mut bad), Some(nerr), "{nerr} errors");
            assert_eq!(bad, cw);
        }
        let mut bad = cw.clone();
        for k in 0..12 {
            bad[k * 13] ^= 0x5A;
        }
        assert!(rs.decode(&mut bad).is_none() || bad != cw);
    }

    #[test]
    fn prbs_first_bytes() {
        // EN 300 429: the first PRBS bytes after the inverted sync byte
        let p = prbs_sequence();
        assert_eq!(&p[..3], &[0x03, 0xF6, 0x08]);
    }

    #[test]
    fn pack_64qam() {
        // 4 six-bit symbols → 3 bytes
        let sym = [0b101010, 0b010101, 0b111000, 0b000111];
        let mut out = Vec::new();
        pack_bytes(&sym, 6, 0, &mut out);
        assert_eq!(out, vec![0b10101001, 0b01011110, 0b00000111]);
    }
}
