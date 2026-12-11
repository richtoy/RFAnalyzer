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
    /// mul_a[j][x] = x·α^j: the syndrome loop is then one table lookup per byte
    mul_a: Box<[[u8; 256]; 16]>,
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
        let mut mul_a = Box::new([[0u8; 256]; 16]);
        for (j, row) in mul_a.iter_mut().enumerate() {
            for x in 1..256usize {
                row[x] = exp[log[x] as usize + j];
            }
        }
        Self { exp, log, mul_a }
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
            let t = &self.mul_a[j];
            let mut acc = 0u8;
            for &c in cw {
                acc = t[acc as usize] ^ c;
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
    pub fn decode(&self, cw: &mut [u8]) -> Option<usize> {
        self.decode_erasures(cw, &[]).map(|(n, _)| n)
    }

    /// Errors-and-erasures decoding. `erasures` are byte positions (0 = first byte) that are
    /// probably wrong; each costs one of the 16 check bytes instead of two, so with ρ erasures
    /// up to ν = (16 − ρ)/2 further errors can be found anywhere: 2ν + ρ ≤ 16. A position marked
    /// as an erasure that was actually right does no harm (its error value comes out 0).
    /// Returns (bytes changed, ν errors found outside the erasures), or None (codeword left
    /// as received).
    ///
    /// Standard chain: syndromes → Berlekamp-Massey started from the erasure locator (error-
    /// and-erasure locator Λ) → Chien search (roots of Λ = positions) → Forney (values).
    /// Careful: with 2ν + ρ = 16 every received word decodes to *some* codeword, so the caller
    /// should keep a margin (see `decode_ts`).
    pub fn decode_erasures(&self, cw: &mut [u8], erasures: &[usize]) -> Option<(usize, usize)> {
        debug_assert_eq!(cw.len(), RS_N);
        let rho = erasures.len();
        if rho > 16 {
            return None;
        }
        let s = self.syndromes(cw);
        if s.iter().all(|&x| x == 0) {
            return Some((0, 0));
        }
        // --- erasure locator Γ(x) = Π (1 + X_i·x), X_i = α^(203 − p_i)
        let mut gamma = [0u8; 17];
        gamma[0] = 1;
        for (k, &p) in erasures.iter().enumerate() {
            let x = self.pow_a(RS_N - 1 - p);
            for i in (1..=k + 1).rev() {
                gamma[i] ^= self.mul(x, gamma[i - 1]);
            }
        }
        // --- Berlekamp-Massey, starting with Λ = B = Γ and L = ρ
        let mut lambda = gamma;
        let mut b = gamma;
        let mut l = rho; // degree of Λ: erasures + errors found so far
        let mut m = 1usize; // steps since b was last updated
        let mut bb = 1u8; // discrepancy when b was last updated
        for n in rho..16 {
            // discrepancy d = Σ Λ_i S_{n−i}
            let mut d = 0u8;
            for i in 0..=n.min(16) {
                d ^= self.mul(lambda[i], s[n - i]);
            }
            if d == 0 {
                m += 1;
                continue;
            }
            let t = lambda;
            let coef = self.div(d, bb);
            for i in 0..17 - m {
                lambda[i + m] ^= self.mul(coef, b[i]);
            }
            if 2 * l <= n + rho {
                l = n + 1 + rho - l;
                b = t;
                bb = d;
                m = 1;
            } else {
                m += 1;
            }
        }
        if l < rho || 2 * (l - rho) + rho > 16 {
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
        // --- Forney. Ω(x) = S(x)·Λ(x) mod x^16; with first consecutive root α^0 the value is
        // e = X · Ω(X⁻¹) / Λ'(X⁻¹).
        let mut omega = [0u8; 16];
        for (i, o) in omega.iter_mut().enumerate() {
            let mut v = 0u8;
            for j in 0..=i.min(l) {
                v ^= self.mul(lambda[j], s[i - j]);
            }
            *o = v;
        }
        let mut fixes = Vec::with_capacity(l);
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
            fixes.push((p, self.mul(x, self.div(om, dl))));
        }
        let saved: Vec<(usize, u8)> = fixes.iter().map(|&(p, _)| (p, cw[p])).collect();
        for &(p, v) in &fixes {
            cw[p] ^= v;
        }
        // make sure the result is really a codeword
        if !self.check(cw) {
            for (p, v) in saved {
                cw[p] = v;
            }
            return None;
        }
        let changed = fixes.iter().filter(|f| f.1 != 0).count();
        let errors = positions.iter().filter(|p| !erasures.contains(p)).count();
        Some((changed, errors))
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

    /// The inverse of [`Mapper::symbols`] for one symbol: the grid point that carries the
    /// m-bit `value`, given the quadrant (0…3, as in `symbols`) of the symbol before it.
    /// Returns the point and its quadrant.
    pub fn point_of(&self, value: u8, q_prev: u8) -> (Decision, u8) {
        let msb = value >> (self.m - 2);
        let step = self.diff.iter().position(|&d| d == msb).unwrap_or(0) as u8;
        let q = (q_prev + step) & 3;
        let low = value & ((1u8 << (self.m - 2)) - 1);
        let idx = self.lut.iter().position(|&v| v == low).unwrap_or(0);
        let a = 2 * (idx / self.half) as i32 + 1;
        let b = 2 * (idx % self.half) as i32 + 1;
        // undo "bring the point back into quadrant 1"
        let (x, y) = if self.map.mirror {
            match q {
                0 => (a, b),
                1 => (-a, b),
                2 => (-a, -b),
                _ => (a, -b),
            }
        } else {
            match q {
                0 => (a, b),
                1 => (-b, a),
                2 => (-a, -b),
                _ => (b, -a),
            }
        };
        let y = if self.map.conj { -y } else { y };
        (Decision { x: x as i8, y: y as i8, q: 255 }, q)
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

/// Reliability of each symbol value from [`Mapper::symbols`] (same length and order): the
/// decision's own reliability, and for the two differential MSBs also that of the previous
/// symbol when it sat next to an axis (a quadrant mistake there flips this symbol's MSBs).
pub fn symbol_reliability(dec: &[Decision], out: &mut Vec<u8>) {
    out.clear();
    out.reserve(dec.len());
    let mut prev = 255u8;
    for d in dec {
        out.push(d.q.min(prev));
        prev = if d.x.abs() == 1 || d.y.abs() == 1 { d.q } else { 255 };
    }
}

/// Byte reliabilities for [`pack_bytes`] output: each byte gets the lowest reliability of the
/// symbols it holds bits of.
pub fn pack_reliability(rel: &[u8], m: u32, phase: usize, out: &mut Vec<u8>) {
    out.clear();
    if m == 8 {
        out.extend_from_slice(&rel[phase.min(rel.len())..]);
        return;
    }
    let mut nbits = 0;
    let mut cur = 255u8;
    for &r in &rel[phase.min(rel.len())..] {
        cur = cur.min(r);
        nbits += m;
        if nbits >= 8 {
            nbits -= 8;
            out.push(cur);
            // the symbol's remaining bits start the next byte
            cur = if nbits > 0 { r } else { 255 };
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
    /// of `corrected`: codewords only saved by erasure decoding (beyond 8 byte errors)
    pub by_erasures: usize,
}

/// Decodes all the decisions with a known mapping into TS packets (188 bytes, sync 0x47).
/// Packets RS could not correct are returned too, with the transport_error_indicator set,
/// which is what a real demodulator does; the TS parser skips them.
pub fn decode_ts(order: u32, map: Mapping, dec: &[Decision], rs: &Rs) -> (Vec<[u8; RS_K]>, FecStats) {
    decode_ts_known(order, map, dec, rs, None)
}

/// [`decode_ts`] that can also hand back what the corrected codewords say was sent: for each
/// decision, the transmitted grid point, or None where its codeword failed (or for 16/64-QAM,
/// where bytes and symbols don't line up; only 256-QAM is done).
pub fn decode_ts_known(
    order: u32,
    map: Mapping,
    dec: &[Decision],
    rs: &Rs,
    mut known: Option<&mut Vec<Option<Decision>>>,
) -> (Vec<[u8; RS_K]>, FecStats) {
    // known byte values in received (interleaved) stream order; byte b is symbol b + 1
    let mut known_bytes: Vec<i16> = Vec::new();
    let m = bits_per_symbol(order);
    let mut sym = Vec::new();
    let mut bytes = Vec::new();
    Mapper::new(order, map).symbols(dec, &mut sym);
    // the first symbol of `dec` has a wrong differential reference: drop it
    pack_bytes(&sym[1.min(sym.len())..], m, map.phase as usize, &mut bytes);
    // Erasure decoding (see `Rs::decode_erasures`) is off by default: once the data-aided
    // second pass runs (`analyse`) it no longer saves packets but doubles the decoding time.
    // CATV_ERASE=1 turns it on.
    let use_erasures = crate::catv::qam::knob("ERASE", 0.0) > 0.5;
    let diag = std::env::var_os("CATV_DIAG").is_some();
    // byte reliabilities: only needed for erasures and the diagnostics
    let mut rel = Vec::new();
    if use_erasures || diag {
        let mut rel_sym = Vec::new();
        symbol_reliability(dec, &mut rel_sym);
        pack_reliability(&rel_sym[1.min(rel_sym.len())..], m, map.phase as usize, &mut rel);
    }
    let mut cw_rel = [0u8; RS_N];
    let mut rank_hist = [0usize; 26];
    let mut err_hist = [0usize; 17];
    let mut order_buf: Vec<usize> = Vec::with_capacity(RS_N);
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
        let raw = cw;
        let mut res = rs.decode(&mut cw);
        if diag && matches!(res, Some(n) if n > 0) {
            // where did the corrected bytes rank in the reliability order?
            let mut r = [0u8; RS_N];
            for (i, v) in r.iter_mut().enumerate() {
                *v = deint_byte(&rel, off, start + i);
            }
            let mut idx: Vec<usize> = (0..RS_N).collect();
            idx.sort_by_key(|&i| r[i]);
            for i in 0..RS_N {
                if raw[i] != cw[i] {
                    let rank = idx.iter().position(|&j| j == i).unwrap();
                    rank_hist[(rank / 8).min(25)] += 1;
                }
            }
            err_hist[res.unwrap().min(16)] += 1;
        }
        if res.is_none() && use_erasures {
            // More than 8 byte errors. Erase the least reliable bytes and try again, with a
            // decreasing number of erasures. Keep two check bytes in reserve (2ν + ρ ≤ 14) so
            // a wrong "correction" is still caught, and the result must start with a sync byte.
            for (i, r) in cw_rel.iter_mut().enumerate() {
                *r = deint_byte(&rel, off, start + i);
            }
            order_buf.clear();
            order_buf.extend(0..RS_N);
            order_buf.sort_by_key(|&i| cw_rel[i]);
            let keep = crate::catv::qam::knob("EKEEP", 2.0) as usize;
            for rho in (1..=16usize).rev() {
                let mut trial = cw;
                if let Some((n, nu)) = rs.decode_erasures(&mut trial, &order_buf[..rho]) {
                    let sure = 2 * nu + rho <= 14 || (nu == 0 && n + keep <= rho);
                    if sure && (trial[0] == 0x47 || trial[0] == 0xB8) {
                        cw = trial;
                        stats.by_erasures += 1;
                        res = Some(n.max(1));
                        break;
                    }
                }
            }
        }
        if res.is_some() && known.is_some() && order == 256 {
            if known_bytes.is_empty() {
                known_bytes = vec![-1; bytes.len()];
            }
            // put the corrected bytes back where the interleaver had them
            for (i, &c) in cw.iter().enumerate() {
                let k = start + i;
                let j = (k - off) % IL_I;
                known_bytes[k - (IL_I - 1 - j) * IL_M * IL_I] = c as i16;
            }
        }
        let ok = match res {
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
    if let Some(kn) = known.as_deref_mut() {
        kn.clear();
        kn.resize(dec.len(), None);
        if !known_bytes.is_empty() {
            let mapper = Mapper::new(order, map);
            let quad = |d: &Decision| -> u8 {
                let y = if map.conj { -(d.y as i32) } else { d.y as i32 };
                match (d.x < 0, y < 0) {
                    (false, false) => 0,
                    (true, false) => 1,
                    (true, true) => 2,
                    (false, true) => 3,
                }
            };
            // the quadrant of the previous symbol: the reconstructed one if that was known,
            // else the decision's
            let mut q_prev = quad(&dec[0]);
            for (b, &v) in known_bytes.iter().enumerate() {
                let k = b + 1;
                if k >= dec.len() {
                    break;
                }
                if v >= 0 {
                    let (d, q) = mapper.point_of(v as u8, q_prev);
                    kn[k] = Some(d);
                    q_prev = q;
                } else {
                    q_prev = quad(&dec[k]);
                }
            }
        }
    }
    if diag {
        println!("diag: byte errors per corrected codeword {err_hist:?}");
        println!("diag: reliability rank of corrected bytes, per 8 ranks {rank_hist:?}");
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
    fn rs_errors_and_erasures() {
        let rs = Rs::new();
        let msg: Vec<u8> = (0..188).map(|i| (i * 53 + 7) as u8).collect();
        let cw = rs.encode(&msg);
        // (ρ erasures, ν errors elsewhere) with 2ν + ρ ≤ 16
        for (rho, nu) in [(16, 0), (14, 1), (10, 3), (6, 5), (2, 7), (4, 0)] {
            let mut bad = cw.clone();
            let eras: Vec<usize> = (0..rho).map(|k| (k * 11 + 3) % 204).collect();
            for (k, &p) in eras.iter().enumerate() {
                // some erased positions are actually right
                if k % 3 != 0 {
                    bad[p] ^= 0x33 + k as u8;
                }
            }
            let mut placed = 0;
            let mut p = 100;
            while placed < nu {
                if !eras.contains(&p) {
                    bad[p] ^= 0xC5;
                    placed += 1;
                }
                p += 7;
            }
            let r = rs.decode_erasures(&mut bad, &eras);
            assert!(r.is_some(), "rho {rho} nu {nu}");
            assert_eq!(r.unwrap().1, nu, "rho {rho} nu {nu}");
            assert_eq!(bad, cw, "rho {rho} nu {nu}");
        }
        // 12 errors and no erasures: plain decoding gives up, and leaves the word as it was
        let mut bad = cw.clone();
        for k in 0..12 {
            bad[k * 15 + 1] ^= 0x77;
        }
        let before = bad.clone();
        if rs.decode(&mut bad).is_none() {
            assert_eq!(bad, before);
        }
    }

    #[test]
    fn point_of_inverts_symbols() {
        let map = Mapping { diff_alt: true, interleave: true, ..Default::default() };
        let mapper = Mapper::new(256, map);
        // a run of points; their symbol values, mapped back, give the points again
        let pts: Vec<Decision> = (0..200)
            .map(|i| Decision { x: (((i * 7) % 16) * 2 - 15) as i8, y: (((i * 11 + 3) % 16) * 2 - 15) as i8, q: 0 })
            .collect();
        let mut sym = Vec::new();
        mapper.symbols(&pts, &mut sym);
        let quad = |d: &Decision| match (d.x < 0, d.y < 0) {
            (false, false) => 0u8,
            (true, false) => 1,
            (true, true) => 2,
            (false, true) => 3,
        };
        for k in 1..pts.len() {
            let (d, _) = mapper.point_of(sym[k], quad(&pts[k - 1]));
            assert_eq!(d, pts[k], "symbol {k}");
        }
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
