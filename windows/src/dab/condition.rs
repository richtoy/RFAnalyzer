//! Tests of the carrier removal and channel filter in front of the DAB decoder. The code itself is
//! shared with the Android app: nativedab's dab_conditioner.cpp.

use crate::dsp::C32;
use std::ffi::{c_int, c_void};

const RATE: f64 = 2_048_000.0;

unsafe extern "C" {
    fn rfa_cond_create() -> *mut c_void;
    fn rfa_cond_destroy(h: *mut c_void);
    fn rfa_cond_process(h: *mut c_void, iq: *mut f32, n: c_int);
    fn rfa_cond_carriers(h: *mut c_void, out: *mut f64, max: c_int) -> c_int;
}

struct Conditioner(*mut c_void);

impl Conditioner {
    fn new() -> Self {
        Self(unsafe { rfa_cond_create() })
    }
    fn process(&mut self, x: &[C32]) -> Vec<C32> {
        let mut y = x.to_vec();
        // C32 is two f32s: the C side sees interleaved I and Q
        unsafe { rfa_cond_process(self.0, y.as_mut_ptr() as *mut f32, y.len() as c_int) };
        y
    }
    /// Carriers being removed (Hz from the block centre).
    fn carriers(&self) -> Vec<f64> {
        let mut f = vec![0.0; 16];
        let k = unsafe { rfa_cond_carriers(self.0, f.as_mut_ptr(), 16) };
        f.truncate(k as usize);
        f
    }
}

impl Drop for Conditioner {
    fn drop(&mut self) {
        unsafe { rfa_cond_destroy(self.0) }
    }
}

/// Noise in the block with the DAB frame's silent null symbol (2656 of 196608 samples).
fn frames(n: usize, carrier: Option<(f64, f32)>) -> Vec<C32> {
    let mut seed = 1u32;
    let mut rnd = || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed as f32 / u32::MAX as f32 - 0.5
    };
    (0..n)
        .map(|i| {
            let on = if i % 196_608 < 2656 { 0.0 } else { 0.1 };
            let mut s = C32::new(rnd(), rnd()) * on;
            if let Some((f, a)) = carrier {
                let p = std::f64::consts::TAU * f * i as f64 / RATE;
                s += C32::new(p.cos() as f32, p.sin() as f32) * a;
            }
            s
        })
        .collect()
}
/// Mean level inside the last null symbol over the overall mean level.
fn null_ratio(y: &[C32]) -> f32 {
    let mean = |v: &[C32]| v.iter().map(|s| s.norm()).sum::<f32>() / v.len() as f32;
    let last = (y.len() / 196_608 - 1) * 196_608;
    mean(&y[last + 300..last + 2400]) / mean(&y[last..])
}
fn run(x: &[C32]) -> (Vec<C32>, Conditioner) {
    let mut c = Conditioner::new();
    let mut all = Vec::new();
    for b in x.chunks(65_536) {
        all.extend(c.process(b));
    }
    (all, c)
}

#[test]
fn carrier_in_the_null_symbol_is_removed() {
    let x = frames(196_608 * 12, Some((-344_310.0, 0.06)));
    assert!(null_ratio(&x) > 0.6, "the test signal must show the problem");
    let (y, c) = run(&x);
    assert_eq!(y.len(), x.len());
    assert_eq!(c.carriers().len(), 1);
    assert!((c.carriers()[0] + 344_310.0).abs() < 5.0, "{:?}", c.carriers());
    assert!(null_ratio(&y) < 0.15, "{}", null_ratio(&y));
}

#[test]
fn clean_ensemble_gets_no_notches() {
    let (y, c) = run(&frames(196_608 * 12, None));
    assert!(c.carriers().is_empty(), "{:?}", c.carriers());
    assert!(null_ratio(&y) < 0.1);
}

#[test]
fn neighbour_block_is_filtered_out() {
    let tone = |f: f64| -> f32 {
        let x: Vec<C32> = (0..20_000)
            .map(|i| {
                let p = std::f64::consts::TAU * f * i as f64 / RATE;
                C32::new(p.cos() as f32, p.sin() as f32)
            })
            .collect();
        let (y, _) = run(&x);
        20.0 * y[10_000].norm().log10()
    };
    assert!(tone(768_000.0).abs() < 1.0, "{}", tone(768_000.0));
    assert!(tone(950_000.0) < -40.0, "{}", tone(950_000.0));
}
