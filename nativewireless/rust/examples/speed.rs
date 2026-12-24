//! How long the decoders need for a recording, as a share of the time it took to receive it.
//! Pure Rust, so it also runs on a phone without the app:
//!
//! ```text
//! rustup target add aarch64-unknown-linux-musl
//! CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER=rust-lld \
//!   cargo build --release --example speed --target aarch64-unknown-linux-musl
//! adb push target/aarch64-unknown-linux-musl/release/examples/speed /data/local/tmp/
//! adb shell /data/local/tmp/speed wifi /data/local/tmp/recording.cs8
//! ```
use rfa_wireless::{C32, ble::BleReceiver, btclassic::ClassicReceiver, wifi::WifiReceiver};
use std::time::Instant;

const BLOCK: usize = 131_072;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let [mode, file, ..] = &a[..] else {
        eprintln!("speed wifi|wifi5|ble37|ble38|ble39|classic recording.cs8 (20 MS/s)");
        std::process::exit(2);
    };
    let raw = std::fs::read(file).expect("recording");
    let x: Vec<C32> = raw
        .chunks_exact(2)
        .map(|c| C32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
        .collect();
    let mut found = 0;
    let mut run: Box<dyn FnMut(&[C32]) -> usize> = match mode.as_str() {
        "wifi" | "wifi5" => {
            let mut rx = WifiReceiver::new(if mode == "wifi5" { 5.0 } else { 8.0 });
            let mut out = Vec::new();
            Box::new(move |b| {
                out.clear();
                rx.process(b, &mut out);
                out.len()
            })
        }
        "classic" => {
            let mut rx = ClassicReceiver::new();
            let mut out = Vec::new();
            Box::new(move |b| {
                out.clear();
                rx.process(b, &mut out);
                out.len()
            })
        }
        m => {
            let ch = m.trim_start_matches("ble").parse().expect("ble37, ble38 or ble39");
            let mut rx = BleReceiver::new(ch);
            let mut out = Vec::new();
            Box::new(move |b| {
                out.clear();
                rx.process(b, &mut out);
                out.iter().filter(|p| p.crc_ok).count()
            })
        }
    };
    let mut times: Vec<f64> = x
        .chunks(BLOCK)
        .map(|b| {
            let t = Instant::now();
            found += run(b);
            t.elapsed().as_secs_f64()
        })
        .collect();
    let signal = x.len() as f64 / 20e6;
    let total: f64 = times.iter().sum();
    times.sort_by(f64::total_cmp);
    println!(
        "{mode}: {found} packets in {signal:.1} s; load {:.0} %, slowest block {:.1} ms of 6.6 ms",
        100.0 * total / signal,
        1e3 * times.last().unwrap_or(&0.0)
    );
}
