//! The Android app's way in: the native methods of `NativeWireless.kt`.
//!
//! A handle is a `Box<Mutex<Session>>` as a number: samples come from the scheduler thread, all
//! other calls from the app's scan loop. The Kotlin side guarantees that no call follows or
//! overlaps `nativeClose`.

use crate::session::{Session, params_from_json};
use jni::JNIEnv;
use jni::objects::{JClass, JFloatArray, JString, ReleaseMode};
use jni::sys::{jint, jlong, jstring};
use parking_lot::Mutex;

type Handle = Mutex<Session>;

/// # Safety
/// `h` must come from `nativeOpen` and not have been closed.
unsafe fn session<'a>(h: jlong) -> &'a Handle {
    unsafe { &*(h as *const Handle) }
}

fn text(env: &mut JNIEnv, s: &JString) -> String {
    env.get_string(s).map(|s| s.into()).unwrap_or_default()
}

#[unsafe(no_mangle)]
extern "system" fn Java_com_mantz_1it_nativewireless_NativeWireless_nativeOpen(
    mut env: JNIEnv,
    _: JClass,
    params: JString,
) -> jlong {
    let p = params_from_json(&text(&mut env, &params));
    Box::into_raw(Box::new(Mutex::new(Session::new(p)))) as jlong
}

#[unsafe(no_mangle)]
extern "system" fn Java_com_mantz_1it_nativewireless_NativeWireless_nativeClose(
    _: JNIEnv,
    _: JClass,
    h: jlong,
) {
    drop(unsafe { Box::from_raw(h as *mut Handle) });
}

#[unsafe(no_mangle)]
extern "system" fn Java_com_mantz_1it_nativewireless_NativeWireless_nativeSetParams(
    mut env: JNIEnv,
    _: JClass,
    h: jlong,
    params: JString,
) {
    let p = params_from_json(&text(&mut env, &params));
    unsafe { session(h) }.lock().set_params(p);
}

#[unsafe(no_mangle)]
extern "system" fn Java_com_mantz_1it_nativewireless_NativeWireless_nativeReset(
    _: JNIEnv,
    _: JClass,
    h: jlong,
) {
    unsafe { session(h) }.lock().reset();
}

/// `count` floats of `iq` (interleaved), received at `center` Hz.
#[unsafe(no_mangle)]
extern "system" fn Java_com_mantz_1it_nativewireless_NativeWireless_nativeFeed(
    mut env: JNIEnv,
    _: JClass,
    h: jlong,
    iq: JFloatArray,
    count: jint,
    center: jlong,
    rate: jint,
) {
    let s = unsafe { session(h) }.lock();
    // no JNI calls and nothing that waits for the Java side while the array is held
    if let Ok(a) = unsafe { env.get_array_elements_critical(&iq, ReleaseMode::NoCopyBack) } {
        let n = (count.max(0) as usize).min(a.len());
        s.feed(&a[..n], center as u64, rate as u32);
    }
}

#[unsafe(no_mangle)]
extern "system" fn Java_com_mantz_1it_nativewireless_NativeWireless_nativeTuneFrequency(
    _: JNIEnv,
    _: JClass,
    h: jlong,
) -> jlong {
    unsafe { session(h) }.lock().tune_freq() as jlong
}

/// The new tables as JSON, or null if nothing changed since the last call.
#[unsafe(no_mangle)]
extern "system" fn Java_com_mantz_1it_nativewireless_NativeWireless_nativeTables(
    env: JNIEnv,
    _: JClass,
    h: jlong,
) -> jstring {
    let t = unsafe { session(h) }.lock().tables();
    t.and_then(|t| env.new_string(t).ok())
        .map_or(std::ptr::null_mut(), |s| s.into_raw())
}
