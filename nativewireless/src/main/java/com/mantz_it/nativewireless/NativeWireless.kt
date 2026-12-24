package com.mantz_it.nativewireless

import android.util.Log
import androidx.annotation.Keep

/**
 * <h1>RF Analyzer - native Wi-Fi and Bluetooth decoders</h1>
 *
 * JNI front of rust/ (the decoders shared with the Windows app; the other side is
 * rust/src/android.rs). Feed 20 Msps samples with [feed], tune the radio to [tuneFrequency]
 * (which steps through the channels while scanning) and read the [tables] as JSON. Decoding runs
 * on a thread of its own.
 *
 * Calls may come from any thread, but none may follow or overlap [close].
 *
 * Part of Richard's personal RF Analyzer fork. License: GPL-2.0-or-later.
 */
@Keep
class NativeWireless(paramsJson: String) : AutoCloseable {
    private var handle = nativeOpen(paramsJson)

    fun setParams(json: String) = nativeSetParams(handle, json)

    /** Clears the tables and counters. */
    fun reset() = nativeReset(handle)

    /** The first [count] floats of [iq] (I and Q in turn), received at [centerHz]. Doesn't wait for the decoder. */
    fun feed(iq: FloatArray, count: Int, centerHz: Long, sampleRate: Int) = nativeFeed(handle, iq, count, centerHz, sampleRate)

    /** The centre frequency the radio should be on now. */
    fun tuneFrequency(): Long = nativeTuneFrequency(handle)

    /** The tables, or null if they didn't change since the last call (they do 4 times a second). */
    fun tables(): String? = nativeTables(handle)

    override fun close() {
        if (handle != 0L) nativeClose(handle)
        handle = 0
    }

    companion object {
        /** Whether the library is there: it is built for 64-bit ARM only. */
        val isAvailable: Boolean by lazy {
            try {
                System.loadLibrary("rfa_wireless")
                true
            } catch (e: UnsatisfiedLinkError) {
                Log.i("NativeWireless", "no Wi-Fi/Bluetooth decoders on this device: ${e.message}")
                false
            }
        }

        @JvmStatic private external fun nativeOpen(params: String): Long
        @JvmStatic private external fun nativeClose(handle: Long)
        @JvmStatic private external fun nativeSetParams(handle: Long, params: String)
        @JvmStatic private external fun nativeReset(handle: Long)
        @JvmStatic private external fun nativeFeed(handle: Long, iq: FloatArray, count: Int, center: Long, rate: Int)
        @JvmStatic private external fun nativeTuneFrequency(handle: Long): Long
        @JvmStatic private external fun nativeTables(handle: Long): String?
    }
}
