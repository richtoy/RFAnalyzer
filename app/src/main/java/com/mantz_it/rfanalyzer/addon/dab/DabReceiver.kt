package com.mantz_it.rfanalyzer.addon.dab

import com.mantz_it.rfanalyzer.database.GlobalPerformanceData
import java.util.Locale
import android.util.Log
import com.mantz_it.nativedab.NativeDab

/**
 * <h1>RF Analyzer - DAB receiver</h1>
 *
 * Module:      DabReceiver.kt
 * Description: Drives the native DAB/DAB+ receiver (nativedab) from the Demodulator thread: pushes
 *              the 2.048 Msps channel samples, folds its events into [LocalDab]'s state, plays the
 *              selected service and paces its audio by the input sample clock (DAB delivers audio in
 *              bursts of 24-120 ms frames). Restarts the receiver when the channel moves.
 *
 * Not thread-safe: all calls on the Demodulator thread, except [release] (synchronized).
 *
 * Part of Richard's personal RF Analyzer fork.
 * License: http://www.gnu.org/licenses/gpl.html GPL version 2 or higher
 */
class DabReceiver {
    companion object {
        private const val TAG = "DabReceiver"
        const val INPUT_RATE = 2_048_000
        private const val FIFO_FRAMES = 48_000 * 2         // 2 s at 48 kHz
        private const val PREBUFFER_MS = 300
        private const val STATUS_INTERVAL_MS = 500L
    }

    private var handle = 0L
    private var state = DabState()
    private var lastStatusMs = 0L
    private var tuneTimeMs = 0L
    private var lastDescribeMs = 0L
    private var handledRequest = -1
    private var pendingSid = -1L
    private var lastSelectAttemptMs = 0L
    private var firstServiceMs = 0L
    private var guardSetMs = 0L
    private var playedMs = 0L
    private var lastSelectionTickMs = 0L
    private var inputCount = 0L
    private var inputPower = 0.0
    private var inputPowerN = 0L
    private var gaps = 0
    private var lastPacketEndMs = 0L
    private var audioInFrames = 0L
    private var audioOutFrames = 0L
    // for the log file: the samples since [countStartNs], against the time that took
    private var countStartNs = 0L
    private var countedSamples = 0L
    private var lastLogMs = 0L
    private var pauses = 0

    // audio
    private val pcm = ShortArray(16_384)
    private val fifoL = FloatArray(FIFO_FRAMES)
    private val fifoR = FloatArray(FIFO_FRAMES)
    private var fifoRead = 0
    private var fifoWrite = 0
    private var fifoCount = 0
    private var playing = false
    private var audioRate = 48_000
    private var owedFrames = 0.0
    private val constellation = FloatArray(2 * 1536)

    val outputRate: Int get() = audioRate

    @Synchronized
    private fun ensureStarted(): Boolean {
        if (handle != 0L) return true
        return try {
            handle = NativeDab.nativeCreate()
            NativeDab.nativeStart(handle)
            Log.i(TAG, "native receiver started")
            true
        } catch (e: Throwable) {
            Log.e(TAG, "native receiver unavailable: ${e.message}")
            handle = 0L
            false
        }
    }

    @Synchronized
    fun release() {
        if (handle == 0L) return
        val h = handle
        handle = 0L
        try {
            NativeDab.nativeStop(h)
            NativeDab.nativeDestroy(h)
        } catch (e: Throwable) {
            Log.w(TAG, "release: ${e.message}")
        }
        state = DabState()
        LocalDab.publish(state)
        clearAudio()
        if (guardSetMs > 0) { LocalDab.clearPlayingGuard(); guardSetMs = 0 }
        Log.i(TAG, "native receiver released")
    }

    @Synchronized
    private fun recreateNative(): Boolean {
        val h = handle
        handle = 0L
        try {
            NativeDab.nativeStop(h)
            NativeDab.nativeDestroy(h)
        } catch (e: Throwable) {
            Log.w(TAG, "recreate: ${e.message}")
        }
        Log.i(TAG, "new channel: native receiver recreated")
        return ensureStarted()
    }

    private fun clearAudio() {
        fifoRead = 0; fifoWrite = 0; fifoCount = 0; playing = false; owedFrames = 0.0
    }

    /** Feeds one packet of channel samples (centred on [frequencyHz]); [rate] must be 2.048 Msps. */
    @Synchronized
    fun process(re: FloatArray, im: FloatArray, n: Int, rate: Int, frequencyHz: Long) {
        if (n <= 0 || rate != INPUT_RATE) return
        if (!ensureStarted()) return
        val now = System.currentTimeMillis()
        if (kotlin.math.abs(frequencyHz - state.frequencyHz) > 100_000 || !state.active) {
            // A new channel gets a fresh native receiver, as a stop/start of the source does:
            // nativeReset() kept MSC/audio state from the old ensemble and left it silent.
            if (state.active && !recreateNative()) return
            state = DabState(active = true, frequencyHz = frequencyHz)
            tuneTimeMs = now
            countStartNs = 0L; countedSamples = 0L; pauses = 0
            pendingSid = -1; firstServiceMs = 0; handledRequest = LocalDab.requestSerial
            LocalDab.slide = null
            clearAudio()
            LocalDab.publish(state)
        } else if (frequencyHz != state.frequencyHz) {
            state = state.copy(frequencyHz = frequencyHz)
        }

        inputCount += n
        if (countStartNs == 0L) countStartNs = System.nanoTime() else countedSamples += n
        var p = 0.0
        var i = 0
        while (i < n) { p += re[i] * re[i] + im[i] * im[i]; i += 16 }
        inputPower += p; inputPowerN += (n + 15) / 16
        val dropped = NativeDab.nativePush(handle, re, im, n)
        if (dropped > 0) Log.d(TAG, "process: receiver behind, dropped $dropped samples")

        // events
        var changed = false
        NativeDab.nativePollEvents(handle)?.let { bytes ->
            state = DabEvents.apply(state, String(bytes, Charsets.UTF_8), now)
            changed = true
        }
        NativeDab.nativeTakeSlide(handle)?.let { bytes ->
            LocalDab.slide = bytes
            state = state.copy(slideSerial = state.slideSerial + 1)
            changed = true
        }

        handleSelection(now)
        pullAudio()
        owedFrames = minOf(owedFrames + n.toDouble() * audioRate / INPUT_RATE, audioRate.toDouble())

        if (now - lastStatusMs >= STATUS_INTERVAL_MS) {
            if (now - lastDescribeMs >= 1000) {
                lastDescribeMs = now
                for (svc in state.services) if (!svc.described) NativeDab.nativeDescribeService(handle, svc.sid.toInt())
            }
            if (LocalDab.constellationWanted) {
                val k = NativeDab.nativePollConstellation(handle, constellation)
                if (k > 0) LocalDab.publishConstellation(constellation.copyOf(2 * k))
            }
            val dt = (now - lastStatusMs).coerceAtLeast(1)
            val rateNow = (inputCount * 1000 / dt).toInt()
            val level = if (inputPowerN > 0) (10 * kotlin.math.log10(inputPower / inputPowerN + 1e-12)).toFloat() else -120f
            if (!state.sync) Log.d(TAG, "status: no sync, input $rateNow S/s, level %.1f dBFS, dropped ${NativeDab.nativeDroppedSamples(handle)}".format(level))
            inputCount = 0; inputPower = 0.0; inputPowerN = 0
            val audioIn = (audioInFrames * 1000 / dt).toInt()
            val audioOut = (audioOutFrames * 1000 / dt).toInt()
            audioInFrames = 0; audioOutFrames = 0
            if (state.selectedSid >= 0) Log.d(TAG, "status: audio in $audioIn/s out $audioOut/s, buffered $fifoCount frames at $audioRate Hz, playing=$playing")
            state = state.copy(
                audioInPerSec = audioIn,
                audioOutPerSec = audioOut,
                inputRate = rateNow,
                inputLevelDb = level,
                audioRate = audioRate,
                audioBufferedMs = fifoCount * 1000 / audioRate.coerceAtLeast(1),
                droppedSamples = NativeDab.nativeDroppedSamples(handle).toLong() and 0xFFFFFFFFL,
                secondsSinceTune = ((now - tuneTimeMs) / 1000).toInt(),
            )
            lastStatusMs = now
            changed = true
            if (now - lastLogMs >= 1000) { lastLogMs = now; logStatus() }
        }
        if (changed) LocalDab.publish(state)
    }

    /** One line per second in files/dab_log.txt: reception, lost samples and audio side by side. */
    private fun logStatus() {
        val missingMs = (System.nanoTime() - countStartNs) / 1_000_000 - countedSamples * 1000 / INPUT_RATE
        val q = state.quality
        val stalls = GlobalPerformanceData.getAllCounters()
        LocalDab.log("%s sync %s SNR %d FIC %d%% | frames %d RS %d AAC %d | level %.1f dBFS | behind %d ms, dropped %d, stalls %d (%d ms), queue drops %d | %s buffer %d ms, pauses %d".format(Locale.US,
            state.channel?.name ?: "-", if (state.sync) "yes" else "no", state.snrDb, q.ficPercent, q.framePercent, q.rsPercent, q.aacPercent,
            state.inputLevelDb, missingMs, state.droppedSamples, stalls["source.bufferStalls"] ?: 0, stalls["source.bufferStallMs"] ?: 0,
            stalls["scheduler.demodQueueDrops"] ?: 0, state.selectedService?.label ?: "-", state.audioBufferedMs, pauses))
    }

    /** User requests first; else the ensemble's remembered service; else the first audio service after a few seconds. */
    private fun handleSelection(now: Long) {
        if (LocalDab.requestSerial != handledRequest) {
            handledRequest = LocalDab.requestSerial
            pendingSid = LocalDab.requestedSid
            lastSelectAttemptMs = 0
        }
        if (state.services.isNotEmpty() && firstServiceMs == 0L) firstServiceMs = now
        // After a crash while playing, nothing starts by itself (a crash loop otherwise): the user picks a station.
        if (pendingSid < 0 && state.selectedSid < 0 && firstServiceMs > 0 && LocalDab.crashedSid < 0) {
            val remembered = LocalDab.rememberedSid(state)
            pendingSid = when {
                // only once the receiver is synced and has read the service's subchannel (FIG 0/1, 0/2)
                !state.sync -> -1
                remembered >= 0 && !LocalDab.isSuspect(remembered) && state.services.any { it.sid == remembered && it.described } -> remembered
                now - firstServiceMs > 4000 -> state.services.firstOrNull { it.isAudio == true && !LocalDab.isSuspect(it.sid) }?.sid ?: -1
                else -> -1
            }
        }
        if (pendingSid >= 0 && pendingSid != state.selectedSid && now - lastSelectAttemptMs >= 1000) {
            lastSelectAttemptMs = now
            LocalDab.guardPlaying(pendingSid)
            guardSetMs = now
            playedMs = 0
            if (NativeDab.nativeSelectServiceBySid(handle, pendingSid.toInt())) {
                val svc = state.services.firstOrNull { it.sid == pendingSid }
                Log.i(TAG, "selected service %04X %s: %s %d kbps, %s, subch %d, CU %d+%d".format(pendingSid, svc?.label ?: "?",
                    svc?.codec ?: "?", svc?.bitrateKbps ?: 0, svc?.protection ?: "?", svc?.subchId ?: -1, svc?.startCu ?: -1, svc?.lengthCu ?: 0))
                clearAudio()
                state = state.copy(selectedSid = pendingSid)
                pendingSid = -1
            }
        } else if (pendingSid == state.selectedSid) {
            pendingSid = -1
        }
        // Audio has played for 10 s without a crash (the crashes came within a second): the service is fine.
        // Not 30 s: closing the app soon after picking a station would otherwise mark it as crashed.
        if (playing) playedMs += (now - lastSelectionTickMs).coerceIn(0, 1000)
        lastSelectionTickMs = now
        if (guardSetMs > 0 && playedMs > 10_000 && state.selectedSid >= 0) { LocalDab.clearPlayingGuard(state.selectedSid); guardSetMs = 0 }
    }

    private fun pullAudio() {
        while (true) {
            val k = NativeDab.nativePollAudio(handle, pcm)
            if (k <= 0) break
            val rate = NativeDab.nativeAudioRate(handle)
            if (rate > 0 && rate != audioRate) { audioRate = rate; clearAudio() }
            audioInFrames += k / 2
            var i = 0
            while (i + 1 < k) {
                if (fifoCount == FIFO_FRAMES) { fifoRead = (fifoRead + 1) % FIFO_FRAMES; fifoCount-- }
                fifoL[fifoWrite] = pcm[i] / 32768f
                fifoR[fifoWrite] = pcm[i + 1] / 32768f
                fifoWrite = (fifoWrite + 1) % FIFO_FRAMES
                fifoCount++
                i += 2
            }
            if (k < pcm.size) break
        }
    }

    /**
     * Writes the audio due for the input consumed so far (pacing by the sample clock), nudged
     * towards [PREBUFFER_MS] of buffered audio. Returns the number of frames written.
     */
    @Synchronized
    fun pollAudio(outL: FloatArray, outR: FloatArray, capacity: Int): Int {
        val target = audioRate * PREBUFFER_MS / 1000
        if (!playing) {
            if (fifoCount < target) { owedFrames = 0.0; return 0 }
            playing = true
            owedFrames = 0.0
        }
        if (fifoCount == 0) { playing = false; pauses++; return 0 }
        val nudge = when {
            fifoCount > 2 * target -> 1.02
            fifoCount < target / 2 -> 0.98
            else -> 1.0
        }
        val due = (owedFrames * nudge).toInt()
        val k = minOf(due, fifoCount, capacity)
        if (k <= 0) return 0
        owedFrames -= k / nudge
        for (i in 0 until k) {
            outL[i] = fifoL[fifoRead]; outR[i] = fifoR[fifoRead]
            fifoRead = (fifoRead + 1) % FIFO_FRAMES
        }
        fifoCount -= k
        audioOutFrames += k
        return k
    }
}
