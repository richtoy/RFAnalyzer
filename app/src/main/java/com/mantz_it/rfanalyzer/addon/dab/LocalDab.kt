package com.mantz_it.rfanalyzer.addon.dab

import java.util.Locale
import java.util.Date
import java.text.SimpleDateFormat
import java.io.File
import android.content.Context
import android.content.SharedPreferences
import android.util.Log
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.launch
import org.json.JSONArray
import org.json.JSONObject

/**
 * <h1>RF Analyzer - local DAB receiver state</h1>
 *
 * Module:      LocalDab.kt
 * Description: The bridge between the DAB screens and [DabReceiver] (which runs on the
 *              Demodulator thread): the live [DabState], the newest slide, the constellation, the
 *              user's requests (service selection) and the Band III scan. Process-wide, like the
 *              receiver. MainViewModel installs [tuner] so the screens can tune to a channel.
 *
 * Part of Richard's personal RF Analyzer fork.
 * License: http://www.gnu.org/licenses/gpl.html GPL version 2 or higher
 */
object LocalDab {
    private const val TAG = "LocalDab"
    private const val PREFS = "local_dab"

    private val _state = MutableStateFlow(DabState())
    val state: StateFlow<DabState> = _state.asStateFlow()

    /** The newest MOT slide's bytes (JPEG/PNG); the state's slideSerial says when it changed. */
    @Volatile var slide: ByteArray? = null
        internal set

    /** Constellation points (interleaved I/Q, unit magnitude) of the newest OFDM symbol batch. */
    private val _constellation = MutableStateFlow(FloatArray(0))
    val constellation: StateFlow<FloatArray> = _constellation.asStateFlow()
    @Volatile var constellationWanted = false

    private val _scan = MutableStateFlow(DabScanState())
    val scan: StateFlow<DabScanState> = _scan.asStateFlow()

    /** Tunes the receiver to a DAB channel frequency (installed by MainViewModel). */
    @Volatile var tuner: ((label: String, frequencyHz: Long) -> Unit)? = null

    // --- requests to the receiver (read on the Demodulator thread) ---
    @Volatile internal var requestedSid: Long = -1
    @Volatile internal var requestSerial = 0

    private var prefs: SharedPreferences? = null
    private var logFile: File? = null
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Main)
    private var scanJob: Job? = null

    /** The service that was being started or playing when the last session ended abruptly (a crash): not auto-played again. */
    @Volatile var crashedSid: Long = -1
        private set

    fun init(context: Context) {
        if (prefs == null) {
            prefs = context.applicationContext.getSharedPreferences(PREFS, Context.MODE_PRIVATE)
            logFile = File(context.applicationContext.filesDir, "dab_log.txt")
            // The guard stays until the service has played 10 s of audio or the user picks a station:
            // Android restarts a crashed service in a new process, which must not auto-play again.
            crashedSid = prefs?.getLong("playing_guard", -1L) ?: -1L
            if (crashedSid >= 0) {
                Log.w(TAG, "init: the last session ended while playing %04X: no auto-play".format(crashedSid))
                prefs?.edit()?.putStringSet("crashed_sids", crashedSids() + crashedSid.toString())?.commit()
            }
        }
        if (_scan.value.found.isEmpty()) _scan.value = _scan.value.copy(found = loadEnsembles())
    }

    internal fun publish(s: DabState) { _state.value = s }

    private const val LOG_LIMIT = 1_000_000L
    /** Adds a line to files/dab_log.txt (kept when logcat has long dropped it); starts over at 1 MB, keeping the last file. */
    @Synchronized
    internal fun log(line: String) {
        val f = logFile ?: return
        try {
            if (f.length() > LOG_LIMIT) f.renameTo(File(f.path + ".old"))
            f.appendText(SimpleDateFormat("MM-dd HH:mm:ss", Locale.US).format(Date()) + " " + line + "\n")
        } catch (e: Exception) {
            Log.w(TAG, "log: ${e.message}")
        }
    }
    internal fun publishConstellation(points: FloatArray) { _constellation.value = points }

    /** Plays [sid]; remembered as this ensemble's choice. */
    fun selectService(sid: Long) {
        crashedSid = -1 // the user's choice: auto-play is allowed again
        requestedSid = sid
        requestSerial++
        val s = _state.value
        prefs?.edit()?.putLong(prefKey(s), sid)?.apply()
    }

    fun tuneToChannel(channel: DabChannel) {
        tuner?.invoke("DAB ${channel.name}", channel.frequencyHz) ?: Log.w(TAG, "tuneToChannel: no tuner installed")
    }

    /** Written synchronously (commit) before the receiver starts a service, so it survives a native crash. */
    internal fun guardPlaying(sid: Long) { prefs?.edit()?.putLong("playing_guard", sid)?.commit() }
    /** The service played fine for a while: no longer suspected of crashing. */
    internal fun clearPlayingGuard(sid: Long = -1) {
        val e = prefs?.edit() ?: return
        e.remove("playing_guard")
        if (sid >= 0) e.putStringSet("crashed_sids", crashedSids() - sid.toString())
        e.apply()
    }

    /** Services that were playing when a session crashed: never started automatically. */
    internal fun crashedSids(): Set<String> = prefs?.getStringSet("crashed_sids", emptySet())?.toSet() ?: emptySet()
    internal fun isSuspect(sid: Long) = crashedSids().contains(sid.toString())

    /** The service last chosen in the ensemble ([s]'s EId, else its channel), or -1. */
    internal fun rememberedSid(s: DabState): Long = prefs?.getLong(prefKey(s), -1L) ?: -1L
    private fun prefKey(s: DabState) = if (s.ensembleId >= 0) "sid_e${s.ensembleId}" else "sid_f${s.frequencyHz / 1000}"

    // ------------------------------------------------------------------ scan

    /** Tunes through Band III and lists the ensembles found; ends on the first one found. */
    fun startScan() {
        if (scanJob?.isActive == true) return
        val channels = DabChannels.scanList
        scanJob = scope.launch {
            val found = ArrayList<DabEnsembleEntry>()
            val log = ArrayList<String>()
            val previous = _scan.value.found
            fun note(line: String) { log += line; Log.i(TAG, "scan: $line"); log("scan: $line"); _scan.value = _scan.value.copy(log = log.toList()) }
            _scan.value = DabScanState(running = true, channelCount = channels.size, found = emptyList())
            for ((i, ch) in channels.withIndex()) {
                _scan.value = _scan.value.copy(channelIndex = i, currentChannel = ch.name)
                tuneToChannel(ch)
                // wait for the receiver to be on the channel (a fresh state: syncSeen false)
                var waited = 0
                while (waited < 4000 && (_state.value.frequencyHz != ch.frequencyHz || _state.value.secondsSinceTune > 1)) { delay(100); waited += 100 }
                if (_state.value.frequencyHz != ch.frequencyHz) { note("${ch.name}: not tuned (is the analyzer running?)"); continue }
                // time sync within a few seconds, else nothing here
                waited = 0
                while (waited < 4000 && !_state.value.syncSeen) { delay(100); waited += 100 }
                if (!_state.value.syncSeen) { note("${ch.name}: no signal"); continue }
                // the ensemble label and the service list (FIG 1) take a few seconds
                waited = 0
                while (waited < 10_000 && (_state.value.ensembleLabel.isEmpty() || _state.value.services.isEmpty())) { delay(200); waited += 200 }
                if (_state.value.ensembleLabel.isEmpty() && _state.value.services.isEmpty()) {
                    note("${ch.name}: DAB signal but no ensemble info (SNR ${_state.value.snrDb} dB, FIC ${_state.value.quality.ficPercent}%)")
                    continue
                }
                delay(2500) // collect the rest of the services
                val s = _state.value
                if (s.ensembleLabel.isEmpty() && s.services.isEmpty()) { // the receiver started afresh meanwhile
                    note("${ch.name}: DAB signal, but it was lost while reading the station list (SNR ${s.snrDb} dB)")
                    continue
                }
                found += DabEnsembleEntry(ch.name, ch.frequencyHz, s.ensembleLabel.ifEmpty { "(unnamed)" }, s.ensembleId,
                    s.services.map { it.label })
                note("${ch.name}: ${s.ensembleLabel.ifEmpty { "(unnamed)" }}, ${s.services.size} services (SNR ${s.snrDb} dB)")
                _scan.value = _scan.value.copy(found = found.toList())
            }
            _scan.value = _scan.value.copy(running = false, finished = true, found = found.toList().ifEmpty { previous })
            if (found.isNotEmpty()) {
                saveEnsembles(found)
                DabChannels.byName(found.first().channel)?.let { tuneToChannel(it) }
            }
        }
    }

    fun stopScan() {
        scanJob?.cancel()
        _scan.value = _scan.value.copy(running = false)
    }

    private fun saveEnsembles(list: List<DabEnsembleEntry>) {
        val a = JSONArray()
        list.forEach { e ->
            a.put(JSONObject().put("ch", e.channel).put("f", e.frequencyHz).put("l", e.label).put("id", e.ensembleId)
                .put("s", JSONArray(e.services)))
        }
        prefs?.edit()?.putString("ensembles", a.toString())?.apply()
    }

    private fun loadEnsembles(): List<DabEnsembleEntry> = try {
        val a = JSONArray(prefs?.getString("ensembles", "[]") ?: "[]")
        (0 until a.length()).map { i ->
            val o = a.getJSONObject(i)
            val s = o.optJSONArray("s") ?: JSONArray()
            DabEnsembleEntry(o.getString("ch"), o.getLong("f"), o.getString("l"), o.optLong("id", -1),
                (0 until s.length()).map { s.getString(it) })
        }
    } catch (e: Exception) {
        emptyList()
    }
}
