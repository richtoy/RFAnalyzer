package com.mantz_it.rfanalyzer.addon.wireless

import kotlinx.serialization.SerialName
import kotlinx.serialization.Serializable
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.put

/**
 * <h1>RF Analyzer - Wi-Fi and Bluetooth data</h1>
 *
 * Module:      WirelessModel.kt
 * Description: The channels and settings of the WiFi and Bluetooth modes, and the tables the
 *              native decoders deliver as JSON (nativewireless/rust/src/session.rs writes them;
 *              a new field there needs one here). No Android classes, so it can be unit tested.
 *
 * Part of Richard's personal RF Analyzer fork.
 * License: http://www.gnu.org/licenses/gpl.html GPL version 2 or higher
 */

/** Both modes receive 20 MHz at once. */
const val WIRELESS_RATE = 20_000_000L

object WirelessChannels {
    val wifi24: List<Int> = (1..13).toList()
    val wifi5: List<Int> = (36..64 step 4) + (100..140 step 4) + (149..165 step 4)
    fun wifi(band5: Boolean) = if (band5) wifi5 else wifi24
    fun wifiFrequency(channel: Int): Long = (if (channel <= 14) 2407L + 5 * channel else 5000L + 5 * channel) * 1_000_000

    /** Bluetooth Low Energy advertises on these; [BLE_CYCLE] takes them in turn. */
    val ble = listOf(37, 38, 39)
    const val BLE_CYCLE = 0
    /** Classic Bluetooth's 79 channels in four ranges of 19 MHz; [CLASSIC_CYCLE] takes them in turn. */
    val classic = listOf(101, 102, 103, 104)
    const val CLASSIC_CYCLE = 100
    fun isClassic(channel: Int) = channel >= CLASSIC_CYCLE

    /** The middle of what is received on [channel] (for a cycle: on its first one). */
    fun btFrequency(channel: Int): Long = when (channel) {
        38 -> 2_426_000_000
        39 -> 2_480_000_000
        in classic -> 2_411_000_000L + (channel - 101) * 20_000_000L
        CLASSIC_CYCLE -> 2_411_000_000
        else -> 2_402_000_000
    }
    fun btName(channel: Int): String = when (channel) {
        BLE_CYCLE, CLASSIC_CYCLE -> "Cycle"
        in classic -> btFrequency(channel).let { "${it / 1_000_000 - 9}–${it / 1_000_000 + 9}" }
        else -> "$channel"
    }

    /** The radio is tuned this far below a BLE channel, to keep its DC spike off the signal. */
    const val BLE_TUNE_OFFSET = 5_000_000L
    /** The radio's frequency for a channel at [channelHz], and back. */
    fun btSourceFrequency(channel: Int) = btFrequency(channel) - if (isClassic(channel)) 0 else BLE_TUNE_OFFSET
}

/** What the user chose; kept over restarts. */
@Serializable
data class WirelessSettings(
    val band5: Boolean = false,
    val wifiChannel24: Int = 6,
    val wifiChannel5: Int = 36,
    val wifiScan: Boolean = true,
    val wifiDwellMs: Int = 400,
    /** How far above the noise a burst must rise to count. Weak 5 GHz networks need less. */
    val threshold24: Float = 8f,
    val threshold5: Float = 5f,
    val btChannel: Int = 37,
    val btDwellMs: Int = 2000,
) {
    val wifiChannel get() = if (band5) wifiChannel5 else wifiChannel24
    val threshold get() = if (band5) threshold5 else threshold24
    val btCycling get() = btChannel == WirelessChannels.BLE_CYCLE || btChannel == WirelessChannels.CLASSIC_CYCLE

    fun withWifiChannel(channel: Int) =
        if (channel > 14) copy(band5 = true, wifiChannel5 = channel, wifiScan = false)
        else copy(band5 = false, wifiChannel24 = channel, wifiScan = false)

    /** For the native decoder (session.rs: params_from_json). */
    fun toParams(wifi: Boolean): String = buildJsonObject {
        put("mode", if (wifi) "wifi" else "bt")
        put("wifi_channel", wifiChannel)
        put("wifi_band5", band5)
        put("wifi_scan", wifiScan)
        put("wifi_dwell_ms", wifiDwellMs)
        put("threshold_db", threshold)
        put("bt_channel", btChannel)
        put("bt_dwell_ms", btDwellMs)
    }.toString()

    /** Where the radio is tuned before the decoder says so (while scanning, the first channel). */
    fun sourceFrequency(wifi: Boolean): Long =
        if (wifi) WirelessChannels.wifiFrequency(if (wifiScan) WirelessChannels.wifi(band5).first() else wifiChannel)
        else WirelessChannels.btSourceFrequency(btChannel)

    /** One channel up or down ([dir] = +-1), ending a scan on the channel [now] received. */
    fun stepped(wifi: Boolean, dir: Int, now: Int): WirelessSettings {
        val list = when {
            wifi -> WirelessChannels.wifi(band5)
            WirelessChannels.isClassic(btChannel) -> WirelessChannels.classic
            else -> WirelessChannels.ble
        }
        val i = list.indexOf(now)
        val next = if (i < 0) list.first() else list[(i + dir).coerceIn(0, list.lastIndex)]
        return if (wifi) withWifiChannel(next) else copy(btChannel = next)
    }

    /** The channel nearest to a frequency the user tapped or typed; in Bluetooth within the kind shown. */
    fun nearest(wifi: Boolean, frequencyHz: Long): WirelessSettings {
        fun List<Int>.closest(f: (Int) -> Long) = minBy { kotlin.math.abs(f(it) - frequencyHz) }
        return if (wifi) withWifiChannel((WirelessChannels.wifi24 + WirelessChannels.wifi5).closest(WirelessChannels::wifiFrequency))
        else copy(btChannel = (if (WirelessChannels.isClassic(btChannel)) WirelessChannels.classic else WirelessChannels.ble)
            .closest(WirelessChannels::btFrequency))
    }
}

// ------------------------------------------------------------------ the decoder's tables

@Serializable
data class WifiTables(
    val channel: Int = 0,
    val mhz: Int = 0,
    @SerialName("rate_ok") val rateOk: Boolean = true,
    val scanning: Boolean = false,
    @SerialName("noise_db") val noiseDb: Float = -100f,
    @SerialName("bursts_per_s") val burstsPerS: Float = 0f,
    /** Decoding time per second of signal; above 1 it can't keep up. */
    val load: Float = 0f,
    /** Behind: only packet headers are read until the decoder caught up. */
    val reduced: Boolean = false,
    /** Blocks (6.6 ms) the decoder never saw. */
    val dropped: Long = 0,
    val ok: Long = 0,
    val bad: Long = 0,
    /** Packets of 802.11a/g, n, ac and ax. */
    val gens: List<Long> = listOf(0, 0, 0, 0),
    /** The last second's bursts, four numbers each: µs before the newest one's end, length µs, kind, dB over the noise. */
    val strip: List<Int> = emptyList(),
    val channels: List<WifiChannelStat> = emptyList(),
    val networks: List<WifiNetwork> = emptyList(),
    val stations: List<WifiStation> = emptyList(),
    val clients: List<WifiClient> = emptyList(),
    val packets: List<WifiPacket> = emptyList(),
)

@Serializable
data class WifiChannelStat(
    val channel: Int, val seconds: Double, val busy: Float, val bursts: Long,
    @SerialName("noise_db") val noiseDb: Float, val ok: Long, val bad: Long, val gens: List<Long>,
)

@Serializable
data class WifiNetwork(
    val bssid: String, val ssid: String, val channel: Int, val security: String, val snr: Float, val dbfs: Float,
    val beacons: Long, @SerialName("nominal_ms") val nominalMs: Float, @SerialName("measured_ms") val measuredMs: Float,
    @SerialName("rate_kbps") val rateKbps: Int, val ago: Double,
)

/** A device that sends data to an access point. */
@Serializable
data class WifiStation(
    val mac: String, val bssid: String, val network: String, val frames: Long,
    @SerialName("max_mbps") val maxMbps: Int, val dbfs: Float, val ago: Double,
)

/** A device looking for networks. */
@Serializable
data class WifiClient(
    val mac: String, val random: Boolean, val probes: List<String>, val frames: Long, val dbfs: Float, val ago: Double,
)

@Serializable
data class WifiPacket(
    val ago: Double, val channel: Int, val type: String, @SerialName("rate_kbps") val rateKbps: Int,
    val from: String, val to: String, val bytes: Int, val us: Float, @SerialName("gap_us") val gapUs: Float,
    val dbfs: Float, val ok: Boolean, val ssid: String? = null,
)

@Serializable
data class BtTables(
    val channel: Int = 0,
    val mhz: Int = 0,
    @SerialName("is_classic") val isClassic: Boolean = false,
    @SerialName("rate_ok") val rateOk: Boolean = true,
    val scanning: Boolean = false,
    @SerialName("noise_db") val noiseDb: Float = -100f,
    val load: Float = 0f,
    val dropped: Long = 0,
    /** Seconds listened for classic connections. */
    @SerialName("classic_s") val classicS: Double = 0.0,
    /** The last 10 s of good packets, three numbers each: ms ago, channel, dB over the noise. */
    val strip: List<Int> = emptyList(),
    @SerialName("per_channel") val perChannel: List<BtChannelStat> = emptyList(),
    val devices: List<BtDevice> = emptyList(),
    val classic: List<BtClassicNet> = emptyList(),
    val packets: List<BtPacket> = emptyList(),
)

@Serializable
data class BtChannelStat(val channel: Int, val ok: Long, val bad: Long, val seconds: Double)

@Serializable
data class BtDevice(
    val addr: String, val letter: String, val kind: String, val name: String? = null, val what: String? = null,
    val company: String? = null, val services: List<String>, val pdus: List<String>, val snr: Float, val count: Long,
    @SerialName("per_ch") val perChannel: List<Long>, @SerialName("interval_ms") val intervalMs: Float,
    @SerialName("tx_power") val txPower: Int? = null, @SerialName("cfo_khz") val cfoKhz: Float, val ago: Double,
) {
    /** Name, what it is and maker, as far as known. */
    val about: String get() = listOfNotNull(name, what, company).filter { it.isNotEmpty() }.joinToString(" · ")
}

@Serializable
data class BtClassicNet(
    val addr: String, val state: String, val packets: Long, val dbfs: Float, val channels: Int,
    @SerialName("longest_us") val longestUs: Float, val ago: Double, val types: List<String>,
)

@Serializable
data class BtPacket(
    val ago: Double, val channel: Int, val type: String, val from: String, val name: String? = null,
    val bytes: Int, val snr: Float, val ok: Boolean, val fixed: Int,
)

internal val wirelessJson = Json { ignoreUnknownKeys = true }

/** The decoder's JSON as [WifiTables] or [BtTables]. */
fun parseWirelessTables(json: String): Any =
    if (json.contains("\"mode\":\"bt\"")) wirelessJson.decodeFromString<BtTables>(json)
    else wirelessJson.decodeFromString<WifiTables>(json)
