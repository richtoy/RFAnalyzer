package com.mantz_it.rfanalyzer.addon.ui

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.FilterChip
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.SecondaryTabRow
import androidx.compose.material3.Slider
import androidx.compose.material3.Surface
import androidx.compose.material3.Tab
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.drawText
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.window.Dialog
import androidx.compose.ui.window.DialogProperties
import com.mantz_it.rfanalyzer.addon.wireless.BtClassicNet
import com.mantz_it.rfanalyzer.addon.wireless.BtDevice
import com.mantz_it.rfanalyzer.addon.wireless.BtTables
import com.mantz_it.rfanalyzer.addon.wireless.LocalWireless
import com.mantz_it.rfanalyzer.addon.wireless.WifiNetwork
import com.mantz_it.rfanalyzer.addon.wireless.WifiTables
import com.mantz_it.rfanalyzer.addon.wireless.WirelessChannels
import com.mantz_it.rfanalyzer.addon.wireless.WirelessSettings
import java.util.Locale

/**
 * <h1>RF Analyzer - WiFi and Bluetooth screens</h1>
 *
 * Module:      WirelessUi.kt
 * Description: The panels of the WiFi and Bluetooth modes in the Demodulation tab (channel, scan,
 *              what is heard) and their full-screen views: networks, devices, channel use and
 *              packets. Everything shown comes from [LocalWireless]; the layout follows the
 *              Windows app's WIFI and BT panels, cut to a phone's width.
 *
 * Part of Richard's personal RF Analyzer fork.
 * License: http://www.gnu.org/licenses/gpl.html GPL version 2 or higher
 */

/** Bursts on the timing strip: decoded, 802.11b not decoded, OFDM not decoded, other. */
private val burstColors = listOf(Color(0xFF46C86E), Color(0xFFE6BE3C), Color(0xFF5AA0FF), Color(0xFF8C8C8C))
private val burstNames = listOf("decoded", "802.11b", "OFDM", "other")
private val bleColors = listOf(Color(0xFF5AA0FF), Color(0xFF46C86E), Color(0xFFE6963C))

private fun agoText(seconds: Double) = when {
    seconds < 1 -> "now"
    seconds < 120 -> "%.0f s".format(Locale.US, seconds)
    else -> "%.0f min".format(Locale.US, seconds / 60)
}

private fun securityColor(security: String) = when (security) {
    "Open", "WEP" -> Bad
    "WPA" -> Warn
    else -> Good
}

// ------------------------------------------------------------------ shared pieces

@Composable
private fun Mono(text: String, color: Color = Color.Unspecified, modifier: Modifier = Modifier) =
    Text(text, modifier = modifier, style = MaterialTheme.typography.bodySmall, fontFamily = FontFamily.Monospace, color = color, maxLines = 1)

@Composable
private fun Hint(text: String, color: Color = MaterialTheme.colorScheme.onSurfaceVariant) =
    Text(text, style = MaterialTheme.typography.bodySmall, color = color, modifier = Modifier.padding(vertical = 2.dp))

@Composable
private fun Heading(text: String) =
    Text(text, style = MaterialTheme.typography.labelMedium, modifier = Modifier.padding(top = 8.dp, bottom = 4.dp))

/** What keeps the mode from working well, if anything. */
@Composable
private fun Warnings(rateOk: Boolean, dropped: Long, load: Float) {
    val radio = LocalWireless.radio
    if (radio != null && !radio.canTune() && !radio.isFile())
        Hint("Needs the HackRF: choose it in the Source tab.", Bad)
    else if (!LocalWireless.receiving) Hint("Start the analyzer to listen.")
    else if (!rateOk) Hint("Needs 20 MSps; the source delivers less.", Bad)
    if (dropped > 0) Hint("The phone fell behind: ${dropped * 66 / 10} ms not decoded (load ${(load * 100).toInt()} %)", Warn)
}

@Composable
private fun Gains() {
    val radio = LocalWireless.radio?.takeIf { it.canTune() } ?: return
    var shown by remember { mutableStateOf(radio.gains()) }
    Row(verticalAlignment = Alignment.CenterVertically) {
        Text("Gain: $shown", style = MaterialTheme.typography.bodySmall, modifier = Modifier.weight(1f))
        TextButton(onClick = { radio.setRecommendedGains(); shown = radio.gains() }) { Text("Use recommended") }
    }
}

/** One entry of a list: title and a value on the right, a line of details below, more after a tap. */
@Composable
private fun Entry(title: String, right: String, below: String, rightColor: Color = Color.Unspecified, more: List<String> = emptyList()) {
    var open by remember { mutableStateOf(false) }
    Column(Modifier.fillMaxWidth().clickable(enabled = more.isNotEmpty()) { open = !open }.padding(horizontal = 10.dp, vertical = 6.dp)) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text(title, style = MaterialTheme.typography.bodyMedium, fontWeight = FontWeight.SemiBold, maxLines = if (open) 4 else 1,
                overflow = TextOverflow.Ellipsis, modifier = Modifier.weight(1f))
            Spacer(Modifier.width(6.dp))
            Mono(right, rightColor)
        }
        Text(below, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant,
            fontFamily = FontFamily.Monospace, maxLines = 1, overflow = TextOverflow.Ellipsis)
        if (open) more.filter { it.isNotEmpty() }.forEach { Hint(it) }
    }
}

@Composable
private fun EntryList(content: @Composable ColumnScope.() -> Unit) =
    Column(Modifier.fillMaxWidth().border(1.dp, MaterialTheme.colorScheme.outlineVariant, RoundedCornerShape(8.dp)), content = content)

/** [id] tells the items apart (an address), so that an opened entry stays with its item when the order changes. */
@Composable
private fun <T> ColumnScope.Entries(items: List<T>, id: (T) -> String, entry: @Composable (T) -> Unit) = items.forEachIndexed { i, item ->
    key(id(item)) {
        if (i > 0) HorizontalDivider(color = MaterialTheme.colorScheme.outlineVariant)
        entry(item)
    }
}

@Composable
private fun FullScreen(title: String, subtitle: String, tabs: List<String>, onDismiss: () -> Unit, page: @Composable ColumnScope.(Int) -> Unit) {
    var tab by remember { mutableIntStateOf(0) }
    Dialog(onDismissRequest = onDismiss, properties = DialogProperties(usePlatformDefaultWidth = false)) {
        Surface(Modifier.fillMaxSize(), color = MaterialTheme.colorScheme.surface) {
            Column {
                Row(verticalAlignment = Alignment.CenterVertically, modifier = Modifier.padding(start = 16.dp, end = 4.dp, top = 8.dp)) {
                    Column(Modifier.weight(1f)) {
                        Text(title, style = MaterialTheme.typography.titleLarge)
                        Text(subtitle, style = MaterialTheme.typography.bodySmall, maxLines = 1, overflow = TextOverflow.Ellipsis)
                    }
                    TextButton(onClick = { LocalWireless.reset() }) { Text("Clear") }
                    TextButton(onClick = onDismiss) { Text("Close") }
                }
                val shown = tab.coerceAtMost(tabs.lastIndex)
                SecondaryTabRow(selectedTabIndex = shown) {
                    tabs.forEachIndexed { i, t -> Tab(selected = shown == i, onClick = { tab = i }, text = { Text(t, maxLines = 1) }) }
                }
                Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(12.dp)) { page(shown) }
            }
        }
    }
}

// ------------------------------------------------------------------ WiFi

/** The Demodulation tab's WiFi panel. */
@Composable
fun WifiControls(modifier: Modifier = Modifier) {
    val s by LocalWireless.wifi.collectAsState()
    val set by LocalWireless.settings.collectAsState()
    var showDetails by remember { mutableStateOf(false) }
    Column(modifier.fillMaxWidth().padding(4.dp)) {
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            FilterChip(!set.band5, onClick = { LocalWireless.change(set.copy(band5 = false)) }, label = { Text("2.4 GHz") })
            FilterChip(set.band5, onClick = { LocalWireless.change(set.copy(band5 = true)) }, label = { Text("5 GHz") })
            Spacer(Modifier.weight(1f))
            TextButton(onClick = { showDetails = true }) { Text("Details") }
        }
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            WifiChannelPicker(set)
            FilterChip(set.wifiScan, onClick = { LocalWireless.change(set.copy(wifiScan = !set.wifiScan)) }, label = { Text("Scan all channels") })
        }
        WifiStatus(s, set)
        Heading("Channel use")
        OccupancyChart(s, set)
        Heading("Networks (${s.networks.size})")
        if (s.networks.isEmpty()) Hint("None yet. Each network announces itself about 10 times a second.")
        else EntryList { Entries(s.networks.take(12), { it.bssid }) { NetworkEntry(it) } }
        if (s.networks.size > 12) TextButton(onClick = { showDetails = true }) { Text("All ${s.networks.size} networks") }
    }
    if (showDetails) WifiDetails(onDismiss = { showDetails = false })
}

@Composable
private fun WifiChannelPicker(set: WirelessSettings) {
    var open by remember { mutableStateOf(false) }
    Box {
        OutlinedButton(onClick = { open = true }) { Text(if (set.wifiScan) "Channel ▾" else "Channel ${set.wifiChannel} ▾") }
        DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
            WirelessChannels.wifi(set.band5).forEach { ch ->
                DropdownMenuItem(
                    text = { Text("%3d  %d MHz".format(ch, WirelessChannels.wifiFrequency(ch) / 1_000_000), fontFamily = FontFamily.Monospace) },
                    onClick = { open = false; LocalWireless.change(set.withWifiChannel(ch)) },
                )
            }
        }
    }
}

/** Whether the channels are really changing: a file stays on its own. */
private fun scanning(set: WirelessSettings) = set.wifiScan && LocalWireless.radio?.isFile() != true

@Composable
private fun WifiStatus(s: WifiTables, set: WirelessSettings) {
    val channel = if (s.channel > 0) s.channel else set.wifiChannel
    Text("${if (scanning(set)) "Scanning · channel" else "Channel"} $channel · ${WirelessChannels.wifiFrequency(channel) / 1_000_000} MHz",
        style = MaterialTheme.typography.titleSmall, fontWeight = FontWeight.SemiBold, modifier = Modifier.padding(top = 6.dp))
    Hint("${s.ok} packets read, ${s.bad} failed · ${s.burstsPerS.toInt()} bursts/s")
    Warnings(s.rateOk, s.dropped, s.load)
    if (s.reduced) Hint("Busy channel: reading packet headers only until the phone catches up", Warn)
}

@Composable
private fun NetworkEntry(n: WifiNetwork) = Entry(
    title = n.ssid.ifEmpty { "(hidden)" },
    right = "%.0f dB".format(Locale.US, n.snr),
    below = "ch ${n.channel} · ${n.security} · ${agoText(n.ago)}",
    rightColor = if (n.snr >= 20) Good else if (n.snr >= 10) Warn else Bad,
    more = listOf(
        "Address ${n.bssid}",
        "${n.beacons} beacons at ${n.rateKbps / 1000f} Mbit/s" +
            (if (n.nominalMs > 0) ", every %.0f ms".format(Locale.US, n.nominalMs) else "") +
            (if (n.measuredMs > 0) " (measured %.0f ms)".format(Locale.US, n.measuredMs) else ""),
        "Signal %.0f dBFS, %.0f dB over the noise".format(Locale.US, n.dbfs, n.snr),
    ),
)

@Composable
private fun WifiDetails(onDismiss: () -> Unit) {
    val s by LocalWireless.wifi.collectAsState()
    val set by LocalWireless.settings.collectAsState()
    FullScreen("WiFi", "${if (set.band5) "5" else "2.4"} GHz, ${if (scanning(set)) "scanning, " else ""}channel ${s.channel}",
        listOf("Networks", "Devices", "Channels", "Packets"), onDismiss) { page ->
        when (page) {
            0 -> if (s.networks.isEmpty()) Hint("None yet.") else {
                Hint("Tap a network for its address and beacons. The number is the signal over the noise.")
                EntryList { Entries(s.networks, { it.bssid }) { NetworkEntry(it) } }
            }
            1 -> WifiDevicesPage(s)
            2 -> WifiChannelsPage(s, set)
            else -> WifiPacketsPage(s)
        }
    }
}

@Composable
private fun WifiDevicesPage(s: WifiTables) {
    Heading("Sending data (${s.stations.size})")
    Hint("From the headers of data packets; the data itself is encrypted. Devices that only send 802.11n/ac/ax packets don't show up.")
    if (s.stations.isNotEmpty()) EntryList {
        Entries(s.stations, { it.mac }) { d ->
            Entry(d.mac, "%.0f dBFS".format(Locale.US, d.dbfs), "${d.network.ifEmpty { d.bssid }} · ${d.frames} frames · up to ${d.maxMbps} Mbit/s · ${agoText(d.ago)}")
        }
    }
    Heading("Looking for networks (${s.clients.size})")
    Hint("Phones and laptops searching. Most use a random address that changes.")
    if (s.clients.isNotEmpty()) EntryList {
        Entries(s.clients, { it.mac }) { c ->
            Entry(c.mac, "%.0f dBFS".format(Locale.US, c.dbfs),
                "asks for ${c.probes.joinToString(", ") { it.ifEmpty { "any" } }.ifEmpty { "any" }} · ${agoText(c.ago)}" + if (c.random) " · random" else "")
        }
    }
}

@Composable
private fun WifiChannelsPage(s: WifiTables, set: WirelessSettings) {
    Heading("Share of time each channel is in use")
    OccupancyChart(s, set)
    Hint("Tap a bar to stay on that channel.")
    Heading("Packets of the last ${(STRIP_US / 1000).toInt()} ms")
    TimingStrip(s)
    Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
        burstNames.forEachIndexed { i, name -> Text("■ $name", style = MaterialTheme.typography.labelSmall, color = burstColors[i]) }
    }
    Heading("Packets by generation")
    FlowRowCompat { listOf("802.11a/g", "802.11n", "802.11ac", "802.11ax").forEachIndexed { i, g -> Metric(g, "${s.gens.getOrElse(i) { 0 }}") } }
    Heading("Channels")
    Column(Modifier.horizontalScroll(rememberScrollState())) {
        Mono(" ch   MHz  in use  listened  noise    read  failed", MaterialTheme.colorScheme.onSurfaceVariant)
        s.channels.forEach { c ->
            val measured = c.seconds > 0
            Mono("%3d  %4d  %s".format(Locale.US, c.channel, WirelessChannels.wifiFrequency(c.channel) / 1_000_000,
                if (measured) "%5.1f%%  %6.1f s  %4.0f dB  %5d   %5d".format(Locale.US, c.busy, c.seconds, c.noiseDb, c.ok, c.bad) else "     -"))
        }
    }
    Heading("Reception")
    FlowRowCompat {
        Metric("Noise", "%.0f dBFS".format(Locale.US, s.noiseDb))
        Metric("Decoder load", "${(s.load * 100).toInt()} %")
        Metric("Blocks lost", "${s.dropped}")
    }
    Gains()
    var threshold by remember(set.band5, set.threshold) { mutableStateOf(set.threshold) }
    Text("Threshold: %.0f dB over the noise".format(Locale.US, threshold), style = MaterialTheme.typography.bodySmall)
    Slider(threshold, onValueChange = { threshold = it }, valueRange = 3f..15f, steps = 11,
        onValueChangeFinished = { LocalWireless.change(if (set.band5) set.copy(threshold5 = threshold) else set.copy(threshold24 = threshold)) })
    Hint("Lower finds weaker networks but takes more computing.")
    Text("Time per channel while scanning", style = MaterialTheme.typography.bodySmall)
    Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
        listOf(200, 400, 1000, 2000).forEach { ms ->
            FilterChip(set.wifiDwellMs == ms, onClick = { LocalWireless.change(set.copy(wifiDwellMs = ms)) }, label = { Text("$ms ms") })
        }
    }
}

@Composable
private fun WifiPacketsPage(s: WifiTables) {
    if (s.packets.isEmpty()) { Hint("None yet."); return }
    Column(Modifier.horizontalScroll(rememberScrollState())) {
        s.packets.forEach { p ->
            Mono("%3d %-26s %5s %-17s > %-17s %5s %6.0f µs %4.0f dBFS".format(Locale.US, p.channel, p.type.take(26),
                if (p.rateKbps > 0) "${p.rateKbps / 1000f}M" else "", p.from, p.to, if (p.bytes > 0) "${p.bytes}B" else "", p.us, p.dbfs),
                color = if (p.ok) Color.Unspecified else MaterialTheme.colorScheme.onSurfaceVariant)
        }
    }
}

/** A bar per channel: its share of time in use. The one received now is outlined; a tap stays on one. */
@Composable
private fun OccupancyChart(s: WifiTables, set: WirelessSettings) {
    val channels = WirelessChannels.wifi(set.band5)
    val stats = s.channels.associateBy { it.channel }
    val max = channels.maxOf { stats[it]?.busy ?: 0f }
    val top = listOf(10f, 25f, 50f).firstOrNull { max <= it } ?: 100f
    val measurer = rememberTextMeasurer()
    val labels = MaterialTheme.typography.labelSmall.copy(color = MaterialTheme.colorScheme.onSurfaceVariant)
    val grid = MaterialTheme.colorScheme.outlineVariant
    val current = MaterialTheme.colorScheme.onSurface
    val latest by rememberUpdatedState(set)
    Canvas(Modifier.fillMaxWidth().height(96.dp).pointerInput(set.band5) {
        detectTapGestures { p ->
            val list = WirelessChannels.wifi(latest.band5)
            LocalWireless.change(latest.withWifiChannel(list[(p.x / size.width * list.size).toInt().coerceIn(0, list.lastIndex)]))
        }
    }) {
        val bottom = size.height - 14.dp.toPx()
        val w = size.width / channels.size
        for (k in 0..2) (bottom * k / 2).let { drawLine(grid, Offset(0f, it), Offset(size.width, it)) }
        drawText(measurer, "${top.toInt()} %", Offset(2f, 0f), labels)
        channels.forEachIndexed { i, ch ->
            val busy = stats[ch]?.takeIf { it.seconds > 0 }?.busy
            val h = bottom * ((busy ?: 0f) / top).coerceIn(0f, 1f)
            val color = when { busy == null -> grid; busy > 30 -> Bad; busy > 10 -> Warn; else -> Good }
            drawRect(color, Offset(i * w + w * 0.15f, bottom - h), Size(w * 0.7f, h.coerceAtLeast(1f)))
            if (ch == s.channel) drawRect(current, Offset(i * w + w * 0.08f, 0f), Size(w * 0.84f, bottom), style = Stroke(1.dp.toPx()))
            // 24 numbers don't fit side by side on 5 GHz
            if (!set.band5 || i % 3 == 0) measurer.measure("$ch", labels).let {
                drawText(it, topLeft = Offset((i * w + w / 2 - it.size.width / 2).coerceIn(0f, size.width - it.size.width), bottom))
            }
        }
    }
}

/** The strip shows 100 ms: short enough to see single packets, long enough for a beacon of each network. */
private const val STRIP_US = 100_000f

@Composable
private fun TimingStrip(s: WifiTables) {
    val background = MaterialTheme.colorScheme.surfaceVariant
    Canvas(Modifier.fillMaxWidth().height(56.dp).background(background, RoundedCornerShape(4.dp))) {
        for (i in 0 until s.strip.size / 4) {
            val before = s.strip[4 * i]
            if (before > STRIP_US) continue
            val h = size.height * (s.strip[4 * i + 3] / 40f).coerceIn(0.15f, 1f)
            val w = (s.strip[4 * i + 1] / STRIP_US * size.width).coerceAtLeast(1f)
            drawRect(burstColors[s.strip[4 * i + 2].coerceIn(0, 3)], Offset(size.width * (1 - before / STRIP_US), size.height - h), Size(w, h))
        }
    }
}

// ------------------------------------------------------------------ Bluetooth

/** The Demodulation tab's Bluetooth panel. */
@Composable
fun BluetoothControls(modifier: Modifier = Modifier) {
    val s by LocalWireless.bt.collectAsState()
    val set by LocalWireless.settings.collectAsState()
    val classic = WirelessChannels.isClassic(set.btChannel)
    var showDetails by remember { mutableStateOf(false) }
    Column(modifier.fillMaxWidth().padding(4.dp)) {
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            FilterChip(!classic, onClick = { if (classic) LocalWireless.change(set.copy(btChannel = 37)) }, label = { Text("Low Energy") })
            FilterChip(classic, onClick = { if (!classic) LocalWireless.change(set.copy(btChannel = WirelessChannels.CLASSIC_CYCLE)) }, label = { Text("Classic") })
            Spacer(Modifier.weight(1f))
            TextButton(onClick = { showDetails = true }) { Text("Details") }
        }
        Row(Modifier.horizontalScroll(rememberScrollState()), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            val list = if (classic) WirelessChannels.classic + WirelessChannels.CLASSIC_CYCLE else WirelessChannels.ble + WirelessChannels.BLE_CYCLE
            list.forEach { ch -> FilterChip(set.btChannel == ch, onClick = { LocalWireless.change(set.copy(btChannel = ch)) }, label = { Text(WirelessChannels.btName(ch)) }) }
        }
        BluetoothStatus(s, set)
        if (classic) ClassicList(s) else {
            Heading("Devices (${s.devices.size})")
            if (s.devices.isEmpty()) Hint("None yet.") else EntryList { Entries(s.devices.take(15), { it.addr + it.letter }) { BtDeviceEntry(it) } }
            if (s.devices.size > 15) TextButton(onClick = { showDetails = true }) { Text("All ${s.devices.size} devices") }
        }
    }
    if (showDetails) BluetoothDetails(classic, onDismiss = { showDetails = false })
}

@Composable
private fun BluetoothStatus(s: BtTables, set: WirelessSettings) {
    val classic = WirelessChannels.isClassic(set.btChannel)
    // just after a change between Low Energy and classic, the tables are still of the other kind
    val now = if (set.btCycling && s.channel > 0 && WirelessChannels.isClassic(s.channel) == classic) s.channel else set.btChannel
    val title = when {
        classic && now == WirelessChannels.CLASSIC_CYCLE || now == WirelessChannels.BLE_CYCLE -> "Cycling through the channels"
        classic -> "Classic · ${WirelessChannels.btName(now)} MHz"
        else -> "Channel $now · ${WirelessChannels.btFrequency(now) / 1_000_000} MHz"
    }
    Text(title, style = MaterialTheme.typography.titleSmall, fontWeight = FontWeight.SemiBold, modifier = Modifier.padding(top = 6.dp))
    if (!classic) Hint("${s.perChannel.sumOf { it.ok }} packets, ${s.perChannel.sumOf { it.bad }} with errors")
    else Hint("Listened for %.0f s".format(Locale.US, s.classicS))
    Warnings(s.rateOk, s.dropped, s.load)
}

@Composable
private fun BtDeviceEntry(d: BtDevice) = Entry(
    title = d.about.ifEmpty { "Unknown device" },
    right = "%.0f dB".format(Locale.US, d.snr),
    below = "${d.addr} ${d.letter} · ${d.count} · ${agoText(d.ago)}",
    rightColor = if (d.snr >= 20) Good else if (d.snr >= 12) Warn else Bad,
    more = listOf(
        "Address: ${d.kind}",
        if (d.intervalMs > 0) "Sends every %.0f ms".format(Locale.US, d.intervalMs) else "",
        if (d.services.isEmpty()) "" else "Services: ${d.services.joinToString(", ")}",
        "Packets: ${d.pdus.joinToString(", ")} (channel 37: ${d.perChannel.getOrElse(0) { 0 }}, 38: ${d.perChannel.getOrElse(1) { 0 }}, 39: ${d.perChannel.getOrElse(2) { 0 }})",
        "Frequency error %+.1f kHz".format(Locale.US, d.cfoKhz) + (d.txPower?.let { ", sends at $it dBm" } ?: ""),
    ),
)

@Composable
private fun ClassicList(s: BtTables) {
    Heading("Connections (${s.classic.size})")
    Hint("Classic connections (headphones, car kits) hop over 79 channels; about a quarter of their packets is heard. Only part of the address is sent in the clear, names and contents are not.")
    if (s.classic.isEmpty()) Hint("None yet.") else EntryList { Entries(s.classic, { it.addr.takeLast(8) }) { ClassicEntry(it) } }
}

@Composable
private fun ClassicEntry(c: BtClassicNet) = Entry(
    title = c.addr, right = "%.0f dBFS".format(Locale.US, c.dbfs),
    below = "${c.state} · ${c.packets} packets · ${agoText(c.ago)}",
    more = listOf(
        if (c.types.isEmpty()) "" else "Packet types: ${c.types.joinToString("  ")}",
        "Heard on ${c.channels} of 79 channels, longest packet %.0f µs".format(Locale.US, c.longestUs),
        when (c.state) {
            "Calling this device" -> "Some device is trying to reach the one with this address."
            "Looking for devices" -> "A search for anything nearby."
            "Idle connection" -> "Linked, but hardly any packet carries data."
            else -> ""
        },
    ),
)

@Composable
private fun BluetoothDetails(classic: Boolean, onDismiss: () -> Unit) {
    val s by LocalWireless.bt.collectAsState()
    val tabs = if (classic) listOf("Connections", "Reception") else listOf("Devices", "Packets", "Reception")
    FullScreen("Bluetooth", if (classic) "Classic connections" else "Low Energy advertising", tabs, onDismiss) { page ->
        when (tabs[page]) {
            "Connections" -> ClassicList(s)
            "Devices" -> if (s.devices.isEmpty()) Hint("None yet.") else {
                Hint("Tap a device for more. After the address: P = public, S = static random, R and N = private, changing every 15 minutes or so, so one phone can appear more than once.")
                EntryList { Entries(s.devices, { it.addr + it.letter }) { BtDeviceEntry(it) } }
            }
            "Packets" -> {
                Heading("The last 10 s, a mark per packet")
                BtTimeline(s)
                Heading("Latest packets")
                Column(Modifier.horizontalScroll(rememberScrollState())) {
                    s.packets.forEach { p ->
                        Mono("%d %-16s %-17s %3d B %3.0f dB  %s".format(Locale.US, p.channel, p.type, p.from, p.bytes, p.snr, p.name.orEmpty()),
                            color = if (p.ok) Color.Unspecified else Bad)
                    }
                }
            }
            else -> BluetoothReceptionPage(s, classic)
        }
    }
}

@Composable
private fun BluetoothReceptionPage(s: BtTables, classic: Boolean) {
    val set by LocalWireless.settings.collectAsState()
    if (!classic) {
        Heading("Advertising channels")
        Hint("Devices use all three in turn, so one channel already shows every device.")
        s.perChannel.forEachIndexed { i, c ->
            Mono("%d  %6d packets  %5d errors  %s".format(Locale.US, c.channel, c.ok, c.bad,
                if (c.seconds > 0.5) "%5.1f per s".format(Locale.US, c.ok / c.seconds) else ""), bleColors[i % 3])
        }
    }
    Heading("Reception")
    FlowRowCompat {
        if (!classic) Metric("Noise", "%.0f dBFS".format(Locale.US, s.noiseDb))
        Metric("Decoder load", "${(s.load * 100).toInt()} %")
        Metric("Blocks lost", "${s.dropped}")
    }
    Gains()
    Text("Time per channel while cycling", style = MaterialTheme.typography.bodySmall)
    Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
        listOf(500, 1000, 2000, 5000).forEach { ms ->
            FilterChip(set.btDwellMs == ms, onClick = { LocalWireless.change(set.copy(btDwellMs = ms)) }, label = { Text("${ms / 1000f} s") })
        }
    }
}

/** Good Low Energy packets, a row per advertising channel; stronger ones are brighter. */
@Composable
private fun BtTimeline(s: BtTables) {
    val background = MaterialTheme.colorScheme.surfaceVariant
    Canvas(Modifier.fillMaxWidth().height(72.dp).background(background, RoundedCornerShape(4.dp))) {
        val row = size.height / 3
        for (i in 0 until s.strip.size / 3) {
            val k = (s.strip[3 * i + 1] - 37).coerceIn(0, 2)
            val x = size.width * (1 - s.strip[3 * i] / 10_000f)
            drawLine(bleColors[k].copy(alpha = (s.strip[3 * i + 2] / 30f).coerceIn(0.25f, 1f)),
                Offset(x, k * row + row * 0.15f), Offset(x, k * row + row * 0.85f), strokeWidth = 1.5.dp.toPx())
        }
    }
}
