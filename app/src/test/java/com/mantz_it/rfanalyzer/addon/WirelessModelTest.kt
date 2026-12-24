package com.mantz_it.rfanalyzer.addon

import com.mantz_it.rfanalyzer.addon.wireless.BtTables
import com.mantz_it.rfanalyzer.addon.wireless.WifiTables
import com.mantz_it.rfanalyzer.addon.wireless.WirelessChannels
import com.mantz_it.rfanalyzer.addon.wireless.WirelessSettings
import com.mantz_it.rfanalyzer.addon.wireless.parseWirelessTables
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** The WiFi and Bluetooth modes' settings, and the tables as the Rust side writes them. */
class WirelessModelTest {
    /** Written by the Rust tests: RFA_JSON=../../app/src/test/resources/wireless cargo test session */
    private fun tables(name: String) =
        parseWirelessTables(javaClass.getResource("/wireless/$name.json")!!.readText())

    @Test
    fun wifiTablesFromTheDecoder() {
        val t = tables("wifi") as WifiTables
        assertEquals(6, t.channel)
        assertEquals(2437, t.mhz)
        assertEquals("Say \"hi\"", t.networks.single().ssid)
        assertEquals("02:00:00:00:00:1F", t.networks.single().bssid)
        assertEquals(WirelessChannels.wifi24, t.channels.map { it.channel })
        assertEquals(0, t.strip.size % 4)
        assertTrue(t.packets.isNotEmpty())
    }

    @Test
    fun bluetoothTablesFromTheDecoder() {
        val t = tables("bt") as BtTables
        assertEquals(38, t.channel)
        assertEquals("Test tag · Espressif Systems (Shanghai)", t.devices.single().about)
        assertEquals(listOf(37, 38, 39), t.perChannel.map { it.channel })
        assertEquals(3, t.strip.size)
    }

    @Test
    fun channelFrequencies() {
        assertEquals(2_412_000_000, WirelessChannels.wifiFrequency(1))
        assertEquals(5_220_000_000, WirelessChannels.wifiFrequency(44))
        assertEquals(24, WirelessChannels.wifi5.size)
        // 5 MHz below the Low Energy channels, on the middle of the classic ranges
        assertEquals(2_397_000_000, WirelessChannels.btSourceFrequency(37))
        assertEquals(2_471_000_000, WirelessChannels.btSourceFrequency(104))
        assertEquals("2402–2420", WirelessChannels.btName(101))
    }

    @Test
    fun theWheelLeavesTheScanOnTheChannelBesideTheCurrentOne() {
        val s = WirelessSettings(wifiScan = true).stepped(wifi = true, dir = 1, now = 9)
        assertEquals(10, s.wifiChannel)
        assertFalse(s.wifiScan)
        assertEquals(13, WirelessSettings().stepped(wifi = true, dir = 1, now = 13).wifiChannel) // stays at the end
        assertEquals(38, WirelessSettings(btChannel = 0).stepped(wifi = false, dir = 1, now = 37).btChannel)
        assertEquals(103, WirelessSettings(btChannel = 104).stepped(wifi = false, dir = -1, now = 104).btChannel)
    }

    @Test
    fun aTappedFrequencyPicksTheNearestChannel() {
        val s = WirelessSettings()
        assertEquals(6, s.nearest(wifi = true, frequencyHz = 2_438_100_000).wifiChannel)
        assertTrue(s.nearest(wifi = true, frequencyHz = 5_500_000_000).band5)
        assertEquals(39, s.nearest(wifi = false, frequencyHz = 2_470_000_000).btChannel)
        assertEquals(104, WirelessSettings(btChannel = 101).nearest(wifi = false, frequencyHz = 2_475_000_000).btChannel)
    }

    @Test
    fun eachBandHasItsOwnThreshold() {
        val s = WirelessSettings()
        assertTrue(s.toParams(wifi = true).contains("\"threshold_db\":8.0"))
        assertTrue(s.copy(band5 = true).toParams(wifi = true).contains("\"threshold_db\":5.0"))
        assertTrue(s.toParams(wifi = false).contains("\"mode\":\"bt\""))
    }
}
