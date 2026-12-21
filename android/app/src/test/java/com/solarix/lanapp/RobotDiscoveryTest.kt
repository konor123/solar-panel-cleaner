package com.solarix.lanapp

import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class RobotDiscoveryTest {
    @Test
    fun validatesOnlyPrivateLanIpv4() {
        assertTrue(RobotConfigStore.isValidLanIpv4("10.0.0.5"))
        assertTrue(RobotConfigStore.isValidLanIpv4("172.16.10.20"))
        assertTrue(RobotConfigStore.isValidLanIpv4("192.168.1.42"))
        assertTrue(RobotConfigStore.isValidLanIpv4("100.64.0.10"))

        assertFalse(RobotConfigStore.isValidLanIpv4(""))
        assertFalse(RobotConfigStore.isValidLanIpv4("127.0.0.1"))
        assertFalse(RobotConfigStore.isValidLanIpv4("0.0.0.0"))
        assertFalse(RobotConfigStore.isValidLanIpv4("8.8.8.8"))
        assertFalse(RobotConfigStore.isValidLanIpv4("224.0.0.1"))
        assertFalse(RobotConfigStore.isValidLanIpv4("192.168.1.01"))
        assertFalse(RobotConfigStore.isValidLanIpv4("http://192.168.1.5"))
        assertFalse(RobotConfigStore.isValidLanIpv4("192.168.1.300"))
    }

    @Test
    fun candidateOrderPrioritizesPreferredAndGatewayAndExcludesDeviceIp() {
        val candidates = RobotDiscovery.buildCandidates(
            subnet = WifiSubnetInfo(deviceIp = "10.0.0.20", prefixLength = 24, gatewayIp = "10.0.0.1"),
            preferredHost = "10.0.0.55",
        )
        assertEquals("10.0.0.55", candidates[0])
        assertEquals("10.0.0.1", candidates[1])
        assertFalse(candidates.contains("10.0.0.20"))
        assertEquals(253, candidates.size)
    }

    @Test
    fun discoveryFindsVerifiedRobot() {
        val transport = FakeHttpTransport { url, _, _ ->
            if (url == "http://10.0.0.42:8091/api/v1/multisensor/area-coverage-v63r3/status") {
                val doc = JSONObject()
                    .put("ok", true)
                    .put("recipe", JSONObject().put("distance_reference", JSONObject().put("board_id", "demo-board")))
                HttpResponse(200, "application/json", doc.toString().toByteArray(Charsets.UTF_8))
            } else {
                HttpResponse(404, "application/json", JSONObject().put("ok", false).toString().toByteArray(Charsets.UTF_8))
            }
        }
        val discovery = RobotDiscovery(RobotClient(transport), connectTimeoutMs = 100, readTimeoutMs = 100, maxConcurrency = 16)
        val found = discovery.discover(
            port = 8091,
            subnet = WifiSubnetInfo("10.0.0.10", 24, "10.0.0.1"),
        )
        assertEquals(1, found.size)
        assertEquals("10.0.0.42", found[0].host)
        assertEquals("demo-board", found[0].boardId)
    }
}
