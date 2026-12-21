package com.solarix.lanapp

import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test

internal class FakeHttpTransport(
    private val handler: (url: String, method: String, body: String?) -> HttpResponse,
) : HttpTransport {
    val calls = mutableListOf<Triple<String, String, String?>>()

    override fun request(
        url: String,
        method: String,
        jsonBody: ByteArray?,
        connectTimeoutMs: Int,
        readTimeoutMs: Int,
        maxBytes: Int,
        extraHeaders: Map<String, String>,
    ): HttpResponse {
        val bodyStr = jsonBody?.toString(Charsets.UTF_8)
        calls.add(Triple(url, method, bodyStr))
        return handler(url, method, bodyStr)
    }
}

class RobotClientTest {
    private fun jsonResp(code: Int, obj: JSONObject): HttpResponse =
        HttpResponse(code, "application/json; charset=utf-8", obj.toString().toByteArray(Charsets.UTF_8))

    private fun sampleStatus(
        active: Boolean = false,
        state: String = "IDLE",
        jobId: String? = "job-1",
    ): JSONObject = JSONObject().apply {
        put("ok", true)
        put("is_this_version", true)
        put("software", JSONObject().put("firmware_patch", "spc-vertical-v2"))
        put("recipe", JSONObject().put("distance_reference", JSONObject().put("board_id", "test-board-001")))
        put("startup", JSONObject().put("encoder_ready", true))
        put(
            "tof",
            JSONObject()
                .put("distances_mm", JSONObject().put("2", 95).put("3", 110).put("4", 88))
                .put("channel_ages_sec", JSONObject().put("2", 0.4).put("3", 3.1).put("4", 0.2)),
        )
        put("rear_tof", JSONObject().put("range_mm", 420).put("valid", true).put("age_sec", 0.5))
        put("fusion", JSONObject().put("states", JSONObject().put("front", "OK").put("rear", "OK")))
        put(
            "square_job",
            JSONObject()
                .put("active", active)
                .put("state", state)
                .put("job_id", jobId ?: JSONObject.NULL)
                .put("error", "")
                .put(
                    "coverage_plan",
                    JSONObject().put(
                        "segments",
                        JSONArray().put(
                            JSONObject()
                                .put("kind", "reverse_to_dock")
                                .put("a", JSONObject().put("x", 0.0).put("y", 0.2))
                                .put("b", JSONObject().put("x", 0.0).put("y", 0.0)),
                        ),
                    ),
                )
                .put(
                    "progress",
                    JSONObject()
                        .put("row", 2)
                        .put("row_limit", 6)
                        .put("kind", "uphill")
                        .put("scanned_m", 3.5)
                        .put("heading_error_deg", 1.2)
                        .put(
                            "vertical_pos",
                            JSONObject()
                                .put("x_m", -1.2)
                                .put("y_m", 1.4)
                                .put("yaw_deg", 90.0)
                                .put("leg_idx", 3)
                                .put("leg_count", 25),
                        ),
                ),
        )
    }

    private fun sampleTelemetry(
        safetyState: String = "STOPPED",
        baseState: String = "LOCKED",
        diagState: String = "OK",
        locked: Boolean = true,
        output: Boolean = false,
        motion: Boolean = false,
        issues: JSONArray = JSONArray(),
    ): JSONObject = JSONObject().apply {
        put("ok", true)
        put("ros_online", true)
        put("timestamp_ms", 1000L)
        put("ages_sec", JSONObject().put("safety", 0.1).put("base", 0.2).put("diagnostics", 0.3))
        put(
            "telemetry",
            JSONObject()
                .put("safety", JSONObject().put("state", safetyState).put("motion_enabled", motion))
                .put("base", JSONObject().put("state", baseState).put("locked", locked).put("output_enabled", output))
                .put("diagnostics", JSONObject().put("state", diagState).put("issues", issues))
                .put("attitude", JSONObject().put("roll_deg", 1.5).put("pitch_deg", 19.2).put("age_s", 0.2))
                .put("coverage", JSONObject().put("done", 2).put("total", 6).put("percent", 33.3)),
        )
    }

    @Test
    fun snapshotMapsVerticalPosAgesAndFlags() {
        val snap = RobotClient.buildSnapshot("10.0.0.5", sampleStatus(active = true, state = "RUNNING"), sampleTelemetry())
        assertTrue(snap.getBoolean("online"))
        assertEquals("10.0.0.5", snap.getString("via"))
        assertEquals(95, snap.getJSONArray("sensors").getInt(0))
        assertTrue(snap.getJSONArray("sensors").isNull(1)) // age 3.1 > 2.5
        assertEquals(88, snap.getJSONArray("sensors").getInt(2))
        assertEquals(420, snap.getJSONArray("sensors").getInt(3))
        val pos = snap.getJSONArray("pos")
        assertEquals(-1.2, pos.getDouble(0), 1e-6)
        assertEquals(1.4, pos.getDouble(1), 1e-6)
        assertEquals(Math.PI / 2.0, pos.getDouble(2), 1e-6)
        assertEquals(3, snap.getInt("leg_idx"))
        assertEquals(25, snap.getInt("leg_count"))
        assertEquals(1, snap.getJSONArray("plan_segments").length())
    }

    @Test
    fun allowedAndResettableAndWarningsParity() {
        val idleSnap = RobotClient.buildSnapshot("10.0.0.5", sampleStatus(), sampleTelemetry())
        assertTrue(RobotClient.allowed(idleSnap))
        assertFalse(RobotClient.resettable(idleSnap))
        assertTrue(RobotClient.warnings(idleSnap).isEmpty())

        val estopSnap = RobotClient.buildSnapshot(
            "10.0.0.5",
            sampleStatus(),
            sampleTelemetry(
                safetyState = "ESTOP",
                baseState = "ESTOP",
                diagState = "FAULT",
                issues = JSONArray().put("ESTOP_LATCHED").put("ALPHA"),
            ),
        )
        assertFalse(RobotClient.allowed(estopSnap))
        assertTrue(RobotClient.resettable(estopSnap))
        assertEquals(listOf("ALPHA", "ESTOP_LATCHED", "FAULT"), RobotClient.warnings(estopSnap))
    }

    @Test
    fun planStartTtlReceiptReconcileAndEstopLatch() {
        var nowMs = 1_000L
        var currentJobId = "job-1"
        var receiptRejected = false
        var startFailCode: Int? = null
        var startFailDefinite = false

        val transport = FakeHttpTransport { url, method, _ ->
            when {
                url.endsWith("/status") -> jsonResp(200, sampleStatus(jobId = currentJobId))
                url.endsWith("/telemetry") -> jsonResp(200, sampleTelemetry())
                url.endsWith("/coverage-plan") && method == "POST" -> jsonResp(
                    200,
                    JSONObject().put("ok", true).put(
                        "plan",
                        JSONObject()
                            .put("plan_id", "plan-123")
                            .put("width_m", 4.5)
                            .put("length_m", 2.5)
                            .put("rows", 10)
                            .put("segments", JSONArray()),
                    ),
                )
                url.endsWith("/coverage-start") && method == "POST" -> {
                    val failCode = startFailCode
                    if (failCode != null) {
                        val err = JSONObject().put("ok", false).put("error", "REJECTED")
                        if (startFailDefinite) err.put("start_rejected", true)
                        jsonResp(failCode, err)
                    } else {
                        jsonResp(200, JSONObject().put("ok", true))
                    }
                }
                url.contains("/start-receipt?request_id=") -> {
                    val reqId = url.substringAfter("request_id=")
                    jsonResp(200, JSONObject().put("ok", true).put("request_id", reqId).put("start_rejected", receiptRejected))
                }
                url.endsWith("/estop") && method == "POST" -> jsonResp(200, JSONObject().put("ok", true))
                url.endsWith("/reset") && method == "POST" -> jsonResp(200, JSONObject().put("ok", true))
                else -> jsonResp(404, JSONObject().put("ok", false))
            }
        }

        val client = RobotClient(transport)
        val ctrl = RobotControl(client) { nowMs }

        // Removed return command is rejected
        try {
            ctrl.run("10.0.0.5", 8091, "return", JSONObject().put("job", "job-1"))
            fail("Expected unsupported command error")
        } catch (e: IllegalArgumentException) {
            assertEquals("지원하지 않는 명령", e.message)
        }

        // Plan TTL expiry after >90s
        val p1 = ctrl.run("10.0.0.5", 8091, "plan", JSONObject().put("length_m", 2.5).put("width_m", 4.5))
        nowMs += 91_000L
        try {
            ctrl.run("10.0.0.5", 8091, "start", JSONObject().put("key", p1.getString("key")))
            fail("Expected TTL expiry failure")
        } catch (e: IllegalArgumentException) {
            assertEquals("계획을 다시 확인하세요", e.message)
        }

        // Indefinite start rejection keeps pending until start-receipt confirms rejection
        val p2 = ctrl.run("10.0.0.5", 8091, "plan", JSONObject().put("length_m", 2.5).put("width_m", 4.5))
        startFailCode = 500
        startFailDefinite = false
        try {
            ctrl.run("10.0.0.5", 8091, "start", JSONObject().put("key", p2.getString("key")))
            fail("Expected RobotRejectedException")
        } catch (e: RobotRejectedException) {
            assertFalse(e.definite)
        }
        assertTrue(ctrl.pending != null)

        val snap = RobotClient.buildSnapshot("10.0.0.5", sampleStatus(jobId = currentJobId), sampleTelemetry())
        nowMs += 3_100L
        receiptRejected = true
        ctrl.reconcile(snap, 8091)
        assertNull(ctrl.pending)

        // Definite start rejection clears pending immediately
        val p3 = ctrl.run("10.0.0.5", 8091, "plan", JSONObject().put("length_m", 2.5).put("width_m", 4.5))
        startFailCode = 400
        startFailDefinite = true
        try {
            ctrl.run("10.0.0.5", 8091, "start", JSONObject().put("key", p3.getString("key")))
            fail("Expected definite RobotRejectedException")
        } catch (e: RobotRejectedException) {
            assertTrue(e.definite)
        }
        assertNull(ctrl.pending)

        // E-stop latches blocked and clears pending plan
        ctrl.run("10.0.0.5", 8091, "plan", JSONObject().put("length_m", 2.5).put("width_m", 4.5))
        ctrl.emergency("10.0.0.5", 8091)
        assertTrue(ctrl.blocked)
        assertNull(ctrl.plan)
        try {
            ctrl.run("10.0.0.5", 8091, "plan", JSONObject().put("length_m", 2.5).put("width_m", 4.5))
            fail("Expected blocked error")
        } catch (e: IllegalArgumentException) {
            assertEquals("제어 권한 재확인 필요", e.message)
        }
    }
}
