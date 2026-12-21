package com.solarix.lanapp

import org.json.JSONArray
import org.json.JSONObject
import org.junit.After
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import java.io.ByteArrayOutputStream
import java.net.Socket

class LocalDashboardServerTest {
    private lateinit var server: LocalDashboardServer
    private var endpoint = RobotEndpoint("10.0.0.5", 8091)
    private var nowNs = 10_000_000_000L
    private var stampCounter = 1000L
    private var robotActive = false
    private val validJpeg = byteArrayOf(
        0xFF.toByte(), 0xD8.toByte(), 0xFF.toByte(), 0xE0.toByte(), 0x00, 0x10, 0xFF.toByte(), 0xD9.toByte(),
    )

    @Before
    fun setUp() {
        robotActive = false
        val transport = FakeHttpTransport { url, method, _ ->
            when {
                url.endsWith("/status") -> {
                    val doc = JSONObject()
                        .put("ok", true)
                        .put("is_this_version", true)
                        .put("software", JSONObject().put("firmware_patch", "spc-vertical-v2"))
                        .put("recipe", JSONObject().put("distance_reference", JSONObject().put("board_id", "demo-board")))
                        .put("startup", JSONObject().put("encoder_ready", true))
                        .put("tof", JSONObject().put("distances_mm", JSONObject()).put("channel_ages_sec", JSONObject()))
                        .put("rear_tof", JSONObject().put("valid", false))
                        .put("fusion", JSONObject().put("states", JSONObject()))
                        .put(
                            "square_job",
                            JSONObject().put("active", robotActive).put("state", if (robotActive) "RUNNING" else "IDLE").put("job_id", "j1").put("error", ""),
                        )
                    HttpResponse(200, "application/json", doc.toString().toByteArray(Charsets.UTF_8))
                }
                url.endsWith("/telemetry") -> {
                    stampCounter += 100L
                    val doc = JSONObject()
                        .put("ok", true)
                        .put("ros_online", true)
                        .put("timestamp_ms", stampCounter)
                        .put("ages_sec", JSONObject().put("safety", 0.1).put("base", 0.1).put("diagnostics", 0.1))
                        .put(
                            "telemetry",
                            JSONObject()
                                .put("safety", JSONObject().put("state", "STOPPED").put("motion_enabled", false))
                                .put("base", JSONObject().put("state", "LOCKED").put("locked", true).put("output_enabled", false))
                                .put("diagnostics", JSONObject().put("state", "OK").put("issues", JSONArray()))
                                .put("coverage", JSONObject().put("done", 0).put("total", 6).put("percent", 0.0)),
                        )
                    HttpResponse(200, "application/json", doc.toString().toByteArray(Charsets.UTF_8))
                }
                url.endsWith("/preview/front.jpg") -> HttpResponse(200, "image/jpeg", validJpeg)
                url.endsWith("/coverage-plan") && method == "POST" -> {
                    val doc = JSONObject().put("ok", true).put(
                        "plan",
                        JSONObject()
                            .put("plan_id", "p-1")
                            .put("width_m", 4.5)
                            .put("length_m", 2.5)
                            .put("rows", 10)
                            .put("segments", JSONArray()),
                    )
                    HttpResponse(200, "application/json", doc.toString().toByteArray(Charsets.UTF_8))
                }
                url.endsWith("/estop") && method == "POST" ->
                    HttpResponse(200, "application/json", JSONObject().put("ok", true).toString().toByteArray(Charsets.UTF_8))
                else -> HttpResponse(404, "application/json", JSONObject().put("ok", false).toString().toByteArray(Charsets.UTF_8))
            }
        }
        val robotClient = RobotClient(transport)
        server = LocalDashboardServer(
            assetLoader = { path ->
                when (path) {
                    "dashboard/index.html" -> "<!doctype html><html></html>".toByteArray(Charsets.UTF_8)
                    "dashboard/ui.js" -> "/*js*/".toByteArray(Charsets.UTF_8)
                    "dashboard/ui.css" -> "/*css*/".toByteArray(Charsets.UTF_8)
                    else -> null
                }
            },
            robotClient = robotClient,
            cameraFeed = CameraFeedClient(transport, nanoClock = { nowNs }),
            discovery = RobotDiscovery(robotClient, connectTimeoutMs = 50, readTimeoutMs = 50, maxConcurrency = 8),
            subnetProvider = { WifiSubnetInfo("10.0.0.10", 24, "10.0.0.1") },
            loadEndpoint = { endpoint },
            saveEndpoint = { h, p ->
                val saved = RobotEndpoint(h, p)
                endpoint = saved
                saved
            },
            nanoClock = { nowNs },
            autoDiscoverOnEmpty = false,
        )
        server.start()
    }

    @After
    fun tearDown() {
        server.stop()
    }

    private data class RawResponse(
        val code: Int,
        val headers: Map<String, String>,
        val body: ByteArray,
    ) {
        fun text(): String = body.toString(Charsets.UTF_8)
    }

    private fun open(
        path: String,
        method: String = "GET",
        auth: Boolean = true,
        xSolar: Boolean = true,
        origin: String? = null,
        body: String? = null,
    ): RawResponse {
        val bodyBytes = body?.toByteArray(Charsets.UTF_8) ?: ByteArray(0)
        val req = StringBuilder()
        req.append("$method $path HTTP/1.1\r\n")
        req.append("Host: 127.0.0.1:${server.port}\r\n")
        if (auth) req.append("Authorization: Bearer ${server.launchToken}\r\n")
        if (xSolar) req.append("X-Solar: 1\r\n")
        if (origin != null) req.append("Origin: $origin\r\n")
        if (body != null) {
            req.append("Content-Type: application/json\r\n")
            req.append("Content-Length: ${bodyBytes.size}\r\n")
        }
        req.append("Connection: close\r\n\r\n")
        Socket("127.0.0.1", server.port).use { sock ->
            sock.soTimeout = 5000
            val out = sock.getOutputStream()
            out.write(req.toString().toByteArray(Charsets.ISO_8859_1))
            if (bodyBytes.isNotEmpty()) out.write(bodyBytes)
            out.flush()
            val all = sock.getInputStream().readBytes()
            val sep = findHeaderEnd(all)
            val headerStr = all.copyOfRange(0, sep).toString(Charsets.ISO_8859_1)
            val lines = headerStr.split("\r\n")
            val code = lines[0].split(' ')[1].toInt()
            val headers = HashMap<String, String>()
            for (i in 1 until lines.size) {
                val idx = lines[i].indexOf(':')
                if (idx > 0) {
                    headers[lines[i].substring(0, idx).trim().lowercase()] = lines[i].substring(idx + 1).trim()
                }
            }
            val respBody = all.copyOfRange(sep + 4, all.size)
            return RawResponse(code, headers, respBody)
        }
    }

    private fun findHeaderEnd(bytes: ByteArray): Int {
        for (i in 0 until bytes.size - 3) {
            if (bytes[i] == '\r'.code.toByte() &&
                bytes[i + 1] == '\n'.code.toByte() &&
                bytes[i + 2] == '\r'.code.toByte() &&
                bytes[i + 3] == '\n'.code.toByte()
            ) {
                return i
            }
        }
        throw IllegalStateException("Malformed HTTP response")
    }

    @Test
    fun staticHeadersAndAuthGuards() {
        val home = open("/", auth = false, xSolar = false)
        assertEquals(200, home.code)
        assertEquals("DENY", home.headers["x-frame-options"])
        assertTrue(home.headers["content-security-policy"].orEmpty().contains("default-src 'self'"))

        assertEquals(401, open("/status", auth = false).code)
        assertEquals(403, open("/status", xSolar = false).code)

        val badOrigin = open(
            "/enable",
            method = "POST",
            origin = "http://evil.example",
            body = """{"on":true}""",
        )
        assertEquals(403, badOrigin.code)
    }

    @Test
    fun statusEnablePlanEstopCameraAndConfigFlow() {
        val origin = "http://127.0.0.1:${server.port}"
        val statusConn = open("/status")
        assertEquals(200, statusConn.code)
        val statusJson = JSONObject(statusConn.text())
        assertTrue(statusJson.getBoolean("app_mode"))
        assertTrue(statusJson.getBoolean("online"))
        assertTrue(statusJson.getBoolean("ready"))
        assertEquals("10.0.0.5", statusJson.getString("robot_host"))

        // Plan denied before enable
        val planDenied = open("/plan", method = "POST", origin = origin, body = """{"width_m":4.5,"length_m":2.5}""")
        assertEquals(403, planDenied.code)

        // Enable then plan succeeds; removed /return route returns 404
        assertEquals(200, open("/enable", method = "POST", origin = origin, body = """{"on":true}""").code)
        assertEquals(404, open("/return", method = "POST", origin = origin, body = """{"job":"j1","confirm":"return"}""").code)
        val planOk = open("/plan", method = "POST", origin = origin, body = """{"width_m":4.5,"length_m":2.5}""")
        assertEquals(200, planOk.code)
        assertEquals(10, JSONObject(planOk.text()).getInt("rows"))

        // Camera returns JPEG
        val cam = open("/camera/front")
        assertEquals(200, cam.code)
        assertEquals("Wi-Fi", cam.headers["x-video-path"])
        assertArrayEquals(validJpeg, cam.body)

        // E-stop succeeds and revokes enablement
        assertEquals(200, open("/estop", method = "POST", origin = origin, body = "{}").code)
        val planAfterEstop = open("/plan", method = "POST", origin = origin, body = """{"width_m":4.5,"length_m":2.5}""")
        assertEquals(403, planAfterEstop.code)

        // App config rejects public IP and accepts LAN IP
        val badCfg = open("/app/config", method = "POST", origin = origin, body = """{"host":"8.8.8.8","port":8091}""")
        assertEquals(409, badCfg.code)

        val goodCfg = open("/app/config", method = "POST", origin = origin, body = """{"host":"10.0.0.9","port":8091}""")
        assertEquals(200, goodCfg.code)
        assertEquals("10.0.0.9", endpoint.host)
    }

    @Test
    fun rejectsBadHttpFramingAndBlocksRetargetWhenActiveAndClearsOnNetworkLost() {
        val origin = "http://127.0.0.1:${server.port}"

        // Duplicate Content-Length rejected with 400
        Socket("127.0.0.1", server.port).use { sock ->
            val raw = "POST /enable HTTP/1.1\r\n" +
                "Host: 127.0.0.1:${server.port}\r\n" +
                "Authorization: Bearer ${server.launchToken}\r\n" +
                "X-Solar: 1\r\n" +
                "Origin: $origin\r\n" +
                "Content-Type: application/json\r\n" +
                "Content-Length: 11\r\n" +
                "Content-Length: 11\r\n\r\n" +
                "{\"on\":true}"
            sock.getOutputStream().write(raw.toByteArray(Charsets.ISO_8859_1))
            sock.getOutputStream().flush()
            val statusLine = sock.getInputStream().bufferedReader().readLine()
            assertTrue(statusLine.contains(" 400 "))
        }

        // Transfer-Encoding rejected with 400
        Socket("127.0.0.1", server.port).use { sock ->
            val raw = "POST /enable HTTP/1.1\r\n" +
                "Host: 127.0.0.1:${server.port}\r\n" +
                "Authorization: Bearer ${server.launchToken}\r\n" +
                "X-Solar: 1\r\n" +
                "Origin: $origin\r\n" +
                "Content-Type: application/json\r\n" +
                "Transfer-Encoding: chunked\r\n\r\n0\r\n\r\n"
            sock.getOutputStream().write(raw.toByteArray(Charsets.ISO_8859_1))
            sock.getOutputStream().flush()
            val statusLine = sock.getInputStream().bufferedReader().readLine()
            assertTrue(statusLine.contains(" 400 "))
        }

        // Enable, then mark robot active and verify /app/config and /app/discover return 409
        assertEquals(200, open("/enable", method = "POST", origin = origin, body = """{"on":true}""").code)
        robotActive = true
        nowNs += 2_000_000_000L
        assertEquals(200, open("/status").code)
        assertEquals(409, open("/app/config", method = "POST", origin = origin, body = """{"host":"10.0.0.12","port":8091}""").code)
        assertEquals(409, open("/app/discover", method = "POST", origin = origin, body = """{"port":8091}""").code)

        // onNetworkLost clears enabled and cached online status
        server.onNetworkLost()
        robotActive = false
        nowNs += 2_000_000_000L
        val afterLoss = open("/plan", method = "POST", origin = origin, body = """{"width_m":4.5,"length_m":2.5}""")
        assertEquals(403, afterLoss.code)
    }
}
