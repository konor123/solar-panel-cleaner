package com.solarix.lanapp

import org.json.JSONArray
import org.json.JSONObject
import java.io.BufferedInputStream
import java.io.ByteArrayOutputStream
import java.io.IOException
import java.net.InetAddress
import java.net.ServerSocket
import java.net.Socket
import java.security.MessageDigest
import java.security.SecureRandom
import java.util.Base64
import java.util.concurrent.ExecutorService
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.Semaphore
import java.util.concurrent.ThreadPoolExecutor
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean

class LocalDashboardServer(
    private val assetLoader: (String) -> ByteArray?,
    private val robotClient: RobotClient,
    private val cameraFeed: CameraFeedClient,
    private val discovery: RobotDiscovery,
    private val subnetProvider: () -> WifiSubnetInfo?,
    private val loadEndpoint: () -> RobotEndpoint,
    private val saveEndpoint: (String, Int) -> RobotEndpoint,
    private val nanoClock: () -> Long = System::nanoTime,
    private val autoDiscoverOnEmpty: Boolean = true,
) {
    private val ctrl = RobotControl(robotClient) { nanoClock() / 1_000_000L }
    private val statusLock = Any()
    private var serverSocket: ServerSocket? = null
    private var acceptThread: Thread? = null
    private var workerPool: ExecutorService? = null
    private val running = AtomicBoolean(false)
    private val discovering = AtomicBoolean(false)
    private val cameraSlots = Semaphore(4)

    @Volatile var port: Int = 0
        private set

    val launchToken: String = run {
        val raw = ByteArray(32)
        SecureRandom().nextBytes(raw)
        Base64.getUrlEncoder().withoutPadding().encodeToString(raw)
    }

    @Volatile private var endpoint: RobotEndpoint = loadEndpoint()
    @Volatile private var seenNs: Long = 0L
    @Volatile private var lastOnlineNs: Long = 0L
    @Volatile private var lastChangeNs: Long = 0L
    @Volatile private var lastStamp: Any? = null
    @Volatile private var cache: JSONObject = JSONObject().put("online", false)
    @Volatile private var expiryNs: Long = 0L

    fun start() {
        if (!running.compareAndSet(false, true)) return
        endpoint = loadEndpoint()
        val ss = ServerSocket(0, 50, InetAddress.getByName("127.0.0.1"))
        serverSocket = ss
        port = ss.localPort
        val pool = ThreadPoolExecutor(
            8,
            32,
            30L,
            TimeUnit.SECONDS,
            LinkedBlockingQueue(64),
            ThreadPoolExecutor.AbortPolicy(),
        )
        workerPool = pool
        val acceptor = Thread({
            while (running.get()) {
                val clientSocket = try {
                    ss.accept()
                } catch (_: IOException) {
                    if (!running.get()) break
                    continue
                }
                try {
                    pool.execute { handleClient(clientSocket) }
                } catch (_: Exception) {
                    try {
                        clientSocket.close()
                    } catch (_: IOException) {
                    }
                }
            }
        }, "solarix-local-httpd")
        acceptor.isDaemon = true
        acceptThread = acceptor
        acceptor.start()

        if (autoDiscoverOnEmpty && endpoint.host.isBlank()) {
            triggerInitialDiscovery()
        }
    }

    fun stop() {
        if (!running.compareAndSet(true, false)) return
        try {
            serverSocket?.close()
        } catch (_: IOException) {
        }
        serverSocket = null
        workerPool?.shutdownNow()
        workerPool = null
        acceptThread = null
    }

    fun launchUrl(): String = "http://127.0.0.1:$port/#$launchToken"

    private fun triggerInitialDiscovery() {
        if (!discovering.compareAndSet(false, true)) return
        val thread = Thread({
            try {
                val found = discovery.discover(endpoint.port, subnetProvider(), "")
                if (found.size == 1 && endpoint.host.isBlank()) {
                    val chosen = saveEndpoint(found[0].host, found[0].port)
                    applyNewEndpoint(chosen)
                }
            } catch (_: Exception) {
            } finally {
                discovering.set(false)
            }
        }, "solarix-init-discovery")
        thread.isDaemon = true
        thread.start()
    }

    fun onNetworkLost() {
        synchronized(statusLock) {
            cache = JSONObject().put("online", false)
            seenNs = 0L
            lastOnlineNs = 0L
            lastChangeNs = 0L
            lastStamp = null
            expiryNs = 0L
            ctrl.clearPlan()
            cameraFeed.clearCache()
        }
    }

    private fun isRetargetBlocked(): Boolean {
        synchronized(statusLock) {
            val isActive = RobotClient.strictBool(cache.opt("online")) == true &&
                RobotClient.strictBool(cache.opt("active")) == true
            return isActive || ctrl.pending != null
        }
    }

    private fun applyNewEndpoint(next: RobotEndpoint) {
        synchronized(statusLock) {
            endpoint = next
            cache = JSONObject().put("online", false)
            seenNs = 0L
            lastOnlineNs = 0L
            lastChangeNs = 0L
            lastStamp = null
            expiryNs = 0L
            ctrl.clearSession()
            cameraFeed.clearCache()
        }
    }

    private fun getStatusSnapshot(): JSONObject {
        synchronized(statusLock) {
            val now = nanoClock()
            if (seenNs > 0L && (now - seenNs) < 1_350_000_000L) {
                return JSONObject(cache.toString())
            }
            val current = endpoint
            if (current.host.isBlank()) {
                val offline = JSONObject().put("online", false)
                cache = offline
                seenNs = now
                return JSONObject(offline.toString())
            }
            val next = try {
                val d = robotClient.snapshot(current.host, current.port)
                val stamp = d.opt("stamp")
                val stampValid = stamp != null && stamp != JSONObject.NULL
                if (stampValid && stamp != lastStamp) {
                    lastStamp = stamp
                    lastChangeNs = now
                }
                if (!stampValid || lastChangeNs == 0L || (now - lastChangeNs) > 6_000_000_000L) {
                    JSONObject().put("online", false).put("stamp", stamp ?: JSONObject.NULL)
                } else {
                    d
                }
            } catch (_: Exception) {
                JSONObject().put("online", false)
            }
            cache = next
            seenNs = now
            lastOnlineNs = if (RobotClient.strictBool(next.opt("online")) == true) now else 0L
            return JSONObject(next.toString())
        }
    }

    private fun buildStatusPayload(): JSONObject {
        val d = getStatusSnapshot()
        val current = endpoint
        ctrl.reconcile(d, current.port)
        val enabled = nanoClock() < expiryNs
        return JSONObject(d.toString()).apply {
            put("local", true)
            put("enabled", enabled)
            put("ready", RobotClient.allowed(d))
            put("pending", ctrl.pending != null)
            put("lan", "")
            put("resettable", RobotClient.resettable(d))
            put("app_mode", true)
            put("robot_host", current.host)
            put("robot_port", current.port)
            put("discovering", discovering.get())
        }
    }

    private fun handleClient(socket: Socket) {
        socket.use { sock ->
            try {
                sock.soTimeout = 10_000
                val input = BufferedInputStream(sock.getInputStream())
                val req = readRequest(input) ?: return
                route(req, sock)
            } catch (_: Exception) {
                // Ignore client disconnect or malformed frame.
            }
        }
    }

    private data class ParsedRequest(
        val method: String,
        val path: String,
        val headers: Map<String, String>,
        val body: ByteArray,
        val framingError: Boolean = false,
    )

    private fun readRequest(input: BufferedInputStream): ParsedRequest? {
        val headerBytes = ByteArrayOutputStream()
        var state = 0
        while (headerBytes.size() < MAX_HEADER_BYTES) {
            val b = input.read()
            if (b < 0) return null
            headerBytes.write(b)
            state = when {
                state == 0 && b == '\r'.code -> 1
                state == 1 && b == '\n'.code -> 2
                state == 2 && b == '\r'.code -> 3
                state == 3 && b == '\n'.code -> 4
                b == '\r'.code -> 1
                else -> 0
            }
            if (state == 4) break
        }
        if (state != 4) return null
        val lines = headerBytes.toString(Charsets.ISO_8859_1.name()).split("\r\n")
        if (lines.isEmpty()) return null
        val requestParts = lines[0].split(' ')
        if (requestParts.size < 2) return null
        val method = requestParts[0].uppercase()
        val rawPath = requestParts[1].substringBefore('?')
        val headers = HashMap<String, String>()
        var contentLengthCount = 0
        var hasTransferEncoding = false
        for (i in 1 until lines.size) {
            val line = lines[i]
            if (line.isEmpty()) break
            val colon = line.indexOf(':')
            if (colon <= 0) continue
            val k = line.substring(0, colon).trim().lowercase()
            val v = line.substring(colon + 1).trim()
            if (k == "transfer-encoding") hasTransferEncoding = true
            if (k == "content-length") contentLengthCount++
            headers[k] = v
        }
        if (hasTransferEncoding || contentLengthCount > 1) {
            return ParsedRequest(method, rawPath, headers, ByteArray(0), framingError = true)
        }
        val rawLen = headers["content-length"]
        val parsedLen = if (rawLen != null) {
            if (rawLen.isEmpty() || !rawLen.all { it in '0'..'9' }) {
                return ParsedRequest(method, rawPath, headers, ByteArray(0), framingError = true)
            }
            rawLen.toIntOrNull() ?: return ParsedRequest(method, rawPath, headers, ByteArray(0), framingError = true)
        } else {
            null
        }
        if (method == "GET" && parsedLen != null && parsedLen != 0) {
            return ParsedRequest(method, rawPath, headers, ByteArray(0), framingError = true)
        }
        val body = if (method == "POST") {
            val len = parsedLen ?: return ParsedRequest(method, rawPath, headers, ByteArray(0), framingError = true)
            if (len !in 1 until MAX_POST_BYTES) {
                return ParsedRequest(method, rawPath, headers, ByteArray(0), framingError = true)
            }
            val buf = ByteArray(len)
            var offset = 0
            while (offset < len) {
                val n = input.read(buf, offset, len - offset)
                if (n < 0) return null
                offset += n
            }
            buf
        } else {
            ByteArray(0)
        }
        return ParsedRequest(method, rawPath, headers, body, framingError = false)
    }

    private fun route(req: ParsedRequest, socket: Socket) {
        if (req.framingError) {
            sendJson(socket, 400, JSONObject().put("msg", "잘못된 요청 형식입니다."))
            return
        }
        val expectedHost = "127.0.0.1:$port"
        if (req.headers["host"] != expectedHost) {
            sendJson(socket, 403, JSONObject())
            return
        }
        val isPost = req.method == "POST"
        if (!isPost && req.method != "GET") {
            sendJson(socket, 405, JSONObject())
            return
        }
        if (!isPost && req.path in STATIC_ASSETS) {
            val (assetName, mime) = STATIC_ASSETS.getValue(req.path)
            val data = assetLoader(assetName)
            if (data == null) {
                sendJson(socket, 404, JSONObject())
            } else {
                sendBytes(socket, 200, mime, data)
            }
            return
        }
        val authHeader = (req.headers["authorization"] ?: "").toByteArray(Charsets.UTF_8)
        val expectedAuth = "Bearer $launchToken".toByteArray(Charsets.UTF_8)
        if (!MessageDigest.isEqual(authHeader, expectedAuth)) {
            sendJson(socket, 401, JSONObject().put("msg", "접속 토큰이 유효하지 않습니다."))
            return
        }
        if (req.headers["x-solar"] != "1") {
            sendJson(socket, 403, JSONObject())
            return
        }
        if (!isPost) {
            handleGet(req, socket)
        } else {
            handlePost(req, socket)
        }
    }

    private fun handleGet(req: ParsedRequest, socket: Socket) {
        when (req.path) {
            "/status" -> {
                sendJson(socket, 200, buildStatusPayload())
            }
            "/camera/front", "/camera/rear" -> {
                val side = req.path.substringAfterLast('/')
                val current = endpoint
                if (current.host.isBlank() || !cameraSlots.tryAcquire()) {
                    sendJson(socket, 503, JSONObject())
                    return
                }
                val result = try {
                    cameraFeed.camera(current.host, current.port, side)
                } finally {
                    cameraSlots.release()
                }
                when (result) {
                    is CameraResult.Unchanged -> sendBytes(socket, 204, "application/json", ByteArray(0))
                    is CameraResult.Unavailable -> sendJson(socket, 503, JSONObject())
                    is CameraResult.Frame -> {
                        val ageMs = ((nanoClock() - result.startedNs) / 1_000_000L).coerceAtLeast(0L)
                        sendBytes(
                            socket,
                            200,
                            "image/jpeg",
                            result.data,
                            extraHeaders = mapOf(
                                "X-Video-Path" to result.via,
                                "X-Video-Age-Ms" to ageMs.toString(),
                            ),
                        )
                    }
                }
            }
            else -> sendJson(socket, 404, JSONObject())
        }
    }

    private fun handlePost(req: ParsedRequest, socket: Socket) {
        val expectedOrigin = "http://127.0.0.1:$port"
        val contentType = (req.headers["content-type"] ?: "").substringBefore(';').trim().lowercase()
        if (req.headers["origin"] != expectedOrigin || contentType != "application/json") {
            sendJson(socket, 403, JSONObject())
            return
        }
        val size = (req.headers["content-length"] ?: "").toIntOrNull() ?: 0
        if (size !in 1 until MAX_POST_BYTES || req.body.size != size) {
            sendJson(socket, 400, JSONObject())
            return
        }
        val params = try {
            JSONObject(req.body.toString(Charsets.UTF_8))
        } catch (_: Exception) {
            sendJson(socket, 400, JSONObject().put("msg", "요청 형식을 확인하세요."))
            return
        }

        try {
            when (req.path) {
                "/app/config" -> {
                    if (isRetargetBlocked()) {
                        sendJson(socket, 409, JSONObject().put("msg", "작업 진행 또는 시작 확인 중에는 로봇 주소를 변경할 수 없습니다."))
                        return
                    }
                    val host = params.optString("host").trim()
                    if (!RobotConfigStore.isValidLanIpv4(host)) {
                        throw IllegalArgumentException("유효한 내부망 IPv4 주소를 입력하세요.")
                    }
                    val targetPort = if (params.has("port") && params.opt("port") != JSONObject.NULL) {
                        RobotClient.finiteDouble(params.opt("port"))?.toInt()
                            ?: throw IllegalArgumentException("포트는 1부터 65535 사이여야 합니다.")
                    } else {
                        RobotConfigStore.DEFAULT_PORT
                    }
                    if (!RobotConfigStore.isValidPort(targetPort)) {
                        throw IllegalArgumentException("포트는 1부터 65535 사이여야 합니다.")
                    }
                    val saved = saveEndpoint(host, targetPort)
                    applyNewEndpoint(saved)
                    val snap = getStatusSnapshot()
                    val online = RobotClient.strictBool(snap.opt("online")) == true
                    val msg = if (online) {
                        "연결됨 · ${saved.host}:${saved.port}"
                    } else {
                        "주소 저장 완료 · 로봇 응답 대기 중 (${saved.host}:${saved.port})"
                    }
                    sendJson(
                        socket,
                        200,
                        JSONObject()
                            .put("msg", msg)
                            .put("host", saved.host)
                            .put("port", saved.port)
                            .put("online", online),
                    )
                }
                "/app/discover" -> {
                    if (isRetargetBlocked()) {
                        sendJson(socket, 409, JSONObject().put("msg", "작업 진행 또는 시작 확인 중에는 로봇 주소를 변경할 수 없습니다."))
                        return
                    }
                    val requestedPort = if (params.has("port") && params.opt("port") != JSONObject.NULL) {
                        RobotClient.finiteDouble(params.opt("port"))?.toInt() ?: endpoint.port
                    } else {
                        endpoint.port
                    }
                    if (!RobotConfigStore.isValidPort(requestedPort)) {
                        throw IllegalArgumentException("포트는 1부터 65535 사이여야 합니다.")
                    }
                    if (!discovering.compareAndSet(false, true)) {
                        sendJson(socket, 409, JSONObject().put("msg", "이미 자동 검색 중입니다."))
                        return
                    }
                    val found = try {
                        discovery.discover(requestedPort, subnetProvider(), endpoint.host)
                    } finally {
                        discovering.set(false)
                    }
                    val arr = JSONArray()
                    for (r in found) {
                        arr.put(
                            JSONObject()
                                .put("host", r.host)
                                .put("port", r.port)
                                .put("board_id", r.boardId),
                        )
                    }
                    if (found.size == 1 && !isRetargetBlocked()) {
                        val saved = saveEndpoint(found[0].host, found[0].port)
                        applyNewEndpoint(saved)
                    }
                    val msg = when {
                        found.isEmpty() -> "같은 Wi-Fi에서 로봇을 찾지 못했습니다. IP를 직접 입력하세요."
                        found.size == 1 -> "로봇 발견 및 연결 설정 완료 · ${found[0].host}:${found[0].port}"
                        else -> "로봇 ${found.size}대 발견 · 목록에서 선택하세요."
                    }
                    sendJson(socket, 200, JSONObject().put("msg", msg).put("robots", arr))
                }
                "/estop", "/reset" -> {
                    val isEstop = req.path == "/estop"
                    if (!isEstop && params.optString("confirm") != "reset") {
                        sendJson(socket, 403, JSONObject())
                        return
                    }
                    expiryNs = 0L
                    ctrl.clearPlan()
                    val snapshotCopy: JSONObject
                    val onlineAtCopy: Long
                    val target: RobotEndpoint
                    synchronized(statusLock) {
                        snapshotCopy = JSONObject(cache.toString())
                        onlineAtCopy = lastOnlineNs
                        target = endpoint
                    }
                    if (
                        target.host.isBlank() ||
                        RobotClient.strictBool(snapshotCopy.opt("online")) != true ||
                        onlineAtCopy == 0L ||
                        (nanoClock() - onlineAtCopy) > 7_000_000_000L
                    ) {
                        sendJson(socket, 409, JSONObject().put("msg", "통신 미확인 · 즉시 현장 비상정지 장치를 사용하세요."))
                        return
                    }
                    synchronized(statusLock) { seenNs = 0L }
                    val answer = try {
                        if (isEstop) ctrl.emergency(target.host, target.port)
                        else ctrl.reset(target.host, target.port)
                    } catch (_: Exception) {
                        sendJson(socket, 409, JSONObject().put("msg", "요청 미확인 · 현장 안전장치를 확인하세요."))
                        return
                    }
                    sendJson(socket, 200, answer)
                }
                "/enable" -> {
                    val turnOn = RobotClient.strictBool(params.opt("on")) == true
                    val current = endpoint
                    if (turnOn && ctrl.blocked) {
                        if (current.host.isBlank()) {
                            sendJson(socket, 409, JSONObject().put("msg", "로봇 연결 확인 필요"))
                            return
                        }
                        val fresh = robotClient.snapshot(current.host, current.port)
                        if (!RobotClient.allowed(fresh)) {
                            sendJson(socket, 409, JSONObject().put("msg", "안전 상태와 진단을 확인하세요."))
                            return
                        }
                        ctrl.blocked = false
                    }
                    expiryNs = if (turnOn) nanoClock() + 600_000_000_000L else 0L
                    sendJson(socket, 200, JSONObject().put("msg", "권한 변경 완료"))
                }
                "/plan", "/start", "/return", "/stop" -> {
                    val act = req.path.substring(1)
                    if (act != "stop" && nanoClock() >= expiryNs) {
                        sendJson(socket, 403, JSONObject().put("msg", "상단에서 제어를 허용하세요"))
                        return
                    }
                    val d = getStatusSnapshot()
                    if (RobotClient.strictBool(d.opt("online")) != true) {
                        sendJson(socket, 409, JSONObject().put("msg", "연결 확인 필요"))
                        return
                    }
                    val current = endpoint
                    if ((act == "start" || act == "return") && params.optString("confirm") != act) {
                        sendJson(socket, 400, JSONObject())
                        return
                    }
                    if (act == "start") {
                        val fresh = robotClient.snapshot(current.host, current.port)
                        if (!RobotClient.allowed(fresh) || ctrl.blocked || nanoClock() >= expiryNs) {
                            sendJson(socket, 409, JSONObject().put("msg", "제어 권한, 안전 상태 및 엔코더 준비를 확인하세요."))
                            return
                        }
                        val ackList = mutableListOf<String>()
                        val ackArr = params.optJSONArray("ack")
                        if (ackArr != null) {
                            for (i in 0 until ackArr.length()) {
                                val item = ackArr.opt(i)
                                if (item != null && item != JSONObject.NULL) ackList.add(item.toString())
                            }
                        }
                        if (RobotClient.warnings(fresh) != ackList) {
                            sendJson(socket, 409, JSONObject().put("msg", "진단 내용이 변경됐습니다. 갱신 후 다시 확인하세요."))
                            return
                        }
                    }
                    val answer = ctrl.run(current.host, current.port, act, params)
                    synchronized(statusLock) { seenNs = 0L }
                    sendJson(socket, 200, answer)
                }
                else -> sendJson(socket, 404, JSONObject())
            }
        } catch (e: RobotRejectedException) {
            sendJson(socket, 409, JSONObject().put("msg", "제어기 응답 · ${e.message}"))
        } catch (e: IllegalArgumentException) {
            val m = e.message
            val msg = if (!m.isNullOrEmpty() && m.length < 80) m else "요청 값을 확인하세요."
            sendJson(socket, 409, JSONObject().put("msg", msg))
        } catch (_: Exception) {
            sendJson(socket, 409, JSONObject().put("msg", "응답 미확인 · 재전송 전 로봇 상태를 확인하세요."))
        }
    }

    private fun sendJson(socket: Socket, code: Int, payload: JSONObject) {
        val data = payload.toString().toByteArray(Charsets.UTF_8)
        sendBytes(socket, code, "application/json; charset=utf-8", data)
    }

    private fun sendBytes(
        socket: Socket,
        code: Int,
        mime: String,
        data: ByteArray,
        extraHeaders: Map<String, String> = emptyMap(),
    ) {
        val reason = when (code) {
            200 -> "OK"
            204 -> "No Content"
            400 -> "Bad Request"
            401 -> "Unauthorized"
            403 -> "Forbidden"
            404 -> "Not Found"
            405 -> "Method Not Allowed"
            409 -> "Conflict"
            503 -> "Service Unavailable"
            else -> "OK"
        }
        val sb = StringBuilder()
        sb.append("HTTP/1.1 ").append(code).append(' ').append(reason).append("\r\n")
        sb.append("Content-Type: ").append(mime).append("\r\n")
        sb.append("Cache-Control: no-store\r\n")
        sb.append("X-Frame-Options: DENY\r\n")
        sb.append("Referrer-Policy: no-referrer\r\n")
        sb.append("X-Content-Type-Options: nosniff\r\n")
        sb.append("Content-Security-Policy: ").append(CSP_HEADER).append("\r\n")
        sb.append("Content-Length: ").append(data.size).append("\r\n")
        sb.append("Connection: close\r\n")
        for ((k, v) in extraHeaders) {
            sb.append(k).append(": ").append(v).append("\r\n")
        }
        sb.append("\r\n")
        val out = socket.getOutputStream()
        out.write(sb.toString().toByteArray(Charsets.ISO_8859_1))
        if (data.isNotEmpty() && code != 204) {
            out.write(data)
        }
        out.flush()
    }

    companion object {
        private const val MAX_HEADER_BYTES = 16_384
        private const val MAX_POST_BYTES = 4096
        private const val CSP_HEADER =
            "default-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'"

        private val STATIC_ASSETS = mapOf(
            "/" to ("dashboard/index.html" to "text/html; charset=utf-8"),
            "/ui.js" to ("dashboard/ui.js" to "text/javascript; charset=utf-8"),
            "/ui.css" to ("dashboard/ui.css" to "text/css; charset=utf-8"),
        )
    }
}
