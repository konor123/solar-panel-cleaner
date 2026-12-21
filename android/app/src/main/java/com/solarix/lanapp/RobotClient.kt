package com.solarix.lanapp

import org.json.JSONArray
import org.json.JSONException
import org.json.JSONObject
import java.io.IOException
import java.util.UUID
import java.util.concurrent.locks.ReentrantLock

class RobotRejectedException(
    val httpCode: Int?,
    val payload: JSONObject,
) : RuntimeException(buildMessage(httpCode, payload)) {
    val definite: Boolean = run {
        val rawRejected = payload.opt("start_rejected")
        val explicitTrue = rawRejected is Boolean && rawRejected
        val explicitFalse = rawRejected is Boolean && !rawRejected
        val okFalse = (payload.opt("ok") as? Boolean) == false
        val jobId = payload.opt("job_id")
        val noJob = jobId == null || jobId == JSONObject.NULL || (jobId is String && jobId.isEmpty())
        explicitTrue || (httpCode == 400 && okFalse && noJob && !explicitFalse)
    }

    companion object {
        private fun buildMessage(code: Int?, d: JSONObject): String {
            val label = if (code != null && code > 0) "HTTP $code" else "장치 응답"
            val reasonObj = listOf("error", "message", "detail")
                .map { d.opt(it) }
                .firstOrNull { it != null && it != JSONObject.NULL && it.toString().isNotEmpty() }
            val reason = (reasonObj?.toString() ?: "상세 사유 없음").take(600)
            return "$label · $reason"
        }
    }
}

class RobotClient(
    private val transport: HttpTransport,
    private val clockMs: () -> Long = System::currentTimeMillis,
) {
    @Throws(IOException::class, RobotRejectedException::class, IllegalArgumentException::class)
    fun call(
        host: String,
        port: Int,
        route: String,
        data: JSONObject? = null,
        connectTimeoutMs: Int = 3000,
        readTimeoutMs: Int = 3000,
    ): JSONObject {
        val path = when (route) {
            "telemetry" -> "/api/v1/device/telemetry"
            "estop" -> "/api/v1/safety/estop"
            "reset" -> "/api/v1/safety/reset"
            else -> "$API_PREFIX$route"
        }
        val bodyBytes = data?.toString()?.toByteArray(Charsets.UTF_8)
        val resp = transport.request(
            url = "http://$host:$port$path",
            method = if (bodyBytes != null) "POST" else "GET",
            jsonBody = bodyBytes,
            connectTimeoutMs = connectTimeoutMs,
            readTimeoutMs = readTimeoutMs,
            maxBytes = 2_500_000,
        )
        val decoded = try {
            JSONObject(resp.body.toString(Charsets.UTF_8))
        } catch (e: JSONException) {
            throw IOException("Invalid JSON response from robot", e)
        }
        val okVal = decoded.opt("ok")
        if (resp.code !in 200..299 || okVal == false) {
            throw RobotRejectedException(resp.code, decoded)
        }
        if (okVal != true && route != "coverage-start") {
            throw IllegalArgumentException("장치 응답 형식 확인 필요")
        }
        return decoded
    }

    @Throws(IOException::class, RobotRejectedException::class, IllegalArgumentException::class)
    fun status(
        host: String,
        port: Int,
        connectTimeoutMs: Int = 3000,
        readTimeoutMs: Int = 3000,
    ): JSONObject {
        val d = call(
            host = host,
            port = port,
            route = "status",
            connectTimeoutMs = connectTimeoutMs,
            readTimeoutMs = readTimeoutMs,
        )
        val boardId = d.optJSONObject("recipe")
            ?.optJSONObject("distance_reference")
            ?.opt("board_id")
            ?.takeIf { it is String } as? String
        if (boardId.isNullOrBlank()) {
            throw IllegalArgumentException("장치 정보(board_id) 미확인")
        }
        return d
    }

    @Throws(IOException::class, RobotRejectedException::class, IllegalArgumentException::class)
    fun snapshot(host: String, port: Int): JSONObject {
        val d = status(host, port)
        val a = call(host, port, "telemetry")
        return buildSnapshot(host, d, a)
    }

    companion object {
        const val API_PREFIX = "/api/v1/multisensor/area-coverage-v63r3/"

        private val ALLOWED_STATES = setOf("IDLE", "STOPPED", "COMPLETED")
        private val ALLOWED_DIAG = setOf("OK", "NORMAL", "READY", "FAULT")
        private val ALLOWED_BASE = setOf("LOCKED", "LOCKED_ZERO")
        private val ALLOWED_SAFETY = setOf("STOPPED", "READY", "IDLE")
        private val ESTOP_STATES = setOf("ESTOP", "E_STOP", "EMERGENCY_STOP", "ESTOPPED", "ESTOP_LATCHED")

        fun buildSnapshot(host: String, d: JSONObject, a: JSONObject): JSONObject {
            val j = d.optJSONObject("square_job") ?: JSONObject()
            val live = strictBool(j.opt("active")) == true
            val p = if (live) j.optJSONObject("progress") ?: JSONObject() else JSONObject()
            val b = a.optJSONObject("telemetry") ?: JSONObject()
            val tof = d.optJSONObject("tof") ?: JSONObject()
            val rear = d.optJSONObject("rear_tof") ?: JSONObject()
            val ages = tof.optJSONObject("channel_ages_sec") ?: JSONObject()
            val distances = tof.optJSONObject("distances_mm") ?: JSONObject()

            val sensors = JSONArray()
            for (ch in listOf("2", "3", "4")) {
                val age = finiteDouble(ages.opt(ch))
                if (age != null && age in 0.0..2.5) {
                    sensors.put(distances.opt(ch) ?: JSONObject.NULL)
                } else {
                    sensors.put(JSONObject.NULL)
                }
            }
            val rearValid = strictBool(rear.opt("valid")) == true
            val rearAge = finiteDouble(rear.opt("age_sec")) ?: 0.0
            if (rearValid && rearAge <= 2.5) {
                sensors.put(rear.opt("range_mm") ?: JSONObject.NULL)
            } else {
                sensors.put(JSONObject.NULL)
            }

            val vpos = p.optJSONObject("vertical_pos") ?: JSONObject()
            val seg = p.optJSONObject("r4_segment") ?: JSONObject()
            val pos = JSONArray()
            if (vpos.has("x_m") && vpos.has("y_m")) {
                pos.put(vpos.opt("x_m") ?: JSONObject.NULL)
                pos.put(vpos.opt("y_m") ?: JSONObject.NULL)
                val yawDeg = finiteDouble(vpos.opt("yaw_deg"))
                pos.put(if (yawDeg != null) Math.toRadians(yawDeg) else JSONObject.NULL)
            } else {
                pos.put(seg.opt("along_m") ?: JSONObject.NULL)
                pos.put(seg.opt("right_m") ?: JSONObject.NULL)
                pos.put(seg.opt("yaw_rad") ?: JSONObject.NULL)
            }

            val planSegments = j.optJSONObject("coverage_plan")?.optJSONArray("segments") ?: JSONArray()
            val baseObj = b.optJSONObject("base") ?: JSONObject()
            val safetyObj = b.optJSONObject("safety") ?: JSONObject()
            val diagObj = b.optJSONObject("diagnostics") ?: JSONObject()
            val agesObj = a.optJSONObject("ages_sec") ?: JSONObject()
            val softwareObj = d.optJSONObject("software") ?: JSONObject()
            val fusionStates = d.optJSONObject("fusion")?.optJSONObject("states") ?: JSONObject()
            val startupObj = d.optJSONObject("startup") ?: JSONObject()
            val jobIdVal = j.opt("job_id")
            val hasJobId = jobIdVal != null && jobIdVal != JSONObject.NULL && jobIdVal.toString().isNotEmpty()
            val errorRaw = j.opt("error")
            val errorStr = if (errorRaw == null || errorRaw == JSONObject.NULL) "" else errorRaw.toString().take(150)

            return JSONObject().apply {
                put("online", true)
                put("via", host)
                put("coverage", if (hasJobId) b.opt("coverage") ?: JSONObject.NULL else JSONObject.NULL)
                put("attitude", if (live) b.opt("attitude") ?: JSONObject.NULL else JSONObject.NULL)
                put("patch", softwareObj.opt("firmware_patch") ?: JSONObject.NULL)
                put("active", live)
                put("own", strictBool(d.opt("is_this_version")) == true)
                put("job", jobIdVal ?: JSONObject.NULL)
                put("state", j.opt("state") ?: JSONObject.NULL)
                put("error", errorStr)
                put("kind", p.opt("kind") ?: JSONObject.NULL)
                put("sensors", sensors)
                put("edges", fusionStates)
                put("row", p.opt("row") ?: JSONObject.NULL)
                put("rows", p.opt("row_limit") ?: JSONObject.NULL)
                put("scanned", p.opt("scanned_m") ?: JSONObject.NULL)
                put("heading", p.opt("heading_error_deg") ?: JSONObject.NULL)
                put("pos", pos)
                put("plan_segments", planSegments)
                put("vertical_cfg", d.optJSONObject("vertical_config") ?: JSONObject())
                put("leg_idx", vpos.opt("leg_idx") ?: JSONObject.NULL)
                put("leg_count", vpos.opt("leg_count") ?: JSONObject.NULL)
                put("ros", a.opt("ros_online") ?: JSONObject.NULL)
                put("base", baseObj.opt("state") ?: JSONObject.NULL)
                put("safety", safetyObj.opt("state") ?: JSONObject.NULL)
                put("diag", diagObj.opt("state") ?: JSONObject.NULL)
                put("encoder", startupObj.opt("encoder_ready") ?: JSONObject.NULL)
                put("stamp", a.opt("timestamp_ms") ?: JSONObject.NULL)
                put("issues", diagObj.optJSONArray("issues") ?: JSONArray())
                put("diag_age", agesObj.opt("diagnostics") ?: JSONObject.NULL)
                put("locked", baseObj.opt("locked") ?: JSONObject.NULL)
                put("output", baseObj.opt("output_enabled") ?: JSONObject.NULL)
                put("motion", safetyObj.opt("motion_enabled") ?: JSONObject.NULL)
                put("safety_age", agesObj.opt("safety") ?: JSONObject.NULL)
                put("base_age", agesObj.opt("base") ?: JSONObject.NULL)
            }
        }

        fun allowed(d: JSONObject): Boolean {
            if (strictBool(d.opt("online")) != true) return false
            if (strictBool(d.opt("active")) != false) return false
            if (d.optString("state") !in ALLOWED_STATES) return false
            if (strictBool(d.opt("encoder")) != true) return false
            if (strictBool(d.opt("ros")) != true) return false
            if (d.optString("diag") !in ALLOWED_DIAG) return false
            if (d.optString("base") !in ALLOWED_BASE) return false
            if (d.optString("safety") !in ALLOWED_SAFETY) return false
            if (strictBool(d.opt("locked")) != true) return false
            if (strictBool(d.opt("motion")) != false) return false
            if (strictBool(d.opt("output")) != false) return false
            val safetyAge = finiteDouble(d.opt("safety_age")) ?: return false
            val baseAge = finiteDouble(d.opt("base_age")) ?: return false
            return safetyAge in 0.0..2.0 && baseAge in 0.0..2.0
        }

        fun resettable(d: JSONObject): Boolean {
            if (strictBool(d.opt("online")) != true) return false
            if (strictBool(d.opt("active")) != false) return false
            if (strictBool(d.opt("locked")) != true) return false
            if (strictBool(d.opt("output")) != false) return false
            if (strictBool(d.opt("motion")) != false) return false
            val safetyAge = finiteDouble(d.opt("safety_age")) ?: return false
            val baseAge = finiteDouble(d.opt("base_age")) ?: return false
            if (safetyAge !in 0.0..2.0 || baseAge !in 0.0..2.0) return false
            return d.optString("safety") in ESTOP_STATES || d.optString("base") in ESTOP_STATES
        }

        fun warnings(d: JSONObject): List<String> {
            val out = sortedSetOf<String>()
            val issues = d.optJSONArray("issues")
            if (issues != null) {
                for (i in 0 until issues.length()) {
                    val v = issues.opt(i)
                    if (v != null && v != JSONObject.NULL) {
                        out.add(v.toString())
                    }
                }
            }
            if (d.optString("diag") == "FAULT") {
                out.add("FAULT")
            }
            return out.toList()
        }

        fun strictBool(value: Any?): Boolean? = if (value is Boolean) value else null

        fun finiteDouble(value: Any?): Double? {
            if (value == null || value == JSONObject.NULL || value is Boolean) return null
            val num = when (value) {
                is Number -> value.toDouble()
                else -> return null
            }
            return if (num.isFinite()) num else null
        }

        fun nullableString(value: Any?): String? {
            if (value == null || value == JSONObject.NULL) return null
            return value.toString()
        }
    }
}

class RobotControl(
    private val client: RobotClient,
    private val monotonicMs: () -> Long = { System.nanoTime() / 1_000_000L },
) {
    data class PendingStart(
        val beforeJobId: String?,
        val requestId: String,
        var lastCheckMs: Long,
        var badRequest: Boolean = false,
    )

    data class StoredPlan(
        val target: String,
        val key: String,
        val createdAtMs: Long,
        val body: JSONObject,
        val beforeJobId: String?,
    )

    private val lock = ReentrantLock()
    @Volatile var pending: PendingStart? = null
        private set
    @Volatile var plan: StoredPlan? = null
        private set
    @Volatile var blocked: Boolean = false

    fun clearSession() {
        plan = null
        pending = null
    }

    fun clearPlan() {
        plan = null
    }

    fun reconcile(d: JSONObject, port: Int) {
        if (pending == null || RobotClient.strictBool(d.opt("online")) != true) return
        if (!lock.tryLock()) return
        try {
            val item = pending ?: return
            val jobId = RobotClient.nullableString(d.opt("job"))
            if (!jobId.isNullOrEmpty() && jobId != item.beforeJobId) {
                pending = null
                return
            }
            val now = monotonicMs()
            if (now - item.lastCheckMs < 3000L) return
            item.lastCheckMs = now
            val target = d.optString("via")
            if (target.isEmpty()) return
            val r = try {
                client.call(target, port, "start-receipt?request_id=${item.requestId}")
            } catch (_: Exception) {
                return
            }
            if (r.optString("request_id") != item.requestId) return
            if (RobotClient.strictBool(r.opt("start_rejected")) == true) {
                pending = null
            } else if (
                RobotClient.strictBool(r.opt("found")) == false &&
                RobotClient.strictBool(d.opt("active")) == false &&
                item.badRequest
            ) {
                pending = null
            }
        } finally {
            lock.unlock()
        }
    }

    fun emergency(host: String, port: Int): JSONObject {
        blocked = true
        plan = null
        client.call(host, port, "estop", JSONObject())
        return JSONObject().put("msg", "비상정지 요청 수신 응답 · 현장에서 정지 여부를 확인하세요.")
    }

    fun reset(host: String, port: Int): JSONObject {
        if (!lock.tryLock()) throw IllegalArgumentException("다른 명령 처리 중")
        try {
            if (!RobotClient.resettable(client.snapshot(host, port))) {
                throw IllegalArgumentException("비상정지 상태와 구동 잠금을 확인하세요.")
            }
            client.call(host, port, "reset", JSONObject())
            plan = null
            return JSONObject().put("msg", "리셋 응답 수신 · 구동 잠금과 안전 상태를 확인하세요.")
        } finally {
            lock.unlock()
        }
    }

    fun run(host: String, port: Int, action: String, params: JSONObject): JSONObject {
        if (action !in setOf("stop", "return", "plan", "start")) {
            throw IllegalArgumentException("지원하지 않는 명령")
        }
        val targetKey = "$host:$port"
        if (action == "stop") {
            val d = client.status(host, port)
            val isOwnActive = RobotClient.strictBool(d.opt("is_this_version")) == true &&
                RobotClient.strictBool(d.optJSONObject("square_job")?.opt("active")) == true
            if (!isOwnActive && pending == null) {
                throw IllegalArgumentException("현재 제어 대상 없음")
            }
            client.call(host, port, "stop", JSONObject())
            return JSONObject().put("msg", "정지 요청 전달 · 정지 상태를 확인하세요")
        }
        if (!lock.tryLock()) throw IllegalArgumentException("처리 중")
        try {
            if (blocked) throw IllegalArgumentException("제어 권한 재확인 필요")
            val d = client.status(host, port)
            val j = d.optJSONObject("square_job") ?: JSONObject()
            if (action == "return") {
                val isOwn = RobotClient.strictBool(d.opt("is_this_version")) == true
                val active = RobotClient.strictBool(j.opt("active")) == true
                val jobId = RobotClient.nullableString(j.opt("job_id"))
                val requestedJob = RobotClient.nullableString(params.opt("job"))
                if (!isOwn || !active || jobId.isNullOrEmpty() || jobId != requestedJob) {
                    throw IllegalArgumentException("작업 재확인 필요")
                }
                if (blocked) throw IllegalArgumentException("비상정지 요청 중")
                client.call(host, port, "return", JSONObject())
                return JSONObject().put("msg", "복귀 요청 전달")
            }
            if (RobotClient.strictBool(j.opt("active")) != false) {
                throw IllegalArgumentException("대기 상태 확인 필요")
            }
            val currentJobId = RobotClient.nullableString(j.opt("job_id"))
            val currentPending = pending
            if (currentPending != null) {
                if (!currentJobId.isNullOrEmpty() && currentJobId != currentPending.beforeJobId) {
                    pending = null
                } else {
                    throw IllegalArgumentException("이전 시작 요청 확인 중 · 상태를 확인하세요")
                }
            }
            if (action == "plan") {
                plan = null
                val body = JSONObject()
                val lengthM = RobotClient.finiteDouble(params.opt("length_m"))
                    ?: throw IllegalArgumentException("길이와 폭 확인")
                val widthM = RobotClient.finiteDouble(params.opt("width_m"))
                    ?: throw IllegalArgumentException("길이와 폭 확인")
                if (lengthM <= 0.0 || widthM <= 0.0) throw IllegalArgumentException("길이와 폭 확인")
                body.put("length_m", lengthM)
                body.put("width_m", widthM)
                for (opt in listOf("dock_exit_m", "uphill_scale", "downhill_scale", "x_uphill_wheel_ratio")) {
                    if (params.has(opt) && params.opt(opt) != JSONObject.NULL) {
                        val v = RobotClient.finiteDouble(params.opt(opt))
                            ?: throw IllegalArgumentException("길이와 폭 확인")
                        if (v <= 0.0) throw IllegalArgumentException("길이와 폭 확인")
                        body.put(opt, v)
                    }
                }
                val p = client.call(host, port, "coverage-plan", body).optJSONObject("plan")
                    ?: throw IllegalArgumentException("계획 ID 미수신")
                val planId = RobotClient.nullableString(p.opt("plan_id"))
                if (planId.isNullOrEmpty()) throw IllegalArgumentException("계획 ID 미수신")
                val key = UUID.randomUUID().toString().replace("-", "")
                val reqId = UUID.randomUUID().toString().replace("-", "")
                val startBody = JSONObject(body.toString())
                    .put("plan_id", planId)
                    .put("request_id", reqId)
                plan = StoredPlan(
                    target = targetKey,
                    key = key,
                    createdAtMs = monotonicMs(),
                    body = startBody,
                    beforeJobId = currentJobId,
                )
                return JSONObject().apply {
                    put("msg", "세로 N자 ${p.opt("width_m")} × ${p.opt("length_m")} m · ${p.opt("rows")}행")
                    put("key", key)
                    put("segments", p.optJSONArray("segments") ?: JSONArray())
                    put("rows", p.opt("rows") ?: JSONObject.NULL)
                }
            }
            val item = plan
            plan = null
            val requestedKey = RobotClient.nullableString(params.opt("key"))
            if (
                item == null ||
                item.target != targetKey ||
                item.key != requestedKey ||
                monotonicMs() - item.createdAtMs > 90_000L ||
                item.beforeJobId != currentJobId
            ) {
                throw IllegalArgumentException("계획을 다시 확인하세요")
            }
            if (blocked) throw IllegalArgumentException("비상정지 요청 중")
            val pendingItem = PendingStart(
                beforeJobId = currentJobId,
                requestId = item.body.getString("request_id"),
                lastCheckMs = monotonicMs(),
            )
            pending = pendingItem
            try {
                client.call(host, port, "coverage-start", item.body)
            } catch (exc: RobotRejectedException) {
                if (exc.definite) {
                    pending = null
                } else {
                    pendingItem.badRequest = (exc.message ?: "").startsWith("HTTP 400")
                }
                throw exc
            }
            return JSONObject().put("msg", "시작 요청 전달 · 작업 상태 확인")
        } finally {
            lock.unlock()
        }
    }
}
