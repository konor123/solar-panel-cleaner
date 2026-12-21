package com.solarix.lanapp

import org.json.JSONObject
import java.util.concurrent.CompletableFuture
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.TimeUnit
import java.util.concurrent.TimeoutException

sealed class CameraResult {
    data class Frame(
        val data: ByteArray,
        val via: String,
        val startedNs: Long,
        val hint: String = "",
    ) : CameraResult()

    object Unchanged : CameraResult()
    object Unavailable : CameraResult()
}

class CameraFeedClient(
    private val transport: HttpTransport,
    private val nanoClock: () -> Long = System::nanoTime,
    private val fallbackPort: Int = 8090,
) {
    data class FreshnessCandidate(
        val stampSec: Double?,
        val analysisId: Int?,
        val source: String,
    )

    class Freshness {
        private var lastStamp = -1e9
        private var analysis: Int? = null
        private var acceptedSec = -1e9

        @Synchronized
        fun check(info: JSONObject, nowSec: Double): FreshnessCandidate? {
            if (info.opt("image_available") == false) return null
            val age = RobotClient.finiteDouble(info.opt("image_age_sec"))
                ?: return FreshnessCandidate(null, null, "")
            if (age < 0.0 || age >= 1.8) return null
            val src = info.optString("image_source")
            val rawFrameId = info.opt("frame_id")
            val number = if (src == "annotated" && rawFrameId is Int) rawFrameId else null
            val stamp = nowSec - age
            if (stamp < lastStamp - 0.04) return null
            val prevAnalysis = analysis
            if (number != null && prevAnalysis != null && number <= prevAnalysis) {
                if (number == prevAnalysis || nowSec - acceptedSec < 4.0) return null
            }
            return FreshnessCandidate(
                stampSec = stamp,
                analysisId = number,
                source = if (src == "raw" || src == "annotated") src else "",
            )
        }

        @Synchronized
        fun commit(candidate: FreshnessCandidate, nowSec: Double) {
            if (candidate.stampSec != null) {
                lastStamp = maxOf(candidate.stampSec, lastStamp)
            }
            if (candidate.analysisId != null) {
                analysis = candidate.analysisId
                acceptedSec = nowSec
            }
        }
    }

    private data class Key(val host: String, val port: Int, val side: String)

    private val lock = Any()
    private val pending = ConcurrentHashMap<Key, CompletableFuture<CameraResult>>()
    private val lastFrame = ConcurrentHashMap<Key, CameraResult.Frame>()
    private val clocks = ConcurrentHashMap<Key, Freshness>()

    fun clearCache() {
        synchronized(lock) {
            lastFrame.clear()
            clocks.clear()
        }
    }

    fun camera(host: String, port: Int, side: String): CameraResult {
        if (side != "front" && side != "rear") return CameraResult.Unavailable
        val key = Key(host, port, side)
        val future: CompletableFuture<CameraResult>
        val owner: Boolean
        synchronized(lock) {
            val recent = lastFrame[key]
            if (recent != null && (nanoClock() - recent.startedNs) < 125_000_000L) {
                return recent
            }
            val existing = pending[key]
            if (existing != null) {
                future = existing
                owner = false
            } else {
                future = CompletableFuture()
                pending[key] = future
                owner = true
            }
        }
        if (!owner) {
            return try {
                future.get(1950L, TimeUnit.MILLISECONDS)
            } catch (_: TimeoutException) {
                CameraResult.Unavailable
            } catch (_: Exception) {
                CameraResult.Unavailable
            }
        }
        var result: CameraResult = CameraResult.Unavailable
        try {
            result = fetch(key)
            return result
        } finally {
            synchronized(lock) {
                if (result is CameraResult.Frame) {
                    lastFrame[key] = result
                }
                pending.remove(key)
                future.complete(result)
            }
        }
    }

    private fun fetch(key: Key): CameraResult {
        val startNs = nanoClock()
        val preview = readJpeg(key.host, key.port, "preview", key.side, startNs)
        if (isValidJpeg(preview)) {
            if (elapsedSec(startNs) >= 1.5) return CameraResult.Unchanged
            return CameraResult.Frame(preview!!, "Wi-Fi", startNs, "preview")
        }

        val clock = clocks.computeIfAbsent(key) { Freshness() }
        val beforeSec = nowSec()
        val info = readMetadata(key.host, key.side)
        val midSec = (beforeSec + nowSec()) / 2.0
        val candidate = clock.check(info, midSec) ?: return CameraResult.Unchanged
        val originSec = if (candidate.stampSec != null) minOf(startNs / 1e9, candidate.stampSec) else startNs / 1e9
        if (nowSec() - originSec >= 1.0) return CameraResult.Unchanged

        val data = readJpeg(key.host, fallbackPort, "camera", key.side, (originSec * 1e9).toLong())
        if (!isValidJpeg(data)) return CameraResult.Unavailable
        val finishedSec = nowSec()
        if (finishedSec - originSec >= 1.98) return CameraResult.Unchanged
        clock.commit(candidate, finishedSec)
        return CameraResult.Frame(data!!, "Wi-Fi", (originSec * 1e9).toLong(), candidate.source)
    }

    private fun readMetadata(host: String, side: String): JSONObject {
        return try {
            val resp = transport.request(
                url = "http://$host:$fallbackPort/api/v1/vision/dirt/status",
                connectTimeoutMs = 550,
                readTimeoutMs = 550,
                maxBytes = 65_536,
            )
            if (resp.code != 200) return JSONObject()
            JSONObject(resp.body.toString(Charsets.UTF_8))
                .optJSONObject("cameras")
                ?.optJSONObject(side)
                ?: JSONObject()
        } catch (_: Exception) {
            JSONObject()
        }
    }

    private fun readJpeg(host: String, port: Int, route: String, side: String, originNs: Long): ByteArray? {
        val leftMs = (1900.0 - (nanoClock() - originNs) / 1e6).toInt()
        if (leftMs <= 0) return null
        return try {
            val resp = transport.request(
                url = "http://$host:$port/api/v1/$route/$side.jpg",
                connectTimeoutMs = leftMs.coerceAtMost(1000),
                readTimeoutMs = leftMs,
                maxBytes = MAX_JPEG_BYTES,
                extraHeaders = mapOf("Cache-Control" to "no-cache"),
            )
            if (resp.code != 200) return null
            val mime = resp.contentType.substringBefore(';').trim().lowercase()
            if (mime != "image/jpeg") return null
            resp.body
        } catch (_: Exception) {
            null
        }
    }

    private fun elapsedSec(startNs: Long): Double = (nanoClock() - startNs) / 1e9

    private fun nowSec(): Double = nanoClock() / 1e9

    companion object {
        const val MAX_JPEG_BYTES = 1_500_000

        fun isValidJpeg(data: ByteArray?): Boolean {
            if (data == null || data.size < 4 || data.size > MAX_JPEG_BYTES) return false
            return (data[0].toInt() and 0xFF) == 0xFF &&
                (data[1].toInt() and 0xFF) == 0xD8 &&
                (data[data.size - 2].toInt() and 0xFF) == 0xFF &&
                (data[data.size - 1].toInt() and 0xFF) == 0xD9
        }
    }
}
