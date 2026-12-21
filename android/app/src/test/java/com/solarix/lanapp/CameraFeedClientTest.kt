package com.solarix.lanapp

import org.json.JSONObject
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicInteger

class CameraFeedClientTest {
    private val validJpeg = byteArrayOf(
        0xFF.toByte(), 0xD8.toByte(), 0xFF.toByte(), 0xE0.toByte(), 0x00, 0x10, 0xFF.toByte(), 0xD9.toByte(),
    )
    private val corruptJpeg = byteArrayOf(0x00, 0x01, 0x02, 0x03)

    @Test
    fun primaryPreviewUsedAndCachedFor125Ms() {
        var nowNs = 10_000_000_000L
        val hits = AtomicInteger(0)
        val transport = FakeHttpTransport { url, _, _ ->
            hits.incrementAndGet()
            assertEquals("http://10.0.0.5:8091/api/v1/preview/front.jpg", url)
            HttpResponse(200, "image/jpeg", validJpeg)
        }
        val feed = CameraFeedClient(transport, nanoClock = { nowNs })

        val r1 = feed.camera("10.0.0.5", 8091, "front")
        assertTrue(r1 is CameraResult.Frame)
        assertArrayEquals(validJpeg, (r1 as CameraResult.Frame).data)
        assertEquals("preview", r1.hint)
        assertEquals(1, hits.get())

        nowNs += 100_000_000L
        val r2 = feed.camera("10.0.0.5", 8091, "front")
        assertTrue(r2 is CameraResult.Frame)
        assertEquals(1, hits.get())

        nowNs += 50_000_000L
        feed.camera("10.0.0.5", 8091, "front")
        assertEquals(2, hits.get())
    }

    @Test
    fun fallbackFreshnessRejectsStaleAndDuplicateAnnotatedFrameId() {
        var nowNs = 20_000_000_000L
        var metaAge = 0.2
        var frameId = 10
        val transport = FakeHttpTransport { url, _, _ ->
            when {
                url.contains(":8091/api/v1/preview/") -> HttpResponse(404, "application/json", ByteArray(0))
                url.contains(":8090/api/v1/vision/dirt/status") -> {
                    val doc = JSONObject().put(
                        "cameras",
                        JSONObject().put(
                            "rear",
                            JSONObject()
                                .put("image_available", true)
                                .put("image_source", "annotated")
                                .put("image_age_sec", metaAge)
                                .put("frame_id", frameId),
                        ),
                    )
                    HttpResponse(200, "application/json", doc.toString().toByteArray(Charsets.UTF_8))
                }
                url.contains(":8090/api/v1/camera/rear.jpg") -> HttpResponse(200, "image/jpeg", validJpeg)
                else -> HttpResponse(404, "text/plain", ByteArray(0))
            }
        }
        val feed = CameraFeedClient(transport, nanoClock = { nowNs })

        val r1 = feed.camera("10.0.0.5", 8091, "rear")
        assertTrue(r1 is CameraResult.Frame)
        assertEquals("annotated", (r1 as CameraResult.Frame).hint)

        // Same frame_id within TTL => Unchanged
        nowNs += 500_000_000L
        val r2 = feed.camera("10.0.0.5", 8091, "rear")
        assertTrue(r2 is CameraResult.Unchanged)

        // Stale age >= 1.8 => Unchanged
        frameId = 11
        metaAge = 2.0
        nowNs += 500_000_000L
        val r3 = feed.camera("10.0.0.5", 8091, "rear")
        assertTrue(r3 is CameraResult.Unchanged)

        // Fresh newer frame succeeds
        metaAge = 0.1
        nowNs += 500_000_000L
        val r4 = feed.camera("10.0.0.5", 8091, "rear")
        assertTrue(r4 is CameraResult.Frame)
    }

    @Test
    fun corruptJpegAndInvalidSideRejected() {
        val transport = FakeHttpTransport { _, _, _ ->
            HttpResponse(200, "image/jpeg", corruptJpeg)
        }
        val feed = CameraFeedClient(transport)
        assertTrue(feed.camera("10.0.0.5", 8091, "side") is CameraResult.Unavailable)
        assertTrue(feed.camera("10.0.0.5", 8091, "front") is CameraResult.Unavailable)
    }

    @Test
    fun concurrentRequestsCoalesceToSingleFetch() {
        val started = CountDownLatch(1)
        val release = CountDownLatch(1)
        val hits = AtomicInteger(0)
        val transport = FakeHttpTransport { _, _, _ ->
            hits.incrementAndGet()
            started.countDown()
            release.await()
            HttpResponse(200, "image/jpeg", validJpeg)
        }
        val feed = CameraFeedClient(transport)
        val pool = Executors.newFixedThreadPool(2)
        try {
            val f1 = pool.submit<CameraResult> { feed.camera("10.0.0.5", 8091, "front") }
            started.await()
            val f2 = pool.submit<CameraResult> { feed.camera("10.0.0.5", 8091, "front") }
            Thread.sleep(60)
            release.countDown()
            assertTrue(f1.get() is CameraResult.Frame)
            assertTrue(f2.get() is CameraResult.Frame)
            assertEquals(1, hits.get())
        } finally {
            pool.shutdownNow()
        }
    }
}
