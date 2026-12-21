package com.solarix.lanapp

import java.io.ByteArrayOutputStream
import java.io.IOException
import java.net.HttpURLConnection
import java.net.Proxy
import java.net.URL

data class HttpResponse(
    val code: Int,
    val contentType: String,
    val body: ByteArray,
)

interface HttpTransport {
    @Throws(IOException::class)
    fun request(
        url: String,
        method: String = "GET",
        jsonBody: ByteArray? = null,
        connectTimeoutMs: Int = 3000,
        readTimeoutMs: Int = 3000,
        maxBytes: Int = 2_500_000,
        extraHeaders: Map<String, String> = emptyMap(),
    ): HttpResponse
}

class UrlConnectionHttpTransport(
    private val wifiProvider: WifiNetworkProvider?,
) : HttpTransport {
    override fun request(
        url: String,
        method: String,
        jsonBody: ByteArray?,
        connectTimeoutMs: Int,
        readTimeoutMs: Int,
        maxBytes: Int,
        extraHeaders: Map<String, String>,
    ): HttpResponse {
        val target = URL(url)
        val conn = (if (wifiProvider != null) {
            val wifiNetwork = wifiProvider.activeWifiNetwork()
                ?: throw IOException("Wi-Fi 연결 없음")
            wifiNetwork.openConnection(target, Proxy.NO_PROXY)
        } else {
            target.openConnection(Proxy.NO_PROXY)
        }) as HttpURLConnection

        try {
            conn.instanceFollowRedirects = false
            conn.useCaches = false
            conn.requestMethod = method
            conn.connectTimeout = connectTimeoutMs.coerceAtLeast(100)
            conn.readTimeout = readTimeoutMs.coerceAtLeast(100)
            conn.setRequestProperty("Cache-Control", "no-store")
            conn.setRequestProperty("Connection", "close")
            for ((k, v) in extraHeaders) {
                conn.setRequestProperty(k, v)
            }
            if (jsonBody != null) {
                conn.doOutput = true
                conn.setRequestProperty("Content-Type", "application/json")
                conn.setFixedLengthStreamingMode(jsonBody.size)
                conn.outputStream.use { os ->
                    os.write(jsonBody)
                    os.flush()
                }
            }
            val code = conn.responseCode
            val contentType = conn.contentType ?: ""
            val contentLength = conn.contentLengthLong
            if (contentLength > maxBytes) {
                throw IOException("Response exceeds maxBytes ($contentLength > $maxBytes)")
            }
            val stream = if (code in 200..299) conn.inputStream else conn.errorStream
            val body = if (stream != null) {
                stream.use { input ->
                    val out = ByteArrayOutputStream()
                    val buf = ByteArray(16_384)
                    var total = 0
                    while (true) {
                        val n = input.read(buf)
                        if (n < 0) break
                        total += n
                        if (total > maxBytes) {
                            throw IOException("Response body exceeds maxBytes ($maxBytes)")
                        }
                        out.write(buf, 0, n)
                    }
                    out.toByteArray()
                }
            } else {
                ByteArray(0)
            }
            return HttpResponse(code = code, contentType = contentType, body = body)
        } finally {
            conn.disconnect()
        }
    }
}
