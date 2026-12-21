package com.solarix.lanapp

import android.content.Context
import java.io.File

data class RobotEndpoint(
    val host: String,
    val port: Int = RobotConfigStore.DEFAULT_PORT,
)

class RobotConfigStore(context: Context) {
    private val prefs = context.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
    private val legacyFile = File(context.filesDir, LEGACY_FILENAME)
    private val flutterLegacyFile = File(context.applicationInfo.dataDir, "app_flutter/$LEGACY_FILENAME")

    @Synchronized
    fun load(): RobotEndpoint {
        val savedHost = prefs.getString(KEY_HOST, null)?.trim().orEmpty()
        val savedPort = prefs.getInt(KEY_PORT, DEFAULT_PORT).let {
            if (isValidPort(it)) it else DEFAULT_PORT
        }
        if (savedHost.isNotEmpty() && isValidLanIpv4(savedHost)) {
            return RobotEndpoint(savedHost, savedPort)
        }
        val migrated = readLegacyHost()
        if (migrated != null) {
            prefs.edit()
                .putString(KEY_HOST, migrated)
                .putInt(KEY_PORT, savedPort)
                .apply()
            return RobotEndpoint(migrated, savedPort)
        }
        return RobotEndpoint("", savedPort)
    }

    @Synchronized
    fun save(host: String, port: Int): RobotEndpoint {
        val cleanHost = host.trim()
        require(isValidLanIpv4(cleanHost)) { "유효한 내부망 IPv4 주소를 입력하세요." }
        require(isValidPort(port)) { "포트는 1부터 65535 사이여야 합니다." }
        prefs.edit()
            .putString(KEY_HOST, cleanHost)
            .putInt(KEY_PORT, port)
            .apply()
        try {
            legacyFile.parentFile?.mkdirs()
            legacyFile.writeText(cleanHost, Charsets.UTF_8)
        } catch (_: Exception) {
            // SharedPreferences remains authoritative.
        }
        return RobotEndpoint(cleanHost, port)
    }

    private fun readLegacyHost(): String? {
        for (candidate in listOf(legacyFile, flutterLegacyFile)) {
            try {
                if (candidate.isFile && candidate.length() in 7..64) {
                    val value = candidate.readText(Charsets.UTF_8).trim()
                    if (isValidLanIpv4(value)) return value
                }
            } catch (_: Exception) {
                // Ignore unreadable legacy file.
            }
        }
        return null
    }

    companion object {
        const val DEFAULT_PORT = 8091
        const val PREFS_NAME = "solarix_lan_prefs"
        const val KEY_HOST = "robot_host"
        const val KEY_PORT = "robot_port"
        const val LEGACY_FILENAME = "lan_host.txt"

        fun isValidPort(port: Int): Boolean = port in 1..65535

        fun parseIpv4Octets(value: String): IntArray? {
            val trimmed = value.trim()
            val parts = trimmed.split('.')
            if (parts.size != 4) return null
            val octets = IntArray(4)
            for (i in 0 until 4) {
                val part = parts[i]
                if (part.isEmpty() || part.length > 3 || !part.all { it in '0'..'9' }) return null
                if (part.length > 1 && part[0] == '0') return null
                val v = part.toIntOrNull() ?: return null
                if (v !in 0..255) return null
                octets[i] = v
            }
            return octets
        }

        fun isValidLanIpv4(value: String): Boolean {
            val o = parseIpv4Octets(value) ?: return false
            val a = o[0]
            val b = o[1]
            // Reject unspecified, loopback, multicast, broadcast, reserved.
            if (a == 0 || a == 127 || a >= 224) return false
            // RFC 1918 private ranges, CGNAT (100.64.0.0/10), or link-local (169.254.0.0/16).
            return a == 10 ||
                (a == 172 && b in 16..31) ||
                (a == 192 && b == 168) ||
                (a == 100 && b in 64..127) ||
                (a == 169 && b == 254)
        }
    }
}
