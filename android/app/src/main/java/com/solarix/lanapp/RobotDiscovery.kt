package com.solarix.lanapp

import java.util.concurrent.Callable
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit

data class DiscoveredRobot(
    val host: String,
    val port: Int,
    val boardId: String,
)

class RobotDiscovery(
    private val client: RobotClient,
    private val connectTimeoutMs: Int = 350,
    private val readTimeoutMs: Int = 700,
    private val maxConcurrency: Int = 32,
) {
    fun discover(
        port: Int,
        subnet: WifiSubnetInfo?,
        preferredHost: String = "",
    ): List<DiscoveredRobot> {
        val candidates = buildCandidates(subnet, preferredHost)
        if (candidates.isEmpty()) return emptyList()
        val poolSize = candidates.size.coerceAtMost(maxConcurrency).coerceAtLeast(1)
        val pool = Executors.newFixedThreadPool(poolSize)
        return try {
            val tasks = candidates.mapIndexed { index, ip ->
                Callable {
                    try {
                        val d = client.status(
                            host = ip,
                            port = port,
                            connectTimeoutMs = connectTimeoutMs,
                            readTimeoutMs = readTimeoutMs,
                        )
                        val boardId = d.optJSONObject("recipe")
                            ?.optJSONObject("distance_reference")
                            ?.optString("board_id")
                            .orEmpty()
                        if (boardId.isNotBlank()) index to DiscoveredRobot(ip, port, boardId) else null
                    } catch (_: Exception) {
                        null
                    }
                }
            }
            val futures = pool.invokeAll(tasks, 12, TimeUnit.SECONDS)
            futures.mapNotNull { f ->
                if (!f.isCancelled) try { f.get() } catch (_: Exception) { null } else null
            }
                .sortedBy { it.first }
                .map { it.second }
        } finally {
            pool.shutdownNow()
        }
    }

    companion object {
        fun buildCandidates(
            subnet: WifiSubnetInfo?,
            preferredHost: String = "",
        ): List<String> {
            val ordered = LinkedHashSet<String>()
            val deviceIp = subnet?.deviceIp?.trim().orEmpty()
            if (preferredHost.isNotBlank() && RobotConfigStore.isValidLanIpv4(preferredHost)) {
                ordered.add(preferredHost.trim())
            }
            val gateway = subnet?.gatewayIp?.trim().orEmpty()
            if (gateway.isNotEmpty() && gateway != deviceIp && RobotConfigStore.isValidLanIpv4(gateway)) {
                ordered.add(gateway)
            }
            if (subnet != null && RobotConfigStore.isValidLanIpv4(deviceIp)) {
                val o = RobotConfigStore.parseIpv4Octets(deviceIp)
                if (o != null) {
                    val prefix = "${o[0]}.${o[1]}.${o[2]}"
                    for (hostOctet in 1..254) {
                        val ip = "$prefix.$hostOctet"
                        if (ip != deviceIp && RobotConfigStore.isValidLanIpv4(ip)) {
                            ordered.add(ip)
                        }
                    }
                }
            }
            return ordered.toList()
        }
    }
}
