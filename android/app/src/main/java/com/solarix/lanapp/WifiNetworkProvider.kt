package com.solarix.lanapp

import android.content.Context
import android.net.ConnectivityManager
import android.net.LinkProperties
import android.net.Network
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import java.net.Inet4Address
import java.util.concurrent.atomic.AtomicReference

data class WifiSubnetInfo(
    val deviceIp: String,
    val prefixLength: Int,
    val gatewayIp: String?,
)

class WifiNetworkProvider(context: Context) {
    private val connectivity = context.getSystemService(Context.CONNECTIVITY_SERVICE) as ConnectivityManager
    private val wifiNetworkRef = AtomicReference<Network?>(null)
    private var registered = false
    @Volatile var onWifiLost: (() -> Unit)? = null

    private val callback = object : ConnectivityManager.NetworkCallback() {
        override fun onAvailable(network: Network) {
            wifiNetworkRef.set(network)
        }

        override fun onLost(network: Network) {
            wifiNetworkRef.compareAndSet(network, null)
            if (refreshFallback() == null) {
                onWifiLost?.invoke()
            }
        }

        override fun onCapabilitiesChanged(network: Network, caps: NetworkCapabilities) {
            if (caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)) {
                wifiNetworkRef.set(network)
            } else {
                wifiNetworkRef.compareAndSet(network, null)
            }
        }
    }

    fun start() {
        if (registered) return
        val req = NetworkRequest.Builder()
            .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
            .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
            .build()
        try {
            connectivity.registerNetworkCallback(req, callback)
            registered = true
        } catch (_: SecurityException) {
            registered = false
        }
        refreshFallback()
    }

    fun stop() {
        if (!registered) return
        try {
            connectivity.unregisterNetworkCallback(callback)
        } catch (_: IllegalArgumentException) {
            // Already unregistered.
        }
        registered = false
    }

    fun activeWifiNetwork(): Network? {
        val current = wifiNetworkRef.get()
        if (current != null) {
            val caps = connectivity.getNetworkCapabilities(current)
            if (caps != null && caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)) {
                return current
            }
            wifiNetworkRef.compareAndSet(current, null)
        }
        return refreshFallback()
    }

    private fun refreshFallback(): Network? {
        val active = connectivity.activeNetwork
        if (active != null) {
            val caps = connectivity.getNetworkCapabilities(active)
            if (caps != null && caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)) {
                wifiNetworkRef.set(active)
                return active
            }
        }
        @Suppress("DEPRECATION")
        for (net in connectivity.allNetworks) {
            val caps = connectivity.getNetworkCapabilities(net)
            if (caps != null && caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)) {
                wifiNetworkRef.set(net)
                return net
            }
        }
        return null
    }

    fun subnetInfo(): WifiSubnetInfo? {
        val net = activeWifiNetwork() ?: return null
        val props: LinkProperties = connectivity.getLinkProperties(net) ?: return null
        val linkAddr = props.linkAddresses.firstOrNull { it.address is Inet4Address && !it.address.isLoopbackAddress }
            ?: return null
        val deviceIp = linkAddr.address.hostAddress ?: return null
        val gatewayIp = props.routes
            .firstOrNull { it.isDefaultRoute && it.gateway is Inet4Address && !it.gateway!!.isAnyLocalAddress }
            ?.gateway
            ?.hostAddress
        return WifiSubnetInfo(
            deviceIp = deviceIp,
            prefixLength = linkAddr.prefixLength.coerceIn(1, 30),
            gatewayIp = gatewayIp,
        )
    }
}
