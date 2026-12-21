package com.solarix.lanapp

import android.app.Application

class SolarixApplication : Application() {
    lateinit var wifiProvider: WifiNetworkProvider
        private set
    lateinit var configStore: RobotConfigStore
        private set
    lateinit var localServer: LocalDashboardServer
        private set

    override fun onCreate() {
        super.onCreate()
        wifiProvider = WifiNetworkProvider(this).also { it.start() }
        configStore = RobotConfigStore(this)
        val transport = UrlConnectionHttpTransport(wifiProvider)
        val robotClient = RobotClient(transport)
        val cameraFeed = CameraFeedClient(transport)
        val discovery = RobotDiscovery(robotClient)

        localServer = LocalDashboardServer(
            assetLoader = { assetPath ->
                try {
                    assets.open(assetPath).use { it.readBytes() }
                } catch (_: Exception) {
                    null
                }
            },
            robotClient = robotClient,
            cameraFeed = cameraFeed,
            discovery = discovery,
            subnetProvider = { wifiProvider.subnetInfo() },
            loadEndpoint = { configStore.load() },
            saveEndpoint = { host, port -> configStore.save(host, port) },
        ).also { it.start() }
        wifiProvider.onWifiLost = { localServer.onNetworkLost() }
    }

    override fun onTerminate() {
        localServer.stop()
        wifiProvider.stop()
        super.onTerminate()
    }
}
