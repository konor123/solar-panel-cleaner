plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

val dashboardAssetsDir = layout.buildDirectory.dir("generated/dashboardAssets")

val syncDashboardAssets by tasks.registering(Sync::class) {
    from(rootProject.file("../dashboard")) {
        include("index.html", "ui.css", "ui.js")
    }
    into(dashboardAssetsDir.map { it.dir("dashboard") })
}

android {
    namespace = "com.solarix.lanapp"
    compileSdk = 36

    defaultConfig {
        applicationId = "com.solarix.lanapp"
        minSdk = 26
        targetSdk = 36
        versionCode = 4
        versionName = "3.0.0"
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            isShrinkResources = false
        }
        debug {
            isMinifyEnabled = false
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }

    sourceSets["main"].assets.srcDir(dashboardAssetsDir)

    testOptions {
        unitTests.isReturnDefaultValues = true
    }

    packaging {
        resources {
            excludes += setOf(
                "META-INF/LICENSE*",
                "META-INF/NOTICE*",
            )
        }
    }
}

tasks.named("preBuild") {
    dependsOn(syncDashboardAssets)
}

dependencies {
    implementation("androidx.core:core-ktx:1.15.0")
    implementation("androidx.appcompat:appcompat:1.7.0")

    testImplementation("junit:junit:4.13.2")
    testImplementation("org.json:json:20240303")
}
