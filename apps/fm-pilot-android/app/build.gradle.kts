// FM Pilot (Android): share a place or route from Google Maps to the comma's navigation. Plain Java, no libraries.
plugins {
    id("com.android.application")
}

android {
    namespace = "com.fmpilot.app"
    compileSdk = 37

    defaultConfig {
        applicationId = "com.fmpilot.app"
        minSdk = 29
        targetSdk = 36
        versionCode = 1
        versionName = "0.1"
    }

    buildTypes {
        release {
            isMinifyEnabled = false
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
}
