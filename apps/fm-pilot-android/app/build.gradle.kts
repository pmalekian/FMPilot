// FM Pilot (Android): Google Maps shares and Rivian navigation to the comma's navigation. Plain Java, no libraries.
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
        versionCode = 4
        versionName = "0.3.1"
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
