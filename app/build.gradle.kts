plugins {
    id("com.android.application")
}

android {
    namespace = "com.rawmechatronics.imucalib"
    compileSdk = 36

    defaultConfig {
        applicationId = "com.rawmechatronics.imucalib"
        minSdk = 29
        targetSdk = 36
        versionCode = 4
        versionName = "0.2.2"
        ndk {
            abiFilters += listOf("arm64-v8a")
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            // Installable directly without a separate release keystore.
            signingConfig = signingConfigs.getByName("debug")
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
}

dependencies {
    // Live AprilGrid detection for 6-DoF capture excitation gating.
    implementation("org.opencv:opencv:4.14.0")

    testImplementation("junit:junit:4.13.2")
}
