package com.rawmechatronics.imucalib

import android.content.Context
import android.content.SharedPreferences

/** Camera capture settings stored in SharedPreferences. */
data class CaptureSettings(
    val targetFps: Int,
    val cameraId: String,
    val manualFocus: Boolean,
    val focusDiopters: Float,
    val manualExposure: Boolean,
    val exposureUs: Int,
    val iso: Int,
    val exposureComp: Int,
) {
    companion object {
        fun prefs(ctx: Context): SharedPreferences =
            ctx.getSharedPreferences("${ctx.packageName}_preferences", Context.MODE_PRIVATE)

        fun load(ctx: Context): CaptureSettings {
            val p = prefs(ctx)
            fun str(k: String, d: String) = p.getString(k, d) ?: d
            fun intStr(k: String, d: Int) = str(k, d.toString()).trim().toIntOrNull() ?: d
            return CaptureSettings(
                targetFps = intStr("target_fps", 30).coerceIn(5, 120),
                cameraId = str("camera_id", ""),
                manualFocus = p.getBoolean("manual_focus", false),
                focusDiopters = p.getInt("focus_tenths", 30) / 10f,
                manualExposure = p.getBoolean("manual_exposure", false),
                exposureUs = p.getInt("exposure_us", 8000),
                iso = p.getInt("iso", 400),
                exposureComp = p.getInt("exposure_comp", 0),
            )
        }
    }
}
