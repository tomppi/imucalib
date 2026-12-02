package com.rawmechatronics.imucalib

import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CameraMetadata
import android.os.Build
import android.util.Log
import android.util.Size
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Discovers back-facing Android Camera2 `LOGICAL_MULTI_CAMERA` physical camera pairs
 * (`cam0` primary + `cam1` secondary) for simultaneous stereo Kalibr capture.
 */
data class StereoRig(
    val logicalCameraId: String,
    val widePhysicalId: String,
    val uwPhysicalId: String,
    val wideInfo: CameraInfo,
    val uwInfo: CameraInfo,
    val uwAnalysisSize: Size,
    /** Factory baseline in mm, or NaN if the HAL omits LENS_POSE_TRANSLATION (Kalibr solves it). */
    val baselineMm: Double,
) {
    val prefKey: String get() = "stereo:$logicalCameraId:$widePhysicalId:$uwPhysicalId"
    private fun roleShort(role: String): String = when (role.lowercase(java.util.Locale.US)) {
        "ultrawide" -> "UW"
        "wide" -> "Wide"
        "tele" -> "Tele"
        else -> role.replaceFirstChar { it.uppercase() }
    }
    val shortLabel: String
        get() {
            val pair = "${roleShort(wideInfo.lensRole)}+${roleShort(uwInfo.lensRole)}"
            return if (baselineMm.isFinite() && baselineMm >= 1.0) {
                "Stereo $pair (%.1fmm)".format(java.util.Locale.US, baselineMm)
            } else {
                "Stereo $pair"
            }
        }
    val label: String
        get() {
            val wRole = wideInfo.lensRole.replaceFirstChar { it.uppercase() }
            val uRole = uwInfo.lensRole.replaceFirstChar { it.uppercase() }
            val bTxt = if (baselineMm.isFinite() && baselineMm >= 1.0) {
                "%.1f mm".format(java.util.Locale.US, baselineMm)
            } else {
                "Kalibr baseline"
            }
            return "Stereo · $wRole($widePhysicalId) + $uRole($uwPhysicalId) · $bTxt · logical $logicalCameraId"
        }

    companion object {
        private const val TAG = "ImuCalibStereo"

        fun isStereoKey(cameraId: String): Boolean = cameraId.startsWith("stereo:")

        /** Enumerates ALL physical camera pairs across every back-facing logical multi-camera, sorted best-first. */
        fun discoverAll(mgr: CameraManager, targetFps: Int, maxLongSide: Int = 960): List<StereoRig> {
            if (Build.VERSION.SDK_INT < Build.VERSION_CODES.P) return emptyList()
            val ids = runCatching { mgr.cameraIdList.toList() }.getOrDefault(emptyList())
            val candidates = ArrayList<Pair<Int, StereoRig>>()

            for (logicalId in ids) {
                val c = runCatching { mgr.getCameraCharacteristics(logicalId) }.getOrNull() ?: continue
                if (c.get(CameraCharacteristics.LENS_FACING) != CameraMetadata.LENS_FACING_BACK) continue
                val caps = c.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES) ?: continue
                if (CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_LOGICAL_MULTI_CAMERA !in caps) continue
                val physIds = runCatching { c.physicalCameraIds.toList() }.getOrDefault(emptyList())
                if (physIds.size < 2) continue

                val physChars = physIds.mapNotNull { pid ->
                    runCatching {
                        val pc = mgr.getCameraCharacteristics(pid)
                        val focal = pc.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)?.firstOrNull()
                            ?: return@runCatching null
                        val physSize = pc.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)
                            ?: return@runCatching null
                        val fNorm = focal / physSize.width.coerceAtLeast(0.1f)
                        Triple(pid, pc, fNorm)
                    }.getOrNull()
                }
                if (physChars.size < 2) continue

                val hw = c.get(CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL) ?: 0
                val sorted = physChars.sortedBy { it.third }
                val wideCache = HashMap<String, CameraInfo?>()
                val uwCache = HashMap<String, CameraInfo?>()

                for (i in sorted.indices) {
                    for (j in (i + 1) until sorted.size) {
                        val uwTriple = sorted[i]
                        val wideTriple = sorted[j]
                        val widePos = wideTriple.second.get(CameraCharacteristics.LENS_POSE_TRANSLATION)
                        val uwPos = uwTriple.second.get(CameraCharacteristics.LENS_POSE_TRANSLATION)
                        val baselineMm = if (widePos != null && uwPos != null && widePos.size >= 3 && uwPos.size >= 3) {
                            val dx = (uwPos[0] - widePos[0]).toDouble()
                            val dy = (uwPos[1] - widePos[1]).toDouble()
                            val dz = (uwPos[2] - widePos[2]).toDouble()
                            val b = sqrt(dx * dx + dy * dy + dz * dz) * 1000.0
                            if (b.isFinite() && b >= 3.0) b else Double.NaN
                        } else Double.NaN

                        val wideInfo = wideCache.getOrPut(wideTriple.first) {
                            runCatching {
                                CameraInfo.query(mgr, wideTriple.first, targetFps, maxLongSide, preferHighestResolution = false)
                            }.getOrNull()
                        } ?: continue
                        val uwInfo = uwCache.getOrPut(uwTriple.first) {
                            runCatching {
                                CameraInfo.query(mgr, uwTriple.first, targetFps, maxLongSide.coerceIn(640, 960), preferHighestResolution = false)
                            }.getOrNull()
                        } ?: continue
                        val uwSize = uwInfo.analysisSizes.firstOrNull { maxOf(it.width, it.height) <= 960 }
                            ?: uwInfo.analysisSizes.lastOrNull()
                            ?: continue

                        var score = 0
                        val isStandardWideUw = uwTriple.third < 0.50f &&
                            wideTriple.third in 0.50f..1.05f &&
                            wideTriple.third > uwTriple.third * 1.25f
                        if (isStandardWideUw) score += 80
                        if (wideTriple.third in 0.50f..1.05f) score += 20
                        if (baselineMm.isFinite()) score += 15
                        if (logicalId == "0") score += 40
                        if (physIds.size == 2) score += 20
                        if (hw == CameraMetadata.INFO_SUPPORTED_HARDWARE_LEVEL_3) score += 15

                        candidates += score to StereoRig(
                            logicalCameraId = logicalId,
                            widePhysicalId = wideTriple.first,
                            uwPhysicalId = uwTriple.first,
                            wideInfo = wideInfo,
                            uwInfo = uwInfo,
                            uwAnalysisSize = uwSize,
                            baselineMm = baselineMm,
                        )
                    }
                }
            }
            return candidates.sortedByDescending { it.first }.map { it.second }
        }

        fun discover(
            mgr: CameraManager,
            targetFps: Int,
            maxLongSide: Int = 960,
            preferredKey: String? = null,
        ): StereoRig? {
            val all = discoverAll(mgr, targetFps, maxLongSide)
            val chosen = if (!preferredKey.isNullOrBlank() && isStereoKey(preferredKey)) {
                all.firstOrNull { it.prefKey == preferredKey }
                    ?: all.firstOrNull { "stereo:${it.logicalCameraId}" == preferredKey }
                    ?: all.firstOrNull()
            } else {
                all.firstOrNull()
            }
            chosen?.let {
                Log.i(TAG, "Selected ${it.label} uw=${it.uwAnalysisSize.width}x${it.uwAnalysisSize.height}")
            }
            return chosen
        }
    }
}
