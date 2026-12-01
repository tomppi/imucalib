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
 * Discovers a back-facing Android Camera2 `LOGICAL_MULTI_CAMERA` pairing physical Wide (`cam0`)
 * and physical Ultrawide (`cam1`) sensors for simultaneous stereo Kalibr capture.
 */
data class StereoRig(
    val logicalCameraId: String,
    val widePhysicalId: String,
    val uwPhysicalId: String,
    val wideInfo: CameraInfo,
    val uwInfo: CameraInfo,
    val uwAnalysisSize: Size,
    val baselineMm: Double,
) {
    val prefKey: String get() = "stereo:$logicalCameraId"
    val shortLabel: String get() = "Stereo W+UW (%.1fmm)".format(java.util.Locale.US, baselineMm)
    val label: String
        get() = "Stereo · Wide($widePhysicalId) + UW($uwPhysicalId) · %.1f mm · logical $logicalCameraId".format(
            java.util.Locale.US, baselineMm,
        )

    companion object {
        private const val TAG = "ImuCalibStereo"

        fun isStereoKey(cameraId: String): Boolean = cameraId.startsWith("stereo:")

        fun discover(mgr: CameraManager, targetFps: Int, maxLongSide: Int = 960): StereoRig? {
            if (Build.VERSION.SDK_INT < Build.VERSION_CODES.P) return null
            val ids = runCatching { mgr.cameraIdList.toList() }.getOrDefault(emptyList())
            var bestScore = Int.MIN_VALUE
            var bestRig: StereoRig? = null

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

                val sorted = physChars.sortedBy { it.third }
                val uwTriple = sorted.first()
                val wideTriple = sorted.drop(1).minByOrNull { abs(it.third - 0.66f) } ?: continue
                if (wideTriple.third <= uwTriple.third * 1.25f) continue

                val widePos = wideTriple.second.get(CameraCharacteristics.LENS_POSE_TRANSLATION) ?: floatArrayOf(0f, 0f, 0f)
                val uwPos = uwTriple.second.get(CameraCharacteristics.LENS_POSE_TRANSLATION) ?: continue
                val dx = (uwPos[0] - widePos[0]).toDouble()
                val dy = (uwPos[1] - widePos[1]).toDouble()
                val dz = (uwPos[2] - widePos[2]).toDouble()
                val baselineMm = sqrt(dx * dx + dy * dy + dz * dz) * 1000.0
                if (!baselineMm.isFinite() || baselineMm < 3.0) continue

                val wideInfo = runCatching {
                    CameraInfo.query(mgr, wideTriple.first, targetFps, maxLongSide, preferHighestResolution = false)
                }.getOrNull() ?: continue
                val uwInfo = runCatching {
                    CameraInfo.query(mgr, uwTriple.first, targetFps, maxLongSide.coerceIn(640, 960), preferHighestResolution = false)
                }.getOrNull() ?: continue
                val uwSize = uwInfo.analysisSizes.firstOrNull { maxOf(it.width, it.height) <= 960 }
                    ?: uwInfo.analysisSizes.lastOrNull()
                    ?: continue

                var score = 0
                if (logicalId == "0") score += 40
                if (physIds.size == 2) score += 20
                val hw = c.get(CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL) ?: 0
                if (hw == CameraMetadata.INFO_SUPPORTED_HARDWARE_LEVEL_3) score += 15
                if (score > bestScore) {
                    bestScore = score
                    bestRig = StereoRig(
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
            bestRig?.let {
                Log.i(TAG, "Discovered ${it.label} uw=${it.uwAnalysisSize.width}x${it.uwAnalysisSize.height}")
            }
            return bestRig
        }
    }
}
