package com.rawmechatronics.imucalib

import android.annotation.SuppressLint
import android.graphics.ImageFormat
import android.graphics.SurfaceTexture
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CameraMetadata
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.CaptureResult
import android.hardware.camera2.TotalCaptureResult
import android.hardware.camera2.params.OutputConfiguration
import android.hardware.camera2.params.SessionConfiguration
import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
import android.util.Range
import android.util.Size
import android.view.Surface
import java.util.concurrent.Executor
import kotlin.math.abs

/** Factory intrinsics estimate, at the active-array resolution. */
data class IntrinsicsGuess(
    val fx: Double,
    val fy: Double,
    val cx: Double,
    val cy: Double,
    val dist: DoubleArray,
    val width: Double,
    val height: Double,
)

/** Capabilities and stream sizes for one back-facing camera. */
data class CameraInfo(
    val id: String,
    val label: String,
    val shortLabel: String,
    val lensRole: String,
    val focalMm: Float?,
    val sensorOrientation: Int,
    /** YUV sizes with the sensor's aspect that reach the target fps, largest first. */
    val analysisSizes: List<Size>,
    /** Largest preview with the sensor's aspect: the viewfinder's shape. */
    val previewSize: Size,
    /** SurfaceTexture sizes the camera can stream. */
    val textureSizes: List<Size>,
    val guess: IntrinsicsGuess?,
    val manualFocus: Boolean,
    /** Closest focus, diopters. */
    val maxDiopters: Float,
    val manualSensor: Boolean,
    val exposureRangeNs: Range<Long>?,
    val isoRange: Range<Int>?,
    val aeCompRange: Range<Int>,
    val fpsRanges: Array<Range<Int>>,
    val hasOisOff: Boolean,
    val hasDistortionOff: Boolean,
    val hasStabilizationOff: Boolean,
) {
    /**
     * Match the preview size to [analysis] when supported so HALs do not crop
     * the analysis stream out of a larger preview buffer.
     */
    fun previewFor(analysis: Size): Size = if (analysis in textureSizes) analysis else previewSize

    companion object {
        fun backCameraIds(mgr: CameraManager): List<String> = mgr.cameraIdList.filter {
            mgr.getCameraCharacteristics(it).get(CameraCharacteristics.LENS_FACING) ==
                CameraMetadata.LENS_FACING_BACK
        }

        fun query(
            mgr: CameraManager,
            id: String,
            targetFps: Int,
            maxLongSide: Int,
            preferHighestResolution: Boolean = false,
        ): CameraInfo {
            val c = mgr.getCameraCharacteristics(id)
            val map = c.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP)!!
            val active = c.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE)!!
            val aspect = active.width().toDouble() / active.height()
            val frameNs = 1e9 / targetFps
            fun sameAspect(s: Size) = abs(s.width.toDouble() / s.height - aspect) < 0.005 * aspect

            val yuv = map.getOutputSizes(ImageFormat.YUV_420_888).toList()
            val reachable = yuv.filter {
                it.width * it.height >= 320 * 240 &&
                    map.getOutputMinFrameDuration(ImageFormat.YUV_420_888, it) <= frameNs * 1.02
            }.ifEmpty { yuv }
            val capped = reachable.filter { maxLongSide <= 0 || maxOf(it.width, it.height) <= maxLongSide }
                .ifEmpty { reachable.sortedBy { it.width * it.height }.take(1) }
            val analysis = if (preferHighestResolution) {
                yuv.filter { it.width * it.height >= 320 * 240 && sameAspect(it) }
                    .ifEmpty { yuv }
                    .sortedByDescending { it.width * it.height }
            } else {
                capped.filter(::sameAspect).ifEmpty { capped }
                    .sortedByDescending { it.width * it.height }
            }

            val texture = map.getOutputSizes(SurfaceTexture::class.java).toList()
            val preview = texture.filter { sameAspect(it) && maxOf(it.width, it.height) <= 1920 }
                .maxByOrNull { it.width * it.height }
                ?: analysis.first()

            val caps = c.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES) ?: IntArray(0)
            val minFocus = c.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE) ?: 0f
            val focal = c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)?.firstOrNull()
            val phys = c.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)
            val fNorm = if (focal != null && phys != null && phys.width > 0.1f) focal / phys.width else null
            val role = when {
                fNorm != null && fNorm < 0.50f -> "Ultrawide"
                fNorm != null && fNorm > 1.15f -> "Tele"
                else -> "Wide"
            }
            val label = buildString {
                append("cam ").append(id).append(" · ").append(role)
                focal?.let { append(" (%.2f mm)".format(java.util.Locale.US, it)) }
                append(" · ").append(active.width()).append('x').append(active.height())
                if (minFocus <= 0f) append(" · fixed")
            }
            val shortLabel = buildString {
                append(id).append(" · ").append(role)
                focal?.let { append(" %.1fmm".format(java.util.Locale.US, it)) }
            }
            return CameraInfo(
                id = id,
                label = label,
                shortLabel = shortLabel,
                lensRole = role.lowercase(java.util.Locale.US),
                focalMm = focal,
                sensorOrientation = c.get(CameraCharacteristics.SENSOR_ORIENTATION) ?: 90,
                analysisSizes = analysis,
                previewSize = preview,
                textureSizes = texture,
                guess = guess(c),
                manualFocus = minFocus > 0f,
                maxDiopters = minFocus,
                manualSensor = CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR in caps,
                exposureRangeNs = c.get(CameraCharacteristics.SENSOR_INFO_EXPOSURE_TIME_RANGE),
                isoRange = c.get(CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE),
                aeCompRange = c.get(CameraCharacteristics.CONTROL_AE_COMPENSATION_RANGE) ?: Range(0, 0),
                fpsRanges = c.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES) ?: emptyArray(),
                hasOisOff = CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF in
                    (c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION) ?: IntArray(0)),
                hasDistortionOff = CameraMetadata.DISTORTION_CORRECTION_MODE_OFF in
                    (c.get(CameraCharacteristics.DISTORTION_CORRECTION_AVAILABLE_MODES) ?: IntArray(0)),
                hasStabilizationOff = CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF in
                    (c.get(CameraCharacteristics.CONTROL_AVAILABLE_VIDEO_STABILIZATION_MODES) ?: IntArray(0)),
            )
        }

        private fun guess(c: CameraCharacteristics): IntrinsicsGuess? {
            val active = c.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE) ?: return null
            val w = active.width().toDouble()
            val h = active.height().toDouble()
            val k = c.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)
            if (k != null && k[0] > 0f && k[1] > 0f) {
                val pre = c.get(CameraCharacteristics.SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE) ?: active
                val d = c.get(CameraCharacteristics.LENS_DISTORTION)
                val dist = VendorIntrinsics.androidDistortionToOpenCv(d)
                val cx = k[2].toDouble() - (active.left - pre.left)
                val cy = k[3].toDouble() - (active.top - pre.top)
                val centred = abs(cx - w / 2) <= 0.08 * w && abs(cy - h / 2) <= 0.08 * h
                return IntrinsicsGuess(
                    k[0].toDouble(),
                    k[1].toDouble(),
                    if (centred) cx else w / 2,
                    if (centred) cy else h / 2,
                    dist,
                    w,
                    h,
                )
            }
            val f = c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)?.firstOrNull() ?: return null
            val phys = c.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE) ?: return null
            val pixels = c.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE) ?: return null
            val fpx = f / phys.width * pixels.width
            return IntrinsicsGuess(fpx.toDouble(), fpx.toDouble(), w / 2, h / 2, DoubleArray(5), w, h)
        }
    }
}

/**
 * Camera2 pipeline configured for metric calibration capture:
 * - Disables OIS, EIS, and hardware distortion correction where supported
 * - Supports locked manual focus (diopters) and short manual shutter/ISO
 *   (including Samsung Camera2 vendor keys via [SamsungCameraVendor])
 * - Streams hardware-timestamped `YUV_420_888` frames to [imageListener]
 */
class CameraController(
    private val mgr: CameraManager,
    private val imageHandler: Handler,
    private val imageListener: ImageReader.OnImageAvailableListener,
    private val onError: (String) -> Unit,
    private val onSizeFailed: (Size) -> Unit,
    private val secondaryImageListener: ImageReader.OnImageAvailableListener? = null,
) {
    private val thread = HandlerThread("imucalib-camera").apply { start() }
    private val handler = Handler(thread.looper)
    private val executor = Executor { if (!handler.post(it)) it.run() }

    @Volatile private var generation = 0

    private var device: CameraDevice? = null
    private var session: CameraCaptureSession? = null
    private var reader: ImageReader? = null
    private var secondaryReader: ImageReader? = null
    private var texture: SurfaceTexture? = null
    private var preview: Surface? = null
    private var info: CameraInfo? = null
    private var stereoRig: StereoRig? = null
    private var previewPhysicalRefused = false
    @Volatile private var loggedPhysicalStreams = false
    private var settings: CaptureSettings? = null
    private var analysisSize: Size? = null

    /** Lens focus of the last frame (diopters), for locking where autofocus settled. */
    @Volatile var focusDiopters: Float? = null
        private set

    /** Autofocus has settled (or focus is manual) at [focusDiopters]. */
    @Volatile var focusSettled = false
        private set

    /** Actual delivered sensor exposure time (ns) reported by Camera2 TotalCaptureResult. */
    @Volatile var actualExposureNs: Long = 0L
        private set

    /** Actual delivered sensor ISO reported by Camera2 TotalCaptureResult. */
    @Volatile var actualIso: Int = 0
        private set

    /** Physical SCALER_CROP_REGION diagnostics recorded into session metadata. */
    @Volatile var wideCropDesc: String = ""
        private set
    @Volatile var uwCropDesc: String = ""
        private set

    private val frameCallback = object : CameraCaptureSession.CaptureCallback() {
        override fun onCaptureCompleted(
            session: CameraCaptureSession,
            request: CaptureRequest,
            result: TotalCaptureResult,
        ) {
            val af = result.get(CaptureResult.CONTROL_AF_STATE)
            focusDiopters = result.get(CaptureResult.LENS_FOCUS_DISTANCE)
            focusSettled = request.get(CaptureRequest.CONTROL_AF_MODE) == CameraMetadata.CONTROL_AF_MODE_OFF ||
                af == CaptureResult.CONTROL_AF_STATE_PASSIVE_FOCUSED ||
                af == CaptureResult.CONTROL_AF_STATE_FOCUSED_LOCKED
            result.get(CaptureResult.SENSOR_EXPOSURE_TIME)?.let { if (it > 0L) actualExposureNs = it }
            result.get(CaptureResult.SENSOR_SENSITIVITY)?.let { if (it > 0) actualIso = it }
            val rig = stereoRig
            if (rig != null && android.os.Build.VERSION.SDK_INT >= android.os.Build.VERSION_CODES.S) {
                val phys = result.physicalCameraTotalResults
                phys[rig.widePhysicalId]?.get(CaptureResult.SCALER_CROP_REGION)?.let { r ->
                    wideCropDesc = "${r.left},${r.top},${r.width()},${r.height()}"
                }
                phys[rig.uwPhysicalId]?.get(CaptureResult.SCALER_CROP_REGION)?.let { r ->
                    uwCropDesc = "${r.left},${r.top},${r.width()},${r.height()}"
                }
                if (!loggedPhysicalStreams) {
                    loggedPhysicalStreams = true
                    val activePhys = result.get(CaptureResult.LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID)
                    val pwFocal = phys[rig.widePhysicalId]?.get(CaptureResult.LENS_FOCAL_LENGTH)
                    val puFocal = phys[rig.uwPhysicalId]?.get(CaptureResult.LENS_FOCAL_LENGTH)
                    Log.i(
                        TAG,
                        "Stereo physical results: keys=${phys.keys} active=$activePhys " +
                            "primary(${rig.widePhysicalId}) f=$pwFocal mm, secondary(${rig.uwPhysicalId}) f=$puFocal mm",
                    )
                }
            }
        }
    }

    @SuppressLint("MissingPermission")
    fun open(
        info: CameraInfo,
        texture: SurfaceTexture,
        analysis: Size,
        settings: CaptureSettings,
        stereo: StereoRig? = null,
    ) = handler.post {
        closeNow()
        val gen = generation
        this.info = info
        this.stereoRig = stereo
        this.previewPhysicalRefused = false
        this.loggedPhysicalStreams = false
        this.settings = settings
        this.analysisSize = analysis
        this.texture = texture
        this.wideCropDesc = ""
        this.uwCropDesc = ""
        preview = Surface(texture)
        val openId = stereo?.logicalCameraId ?: info.id
        try {
            mgr.openCamera(openId, executor, object : CameraDevice.StateCallback() {
                override fun onOpened(d: CameraDevice) {
                    if (gen != generation) {
                        d.close()
                        return
                    }
                    device = d
                    startSession()
                }

                override fun onDisconnected(d: CameraDevice) {
                    d.close()
                    if (device === d) device = null
                }

                override fun onError(d: CameraDevice, error: Int) {
                    d.close()
                    if (device === d) device = null
                    onError("camera error $error")
                }
            })
        } catch (e: Exception) {
            onError("cannot open camera: ${e.message}")
        }
    }

    fun close() = handler.post { closeNow() }

    fun quit() {
        close()
        thread.quitSafely()
    }

    private fun startSession() {
        val d = device ?: return
        val size = analysisSize ?: return
        val surface = preview ?: return
        val inf = info ?: return
        val rig = stereoRig
        session?.close()
        session = null
        retireReader()
        inf.previewFor(size).let { texture?.setDefaultBufferSize(it.width, it.height) }
        val maxImgs = if (rig != null) 4 else 3
        val r = ImageReader.newInstance(size.width, size.height, ImageFormat.YUV_420_888, maxImgs)
        r.setOnImageAvailableListener(imageListener, imageHandler)
        reader = r
        val r1 = if (rig != null && secondaryImageListener != null) {
            val usz = rig.uwAnalysisSize
            ImageReader.newInstance(usz.width, usz.height, ImageFormat.YUV_420_888, maxImgs).also {
                it.setOnImageAvailableListener(secondaryImageListener, imageHandler)
            }
        } else null
        secondaryReader = r1

        val outputs = ArrayList<OutputConfiguration>(3)
        val pinPreviewPhysical = rig != null && android.os.Build.VERSION.SDK_INT >= android.os.Build.VERSION_CODES.P && !previewPhysicalRefused
        outputs += OutputConfiguration(surface).apply {
            if (pinPreviewPhysical) {
                setPhysicalCameraId(rig!!.widePhysicalId)
            }
        }
        outputs += OutputConfiguration(r.surface).apply {
            if (rig != null && android.os.Build.VERSION.SDK_INT >= android.os.Build.VERSION_CODES.P) {
                setPhysicalCameraId(rig.widePhysicalId)
            }
        }
        if (r1 != null && rig != null && android.os.Build.VERSION.SDK_INT >= android.os.Build.VERSION_CODES.P) {
            outputs += OutputConfiguration(r1.surface).apply {
                setPhysicalCameraId(rig.uwPhysicalId)
            }
        }
        val cfg = SessionConfiguration(
            SessionConfiguration.SESSION_REGULAR,
            outputs,
            executor,
            object : CameraCaptureSession.StateCallback() {
                override fun onConfigured(s: CameraCaptureSession) {
                    if (reader !== r) {
                        s.close()
                        return
                    }
                    session = s
                    repeat(s)
                }

                override fun onConfigureFailed(s: CameraCaptureSession) {
                    if (reader !== r) return
                    if (pinPreviewPhysical) {
                        previewPhysicalRefused = true
                        startSession()
                        return
                    }
                    onSizeFailed(size)
                }
            },
        )
        try {
            d.createCaptureSession(cfg)
        } catch (e: Exception) {
            onError("cannot configure camera: ${e.message}")
        }
    }

    private fun repeat(s: CameraCaptureSession) {
        try {
            val b = request(CameraDevice.TEMPLATE_RECORD) ?: return
            s.setRepeatingRequest(b.build(), frameCallback, handler)
        } catch (e: Exception) {
            Log.w(TAG, "repeating request failed", e)
            onError("camera request failed: ${e.message}")
        }
    }

    private fun request(template: Int): CaptureRequest.Builder? {
        val d = device ?: return null
        val r = reader ?: return null
        val inf = info ?: return null
        val st = settings ?: return null
        return d.createCaptureRequest(template).also { b ->
            preview?.let { b.addTarget(it) }
            b.addTarget(r.surface)
            secondaryReader?.let { b.addTarget(it.surface) }
            b.set(CaptureRequest.CONTROL_MODE, CameraMetadata.CONTROL_MODE_AUTO)
            if (stereoRig != null && android.os.Build.VERSION.SDK_INT >= android.os.Build.VERSION_CODES.R) {
                // Match EasyScanner's exact 1.0x logical multi-camera crop so Kalibr intrinsics align 1:1.
                runCatching { b.set(CaptureRequest.CONTROL_ZOOM_RATIO, 1.0f) }
            }
            pickFpsRange(inf.fpsRanges, st.targetFps)?.let {
                b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, it)
            }
            // Geometry must stay fixed for camera-IMU calibration to hold.
            if (inf.hasStabilizationOff) {
                b.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF)
            }
            if (inf.hasOisOff) {
                b.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE, CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF)
            }
            if (inf.hasDistortionOff) {
                b.set(CaptureRequest.DISTORTION_CORRECTION_MODE, CameraMetadata.DISTORTION_CORRECTION_MODE_OFF)
            }
            if (st.manualFocus && inf.manualFocus) {
                b.set(CaptureRequest.CONTROL_AF_MODE, CameraMetadata.CONTROL_AF_MODE_OFF)
                b.set(CaptureRequest.LENS_FOCUS_DISTANCE, st.focusDiopters.coerceIn(0f, inf.maxDiopters))
            } else {
                b.set(CaptureRequest.CONTROL_AF_MODE, CameraMetadata.CONTROL_AF_MODE_CONTINUOUS_VIDEO)
            }
            if (st.manualExposure && (inf.manualSensor || inf.exposureRangeNs != null || SamsungCameraVendor.available)) {
                val exp = (st.exposureUs * 1000L).let { e -> inf.exposureRangeNs?.clamp(e) ?: e }
                val iso = inf.isoRange?.clamp(st.iso) ?: st.iso
                b.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_OFF)
                b.set(CaptureRequest.SENSOR_EXPOSURE_TIME, exp)
                b.set(CaptureRequest.SENSOR_SENSITIVITY, iso)
                b.set(CaptureRequest.SENSOR_FRAME_DURATION, maxOf(exp, 1_000_000_000L / st.targetFps))
                // Samsung HALs ignore standard manual exposure keys in third-party apps.
                SamsungCameraVendor.applyExposure(b, exp, iso)
            } else {
                b.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_ON)
                b.set(CaptureRequest.CONTROL_AE_EXPOSURE_COMPENSATION, inf.aeCompRange.clamp(st.exposureComp))
            }
        }
    }

    private fun retireReader() {
        secondaryReader?.let { old1 ->
            secondaryReader = null
            old1.setOnImageAvailableListener(null, null)
            imageHandler.post { old1.close() }
        }
        val old = reader ?: return
        reader = null
        old.setOnImageAvailableListener(null, null)
        imageHandler.post { old.close() }
    }

    private fun closeNow() {
        generation++
        session?.close()
        session = null
        device?.close()
        device = null
        retireReader()
        preview?.release()
        preview = null
        texture = null
    }

    companion object {
        private const val TAG = "ImuCalibCam"

        fun pickFpsRange(ranges: Array<Range<Int>>, fps: Int): Range<Int>? =
            ranges.filter { it.upper == fps }.maxByOrNull { it.lower }
                ?: ranges.filter { it.upper >= fps }.minWithOrNull(compareBy({ it.upper }, { -it.lower }))
                ?: ranges.maxByOrNull { it.upper }
    }
}
