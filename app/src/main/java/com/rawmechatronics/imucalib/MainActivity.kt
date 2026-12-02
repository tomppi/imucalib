package com.rawmechatronics.imucalib

import android.Manifest
import android.app.Activity
import android.app.AlertDialog
import android.content.ContentValues
import android.content.Intent
import android.content.pm.PackageManager
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.SurfaceTexture
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.hardware.camera2.CameraManager
import android.os.Build
import android.os.Bundle
import android.os.Environment
import android.os.Handler
import android.os.Looper
import android.provider.MediaStore
import android.util.Log
import android.util.Size
import android.view.Gravity
import android.view.TextureView
import android.view.View
import android.view.WindowManager
import android.widget.Button
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.PopupMenu
import android.widget.ScrollView
import android.widget.TextView
import org.json.JSONArray
import org.json.JSONObject
import org.opencv.android.OpenCVLoader
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * Camera-IMU calibration capturer and ROS 1 `.bag` exporter for offline PC Kalibr.
 *
 * Records synchronized full-rate camera frames, high-rate uncalibrated IMU streams, and live
 * 6-DoF AprilGrid excitation diagnostics, then exports a self-contained Kalibr bundle
 * (`*.bag`, `aprilgrid_target.yaml`, `imu.yaml`, `camera_model.json`, `run_kalibr.sh`) to
 * `Download/imucalib/`.
 */
class MainActivity : Activity(), SensorEventListener {

    private lateinit var pipeline: CapturePipeline
    private lateinit var camera: CameraController
    private lateinit var mgr: CameraManager
    private lateinit var preview: TextureView
    private lateinit var previewBox: FrameLayout
    private lateinit var status: TextView
    private lateinit var results: TextView
    private lateinit var startBtn: Button
    private lateinit var bagBtn: Button
    private lateinit var pickSessionBtn: Button
    private lateinit var lensBtn: Button
    private lateinit var resolutionBtn: Button
    private lateinit var targetBtn: Button
    private lateinit var noiseBtn: Button
    private lateinit var exposureBtn: Button
    private lateinit var isoBtn: Button
    private lateinit var focusBtn: Button
    private lateinit var modelBtn: Button
    private var gridOverlay: PinholeGridOverlay? = null
    private var noiseRecorder: ImuNoiseRecorder? = null
    private val main = Handler(Looper.getMainLooper())
    private var activeAnalysis: Size? = null

    private var settings: CaptureSettings? = null
    private var info: CameraInfo? = null
    private var activeStereo: StereoRig? = null
    private var cameraStarted = false
    private var aprilDetector: AprilGridDetector? = null
    private var aprilRecorder: AprilGridRecorder? = null
    private var aprilSeen = 0
    private var aprilFrames = 0

    private var rec: SessionRecorder? = null
    private var recDir: File? = null
    private var recStartNs = 0L
    private var recFrames = 0
    private var recSeen = 0
    private var lastUiNs = 0L
    private var exporting = false

    // Quality-gated recording: safety cap only; stop once all 6 DoF axes are marked ready.
    private val maxDurationS = 120.0
    private val minDurationS = 15.0
    private var sensors: SensorManager? = null
    private var gyroSensor: Sensor? = null
    private var linearSensor: Sensor? = null
    private val gyroMin = FloatArray(3) { Float.MAX_VALUE }
    private val gyroMax = FloatArray(3) { -Float.MAX_VALUE }
    private val linearMin = FloatArray(3) { Float.MAX_VALUE }
    private val linearMax = FloatArray(3) { -Float.MAX_VALUE }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        mgr = getSystemService(CameraManager::class.java)

        // Short manual shutter eliminates motion blur on AprilGrid corners (via SamsungCameraVendor on Samsung HALs).
        if (!CaptureSettings.prefs(this).contains("manual_exposure")) {
            CaptureSettings.prefs(this).edit()
                .putBoolean("manual_exposure", true)
                .putInt("exposure_us", 500)
                .putInt("iso", 3200)
                .apply()
        }
        val st = CaptureSettings.load(this)
        settings = st
        VendorIntrinsics.ensure(this, st.cameraId, st.manualFocus, st.focusDiopters)

        pipeline = CapturePipeline(onFrame = { onCameraFrame() })
        camera = CameraController(
            mgr,
            pipeline.handler,
            pipeline,
            onError = { msg -> main.post { status("camera: $msg") } },
            onSizeFailed = { size -> main.post { status("camera refused $size") } },
            secondaryImageListener = pipeline.secondaryListener,
        )

        preview = TextureView(this)
        preview.surfaceTextureListener = object : TextureView.SurfaceTextureListener {
            override fun onSurfaceTextureAvailable(st: SurfaceTexture, w: Int, h: Int) = openCamera()
            override fun onSurfaceTextureSizeChanged(st: SurfaceTexture, w: Int, h: Int) {}
            override fun onSurfaceTextureDestroyed(st: SurfaceTexture) = true
            override fun onSurfaceTextureUpdated(st: SurfaceTexture) {}
        }

        status = TextView(this).apply {
            textSize = 14f
            setPadding(0, 8, 0, 8)
        }
        results = TextView(this).apply {
            textSize = 12f
            typeface = android.graphics.Typeface.MONOSPACE
        }
        startBtn = Button(this).apply {
            text = "Record"
            setOnClickListener { if (rec != null) stopRecording() else beginRecording() }
        }
        bagBtn = Button(this).apply {
            text = "Export latest .bag"
            setOnClickListener { exportLatestBag() }
        }
        pickSessionBtn = Button(this).apply {
            text = "Sessions…"
            setOnClickListener { showSessionPicker() }
        }

        val root = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        root.addView(TextView(this).apply {
            text = "Kalibr Camera-IMU Capturer"
            textSize = 20f
            setPadding(0, 8, 0, 4)
        })
        root.addView(TextView(this).apply {
            textSize = 12f
            text = getString(R.string.instructions)
            setPadding(0, 0, 0, 8)
        })
        previewBox = FrameLayout(this)
        previewBox.addView(
            preview,
            FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT),
        )
        gridOverlay = PinholeGridOverlay(this).apply {
            visibility = View.GONE
            isClickable = false
        }
        previewBox.addView(
            gridOverlay,
            FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT),
        )
        previewBox.addOnLayoutChangeListener { _, _, _, _, _, _, _, _, _ ->
            fitPreviewToBox()
            gridOverlay?.invalidate()
        }
        root.addView(previewBox, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1.0f))
        root.addView(status, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT))

        val lensRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        lensBtn = Button(this).apply {
            text = "Lens: Wide"
            setOnClickListener { showLensMenu() }
        }
        resolutionBtn = Button(this).apply {
            text = "Resolution: highest"
            setOnClickListener { showResolutionMenu() }
        }
        lensRow.addView(lensBtn, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1.15f))
        lensRow.addView(resolutionBtn, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 0.85f))
        root.addView(lensRow)

        val topRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        targetBtn = Button(this).apply {
            setOnClickListener { showTargetDialog() }
        }
        topRow.addView(targetBtn, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        root.addView(topRow)
        updateTargetLabel()

        val exposureRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        exposureBtn = Button(this).apply {
            setOnClickListener { showExposureMenu() }
        }
        isoBtn = Button(this).apply {
            setOnClickListener { showIsoMenu() }
        }
        exposureRow.addView(exposureBtn, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        exposureRow.addView(isoBtn, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        root.addView(exposureRow)

        val calibrationRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        focusBtn = Button(this).apply {
            setOnClickListener { toggleFocusLock() }
        }
        modelBtn = Button(this).apply {
            text = "Camera model"
            setOnClickListener { showCameraModel() }
        }
        calibrationRow.addView(focusBtn, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        calibrationRow.addView(modelBtn, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        root.addView(calibrationRow)
        updateExposureLabels()

        noiseBtn = Button(this).apply {
            text = "Measure IMU noise (stationary)"
            setOnClickListener { toggleNoise() }
        }
        root.addView(noiseBtn, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT))

        val actionRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        actionRow.addView(startBtn, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        actionRow.addView(bagBtn, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1.2f))
        actionRow.addView(pickSessionBtn, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 0.8f))
        root.addView(actionRow)

        val scroll = ScrollView(this)
        scroll.addView(results)
        root.addView(scroll, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1.3f))
        setContentView(root)

        try {
            if (!OpenCVLoader.initLocal()) status("OpenCV failed to load; live AprilGrid overlay unavailable")
        } catch (e: Throwable) {
            Log.w(TAG, "OpenCV init failed", e)
            status("OpenCV failed: ${e.message}")
        }

        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(arrayOf(Manifest.permission.CAMERA), 7)
        }

        // Optional automation hook: export a specified session directory straight to a Kalibr .bag bundle.
        val exportPath = intent.getStringExtra("export_session_dir")
        if (!exportPath.isNullOrBlank()) {
            val d = File(exportPath)
            main.postDelayed({ if (!exporting && d.isDirectory) exportBagForSession(d) }, 800)
        }
        status("Point at the AprilGrid board, lock focus if desired, then press Record.")
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (grantResults.firstOrNull() == PackageManager.PERMISSION_GRANTED) openCamera()
        else status("Camera permission is required.")
    }

    // ---------------------------------------------------------------- IMU stationary noise

    private fun toggleNoise() {
        val running = noiseRecorder
        if (running != null) {
            noiseRecorder = null
            running.stop(compute = false)
            window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
            setNoiseUi(false)
            status("IMU noise capture cancelled.")
            return
        }
        if (rec != null || exporting) { status("Stop the recording/export first."); return }
        val labels = arrayOf("5 minutes (quick)", "10 minutes", "20 minutes")
        AlertDialog.Builder(this)
            .setTitle("Record stationary IMU noise")
            .setItems(labels) { _, i -> startNoise(intArrayOf(300, 600, 1200)[i]) }
            .setNegativeButton("Cancel", null)
            .show()
    }

    private fun startNoise(seconds: Int) {
        if (cameraStarted) {
            camera.close()
            cameraStarted = false
            info = null
            activeAnalysis = null
        }
        val r = ImuNoiseRecorder(
            this,
            seconds,
            onProgress = { p ->
                runOnUiThread { status(String.format(Locale.US, "IMU noise: keep the phone still … %.0f%%", p * 100)) }
            },
            onDone = { res -> runOnUiThread { finishNoise(res) } },
        )
        if (!r.start()) { status("Accelerometer/gyroscope not available"); r.stop(false); return }
        noiseRecorder = r
        setNoiseUi(true)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        status("Keep the phone perfectly still on a table for ${seconds / 60} min. Do not touch it.")
    }

    private fun setNoiseUi(running: Boolean) {
        noiseBtn.text = if (running) "Stop IMU noise" else "Measure IMU noise (stationary)"
        startBtn.isEnabled = !running
        bagBtn.isEnabled = !running
        pickSessionBtn.isEnabled = !running
        lensBtn.isEnabled = !running
        resolutionBtn.isEnabled = !running
        targetBtn.isEnabled = !running
    }

    private fun finishNoise(res: ImuNoiseRecorder.Result?) {
        window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        noiseRecorder = null
        setNoiseUi(false)
        if (res == null) {
            status("IMU noise capture stopped — no result.")
            openCamera()
            return
        }
        val report = res.report()
        runCatching {
            val stamp = SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(Date())
            val dir = File(filesDir, "imu-noise-$stamp").apply { mkdirs() }
            val yaml = File(dir, "imu.yaml").apply { writeText(res.yaml()) }
            val txt = File(dir, "imu_noise_report.txt").apply { writeText(report) }
            val exported = exportToDownloads(dir.name, yaml, txt)
            status(
                "IMU noise saved (will be bundled into future .bag exports)." +
                    (if (exported != null) " Export: $exported" else ""),
            )
            results.append("\nIMU noise\n$report\n")
        }.onFailure { status("IMU noise result save failed: ${it.message}") }
        openCamera()
    }

    // ---------------------------------------------------------------- Camera controls & target config

    private fun formatShutter(us: Int): String {
        if (us <= 0) return "Auto"
        val denom = Math.round(1_000_000.0 / us).toInt().coerceAtLeast(1)
        val ms = us / 1000.0
        return if (us <= 10_000) {
            String.format(Locale.US, "1/%ds (%.2gms)", denom, ms)
        } else {
            String.format(Locale.US, "1/%ds (%.1fms)", denom, ms)
        }
    }

    private fun updateExposureLabels() {
        val p = CaptureSettings.prefs(this)
        val manual = p.getBoolean("manual_exposure", false)
        val us = p.getInt("exposure_us", 500)
        val iso = p.getInt("iso", 1600)
        if (::exposureBtn.isInitialized) {
            exposureBtn.text = if (manual) "Shutter: ${formatShutter(us)}" else "Shutter: Auto"
        }
        if (::isoBtn.isInitialized) {
            isoBtn.text = if (manual) "ISO: $iso" else "ISO: Auto"
        }
    }

    private fun showLensMenu() {
        if (rec != null || exporting) { status("Stop recording/export before switching lenses"); return }
        val st = settings ?: CaptureSettings.load(this)
        val ids = CameraInfo.backCameraIds(mgr)
        if (ids.isEmpty()) { status("No back cameras reported"); return }
        val stereoRigs = StereoRig.discoverAll(mgr, st.targetFps, 960)
        val cams = ids.mapNotNull { id ->
            runCatching { CameraInfo.query(mgr, id, st.targetFps, 960, preferHighestResolution = false) }.getOrNull()
        }
        if (cams.isEmpty()) { status("No usable back cameras found"); return }
        val curKey = if (activeStereo != null) activeStereo!!.prefKey else (info?.id ?: st.cameraId.ifBlank { cams.first().id })
        val labels = ArrayList<String>()
        for (rig in stereoRigs) {
            labels += (if (curKey == rig.prefKey) "✓ " else "") + rig.label
        }
        for (c in cams) {
            labels += (if (c.id == curKey) "✓ " else "") + c.label
        }
        AlertDialog.Builder(this)
            .setTitle("Select Stereo pair or single lens")
            .setItems(labels.toTypedArray()) { _, i ->
                if (i < stereoRigs.size) {
                    val pickedRig = stereoRigs[i]
                    CaptureSettings.prefs(this).edit()
                        .putString("camera_id", pickedRig.prefKey)
                        .apply()
                    getSharedPreferences("imu_calib", MODE_PRIVATE).edit()
                        .putString("analysis_size", "max")
                        .apply()
                    VendorIntrinsics.ensure(this, pickedRig.widePhysicalId, pickedRig.wideInfo.manualFocus && st.manualFocus, st.focusDiopters, forceRefresh = true)
                    status("Switching to ${pickedRig.label}…")
                    reopenCamera()
                    return@setItems
                }
                val picked = cams[i - stereoRigs.size]
                CaptureSettings.prefs(this).edit()
                    .putString("camera_id", picked.id)
                    .apply { if (!picked.manualFocus) putBoolean("manual_focus", false) }
                    .apply()
                getSharedPreferences("imu_calib", MODE_PRIVATE).edit()
                    .putString("analysis_size", "max")
                    .apply()
                VendorIntrinsics.ensure(this, picked.id, picked.manualFocus && st.manualFocus, st.focusDiopters, forceRefresh = true)
                status("Switching to ${picked.label}…")
                reopenCamera()
            }
            .setNegativeButton("Cancel", null)
            .show()
    }

    private fun showExposureMenu() {
        if (rec != null || exporting) { status("Stop recording/export before changing shutter speed"); return }
        val labels = arrayOf(
            "Auto shutter",
            "1/4000 s (0.25 ms)",
            "1/2000 s (0.5 ms)",
            "1/1000 s (1 ms)",
            "1/500 s (2 ms)",
            "1/250 s (4 ms)",
            "1/125 s (8 ms)",
            "1/60 s (16.7 ms)",
            "1/30 s (33.3 ms)",
            "Custom shutter (µs)…",
        )
        val us = intArrayOf(0, 250, 500, 1000, 2000, 4000, 8000, 16667, 33333, -1)
        AlertDialog.Builder(this).setTitle("Shutter speed").setItems(labels) { _, i ->
            val v = us[i]
            when {
                v == 0 -> {
                    CaptureSettings.prefs(this).edit().putBoolean("manual_exposure", false).apply()
                    updateExposureLabels()
                    status("Shutter set to Auto. Reopening camera…")
                    reopenCamera()
                }
                v < 0 -> showCustomExposureDialog()
                else -> {
                    CaptureSettings.prefs(this).edit()
                        .putBoolean("manual_exposure", true)
                        .putInt("exposure_us", v)
                        .apply()
                    updateExposureLabels()
                    status("Shutter set to ${formatShutter(v)}. Reopening camera…")
                    reopenCamera()
                }
            }
        }.setNegativeButton("Cancel", null).show()
    }

    private fun showCustomExposureDialog() {
        val range = info?.exposureRangeNs
        val minUs = ((range?.lower ?: 80_000L) / 1000L).toInt().coerceAtLeast(50)
        val maxUs = ((range?.upper ?: 33_333_000L) / 1000L).toInt().coerceAtMost(500_000)
        val curUs = CaptureSettings.prefs(this).getInt("exposure_us", 500)
        val et = android.widget.EditText(this).apply {
            inputType = android.text.InputType.TYPE_CLASS_NUMBER
            setText(curUs.toString())
            hint = "$minUs–$maxUs µs (e.g. 500 = 1/2000 s)"
        }
        AlertDialog.Builder(this)
            .setTitle("Custom shutter speed (µs)")
            .setMessage("Supported range for ${info?.shortLabel ?: "camera"}: $minUs–$maxUs µs\n(500 µs = 1/2000 s, 2000 µs = 1/500 s)")
            .setView(et)
            .setPositiveButton("Apply") { _, _ ->
                val parsed = et.text.toString().trim().toIntOrNull()?.coerceIn(minUs, maxUs) ?: return@setPositiveButton
                CaptureSettings.prefs(this).edit()
                    .putBoolean("manual_exposure", true)
                    .putInt("exposure_us", parsed)
                    .apply()
                updateExposureLabels()
                status("Shutter set to ${formatShutter(parsed)}. Reopening camera…")
                reopenCamera()
            }
            .setNegativeButton("Cancel", null)
            .show()
    }

    private fun showIsoMenu() {
        if (rec != null || exporting) { status("Stop recording/export before changing ISO"); return }
        val labels = arrayOf("50", "100", "200", "400", "800", "1600", "3200", "Custom ISO…")
        val values = intArrayOf(50, 100, 200, 400, 800, 1600, 3200, -1)
        AlertDialog.Builder(this).setTitle("ISO (manual exposure)").setItems(labels) { _, i ->
            val v = values[i]
            if (v < 0) {
                showCustomIsoDialog()
                return@setItems
            }
            CaptureSettings.prefs(this).edit()
                .putBoolean("manual_exposure", true)
                .putInt("iso", v)
                .apply()
            updateExposureLabels()
            status("ISO set to $v. Reopening camera…")
            reopenCamera()
        }.setNegativeButton("Cancel", null).show()
    }

    private fun showCustomIsoDialog() {
        val range = info?.isoRange
        val minIso = range?.lower ?: 50
        val maxIso = range?.upper ?: 6400
        val curIso = CaptureSettings.prefs(this).getInt("iso", 1600)
        val et = android.widget.EditText(this).apply {
            inputType = android.text.InputType.TYPE_CLASS_NUMBER
            setText(curIso.toString())
            hint = "$minIso–$maxIso"
        }
        AlertDialog.Builder(this)
            .setTitle("Custom ISO")
            .setMessage("Supported ISO range: $minIso–$maxIso")
            .setView(et)
            .setPositiveButton("Apply") { _, _ ->
                val parsed = et.text.toString().trim().toIntOrNull()?.coerceIn(minIso, maxIso) ?: return@setPositiveButton
                CaptureSettings.prefs(this).edit()
                    .putBoolean("manual_exposure", true)
                    .putInt("iso", parsed)
                    .apply()
                updateExposureLabels()
                status("ISO set to $parsed. Reopening camera…")
                reopenCamera()
            }
            .setNegativeButton("Cancel", null)
            .show()
    }

    private data class AprilTargetConfig(
        val cols: Int,
        val rows: Int,
        val tagMm: Double,
        val spacing: Double,
    )

    private fun aprilTargetConfig(): AprilTargetConfig {
        val p = getSharedPreferences("imu_calib", MODE_PRIVATE)
        return AprilTargetConfig(
            cols = p.getInt("april_cols", 6).coerceIn(2, 12),
            rows = p.getInt("april_rows", 6).coerceIn(2, 12),
            tagMm = p.getFloat("april_tag_mm", 22.0f).toDouble().coerceIn(5.0, 200.0),
            spacing = p.getFloat("april_spacing", 0.3f).toDouble().coerceIn(0.05, 1.0),
        )
    }

    private fun updateTargetLabel() {
        if (!::targetBtn.isInitialized) return
        val t = aprilTargetConfig()
        targetBtn.text = String.format(Locale.US, "Target: %dx%d · %.0fmm", t.cols, t.rows, t.tagMm)
    }

    private fun showTargetDialog() {
        if (rec != null || exporting) { status("Stop recording/export before changing target"); return }
        val cur = aprilTargetConfig()
        val pad = (16 * resources.displayMetrics.density).toInt()
        val box = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(pad, pad, pad, pad / 2)
        }
        fun field(label: String, initial: String, decimal: Boolean): android.widget.EditText {
            box.addView(TextView(this).apply { text = label; textSize = 12f })
            val et = android.widget.EditText(this).apply {
                setText(initial)
                inputType = android.text.InputType.TYPE_CLASS_NUMBER or
                    (if (decimal) android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL else 0)
            }
            box.addView(et)
            return et
        }
        val colsEt = field("AprilGrid columns (tagCols)", cur.cols.toString(), false)
        val rowsEt = field("AprilGrid rows (tagRows)", cur.rows.toString(), false)
        val mmEt = field("Tag size (mm, black square edge)", String.format(Locale.US, "%.2f", cur.tagMm), true)
        val spEt = field("Tag spacing ratio (tagSpacing)", String.format(Locale.US, "%.2f", cur.spacing), true)
        AlertDialog.Builder(this)
            .setTitle("AprilGrid 36h11 target")
            .setView(box)
            .setPositiveButton("Save") { _, _ ->
                val cols = colsEt.text.toString().toIntOrNull()?.coerceIn(2, 12) ?: cur.cols
                val rows = rowsEt.text.toString().toIntOrNull()?.coerceIn(2, 12) ?: cur.rows
                val mm = mmEt.text.toString().toDoubleOrNull()?.coerceIn(5.0, 200.0) ?: cur.tagMm
                val sp = spEt.text.toString().toDoubleOrNull()?.coerceIn(0.05, 1.0) ?: cur.spacing
                getSharedPreferences("imu_calib", MODE_PRIVATE).edit()
                    .putInt("april_cols", cols)
                    .putInt("april_rows", rows)
                    .putFloat("april_tag_mm", mm.toFloat())
                    .putFloat("april_spacing", sp.toFloat())
                    .apply()
                updateTargetLabel()
                status(String.format(Locale.US, "Target saved: %dx%d AprilGrid, %.1f mm tags (spacing %.2f)", cols, rows, mm, sp))
            }
            .setNegativeButton("Cancel", null)
            .show()
    }

    private fun analysisPref(): String =
        getSharedPreferences("imu_calib", MODE_PRIVATE).getString("analysis_size", "max") ?: "max"

    private fun showResolutionMenu() {
        if (rec != null || exporting) { status("Stop recording/export before changing resolution"); return }
        val inf = info ?: return
        val sizes = inf.analysisSizes.distinctBy { it.width to it.height }
        if (sizes.isEmpty()) { status("No analysis sizes reported"); return }
        val menu = PopupMenu(this, resolutionBtn)
        menu.menu.add(0, 0, 0, "Highest (${sizes.first().width}x${sizes.first().height})")
        sizes.forEachIndexed { i, sz -> menu.menu.add(0, i + 1, i + 1, "${sz.width}x${sz.height}") }
        menu.setOnMenuItemClickListener { item ->
            val key = if (item.itemId == 0) "max" else sizes[item.itemId - 1].let { "${it.width}x${it.height}" }
            getSharedPreferences("imu_calib", MODE_PRIVATE).edit().putString("analysis_size", key).apply()
            status("Resolution selected: ${if (key == "max") "highest" else key} — reopening camera")
            reopenCamera()
            true
        }
        menu.show()
    }

    private fun reopenCamera() {
        if (rec != null || exporting) return
        camera.close()
        cameraStarted = false
        info = null
        activeAnalysis = null
        settings = CaptureSettings.load(this)
        main.postDelayed({ openCamera() }, 350L)
    }

    private fun openCamera() {
        if (cameraStarted || !preview.isAvailable) return
        val st = settings ?: CaptureSettings.load(this).also { settings = it }
        val ids = CameraInfo.backCameraIds(mgr)
        if (ids.isEmpty()) { status("No back camera"); return }
        val stereo = if (StereoRig.isStereoKey(st.cameraId)) {
            StereoRig.discover(mgr, st.targetFps, 960, preferredKey = st.cameraId)
        } else null
        activeStereo = stereo
        val inf = stereo?.wideInfo ?: CameraInfo.query(
            mgr,
            st.cameraId.takeIf { it in ids } ?: ids.first(),
            st.targetFps,
            960,
            preferHighestResolution = false,
        )
        runCatching {
            File(filesDir, "camera_info.txt").writeText(
                (stereo?.label ?: inf.label) + "\n" +
                    "analysis=" + inf.analysisSizes.take(6).joinToString { "${it.width}x${it.height}" } + "\n",
            )
        }
        info = inf
        cameraStarted = true
        val pref = analysisPref()
        val chosen = if (pref == "max" || pref.isBlank()) inf.analysisSizes.firstOrNull()
        else inf.analysisSizes.firstOrNull { "${it.width}x${it.height}" == pref }
            ?: inf.analysisSizes.firstOrNull()
        if (chosen == null) { status("No analysis size"); return }
        activeAnalysis = chosen
        camera.open(inf, preview.surfaceTexture!!, chosen, st, stereo = stereo)
        lensBtn.text = if (stereo != null) "Lens: ${stereo.shortLabel}" else "Lens: ${inf.shortLabel}"
        resolutionBtn.text = if (stereo != null) {
            "Res: ${chosen.width}x${chosen.height}+${stereo.uwAnalysisSize.width}x${stereo.uwAnalysisSize.height}"
        } else {
            "Res: ${chosen.width}x${chosen.height}"
        }
        updateExposureLabels()
        updateFocusLabel()
        Log.i(TAG, "OIS off=${inf.hasOisOff} EIS off=${inf.hasStabilizationOff} distortion off=${inf.hasDistortionOff}")
        Log.i(TAG, "camera ${stereo?.label ?: inf.label} analysis $chosen")
        preview.post { fitPreviewToBox(); gridOverlay?.invalidate() }
    }

    /** Letterbox the viewfinder to the camera's own aspect instead of stretching it. */
    private fun fitPreviewToBox() {
        val inf = info ?: return
        val analysis = activeAnalysis ?: inf.analysisSizes.firstOrNull() ?: return
        val previewSize = inf.previewFor(analysis)
        val bw = previewBox.width
        val bh = previewBox.height
        if (bw <= 0 || bh <= 0) return
        val landscape = bw >= bh
        val aspect = if (landscape) {
            previewSize.width.toFloat() / previewSize.height.toFloat()
        } else {
            previewSize.height.toFloat() / previewSize.width.toFloat()
        }
        val w: Int
        val h: Int
        if (bw.toFloat() / bh > aspect) {
            h = bh
            w = (bh * aspect).toInt()
        } else {
            w = bw
            h = (bw / aspect).toInt()
        }
        preview.layoutParams = FrameLayout.LayoutParams(w, h, Gravity.CENTER)
        preview.requestLayout()
    }

    override fun onResume() {
        super.onResume()
        if (checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) openCamera()
    }

    override fun onPause() {
        noiseRecorder?.let { it.stop(compute = false); noiseRecorder = null }
        window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        if (rec != null) stopRecording()
        camera.close()
        cameraStarted = false
        super.onPause()
    }

    override fun onDestroy() {
        stopExportForeground()
        stopSensors()
        runCatching { noiseRecorder?.stop(compute = false) }
        noiseRecorder = null
        camera.quit()
        pipeline.release()
        super.onDestroy()
    }

    // ---------------------------------------------------------------- Recording

    private fun beginRecording() {
        if (rec != null || exporting) return
        val st = settings ?: return
        val inf = info
        val stereo = activeStereo
        val target = aprilTargetConfig()
        val meta = JSONObject()
            .put("kind", if (stereo != null) "stereo_camera_imu_calibration" else "camera_imu_calibration")
            .put("stereo", stereo != null)
            .put("april_cols", target.cols)
            .put("april_rows", target.rows)
            .put("april_tag_mm", target.tagMm)
            .put("april_spacing", target.spacing)
            .put("camera", stereo?.label ?: (inf?.label ?: ""))
            .put("camera_id", stereo?.logicalCameraId ?: (inf?.id ?: st.cameraId))
            .put("cam0_physical_id", stereo?.widePhysicalId ?: (inf?.id ?: ""))
            .put("cam1_physical_id", stereo?.uwPhysicalId ?: "")
            .put("cam0_crop", camera.wideCropDesc)
            .put("cam1_crop", camera.uwCropDesc)
            .put("lens_role", if (stereo != null) "stereo_wide_uw" else (inf?.lensRole ?: "wide"))
            .put("exposure_us", if (st.manualExposure) st.exposureUs else 0)
            .put("iso", if (st.manualExposure) st.iso else 0)
            .put("device", "${Build.MANUFACTURER} ${Build.MODEL}")
            .put("analysis", activeAnalysis?.let { "${it.width}x${it.height}" } ?: "")
            .put("analysis_cam1", stereo?.uwAnalysisSize?.let { "${it.width}x${it.height}" } ?: "")
            .put("focus_diopters", if (inf?.manualFocus == true) st.focusDiopters.toDouble() else 0.0)
            .put("recorded_by", "imucalib")
            .put("duration_s", maxDurationS)
            .toString(2)
        val r = SessionRecorder(this, meta, dirPrefix = "imu-calib-", imageEveryN = 1, stereoMode = stereo != null)
        r.start()
        rec = r
        recDir = r.sessionDir

        // Live AprilGrid detection gives real-time board-visibility & tag-count quality feedback during capture.
        runCatching {
            val cm = cameraModel()
            if (cm != null) {
                aprilDetector = AprilGridDetector(
                    tagCols = target.cols,
                    tagRows = target.rows,
                    tagSizeM = target.tagMm * 0.001,
                    tagSpacing = target.spacing,
                    fx = cm.fx, fy = cm.fy, cx = cm.cx, cy = cm.cy, dist = cm.dist,
                )
                val sessionDir = r.sessionDir
                if (sessionDir != null) {
                    aprilRecorder = AprilGridRecorder(sessionDir)
                    val activeCamId = inf?.id ?: st.cameraId.ifBlank { "0" }
                    writeCameraModelJson(File(sessionDir, "camera_model.json"), cm, st.focusDiopters.toDouble(), activeCamId)
                }
                aprilSeen = 0
                aprilFrames = 0
                pipeline.frameListener = { img ->
                    val det = aprilDetector
                    if (det != null) {
                        val gray = det.gray(img)
                        try {
                            val f = det.detect(gray, img.timestamp)
                            aprilFrames++
                            if (f.tags > 0) aprilSeen++
                            aprilRecorder?.write(f)
                        } finally {
                            gray.release()
                        }
                    }
                }
            }
        }.onFailure { Log.w(TAG, "AprilGrid live detector start failed", it) }

        pipeline.recorder = r
        resetQuality()
        startSensors()
        recStartNs = System.nanoTime()
        recFrames = 0
        recSeen = 0
        status("Recording… move smoothly across all 6 DoF with the board in view.")
        startBtn.text = "Stop"
        bagBtn.isEnabled = false
        pickSessionBtn.isEnabled = false
    }

    private fun stopRecording() {
        val r = rec ?: return
        rec = null
        stopSensors()
        pipeline.frameListener = null
        pipeline.recorder = null
        runCatching { aprilRecorder?.close() }
        aprilRecorder = null
        val dir = recDir
        recDir = null
        r.stop()
        startBtn.text = "Record"
        bagBtn.isEnabled = true
        pickSessionBtn.isEnabled = true
        val q = quality()
        val frames = r.savedFrames
        val frames1 = r.savedFramesCam1
        val seenPct = if (recFrames > 0) 100 * recSeen / recFrames else 0
        if (dir == null) { status("Recording failed."); return }
        val aprilPct = if (aprilFrames > 0) 100 * aprilSeen / aprilFrames else 0
        val frameSummary = if (frames1 > 0) "$frames cam0 + $frames1 cam1 stereo frames" else "$frames frames"
        status(
            "Recorded $frameSummary, board seen $seenPct%" +
                (if (aprilFrames > 0) " (AprilGrid $aprilPct%, ${aprilDetector?.lastTags ?: 0} tags)" else "") +
                ".\n${q.describe()}" +
                (if (q.ready) "\nExcitation looks great — tap Export latest .bag." else "\nLow excitation: ${missingText(q)} (you can still export .bag)."),
        )
    }

    // ---------------------------------------------------------------- ROS 1 .bag & Kalibr bundle export

    private fun sessionDirs(): List<File> {
        val base = getExternalFilesDir(null) ?: filesDir
        val out = ArrayList<File>()
        for (sub in listOf("sessions", "tracker-debug")) {
            val d = File(base, sub)
            d.listFiles { f -> f.isDirectory && f.name.startsWith("imu-calib-") }?.let { out.addAll(it) }
        }
        return out.sortedByDescending { it.name }
    }

    private fun showSessionPicker() {
        if (rec != null || exporting) { status("Stop recording/export first."); return }
        val dirs = sessionDirs()
        if (dirs.isEmpty()) { status("No recordings yet. Press Record first."); return }
        val labels = dirs.map { d ->
            val jpegs = d.listFiles { f -> f.name.endsWith(".jpg") }?.size ?: 0
            "${d.name} ($jpegs frames)"
        }.toTypedArray()
        AlertDialog.Builder(this)
            .setTitle("Export session as Kalibr .bag")
            .setItems(labels) { _, i -> exportBagForSession(dirs[i]) }
            .setNegativeButton("Cancel", null)
            .show()
    }

    private fun exportLatestBag() {
        if (rec != null || exporting) { status("Stop recording/export first."); return }
        val dir = sessionDirs().firstOrNull()
        if (dir == null) { status("No recording yet. Press Record first."); return }
        exportBagForSession(dir)
    }

    private fun exportBagForSession(dir: File) {
        if (rec != null || exporting) return
        val stamp = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        val outDir = File(getExternalFilesDir(null) ?: filesDir, "calib-output/bag-$stamp").apply { mkdirs() }
        val outBag = File(outDir, "kalibr-${dir.name}.bag")
        val target = aprilTargetConfig()
        val targetYaml = File(outDir, "aprilgrid_target.yaml").apply {
            writeText(
                RosBagWriter.aprilGridTargetYaml(
                    target.cols, target.rows, target.tagMm * 0.001, target.spacing,
                ),
            )
        }
        val latestMeasuredImu = filesDir.listFiles { f -> f.isDirectory && f.name.startsWith("imu-noise-") }
            ?.maxByOrNull { it.name }
            ?.let { File(it, "imu.yaml") }
            ?.takeIf { it.isFile }
        val sessionCamModel = File(dir, "camera_model.json").takeIf { it.isFile }

        exporting = true
        bagBtn.isEnabled = false
        pickSessionBtn.isEnabled = false
        startBtn.isEnabled = false
        noiseBtn.isEnabled = false
        status("Exporting Kalibr ROS 1 .bag from ${dir.name}…")
        startExportForeground()

        Thread {
            val res = runCatching {
                SessionBagExporter.export(dir, outBag) { _, msg ->
                    ui { status(msg) }
                }
            }
            ui {
                exporting = false
                bagBtn.isEnabled = true
                pickSessionBtn.isEnabled = true
                startBtn.isEnabled = true
                noiseBtn.isEnabled = true
                res.onSuccess { out ->
                    val imuYaml = File(outDir, "imu.yaml")
                    val imuSource: String
                    if (latestMeasuredImu != null) {
                        latestMeasuredImu.copyTo(imuYaml, overwrite = true)
                        imuSource = "measured stationary IMU noise"
                    } else {
                        imuYaml.writeText(defaultPhoneImuYaml(out.imuRateHz))
                        imuSource = String.format(
                            Locale.US,
                            "default phone MEMS prior (%.1f Hz — run Measure IMU noise for device-specific Allan values)",
                            out.imuRateHz,
                        )
                    }
                    val runScript = File(outDir, "run_kalibr.sh").apply {
                        writeText(kalibrScript(out.bagFile.name, stereo = out.isStereo))
                    }
                    val filesToExport = ArrayList<File>().apply {
                        add(out.bagFile)
                        add(targetYaml)
                        add(imuYaml)
                        add(runScript)
                        if (sessionCamModel != null) add(sessionCamModel)
                    }
                    val exported = exportToDownloads(outDir.name, *filesToExport.toTypedArray())
                    val mb = out.bagFile.length() / (1024.0 * 1024.0)
                    val camLines = if (out.isStereo) {
                        String.format(
                            Locale.US,
                            "  cam0 (Wide): %d (%dx%d mono8) · /cam0/image_raw\n" +
                                "  cam1 (UW):   %d (%dx%d mono8) · /cam1/image_raw\n",
                            out.imageCount, out.width, out.height,
                            out.imageCountCam1, out.widthCam1, out.heightCam1,
                        )
                    } else {
                        String.format(
                            Locale.US,
                            "  images: %d (%dx%d mono8) · /cam0/image_raw\n",
                            out.imageCount, out.width, out.height,
                        )
                    }
                    val summary = String.format(
                        Locale.US,
                        "Kalibr %sbundle ready (%.1f MB)\n" +
                            "  bag: %s\n" +
                            camLines +
                            "  IMU: %d samples (%.1f Hz) · /imu0\n" +
                            "  imu.yaml: %s\n" +
                            "  target: %dx%d AprilGrid (%.1f mm, spacing %.2f)\n" +
                            "  folder: %s\n",
                        if (out.isStereo) "STEREO " else "",
                        mb, out.bagFile.name,
                        out.imuCount, out.imuRateHz, imuSource,
                        target.cols, target.rows, target.tagMm, target.spacing,
                        exported ?: outDir.absolutePath,
                    )
                    val topicsFlag = if (out.isStereo) "/cam0/image_raw /cam1/image_raw" else "/cam0/image_raw"
                    val modelsFlag = if (out.isStereo) "pinhole-radtan pinhole-radtan" else "pinhole-radtan"
                    val syncFlag = if (out.isStereo) " --approx-sync 0.02" else ""
                    status("Exported Kalibr ${if (out.isStereo) "stereo " else ""}.bag bundle to ${exported ?: outDir.absolutePath}")
                    results.text = summary + "\nOn your PC, copy that folder and run:\n" +
                        "  bash run_kalibr.sh\n\n" +
                        "Or manually inside stereolabs/kalibr:\n" +
                        "  kalibr_calibrate_cameras --dont-show-report$syncFlag --bag ${out.bagFile.name} --topics $topicsFlag --models $modelsFlag --target aprilgrid_target.yaml\n" +
                        "  kalibr_calibrate_imu_camera --dont-show-report --bag ${out.bagFile.name} --cam ${out.bagFile.name.removeSuffix(".bag")}-camchain.yaml --imu imu.yaml --target aprilgrid_target.yaml\n"
                }.onFailure { err ->
                    Log.e(TAG, "ROS bag export failed", err)
                    status("Kalibr .bag export failed: ${err.message ?: err.javaClass.simpleName}")
                }
                stopExportForeground()
            }
        }.start()
    }

    private fun defaultPhoneImuYaml(rateHz: Double): String = String.format(
        Locale.US,
        "# Default phone MEMS IMU noise prior (run 'Measure IMU noise' for device-specific Allan values)\n" +
            "rostopic: /imu0\n" +
            "update_rate: %.3f\n" +
            "accelerometer_noise_density: 0.01\n" +
            "accelerometer_random_walk: 0.0002\n" +
            "gyroscope_noise_density: 0.001\n" +
            "gyroscope_random_walk: 0.00002\n",
        rateHz.coerceIn(50.0, 1000.0),
    )

    private fun kalibrScript(bagName: String, stereo: Boolean = false): String {
        val stem = bagName.removeSuffix(".bag")
        val topics = if (stereo) "/cam0/image_raw /cam1/image_raw" else "/cam0/image_raw"
        val models = if (stereo) "pinhole-radtan pinhole-radtan" else "pinhole-radtan"
        val syncOpt = if (stereo) " --approx-sync 0.02" else ""
        return """#!/usr/bin/env bash
set -euo pipefail
DIR="${'$'}(cd "${'$'}(dirname "${'$'}0")" && pwd)"
docker run --rm -v "${'$'}DIR:/data" -w /data stereolabs/kalibr:latest bash -lc '
  source /catkin_ws/devel/setup.bash
  kalibr_calibrate_cameras --dont-show-report$syncOpt \
    --bag "$bagName" \
    --topics $topics \
    --models $models \
    --target aprilgrid_target.yaml
  kalibr_calibrate_imu_camera --dont-show-report \
    --bag "$bagName" \
    --cam "${stem}-camchain.yaml" \
    --imu imu.yaml \
    --target aprilgrid_target.yaml
'
echo "Done! Load ${stem}-camchain-imucam.yaml into EasyScanner -> Settings -> Calibration -> Load calibrations..."
"""
    }

    private fun startExportForeground() {
        runCatching {
            val i = Intent(this, ExportService::class.java).putExtra(
                "text", "Exporting Kalibr ROS 1 .bag bundle…",
            )
            if (Build.VERSION.SDK_INT >= 26) startForegroundService(i) else startService(i)
        }.onFailure { Log.w(TAG, "foreground export service failed", it) }
    }

    private fun stopExportForeground() {
        runCatching { stopService(Intent(this, ExportService::class.java)) }
    }

    private fun ui(block: () -> Unit) = main.post(block)

    // ---------------------------------------------------------------- Camera model & Downloads export

    private data class CameraModel(
        val fx: Double, val fy: Double, val cx: Double, val cy: Double,
        val dist: DoubleArray, val source: String,
        val width: Int = 640, val height: Int = 480,
    )

    private fun cameraModel(): CameraModel? {
        val activeId = info?.id
        val f = File(filesDir, "live_intrinsics.json")
        if (f.exists()) {
            try {
                val j = JSONObject(f.readText())
                val jsonId = j.optString("camera_id", "")
                val w = j.optDouble("width", 0.0)
                val h = j.optDouble("height", 0.0)
                if (w > 1.0 && h > 1.0 && (activeId == null || jsonId.isBlank() || jsonId == activeId)) {
                    val dstW = activeAnalysis?.width ?: 640
                    val dstH = activeAnalysis?.height ?: 480
                    val sx = dstW.toDouble() / w
                    val sy = dstH.toDouble() / h
                    val d = j.optJSONArray("dist")
                    val dist = DoubleArray(4) { if (d != null && it < d.length()) d.optDouble(it, 0.0) else 0.0 }
                    return CameraModel(
                        j.optDouble("fx") * sx, j.optDouble("fy") * sy,
                        (j.optDouble("cx") + 0.5) * sx - 0.5, (j.optDouble("cy") + 0.5) * sy - 0.5,
                        dist, if (j.optBoolean("calibrated")) "calibrated" else "vendor camera2",
                        dstW, dstH,
                    )
                }
            } catch (_: Throwable) {}
        }
        val g = info?.guess ?: return null
        val dstW = activeAnalysis?.width ?: 640
        val dstH = activeAnalysis?.height ?: 480
        val sx = dstW.toDouble() / g.width
        val sy = dstH.toDouble() / g.height
        val dist = DoubleArray(4) { if (it < g.dist.size) g.dist[it] else 0.0 }
        return CameraModel(
            g.fx * sx, g.fy * sy, (g.cx + 0.5) * sx - 0.5, (g.cy + 0.5) * sy - 0.5,
            dist, "vendor camera2", dstW, dstH,
        )
    }

    private fun writeCameraModelJson(file: File, cam: CameraModel, focusDiopters: Double?, cameraId: String) {
        runCatching {
            val dArr = JSONArray().apply {
                put(cam.dist.getOrElse(0) { 0.0 })
                put(cam.dist.getOrElse(1) { 0.0 })
                put(cam.dist.getOrElse(2) { 0.0 })
                put(cam.dist.getOrElse(3) { 0.0 })
                put(0.0)
            }
            val j = JSONObject()
                .put("fx", cam.fx).put("fy", cam.fy).put("cx", cam.cx).put("cy", cam.cy)
                .put("dist", dArr)
                .put("source", cam.source)
                .put("width", cam.width).put("height", cam.height)
                .put("camera_id", cameraId)
            if (focusDiopters != null && focusDiopters.isFinite()) j.put("focus_diopters", focusDiopters)
            file.writeText(j.toString(2))
        }
    }

    /** Copy exported Kalibr bundle files to Download/imucalib/<folder>/. */
    private fun exportToDownloads(folder: String, vararg files: File): String? {
        val rel = "${Environment.DIRECTORY_DOWNLOADS}/imucalib/$folder"
        return try {
            for (f in files) {
                if (!f.exists()) continue
                val values = ContentValues().apply {
                    put(MediaStore.MediaColumns.DISPLAY_NAME, f.name)
                    put(
                        MediaStore.MediaColumns.MIME_TYPE,
                        when {
                            f.name.endsWith(".yaml") -> "text/yaml"
                            f.name.endsWith(".json") -> "application/json"
                            f.name.endsWith(".bag") -> "application/octet-stream"
                            else -> "text/plain"
                        },
                    )
                    put(MediaStore.MediaColumns.RELATIVE_PATH, rel)
                }
                val uri = contentResolver.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, values)
                    ?: return null
                contentResolver.openOutputStream(uri)?.use { os ->
                    f.inputStream().use { it.copyTo(os) }
                } ?: return null
            }
            "Download/imucalib/$folder"
        } catch (e: Throwable) {
            Log.w(TAG, "export to Downloads failed", e)
            null
        }
    }

    // ---------------------------------------------------------------- Live excitation quality gate

    private fun resetQuality() {
        for (i in 0 until 3) {
            gyroMin[i] = Float.MAX_VALUE
            gyroMax[i] = -Float.MAX_VALUE
            linearMin[i] = Float.MAX_VALUE
            linearMax[i] = -Float.MAX_VALUE
        }
    }

    private fun startSensors() {
        val sm = getSystemService(SENSOR_SERVICE) as? SensorManager ?: return
        sensors = sm
        gyroSensor = sm.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
        linearSensor = sm.getDefaultSensor(Sensor.TYPE_LINEAR_ACCELERATION)
        gyroSensor?.let { sm.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME) }
        linearSensor?.let { sm.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME) }
    }

    private fun stopSensors() {
        sensors?.unregisterListener(this)
        sensors = null
    }

    override fun onSensorChanged(event: SensorEvent) {
        when (event.sensor.type) {
            Sensor.TYPE_GYROSCOPE -> for (i in 0 until 3) {
                gyroMin[i] = minOf(gyroMin[i], event.values[i])
                gyroMax[i] = maxOf(gyroMax[i], event.values[i])
            }
            Sensor.TYPE_LINEAR_ACCELERATION -> for (i in 0 until 3) {
                linearMin[i] = minOf(linearMin[i], event.values[i])
                linearMax[i] = maxOf(linearMax[i], event.values[i])
            }
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

    private data class Quality(
        val gyroAxes: BooleanArray,
        val linearAxes: BooleanArray,
        val boardPct: Int,
        val tags: Int,
        val seconds: Double,
    ) {
        val ready: Boolean
            get() = gyroAxes.all { it } && linearAxes.all { it } &&
                boardPct >= 60 && tags >= 4 && seconds >= 15.0

        fun describe(): String {
            val names = charArrayOf('x', 'y', 'z')
            fun marks(a: BooleanArray) = (0 until 3).joinToString("") { i ->
                "${names[i]}${if (a[i]) "✓" else "·"}"
            }
            return "rot ${marks(gyroAxes)}  trans ${marks(linearAxes)}  board $boardPct%/$tags tags"
        }
    }

    private fun quality(): Quality {
        val gyroAxes = BooleanArray(3) { i -> gyroMax[i] - gyroMin[i] > 0.8f && gyroMax[i] > 0.15f && gyroMin[i] < -0.15f }
        val linearAxes = BooleanArray(3) { i -> linearMax[i] - linearMin[i] > 0.8f }
        val seconds = if (recStartNs > 0) (System.nanoTime() - recStartNs) / 1e9 else 0.0
        val boardPct = if (aprilFrames > 0) 100 * aprilSeen / aprilFrames else 0
        val tags = aprilDetector?.lastTags ?: 0
        return Quality(gyroAxes, linearAxes, boardPct, tags, seconds)
    }

    private fun missingText(q: Quality): String {
        val missing = ArrayList<String>()
        val names = charArrayOf('x', 'y', 'z')
        for (i in 0 until 3) if (!q.gyroAxes[i]) missing.add("rotate ${names[i]} more")
        for (i in 0 until 3) if (!q.linearAxes[i]) missing.add("translate ${names[i]} more")
        if (q.boardPct < 60) missing.add("keep the board visible")
        if (q.tags < 4) missing.add("show at least 4 tags")
        if (q.seconds < minDurationS) missing.add("record longer")
        return if (missing.isEmpty()) "none" else missing.joinToString(", ")
    }

    private fun onCameraFrame() {
        if (rec == null) return
        recFrames++
        if ((aprilDetector?.lastTags ?: 0) > 0) recSeen++
        val now = System.nanoTime()
        if (now - lastUiNs > 100_000_000L) {
            lastUiNs = now
            val elapsed = (now - recStartNs) / 1e9
            val q = quality()
            ui {
                status(
                    String.format(
                        Locale.US,
                        "Recording %.0f s · %s\n%s",
                        elapsed,
                        q.describe(),
                        if (q.ready) "Excitation sufficient — tap Stop when ready."
                        else "Need: ${missingText(q)}",
                    ),
                )
            }
            if (elapsed >= maxDurationS && rec != null) ui { stopRecording() }
        }
    }

    private fun updateFocusLabel() {
        if (!::focusBtn.isInitialized) return
        val inf = info
        if (inf != null && !inf.manualFocus) {
            focusBtn.text = "Focus: Fixed (∞)"
            focusBtn.isEnabled = false
            return
        }
        focusBtn.isEnabled = true
        val st = settings
        focusBtn.text = if (st?.manualFocus == true)
            String.format(Locale.US, "Unlock focus (%.1f dpt)", st.focusDiopters)
        else "Lock focus at current"
    }

    private fun toggleFocusLock() {
        if (rec != null || exporting) { status("Stop the recording/export first."); return }
        if (info?.manualFocus == false) { status("This lens is fixed-focus (hyperfocal)."); return }
        val st = settings ?: return
        val prefs = CaptureSettings.prefs(this)
        if (st.manualFocus) {
            prefs.edit().putBoolean("manual_focus", false).apply()
            settings = CaptureSettings.load(this)
            updateFocusLabel()
            reopenCamera()
            status("Autofocus enabled.")
        } else {
            val d = camera.focusDiopters
            if (d == null || !camera.focusSettled) {
                status("Focus has not settled yet; point at the board and wait a moment.")
                return
            }
            prefs.edit()
                .putBoolean("manual_focus", true)
                .putInt("focus_tenths", Math.round(d * 10f))
                .apply()
            settings = CaptureSettings.load(this)
            updateFocusLabel()
            reopenCamera()
            status(String.format(Locale.US, "Focus locked at %.1f dpt (%.2f m).", d, if (d > 0f) 1f / d else 0f))
        }
    }

    private fun showCameraModel() {
        val m = cameraModel()
        if (m == null) { status("Camera model not available yet."); return }
        val actExpUs = (camera.actualExposureNs / 1000L).toInt()
        val actIso = camera.actualIso
        val text = StringBuilder()
            .append("lens: ${info?.label ?: "?"}\n")
            .append("model: pinhole + radial-tangential\n")
            .append("resolution: ${m.width}x${m.height}\n")
            .append(String.format(Locale.US, "fx %.3f  fy %.3f\n", m.fx, m.fy))
            .append(String.format(Locale.US, "cx %.3f  cy %.3f\n", m.cx, m.cy))
            .append("k1 ${m.dist.getOrElse(0) { 0.0 }}\n")
            .append("k2 ${m.dist.getOrElse(1) { 0.0 }}\n")
            .append("p1 ${m.dist.getOrElse(2) { 0.0 }}\n")
            .append("p2 ${m.dist.getOrElse(3) { 0.0 }}\n")
            .append("source: ${m.source}\n")
            .append("actual shutter: ${if (actExpUs > 0) formatShutter(actExpUs) else "?"}  ISO: ${if (actIso > 0) actIso else "?"}\n")
            .append("OIS: ${if (info?.hasOisOff == true) "disabled" else "not supported"}\n")
            .append("EIS: ${if (info?.hasStabilizationOff == true) "disabled" else "not supported"}\n")
            .append("distortion correction: ${if (info?.hasDistortionOff == true) "off" else "not supported"}")
        AlertDialog.Builder(this)
            .setTitle("Camera model (preview reference)")
            .setMessage(text.toString())
            .setPositiveButton("Show grid") { _, _ ->
                gridOverlay?.let {
                    it.visibility = if (it.visibility == View.VISIBLE) View.GONE else View.VISIBLE
                    it.invalidate()
                }
            }
            .setNegativeButton("Close", null)
            .show()
    }

    private inner class PinholeGridOverlay(context: android.content.Context) : View(context) {
        private val pinhole = Paint(Paint.ANTI_ALIAS_FLAG).apply {
            color = Color.GREEN; strokeWidth = 2f; style = Paint.Style.STROKE
        }
        private val distorted = Paint(Paint.ANTI_ALIAS_FLAG).apply {
            color = Color.RED; strokeWidth = 2f; style = Paint.Style.STROKE
        }
        private val label = Paint(Paint.ANTI_ALIAS_FLAG).apply {
            color = Color.WHITE; textSize = 28f
        }

        override fun onDraw(canvas: Canvas) {
            super.onDraw(canvas)
            val m = cameraModel() ?: return
            val imageAspect = m.width.toDouble() / m.height.toDouble()
            val viewAspect = width.toDouble() / height.toDouble()
            val drawW: Double
            val drawH: Double
            if (imageAspect > viewAspect) {
                drawW = width.toDouble(); drawH = drawW / imageAspect
            } else {
                drawH = height.toDouble(); drawW = drawH * imageAspect
            }
            val ox = (width - drawW) / 2.0
            val oy = (height - drawH) / 2.0
            fun px(u: Double, v: Double): android.graphics.PointF =
                android.graphics.PointF((ox + u / m.width * drawW).toFloat(), (oy + v / m.height * drawH).toFloat())
            fun project(x: Double, y: Double, warp: Boolean): android.graphics.PointF {
                var xd = x
                var yd = y
                if (warp) {
                    val r2 = x * x + y * y
                    val radial = 1.0 + m.dist.getOrElse(0) { 0.0 } * r2 + m.dist.getOrElse(1) { 0.0 } * r2 * r2
                    val p1 = m.dist.getOrElse(2) { 0.0 }
                    val p2 = m.dist.getOrElse(3) { 0.0 }
                    xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
                    yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
                }
                return px(m.fx * xd + m.cx, m.fy * yd + m.cy)
            }
            val extent = 0.7
            val steps = 8
            for (i in 0..steps) {
                val t = -extent + 2 * extent * i / steps
                for (warp in booleanArrayOf(false, true)) {
                    val p = if (warp) distorted else pinhole
                    val a1 = project(-extent, t, warp); val b1 = project(extent, t, warp)
                    val a2 = project(t, -extent, warp); val b2 = project(t, extent, warp)
                    canvas.drawLine(a1.x, a1.y, b1.x, b1.y, p)
                    canvas.drawLine(a2.x, a2.y, b2.x, b2.y, p)
                }
            }
            canvas.drawText("green pinhole / red distortion", 24f, height - 30f, label)
        }
    }

    private fun status(text: String) {
        status.text = text
    }

    private companion object {
        const val TAG = "ImuCalib"
    }
}
