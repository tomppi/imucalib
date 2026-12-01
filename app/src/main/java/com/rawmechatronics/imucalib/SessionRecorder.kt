package com.rawmechatronics.imucalib

import android.content.Context
import android.graphics.ImageFormat
import android.graphics.Rect
import android.graphics.YuvImage
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.media.Image
import android.util.Log
import java.io.BufferedWriter
import java.io.ByteArrayOutputStream
import java.io.File
import java.io.FileOutputStream
import java.io.OutputStreamWriter
import java.util.concurrent.ArrayBlockingQueue
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit

/**
 * Records synchronized camera frames (`fNNNNN.jpg` + `frames.csv`) and raw uncalibrated
 * accelerometer + gyroscope streams (`imu.csv`) at `SENSOR_DELAY_FASTEST` into a session
 * directory ready for [SessionBagExporter].
 */
class SessionRecorder(
    private val context: Context,
    private val metaJson: String,
    private val dirPrefix: String = "imu-calib-",
    private val imageEveryN: Int = 1,
    private val stereoMode: Boolean = false,
) {
    private var captureCount = 0L
    private var captureCountCam1 = 0L

    @Volatile var sessionDir: File? = null
        private set

    @Volatile var savedFrames = 0
        private set

    @Volatile var savedFramesCam1 = 0
        private set

    @Volatile var droppedFrames = 0
        private set

    private val lock = Any()
    private val io = Executors.newSingleThreadExecutor { r -> Thread(r, "imucalib-rec") }
    private val queue = ArrayBlockingQueue<QueuedFrame>(if (stereoMode) 16 else 8)
    private var framesWriter: BufferedWriter? = null
    private var framesCam1Writer: BufferedWriter? = null
    private var imuWriter: BufferedWriter? = null
    private var imuRunning = false
    private var sensorManager: SensorManager? = null

    private data class QueuedFrame(val camIdx: Int, val nv21: ByteArray, val w: Int, val h: Int, val tsNs: Long)

    private val imuListener = object : SensorEventListener {
        override fun onSensorChanged(e: SensorEvent) {
            val w = imuWriter ?: return
            val type = when (e.sensor.type) {
                Sensor.TYPE_ACCELEROMETER_UNCALIBRATED, Sensor.TYPE_ACCELEROMETER -> "a"
                Sensor.TYPE_GYROSCOPE_UNCALIBRATED, Sensor.TYPE_GYROSCOPE -> "g"
                else -> return
            }
            synchronized(lock) {
                try {
                    w.write("$type,${e.timestamp},${e.values[0]},${e.values[1]},${e.values[2]}\n")
                } catch (_: Exception) {}
            }
        }

        override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {}
    }

    fun start(): File {
        val root = context.getExternalFilesDir(null) ?: context.filesDir
        val dir = File(root, "sessions/$dirPrefix${System.currentTimeMillis()}").apply { mkdirs() }
        framesWriter = BufferedWriter(OutputStreamWriter(FileOutputStream(File(dir, "frames.csv")), Charsets.UTF_8))
        framesWriter?.write("frame,ts_ns,jpeg\n")
        framesWriter?.flush()
        if (stereoMode) {
            framesCam1Writer = BufferedWriter(OutputStreamWriter(FileOutputStream(File(dir, "frames_cam1.csv")), Charsets.UTF_8))
            framesCam1Writer?.write("frame,ts_ns,jpeg\n")
            framesCam1Writer?.flush()
        }
        imuWriter = BufferedWriter(OutputStreamWriter(FileOutputStream(File(dir, "imu.csv")), Charsets.UTF_8))
        imuWriter?.write("type,ts_ns,x,y,z\n")
        imuWriter?.flush()
        File(dir, "meta.json").writeText(metaJson)
        startImu()
        io.execute { drainLoop() }
        sessionDir = dir
        Log.i(TAG, "recording session: ${dir.absolutePath}")
        return dir
    }

    private fun startImu() {
        val sm = context.getSystemService(Context.SENSOR_SERVICE) as? SensorManager ?: return
        val a = sm.getDefaultSensor(Sensor.TYPE_ACCELEROMETER_UNCALIBRATED)
            ?: sm.getDefaultSensor(Sensor.TYPE_ACCELEROMETER) ?: return
        val g = sm.getDefaultSensor(Sensor.TYPE_GYROSCOPE_UNCALIBRATED)
            ?: sm.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
        sensorManager = sm
        imuRunning = true
        sm.registerListener(imuListener, a, SensorManager.SENSOR_DELAY_FASTEST)
        g?.let { sm.registerListener(imuListener, it, SensorManager.SENSOR_DELAY_FASTEST) }
    }

    private fun stopImu() {
        if (!imuRunning) return
        imuRunning = false
        try { sensorManager?.unregisterListener(imuListener) } catch (_: Exception) {}
        sensorManager = null
    }

    /** Copy YUV planes while [img] is valid; JPEG-encode and write on the IO thread. */
    fun capture(img: Image, camIdx: Int = 0) {
        if (sessionDir == null) return
        if (camIdx == 1 && !stereoMode) return
        val curSaved = if (camIdx == 0) savedFrames else savedFramesCam1
        if (curSaved >= MAX_FRAMES) return
        val count = if (camIdx == 0) captureCount++ else captureCountCam1++
        val wantImage = imageEveryN > 0 && (imageEveryN == 1 || count % imageEveryN == 0L)
        if (!wantImage) return

        val w = img.width
        val h = img.height
        val nv21 = ByteArray(w * h + w * h / 2)
        val planes = img.planes
        val yPlane = planes[0]
        val uPlane = planes[1]
        val vPlane = planes[2]
        val yBuf = yPlane.buffer.duplicate().apply { clear() }
        val uBuf = uPlane.buffer.duplicate().apply { clear() }
        val vBuf = vPlane.buffer.duplicate().apply { clear() }
        for (row in 0 until h) {
            yBuf.position(row * yPlane.rowStride)
            yBuf.get(nv21, row * w, w)
        }
        var p = w * h
        for (row in 0 until h / 2) {
            val uvRow = row * uPlane.rowStride
            for (col in 0 until w / 2) {
                nv21[p++] = vBuf.get(uvRow + col * vPlane.pixelStride)
                nv21[p++] = uBuf.get(uvRow + col * uPlane.pixelStride)
            }
        }
        if (!queue.offer(QueuedFrame(camIdx, nv21, w, h, img.timestamp))) {
            droppedFrames++
        }
    }

    private fun drainLoop() {
        while (true) {
            val f = try {
                queue.poll(200, TimeUnit.MILLISECONDS)
            } catch (_: InterruptedException) {
                null
            } ?: continue
            if (f.w == 0) {
                if (sessionDir == null) return else continue
            }
            writeFrame(f)
        }
    }

    private fun writeFrame(f: QueuedFrame) {
        val dir = sessionDir ?: return
        val isCam1 = f.camIdx == 1
        val idx = if (isCam1) savedFramesCam1 else savedFrames
        try {
            val bos = ByteArrayOutputStream(256 * 1024)
            YuvImage(f.nv21, ImageFormat.NV21, f.w, f.h, null)
                .compressToJpeg(Rect(0, 0, f.w, f.h), 90, bos)
            val name = if (isCam1) "c1_%05d.jpg".format(idx) else "f%05d.jpg".format(idx)
            File(dir, name).writeBytes(bos.toByteArray())
            synchronized(lock) {
                if (isCam1) {
                    framesCam1Writer?.write("$idx,${f.tsNs},$name\n")
                    if (savedFramesCam1 % 10 == 0) framesCam1Writer?.flush()
                } else {
                    framesWriter?.write("$idx,${f.tsNs},$name\n")
                    if (savedFrames % 10 == 0) framesWriter?.flush()
                }
            }
            if (isCam1) savedFramesCam1++ else savedFrames++
        } catch (e: Exception) {
            Log.w(TAG, "frame write failed", e)
        }
    }

    fun stop() {
        stopImu()
        val dir = sessionDir
        sessionDir = null
        queue.clear()
        queue.offer(QueuedFrame(0, ByteArray(0), 0, 0, 0L))
        io.shutdown()
        try { io.awaitTermination(3, TimeUnit.SECONDS) } catch (_: InterruptedException) {}
        synchronized(lock) {
            try { framesWriter?.flush(); framesWriter?.close() } catch (_: Exception) {}
            try { framesCam1Writer?.flush(); framesCam1Writer?.close() } catch (_: Exception) {}
            try { imuWriter?.flush(); imuWriter?.close() } catch (_: Exception) {}
            framesWriter = null
            framesCam1Writer = null
            imuWriter = null
        }
        if (dir != null) {
            Log.i(TAG, "session stopped: ${dir.absolutePath} cam0=$savedFrames cam1=$savedFramesCam1 dropped=$droppedFrames")
        }
    }

    companion object {
        private const val TAG = "SessionRecorder"
        const val MAX_FRAMES = 4000
    }
}
