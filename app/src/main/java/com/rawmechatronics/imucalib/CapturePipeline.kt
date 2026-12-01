package com.rawmechatronics.imucalib

import android.media.Image
import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import android.util.Log

/**
 * Lightweight Camera2 `ImageReader` worker that feeds each `YUV_420_888` frame to
 * the active [SessionRecorder] and live [frameListener] on a dedicated thread.
 */
class CapturePipeline(
    private val onFrame: (timestampNs: Long) -> Unit,
) : ImageReader.OnImageAvailableListener {

    private val thread = HandlerThread("imucalib-frames").apply { start() }
    val handler: Handler = Handler(thread.looper)

    @Volatile var recorder: SessionRecorder? = null
    @Volatile var frameListener: ((Image) -> Unit)? = null
    @Volatile var cam1FrameCount: Int = 0
        private set

    /** Secondary Camera2 listener for physical Ultrawide (`cam1`) in stereo calibration mode. */
    val secondaryListener = ImageReader.OnImageAvailableListener { reader ->
        val img = try {
            reader.acquireLatestImage()
        } catch (_: IllegalStateException) {
            null
        } ?: return@OnImageAvailableListener
        try {
            cam1FrameCount++
            recorder?.capture(img, camIdx = 1)
        } catch (t: Throwable) {
            Log.w(TAG, "cam1 frame callback error", t)
        } finally {
            img.close()
        }
    }

    override fun onImageAvailable(reader: ImageReader) {
        val img = try {
            reader.acquireLatestImage()
        } catch (_: IllegalStateException) {
            null
        } ?: return
        try {
            val ts = img.timestamp
            recorder?.capture(img, camIdx = 0)
            frameListener?.invoke(img)
            onFrame(ts)
        } catch (t: Throwable) {
            Log.w(TAG, "frame callback error", t)
        } finally {
            img.close()
        }
    }

    fun release() {
        recorder = null
        frameListener = null
        thread.quitSafely()
    }

    private companion object {
        const val TAG = "CapturePipeline"
    }
}
