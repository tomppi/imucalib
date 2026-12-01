package com.rawmechatronics.imucalib

import android.graphics.BitmapFactory
import java.io.File

/**
 * Converts a recorded `imucalib` session directory (`frames.csv`, `imu.csv`, `fNNNNN.jpg`)
 * directly into a ROS 1 `.bag` v2.0 file (`/cam0/image_raw` mono8 + `/imu0`) ready for
 * offline Kalibr on a PC.
 */
object SessionBagExporter {

    data class Result(
        val bagFile: File,
        val imageCount: Int,
        val imuCount: Int,
        val width: Int,
        val height: Int,
        val imuRateHz: Double,
        val imageCountCam1: Int = 0,
        val widthCam1: Int = 0,
        val heightCam1: Int = 0,
    ) {
        val isStereo: Boolean get() = imageCountCam1 > 0
    }

    private data class ImuRaw(val tsNs: Long, val x: Double, val y: Double, val z: Double)
    private data class MergedImu(
        val tsNs: Long,
        val gx: Double, val gy: Double, val gz: Double,
        val ax: Double, val ay: Double, val az: Double,
    )
    private data class FrameRef(val tsNs: Long, val file: File, val camIndex: Int)

    fun export(
        sessionDir: File,
        outBag: File,
        onProgress: (Float, String) -> Unit = { _, _ -> },
    ): Result {
        val framesCsv = File(sessionDir, "frames.csv")
        val framesCam1Csv = File(sessionDir, "frames_cam1.csv")
        val imuCsv = File(sessionDir, "imu.csv")
        require(framesCsv.isFile) { "Missing frames.csv in ${sessionDir.name}" }
        require(imuCsv.isFile) { "Missing imu.csv in ${sessionDir.name}" }

        onProgress(0.05f, "Reading IMU samples…")
        val imuSamples = loadMergedImu(imuCsv)
        require(imuSamples.isNotEmpty()) { "No usable IMU samples in imu.csv" }

        onProgress(0.15f, "Scanning camera frames…")
        val frameRefs = ArrayList<FrameRef>(1024)
        frameRefs.addAll(loadFrameRefs(sessionDir, framesCsv, camIndex = 0))
        if (framesCam1Csv.isFile) {
            frameRefs.addAll(loadFrameRefs(sessionDir, framesCam1Csv, camIndex = 1))
        }
        frameRefs.sortBy { it.tsNs }
        require(frameRefs.any { it.camIndex == 0 }) { "No recorded JPEG frames in ${sessionDir.name}" }

        var width = 0
        var height = 0
        var width1 = 0
        var height1 = 0
        var writtenImages = 0
        var writtenImages1 = 0
        var writtenImu = 0
        var rgbBuf = IntArray(0)
        var monoBuf = ByteArray(0)

        RosBagWriter(outBag).use { writer ->
            var ii = 0
            var fi = 0
            val totalEvents = imuSamples.size + frameRefs.size
            var done = 0
            var lastReportedPct = -1

            // Interleave /imu0, /cam0/image_raw, and optional /cam1/image_raw in strict timestamp order.
            while (ii < imuSamples.size || fi < frameRefs.size) {
                val writeImuNext = ii < imuSamples.size &&
                    (fi >= frameRefs.size || imuSamples[ii].tsNs <= frameRefs[fi].tsNs)
                if (writeImuNext) {
                    val s = imuSamples[ii++]
                    writer.writeImu(s.tsNs, s.gx, s.gy, s.gz, s.ax, s.ay, s.az)
                    writtenImu++
                } else {
                    val f = frameRefs[fi++]
                    val bmp = BitmapFactory.decodeFile(f.file.absolutePath)
                    if (bmp != null) {
                        val w = bmp.width
                        val h = bmp.height
                        if (w > 0 && h > 0) {
                            if (f.camIndex == 1) {
                                if (width1 == 0) { width1 = w; height1 = h }
                            } else {
                                if (width == 0) { width = w; height = h }
                            }
                            val px = w * h
                            if (rgbBuf.size < px) rgbBuf = IntArray(px)
                            if (monoBuf.size < px) monoBuf = ByteArray(px)
                            bmp.getPixels(rgbBuf, 0, w, 0, 0, w, h)
                            for (k in 0 until px) {
                                val c = rgbBuf[k]
                                val r = (c ushr 16) and 0xff
                                val g = (c ushr 8) and 0xff
                                val b = c and 0xff
                                monoBuf[k] = ((77 * r + 150 * g + 29 * b) ushr 8).toByte()
                            }
                            writer.writeMono8Image(f.tsNs, w, h, monoBuf, camIndex = f.camIndex)
                            if (f.camIndex == 1) writtenImages1++ else writtenImages++
                        }
                        bmp.recycle()
                    }
                }
                done++
                val pct = 20 + (done * 75) / totalEvents.coerceAtLeast(1)
                if (pct != lastReportedPct && (pct % 5 == 0 || done == totalEvents)) {
                    lastReportedPct = pct
                    val camTxt = if (writtenImages1 > 0) "$writtenImages+$writtenImages1 stereo imgs" else "$writtenImages imgs"
                    onProgress(pct / 100f, "Writing Kalibr .bag ($camTxt, $writtenImu IMU)…")
                }
            }
        }
        onProgress(1f, "Kalibr .bag ready")
        require(writtenImages > 0) { "No JPEG frames could be decoded" }
        val imuSpanS = if (imuSamples.size >= 2) {
            (imuSamples.last().tsNs - imuSamples.first().tsNs) * 1e-9
        } else 0.0
        val imuRateHz = if (imuSpanS > 0.1) (imuSamples.size - 1) / imuSpanS else 200.0
        return Result(outBag, writtenImages, writtenImu, width, height, imuRateHz, writtenImages1, width1, height1)
    }

    private fun loadFrameRefs(sessionDir: File, framesCsv: File, camIndex: Int): List<FrameRef> {
        val out = ArrayList<FrameRef>(512)
        framesCsv.bufferedReader().use { br ->
            val hdr = br.readLine()?.split(',') ?: return emptyList()
            val iTs = hdr.indexOf("ts_ns")
            val iJpeg = hdr.indexOf("jpeg")
            val iFrame = hdr.indexOf("frame")
            if (iTs < 0) return emptyList()
            while (true) {
                val line = br.readLine() ?: break
                if (line.isBlank()) continue
                val cols = line.split(',')
                val ts = cols.getOrNull(iTs)?.trim()?.toLongOrNull() ?: continue
                if (ts <= 0L) continue
                val explicit = if (iJpeg >= 0) cols.getOrNull(iJpeg)?.trim().orEmpty() else ""
                val idx = if (iFrame >= 0) cols.getOrNull(iFrame)?.trim()?.toIntOrNull() else null
                val name = explicit.ifEmpty {
                    if (idx != null) (if (camIndex == 1) "c1_%05d.jpg" else "f%05d.jpg").format(idx) else ""
                }
                if (name.isEmpty()) continue
                val file = File(sessionDir, name)
                if (file.isFile && file.length() > 100L) {
                    out.add(FrameRef(ts, file, camIndex))
                }
            }
        }
        return out
    }

    private fun loadMergedImu(imuCsv: File): List<MergedImu> {
        val gyros = ArrayList<ImuRaw>(8192)
        val accels = ArrayList<ImuRaw>(8192)
        imuCsv.bufferedReader().use { br ->
            br.readLine() // header
            while (true) {
                val line = br.readLine() ?: break
                if (line.isBlank()) continue
                val c = line.split(',')
                if (c.size < 5) continue
                val ts = c[1].trim().toLongOrNull() ?: continue
                val x = c[2].trim().toDoubleOrNull() ?: continue
                val y = c[3].trim().toDoubleOrNull() ?: continue
                val z = c[4].trim().toDoubleOrNull() ?: continue
                if (!x.isFinite() || !y.isFinite() || !z.isFinite()) continue
                when (c[0].trim()) {
                    "g" -> gyros.add(ImuRaw(ts, x, y, z))
                    "a" -> accels.add(ImuRaw(ts, x, y, z))
                }
            }
        }
        if (gyros.isEmpty() || accels.isEmpty()) return emptyList()
        gyros.sortBy { it.tsNs }
        accels.sortBy { it.tsNs }

        val merged = ArrayList<MergedImu>(gyros.size)
        var ai = 0
        val tMin = accels.first().tsNs
        val tMax = accels.last().tsNs
        for (g in gyros) {
            if (g.tsNs < tMin || g.tsNs > tMax) continue
            while (ai + 1 < accels.size && accels[ai + 1].tsNs < g.tsNs) ai++
            val a0 = accels[ai]
            val a1 = if (ai + 1 < accels.size) accels[ai + 1] else a0
            val dt = a1.tsNs - a0.tsNs
            val f = if (dt > 0L) ((g.tsNs - a0.tsNs).toDouble() / dt.toDouble()).coerceIn(0.0, 1.0) else 0.0
            merged.add(
                MergedImu(
                    tsNs = g.tsNs,
                    gx = g.x, gy = g.y, gz = g.z,
                    ax = a0.x + f * (a1.x - a0.x),
                    ay = a0.y + f * (a1.y - a0.y),
                    az = a0.z + f * (a1.z - a0.z),
                ),
            )
        }
        return merged
    }
}
