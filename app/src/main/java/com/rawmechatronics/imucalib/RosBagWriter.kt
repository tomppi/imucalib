package com.rawmechatronics.imucalib

import java.io.ByteArrayOutputStream
import java.io.File
import java.io.RandomAccessFile
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.Locale

/**
 * Self-contained ROS 1 Bag v2.0 writer (`#ROSBAG V2.0`) for Kalibr offline calibration.
 *
 * Writes standard `/cam0/image_raw` (`sensor_msgs/Image`, `mono8`) and `/imu0`
 * (`sensor_msgs/Imu`) topics in uncompressed ~4 MB chunks with full `INDEX_DATA`,
 * top-level `CONNECTION`, and `CHUNK_INFO` records so Kalibr (`kalibr_calibrate_cameras`
 * and `kalibr_calibrate_imu_camera`) reads the `.bag` directly with zero conversion step.
 */
class RosBagWriter(private val outFile: File) : AutoCloseable {

    companion object {
        const val TOPIC_IMAGE = "/cam0/image_raw"
        const val TOPIC_IMAGE_CAM1 = "/cam1/image_raw"
        const val TOPIC_IMU = "/imu0"

        private const val CONN_IMAGE = 0
        private const val CONN_IMU = 1
        private const val CONN_IMAGE_CAM1 = 2

        private const val OP_MSG_DATA: Byte = 0x02
        private const val OP_BAG_HEADER: Byte = 0x03
        private const val OP_INDEX_DATA: Byte = 0x04
        private const val OP_CHUNK: Byte = 0x05
        private const val OP_CHUNK_INFO: Byte = 0x06
        private const val OP_CONNECTION: Byte = 0x07

        private const val BAG_HEADER_DATA_PAD = 4096
        private const val MAX_CHUNK_BYTES = 4 * 1024 * 1024

        const val IMAGE_TYPE = "sensor_msgs/Image"
        const val IMAGE_MD5 = "060021388200f6f0f447d0fcd9c64743"
        private const val IMAGE_DEF =
            "Header header\n" +
                "uint32 height\n" +
                "uint32 width\n" +
                "string encoding\n" +
                "uint8 is_bigendian\n" +
                "uint32 step\n" +
                "uint8[] data\n" +
                "================================================================================\n" +
                "MSG: std_msgs/Header\n" +
                "uint32 seq\n" +
                "time stamp\n" +
                "string frame_id\n"

        const val IMU_TYPE = "sensor_msgs/Imu"
        const val IMU_MD5 = "6a62c6daae103f4ff57a132d6f95cec2"
        private const val IMU_DEF =
            "Header header\n" +
                "geometry_msgs/Quaternion orientation\n" +
                "float64[9] orientation_covariance\n" +
                "geometry_msgs/Vector3 angular_velocity\n" +
                "float64[9] angular_velocity_covariance\n" +
                "geometry_msgs/Vector3 linear_acceleration\n" +
                "float64[9] linear_acceleration_covariance\n" +
                "================================================================================\n" +
                "MSG: std_msgs/Header\n" +
                "uint32 seq\n" +
                "time stamp\n" +
                "string frame_id\n" +
                "================================================================================\n" +
                "MSG: geometry_msgs/Quaternion\n" +
                "float64 x\n" +
                "float64 y\n" +
                "float64 z\n" +
                "float64 w\n" +
                "================================================================================\n" +
                "MSG: geometry_msgs/Vector3\n" +
                "float64 x\n" +
                "float64 y\n" +
                "float64 z\n"

        /** Writes the Kalibr AprilGrid target YAML matching the detector geometry. */
        fun aprilGridTargetYaml(tagCols: Int, tagRows: Int, tagSizeM: Double, tagSpacing: Double): String =
            String.format(
                Locale.US,
                "target_type: 'aprilgrid'\ntagCols: %d\ntagRows: %d\ntagSize: %.6f\ntagSpacing: %.4f\n",
                tagCols, tagRows, tagSizeM, tagSpacing,
            )
    }

    private data class IndexEntry(val sec: Int, val nsec: Int, val offsetInChunk: Int)

    private data class ChunkSummary(
        val filePos: Long,
        val startSec: Int,
        val startNsec: Int,
        val endSec: Int,
        val endNsec: Int,
        val connCounts: Map<Int, Int>,
    )

    private val raf: RandomAccessFile
    private val bagHeaderPos: Long
    private var closed = false

    private var imageSeq = 0
    private var imageCam1Seq = 0
    private var imuSeq = 0
    private var imageConnWritten = false
    private var imageCam1ConnWritten = false
    private var imuConnWritten = false

    private val chunkBuf = ByteArrayOutputStream(256 * 1024)
    private val chunkIndex = LinkedHashMap<Int, ArrayList<IndexEntry>>()
    private var chunkMinNs = Long.MAX_VALUE
    private var chunkMaxNs = Long.MIN_VALUE
    private val chunks = ArrayList<ChunkSummary>()

    init {
        outFile.parentFile?.mkdirs()
        if (outFile.exists()) outFile.delete()
        raf = RandomAccessFile(outFile, "rw")
        raf.write("#ROSBAG V2.0\n".toByteArray(Charsets.US_ASCII))
        bagHeaderPos = raf.filePointer
        writeBagHeaderPlaceholder()
    }

    /** Writes one uncompressed 8-bit monochrome camera frame to `/cam0/image_raw` (or `/cam1/image_raw`). */
    fun writeMono8Image(timestampNs: Long, width: Int, height: Int, mono8: ByteArray, camIndex: Int = 0) {
        require(mono8.size >= width * height) { "mono8 buffer shorter than width*height" }
        val (sec, nsec) = splitTime(timestampNs)
        val isCam1 = camIndex == 1
        val connId = if (isCam1) CONN_IMAGE_CAM1 else CONN_IMAGE
        val seq = if (isCam1) imageCam1Seq++ else imageSeq++

        if (isCam1) {
            if (!imageCam1ConnWritten) {
                writeConnectionIntoChunk(CONN_IMAGE_CAM1, TOPIC_IMAGE_CAM1, IMAGE_TYPE, IMAGE_MD5, IMAGE_DEF)
                imageCam1ConnWritten = true
            }
        } else if (!imageConnWritten) {
            writeConnectionIntoChunk(CONN_IMAGE, TOPIC_IMAGE, IMAGE_TYPE, IMAGE_MD5, IMAGE_DEF)
            imageConnWritten = true
        }

        val frameId = (if (isCam1) "cam1" else "cam0").toByteArray(Charsets.US_ASCII)
        val encoding = "mono8".toByteArray(Charsets.US_ASCII)
        val pixelBytes = width * height
        val msgLen = 4 + 8 + (4 + frameId.size) + 4 + 4 + (4 + encoding.size) + 1 + 4 + (4 + pixelBytes)
        val payload = ByteBuffer.allocate(msgLen).order(ByteOrder.LITTLE_ENDIAN)
        payload.putInt(seq)
        payload.putInt(sec)
        payload.putInt(nsec)
        payload.putInt(frameId.size); payload.put(frameId)
        payload.putInt(height)
        payload.putInt(width)
        payload.putInt(encoding.size); payload.put(encoding)
        payload.put(0.toByte()) // is_bigendian = false
        payload.putInt(width)   // step = width bytes
        payload.putInt(pixelBytes)
        payload.put(mono8, 0, pixelBytes)

        appendMessageToChunk(connId, timestampNs, sec, nsec, payload.array())
    }

    /** Writes one IMU measurement (`gx,gy,gz` rad/s, `ax,ay,az` m/s^2) to `/imu0`. */
    fun writeImu(
        timestampNs: Long,
        gx: Double, gy: Double, gz: Double,
        ax: Double, ay: Double, az: Double,
    ) {
        val (sec, nsec) = splitTime(timestampNs)
        val seq = imuSeq++

        if (!imuConnWritten) {
            writeConnectionIntoChunk(CONN_IMU, TOPIC_IMU, IMU_TYPE, IMU_MD5, IMU_DEF)
            imuConnWritten = true
        }

        val frameId = "imu0".toByteArray(Charsets.US_ASCII)
        val msgLen = 4 + 8 + (4 + frameId.size) + (4 + 9 + 3 + 9 + 3 + 9) * 8
        val payload = ByteBuffer.allocate(msgLen).order(ByteOrder.LITTLE_ENDIAN)
        payload.putInt(seq)
        payload.putInt(sec)
        payload.putInt(nsec)
        payload.putInt(frameId.size); payload.put(frameId)
        // orientation (identity) + covariance[0] = -1 (unknown orientation per ROS REP-145)
        payload.putDouble(0.0); payload.putDouble(0.0); payload.putDouble(0.0); payload.putDouble(1.0)
        payload.putDouble(-1.0)
        repeat(8) { payload.putDouble(0.0) }
        // angular_velocity + zero covariance
        payload.putDouble(gx); payload.putDouble(gy); payload.putDouble(gz)
        repeat(9) { payload.putDouble(0.0) }
        // linear_acceleration + zero covariance
        payload.putDouble(ax); payload.putDouble(ay); payload.putDouble(az)
        repeat(9) { payload.putDouble(0.0) }

        appendMessageToChunk(CONN_IMU, timestampNs, sec, nsec, payload.array())
    }

    private fun appendMessageToChunk(conn: Int, tsNs: Long, sec: Int, nsec: Int, msgData: ByteArray) {
        if (chunkBuf.size() > 0 && chunkBuf.size() + msgData.size + 64 > MAX_CHUNK_BYTES) {
            flushChunk()
        }
        val offsetInChunk = chunkBuf.size()
        val hdr = buildFields {
            putByte("op", OP_MSG_DATA)
            putInt("conn", conn)
            putTime("time", sec, nsec)
        }
        writeRecordTo(chunkBuf, hdr, msgData)
        chunkIndex.getOrPut(conn) { ArrayList() }.add(IndexEntry(sec, nsec, offsetInChunk))
        if (tsNs < chunkMinNs) chunkMinNs = tsNs
        if (tsNs > chunkMaxNs) chunkMaxNs = tsNs
    }

    private fun writeConnectionIntoChunk(conn: Int, topic: String, type: String, md5: String, def: String) {
        val (hdr, data) = buildConnectionRecord(conn, topic, type, md5, def)
        writeRecordTo(chunkBuf, hdr, data)
    }

    private fun flushChunk() {
        if (chunkBuf.size() == 0) return
        val rawChunk = chunkBuf.toByteArray()
        chunkBuf.reset()

        val chunkPos = raf.filePointer
        val chunkHdr = buildFields {
            putByte("op", OP_CHUNK)
            putString("compression", "none")
            putInt("size", rawChunk.size)
        }
        writeRecordToFile(chunkHdr, rawChunk)

        val counts = LinkedHashMap<Int, Int>()
        for ((conn, entries) in chunkIndex) {
            counts[conn] = entries.size
            val idxHdr = buildFields {
                putByte("op", OP_INDEX_DATA)
                putInt("ver", 1)
                putInt("conn", conn)
                putInt("count", entries.size)
            }
            val idxData = ByteBuffer.allocate(entries.size * 12).order(ByteOrder.LITTLE_ENDIAN)
            for (e in entries) {
                idxData.putInt(e.sec)
                idxData.putInt(e.nsec)
                idxData.putInt(e.offsetInChunk)
            }
            writeRecordToFile(idxHdr, idxData.array())
        }

        val (startSec, startNsec) = if (chunkMinNs <= chunkMaxNs) splitTime(chunkMinNs) else (0 to 0)
        val (endSec, endNsec) = if (chunkMinNs <= chunkMaxNs) splitTime(chunkMaxNs) else (0 to 0)
        chunks.add(ChunkSummary(chunkPos, startSec, startNsec, endSec, endNsec, counts))

        chunkIndex.clear()
        chunkMinNs = Long.MAX_VALUE
        chunkMaxNs = Long.MIN_VALUE
    }

    override fun close() {
        if (closed) return
        closed = true
        try {
            flushChunk()
            val indexPos = raf.filePointer
            var connCount = 0
            if (imageConnWritten) {
                val (h, d) = buildConnectionRecord(CONN_IMAGE, TOPIC_IMAGE, IMAGE_TYPE, IMAGE_MD5, IMAGE_DEF)
                writeRecordToFile(h, d)
                connCount++
            }
            if (imageCam1ConnWritten) {
                val (h, d) = buildConnectionRecord(CONN_IMAGE_CAM1, TOPIC_IMAGE_CAM1, IMAGE_TYPE, IMAGE_MD5, IMAGE_DEF)
                writeRecordToFile(h, d)
                connCount++
            }
            if (imuConnWritten) {
                val (h, d) = buildConnectionRecord(CONN_IMU, TOPIC_IMU, IMU_TYPE, IMU_MD5, IMU_DEF)
                writeRecordToFile(h, d)
                connCount++
            }
            for (c in chunks) {
                val ciHdr = buildFields {
                    putByte("op", OP_CHUNK_INFO)
                    putInt("ver", 1)
                    putLong("chunk_pos", c.filePos)
                    putTime("start_time", c.startSec, c.startNsec)
                    putTime("end_time", c.endSec, c.endNsec)
                    putInt("count", c.connCounts.size)
                }
                val ciData = ByteBuffer.allocate(c.connCounts.size * 8).order(ByteOrder.LITTLE_ENDIAN)
                for ((conn, cnt) in c.connCounts) {
                    ciData.putInt(conn)
                    ciData.putInt(cnt)
                }
                writeRecordToFile(ciHdr, ciData.array())
            }
            raf.seek(bagHeaderPos)
            writeBagHeader(indexPos, connCount, chunks.size)
        } finally {
            raf.close()
        }
    }

    private fun writeBagHeaderPlaceholder() = writeBagHeader(0L, 0, 0)

    private fun writeBagHeader(indexPos: Long, connCount: Int, chunkCount: Int) {
        val hdr = buildFields {
            putByte("op", OP_BAG_HEADER)
            putLong("index_pos", indexPos)
            putInt("conn_count", connCount)
            putInt("chunk_count", chunkCount)
        }
        val padLen = (BAG_HEADER_DATA_PAD - hdr.size).coerceAtLeast(0)
        val pad = ByteArray(padLen) { 0x20 }
        writeRecordToFile(hdr, pad)
    }

    private fun buildConnectionRecord(
        conn: Int, topic: String, type: String, md5: String, def: String,
    ): Pair<ByteArray, ByteArray> {
        val hdr = buildFields {
            putByte("op", OP_CONNECTION)
            putInt("conn", conn)
            putString("topic", topic)
        }
        val data = buildFields {
            putString("topic", topic)
            putString("type", type)
            putString("md5sum", md5)
            putString("message_definition", def)
        }
        return hdr to data
    }

    private fun writeRecordToFile(header: ByteArray, data: ByteArray) {
        val len = ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN)
        len.putInt(header.size)
        raf.write(len.array())
        raf.write(header)
        len.clear()
        len.putInt(data.size)
        raf.write(len.array())
        raf.write(data)
    }

    private fun writeRecordTo(os: ByteArrayOutputStream, header: ByteArray, data: ByteArray) {
        val len = ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN)
        len.putInt(header.size)
        os.write(len.array())
        os.write(header)
        len.clear()
        len.putInt(data.size)
        os.write(len.array())
        os.write(data)
    }

    private fun splitTime(tsNs: Long): Pair<Int, Int> {
        // Ensure strictly positive timestamps (Kalibr treats t = 0 as invalid).
        val safeNs = tsNs.coerceAtLeast(1_000_000_000L)
        val sec = (safeNs / 1_000_000_000L).toInt()
        val nsec = (safeNs % 1_000_000_000L).toInt()
        return sec to nsec
    }

    private class FieldBuilder {
        private val out = ByteArrayOutputStream(128)
        private val scratch = ByteBuffer.allocate(8).order(ByteOrder.LITTLE_ENDIAN)

        fun putField(name: String, value: ByteArray) {
            val key = "$name=".toByteArray(Charsets.US_ASCII)
            val total = key.size + value.size
            scratch.clear(); scratch.putInt(total)
            out.write(scratch.array(), 0, 4)
            out.write(key)
            out.write(value)
        }

        fun putByte(name: String, v: Byte) = putField(name, byteArrayOf(v))

        fun putInt(name: String, v: Int) {
            val b = ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN).putInt(v).array()
            putField(name, b)
        }

        fun putLong(name: String, v: Long) {
            val b = ByteBuffer.allocate(8).order(ByteOrder.LITTLE_ENDIAN).putLong(v).array()
            putField(name, b)
        }

        fun putTime(name: String, sec: Int, nsec: Int) {
            val b = ByteBuffer.allocate(8).order(ByteOrder.LITTLE_ENDIAN).putInt(sec).putInt(nsec).array()
            putField(name, b)
        }

        fun putString(name: String, v: String) = putField(name, v.toByteArray(Charsets.US_ASCII))

        fun toByteArray(): ByteArray = out.toByteArray()
    }

    private inline fun buildFields(block: FieldBuilder.() -> Unit): ByteArray =
        FieldBuilder().apply(block).toByteArray()
}
