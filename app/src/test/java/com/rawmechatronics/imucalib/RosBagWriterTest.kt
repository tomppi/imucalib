package com.rawmechatronics.imucalib

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder

class RosBagWriterTest {

    @get:Rule
    val tmp = TemporaryFolder()

    private fun parseFields(bytes: ByteArray, start: Int, len: Int): Map<String, ByteArray> {
        val bb = ByteBuffer.wrap(bytes, start, len).order(ByteOrder.LITTLE_ENDIAN)
        val out = LinkedHashMap<String, ByteArray>()
        val end = start + len
        while (bb.position() < end) {
            val fLen = bb.int
            val fieldBytes = ByteArray(fLen)
            bb.get(fieldBytes)
            val eq = fieldBytes.indexOf('='.code.toByte())
            assertTrue("field must contain '='", eq > 0)
            val name = String(fieldBytes, 0, eq, Charsets.US_ASCII)
            out[name] = fieldBytes.copyOfRange(eq + 1, fieldBytes.size)
        }
        return out
    }

    @Test
    fun writesSpecCompliantRos1BagV2WithImageAndImuTopics() {
        val bag = File(tmp.root, "test_kalibr.bag")
        val w = 8
        val h = 6
        val mono = ByteArray(w * h) { (it * 5).toByte() }

        RosBagWriter(bag).use { writer ->
            writer.writeImu(10_000_000_000L, 0.1, -0.2, 0.3, 0.0, 0.0, 9.81)
            writer.writeMono8Image(10_010_000_000L, w, h, mono)
            writer.writeImu(10_020_000_000L, 0.2, -0.1, 0.4, 0.1, -0.1, 9.80)
            writer.writeMono8Image(10_040_000_000L, w, h, mono)
        }

        val raw = bag.readBytes()
        val magic = String(raw, 0, 13, Charsets.US_ASCII)
        assertEquals("#ROSBAG V2.0\n", magic)

        val bb = ByteBuffer.wrap(raw).order(ByteOrder.LITTLE_ENDIAN)
        bb.position(13)

        // 1) BAG_HEADER
        val bhLen = bb.int
        val bhFields = parseFields(raw, bb.position(), bhLen)
        bb.position(bb.position() + bhLen)
        val bhDataLen = bb.int
        bb.position(bb.position() + bhDataLen)
        assertEquals(0x03.toByte(), bhFields["op"]!![0])
        val indexPos = ByteBuffer.wrap(bhFields["index_pos"]!!).order(ByteOrder.LITTLE_ENDIAN).long
        val connCount = ByteBuffer.wrap(bhFields["conn_count"]!!).order(ByteOrder.LITTLE_ENDIAN).int
        val chunkCount = ByteBuffer.wrap(bhFields["chunk_count"]!!).order(ByteOrder.LITTLE_ENDIAN).int
        assertEquals(2, connCount)
        assertEquals(1, chunkCount)
        assertTrue("index_pos must point past chunks", indexPos > 4100L && indexPos < raw.size)

        // 2) CHUNK
        val chLen = bb.int
        val chFields = parseFields(raw, bb.position(), chLen)
        bb.position(bb.position() + chLen)
        val chDataLen = bb.int
        val chunkStart = bb.position()
        assertEquals(0x05.toByte(), chFields["op"]!![0])
        assertEquals("none", String(chFields["compression"]!!, Charsets.US_ASCII))
        assertEquals(chDataLen, ByteBuffer.wrap(chFields["size"]!!).order(ByteOrder.LITTLE_ENDIAN).int)

        // Parse records inside chunk: expect 2 CONNECTION + 4 MESSAGE_DATA
        var innerConn = 0
        var innerMsg = 0
        val chunkEnd = chunkStart + chDataLen
        while (bb.position() < chunkEnd) {
            val rhLen = bb.int
            val rhFields = parseFields(raw, bb.position(), rhLen)
            bb.position(bb.position() + rhLen)
            val rdLen = bb.int
            val rdStart = bb.position()
            bb.position(rdStart + rdLen)
            when (rhFields["op"]!![0]) {
                0x07.toByte() -> innerConn++
                0x02.toByte() -> {
                    innerMsg++
                    val conn = ByteBuffer.wrap(rhFields["conn"]!!).order(ByteOrder.LITTLE_ENDIAN).int
                    val mb = ByteBuffer.wrap(raw, rdStart, rdLen).order(ByteOrder.LITTLE_ENDIAN)
                    mb.int // seq
                    val sec = mb.int
                    mb.int // nsec
                    assertEquals(10, sec)
                    val fidLen = mb.int
                    val fid = String(raw, mb.position(), fidLen, Charsets.US_ASCII)
                    mb.position(mb.position() + fidLen)
                    if (conn == 0) {
                        assertEquals("cam0", fid)
                        assertEquals(h, mb.int)
                        assertEquals(w, mb.int)
                        val encLen = mb.int
                        assertEquals("mono8", String(raw, mb.position(), encLen, Charsets.US_ASCII))
                    } else {
                        assertEquals("imu0", fid)
                        mb.position(mb.position() + 4 * 8) // quat
                        assertEquals(-1.0, mb.double, 1e-9) // unknown orientation
                    }
                }
            }
        }
        assertEquals(2, innerConn)
        assertEquals(4, innerMsg)

        // 3) Jump to indexPos: expect 2 top-level CONNECTIONs + 1 CHUNK_INFO
        bb.position(indexPos.toInt())
        val topics = HashSet<String>()
        var chunkInfos = 0
        while (bb.position() < raw.size) {
            val rhLen = bb.int
            val rhFields = parseFields(raw, bb.position(), rhLen)
            bb.position(bb.position() + rhLen)
            val rdLen = bb.int
            val rdStart = bb.position()
            bb.position(rdStart + rdLen)
            when (rhFields["op"]!![0]) {
                0x07.toByte() -> {
                    val cData = parseFields(raw, rdStart, rdLen)
                    val topic = String(cData["topic"]!!, Charsets.US_ASCII)
                    topics.add(topic)
                    if (topic == RosBagWriter.TOPIC_IMAGE) {
                        assertEquals(RosBagWriter.IMAGE_MD5, String(cData["md5sum"]!!, Charsets.US_ASCII))
                    } else if (topic == RosBagWriter.TOPIC_IMU) {
                        assertEquals(RosBagWriter.IMU_MD5, String(cData["md5sum"]!!, Charsets.US_ASCII))
                    }
                }
                0x06.toByte() -> chunkInfos++
            }
        }
        assertEquals(setOf(RosBagWriter.TOPIC_IMAGE, RosBagWriter.TOPIC_IMU), topics)
        assertEquals(1, chunkInfos)

        // 4) AprilGrid target YAML formatting
        val yaml = RosBagWriter.aprilGridTargetYaml(6, 6, 0.022, 0.3)
        assertTrue(yaml.contains("target_type: 'aprilgrid'"))
        assertTrue(yaml.contains("tagCols: 6"))
        assertTrue(yaml.contains("tagSize: 0.022000"))
    }

    @Test
    fun writesStereoRos1BagWithCam0Cam1AndImuTopics() {
        val bag = File(tmp.root, "test_stereo_kalibr.bag")
        val mono0 = ByteArray(8 * 6) { it.toByte() }
        val mono1 = ByteArray(6 * 4) { (it * 3).toByte() }

        RosBagWriter(bag).use { writer ->
            writer.writeImu(20_000_000_000L, 0.0, 0.0, 0.0, 0.0, 0.0, 9.81)
            writer.writeMono8Image(20_010_000_000L, 8, 6, mono0, camIndex = 0)
            writer.writeMono8Image(20_011_000_000L, 6, 4, mono1, camIndex = 1)
        }

        val raw = bag.readBytes()
        val bb = ByteBuffer.wrap(raw).order(ByteOrder.LITTLE_ENDIAN)
        bb.position(13)
        val bhLen = bb.int
        val bhFields = parseFields(raw, bb.position(), bhLen)
        val indexPos = ByteBuffer.wrap(bhFields["index_pos"]!!).order(ByteOrder.LITTLE_ENDIAN).long
        val connCount = ByteBuffer.wrap(bhFields["conn_count"]!!).order(ByteOrder.LITTLE_ENDIAN).int
        assertEquals(3, connCount)

        bb.position(indexPos.toInt())
        val topics = HashSet<String>()
        while (bb.position() < raw.size) {
            val rhLen = bb.int
            val rhFields = parseFields(raw, bb.position(), rhLen)
            bb.position(bb.position() + rhLen)
            val rdLen = bb.int
            val rdStart = bb.position()
            bb.position(rdStart + rdLen)
            if (rhFields["op"]!![0] == 0x07.toByte()) {
                val cData = parseFields(raw, rdStart, rdLen)
                topics.add(String(cData["topic"]!!, Charsets.US_ASCII))
            }
        }
        assertEquals(
            setOf(RosBagWriter.TOPIC_IMAGE, RosBagWriter.TOPIC_IMAGE_CAM1, RosBagWriter.TOPIC_IMU),
            topics,
        )
    }
}
