package dev.slimevr.unit

import dev.slimevr.tracking.trackers.udp.BoardType
import dev.slimevr.tracking.trackers.udp.IMUType
import dev.slimevr.tracking.trackers.udp.SensorSpecificPacket
import dev.slimevr.tracking.trackers.udp.UDPPacket15SensorInfo
import dev.slimevr.tracking.trackers.udp.UDPPacket17RotationData
import dev.slimevr.tracking.trackers.udp.UDPProtocolParser
import org.junit.jupiter.api.Test
import java.nio.ByteBuffer
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertTrue

/**
 * One tracker carrying many sensors, as HelaFaye/SlimeVR-Tracker-ESP's I2SPI chains allow:
 * its firmware takes up to 255 sensors, ids 0..254, because the protocol's sensor id is
 * one byte and 255 means the whole device. These parse what such a tracker sends.
 */
class ManySensorsTrackerTests {
	private val parser = UDPProtocolParser()

	private fun header(buf: ByteBuffer, packetId: Int, number: Long) {
		buf.putInt(packetId)
		buf.putLong(number)
	}

	/** A SensorInfo body as the firmware writes it: id, status, type. */
	private fun sensorInfo(buf: ByteBuffer, sensorId: Int) {
		buf.put(sensorId.toByte())
		buf.put(1) // OK
		buf.put(IMUType.ICM45686.id.toByte())
	}

	/** A RotationData body: id, data type, quaternion x, y, z, w, accuracy. */
	private fun rotation(buf: ByteBuffer, sensorId: Int) {
		buf.put(sensorId.toByte())
		buf.put(UDPPacket17RotationData.DATA_TYPE_NORMAL.toByte())
		buf.putFloat(0f)
		buf.putFloat(0f)
		buf.putFloat(0f)
		buf.putFloat(1f)
		buf.put(0)
	}

	@Test
	fun everySensorIdUpTo254IsItsOwnSensor() {
		for (id in 0..254) {
			val buf = ByteBuffer.allocate(64)
			header(buf, UDPProtocolParser.PACKET_SENSOR_INFO, id.toLong())
			sensorInfo(buf, id)
			buf.flip()
			val packet = parser.parse(buf, null).single() as UDPPacket15SensorInfo
			assertEquals(id, packet.sensorId)
			assertEquals(IMUType.ICM45686, packet.sensorType)
			assertFalse(SensorSpecificPacket.isGlobal(packet.sensorId), "sensor $id")
		}
		assertTrue(SensorSpecificPacket.isGlobal(255), "255 is the whole device, not a sensor")
	}

	@Test
	fun aCompactBundleCarriesAll255Sensors() {
		// PACKET_BUNDLE_COMPACT: a one-byte length and a one-byte packet id per inner packet
		val buf = ByteBuffer.allocate(12 + 255 * 22)
		header(buf, UDPProtocolParser.PACKET_BUNDLE_COMPACT, 1)
		for (id in 0..254) {
			buf.put(20) // id byte + 19 bytes of RotationData
			buf.put(UDPProtocolParser.PACKET_ROTATION_DATA.toByte())
			rotation(buf, id)
		}
		buf.flip()
		val packets = parser.parse(buf, null).map { it as UDPPacket17RotationData }
		assertEquals((0..254).toList(), packets.map { it.sensorId })
	}

	@Test
	fun theFirmwaresNewerBoardsHaveNames() {
		for (id in 27u..31u) {
			val board = BoardType.getById(id)
			requireNotNull(board) { "board $id" }
			assertEquals(id, board.id)
			assertTrue(board.toString().isNotBlank())
		}
		assertEquals(BoardType.ESP32C5_RJ45_HUB, BoardType.getById(30u))
	}
}
