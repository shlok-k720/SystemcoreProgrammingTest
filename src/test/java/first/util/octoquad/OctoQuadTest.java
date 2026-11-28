package first.util.octoquad;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;

import org.junit.jupiter.api.Test;

class OctoQuadTest {
    /** Register-addressed memory standing in for the device. */
    static final class FakeBus implements OctoQuad.Bus {
        final byte[] memory = new byte[0x50];
        boolean fail;

        FakeBus() {
            memory[0x00] = OctoQuad.CHIP_ID;
            memory[0x01] = 3;
        }

        @Override
        public boolean read(int register, byte[] buffer) {
            if (fail) {
                return false;
            }
            System.arraycopy(memory, register, buffer, 0, buffer.length);
            return true;
        }

        @Override
        public boolean write(int register, byte[] data) {
            if (fail) {
                return false;
            }
            System.arraycopy(data, 0, memory, register, data.length);
            return true;
        }
    }

    @Test
    void crcMatchesProfibusCheckValue() {
        byte[] check = "123456789".getBytes(StandardCharsets.US_ASCII);
        assertEquals((short) 0xA819, OctoQuad.crc16Profibus(check, check.length));
    }

    @Test
    void parsesLocalizerBlockAndValidatesCrc() {
        byte[] raw = localizerBlock(OctoQuad.LocalizerStatus.RUNNING, 100, -50, 600, 1234, -567, 5000);
        OctoQuad.LocalizerData data = OctoQuad.parseLocalizerData(raw);
        assertTrue(data.isValid());
        assertEquals(1234, data.xMm());
        assertEquals(-567, data.yMm());
        assertEquals(1.0, data.headingRad(), 1e-9);
        assertEquals(100, data.vxMmPerSec());
        assertEquals(-50, data.vyMmPerSec());
        assertEquals(1.0, data.headingVelocityRadPerSec(), 1e-9);

        raw[5] ^= 0x01; // corrupt a byte
        assertFalse(OctoQuad.parseLocalizerData(raw).crcOk());
    }

    @Test
    void notRunningIsInvalid() {
        byte[] raw = localizerBlock(OctoQuad.LocalizerStatus.CALIBRATING_IMU, 0, 0, 0, 0, 0, 0);
        OctoQuad.LocalizerData data = OctoQuad.parseLocalizerData(raw);
        assertTrue(data.crcOk());
        assertFalse(data.isValid());
    }

    @Test
    void readsLocalizerThroughBus() {
        FakeBus bus = new FakeBus();
        byte[] raw = localizerBlock(OctoQuad.LocalizerStatus.RUNNING, 0, 0, 0, 10, 20, 0);
        System.arraycopy(raw, 0, bus.memory, 0x0D, raw.length);
        OctoQuad oq = new OctoQuad(bus);
        assertEquals(10, oq.readLocalizerData().xMm());

        bus.fail = true;
        OctoQuad.LocalizerData failed = oq.readLocalizerData();
        assertFalse(failed.transferOk());
        assertFalse(failed.isValid());
    }

    @Test
    void setPoseWritesInt16MmAndScaledHeading() {
        FakeBus bus = new FakeBus();
        new OctoQuad(bus).setLocalizerPose(1500, -250, 0.5);
        ByteBuffer buf = ByteBuffer.wrap(bus.memory, 0x14, 6).order(ByteOrder.LITTLE_ENDIAN);
        assertEquals(1500, buf.getShort());
        assertEquals(-250, buf.getShort());
        assertEquals(2500, buf.getShort());
    }

    @Test
    void setFloatParamWritesCommandBlock() {
        FakeBus bus = new FakeBus();
        new OctoQuad(bus).setLocalizerImuHeadingScalar(1.5);
        ByteBuffer buf = ByteBuffer.wrap(bus.memory, 0x04, 6).order(ByteOrder.LITTLE_ENDIAN);
        assertEquals(1, buf.get()); // CMD_SET_PARAM
        assertEquals(54, buf.get()); // PARAM_LOCALIZER_IMU_HEADING_SCALAR
        assertEquals(1.5f, buf.getFloat());
    }

    @Test
    void readsEncoderBlock() {
        FakeBus bus = new FakeBus();
        ByteBuffer buf = ByteBuffer.allocate(OctoQuad.ENCODER_DATA_LENGTH + 2).order(ByteOrder.LITTLE_ENDIAN);
        for (int i = 0; i < 8; i++) {
            buf.putInt(i * 1000 - 3);
        }
        for (int i = 0; i < 8; i++) {
            buf.putShort((short) -i);
        }
        byte[] raw = buf.array();
        buf.putShort(OctoQuad.crc16Profibus(raw, OctoQuad.ENCODER_DATA_LENGTH));
        System.arraycopy(raw, 0, bus.memory, 0x1C, raw.length);

        OctoQuad.EncoderData data = new OctoQuad(bus).readAllEncoders();
        assertTrue(data.isValid());
        assertArrayEquals(new int[] {-3, 997, 1997, 2997, 3997, 4997, 5997, 6997}, data.positions());
        assertEquals(-7, data.velocities()[7]);
    }

    private static byte[] localizerBlock(OctoQuad.LocalizerStatus status, int vx, int vy, int vhRaw,
                                         int x, int y, int hRaw) {
        ByteBuffer buf = ByteBuffer.allocate(OctoQuad.LOCALIZER_DATA_LENGTH + 2).order(ByteOrder.LITTLE_ENDIAN);
        buf.put((byte) status.ordinal());
        buf.putShort((short) vx).putShort((short) vy).putShort((short) vhRaw);
        buf.putShort((short) x).putShort((short) y).putShort((short) hRaw);
        byte[] raw = buf.array();
        buf.putShort(OctoQuad.crc16Profibus(raw, OctoQuad.LOCALIZER_DATA_LENGTH));
        return raw;
    }
}
