/*
 * Ported from DigitalChickenLabs' OctoQuadFWv3 FTC driver
 * (https://github.com/DigitalChickenLabs/OctoQuad, code_examples/FTC/OctoQuadFWv3.java)
 * to WPILib's I2C API. Original license:
 *
 * Copyright (c) 2025 DigitalChickenLabs
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package first.util.octoquad;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Objects;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.hardware.bus.I2C;
import org.wpilib.math.util.MathUtil;

/**
 * Driver for the OctoQuad (firmware v3) over I2C: encoder reads and the on-board absolute localizer.
 * Values are in the device's native units (mm, mm/s, rad, rad/s, encoder counts).
 *
 * <p>I2C failures never throw; reads return blocks flagged as invalid and writes return false.
 */
public class OctoQuad implements AutoCloseable {
    /** Byte-level transport. Methods return true on SUCCESS (unlike WPILib's {@link I2C}). */
    public interface Bus extends AutoCloseable {
        boolean read(int register, byte[] buffer);

        /** Writes {@code data} starting at {@code register}. */
        boolean write(int register, byte[] data);

        @Override
        default void close() {}
    }

    public static final int I2C_ADDRESS = 0x30;
    public static final byte CHIP_ID = 0x51;
    public static final int SUPPORTED_FW_MAJOR = 3;
    public static final int NUM_ENCODERS = 8;

    private static final ByteOrder ENDIAN = ByteOrder.LITTLE_ENDIAN;

    private static final int REG_CHIP_ID = 0x00;
    private static final int REG_FIRMWARE_MAJOR = 0x01;
    private static final int REG_COMMAND = 0x04;
    private static final int REG_COMMAND_DAT_0 = 0x05;
    private static final int REG_LOCALIZER_YAW_AXIS = 0x0C;
    private static final int REG_LOCALIZER_STATUS = 0x0D;
    private static final int REG_LOCALIZER_X = 0x14;
    private static final int REG_LOCALIZER_H = 0x18;
    private static final int REG_ENCODER_0_POSITION = 0x1C;

    /** STATUS through H, then a 16-bit CRC. */
    static final int LOCALIZER_DATA_LENGTH = 13;
    /** 8 int32 positions + 8 int16 velocities, then a 16-bit CRC. */
    static final int ENCODER_DATA_LENGTH = 48;

    private static final byte CMD_SET_PARAM = 1;
    private static final byte CMD_READ_PARAM = 2;
    private static final byte CMD_WRITE_PARAMS_TO_FLASH = 3;
    private static final byte CMD_RESET_EVERYTHING = 20;
    private static final byte CMD_RESET_ENCODERS = 21;
    private static final byte CMD_RESET_LOCALIZER = 40;

    private static final byte PARAM_ENCODER_DIRECTIONS = 0;
    private static final byte PARAM_LOCALIZER_X_TICKS_PER_MM = 50;
    private static final byte PARAM_LOCALIZER_Y_TICKS_PER_MM = 51;
    private static final byte PARAM_LOCALIZER_TCP_OFFSET_X_MM = 52;
    private static final byte PARAM_LOCALIZER_TCP_OFFSET_Y_MM = 53;
    private static final byte PARAM_LOCALIZER_IMU_HEADING_SCALAR = 54;
    private static final byte PARAM_LOCALIZER_PORT_X = 55;
    private static final byte PARAM_LOCALIZER_PORT_Y = 56;
    private static final byte PARAM_LOCALIZER_VEL_INTVL = 57;

    static final double HEADING_SCALAR = 1 / 5000.0;
    static final double HEADING_VELOCITY_SCALAR = 1 / 600.0;

    public enum LocalizerStatus {
        INVALID, NOT_INITIALIZED, WARMING_UP_IMU, CALIBRATING_IMU, RUNNING, FAULT_NO_IMU;

        static LocalizerStatus fromCode(int code) {
            LocalizerStatus[] values = values();
            return code >= 0 && code < values.length ? values[code] : INVALID;
        }
    }

    public enum YawAxis {
        UNDECIDED, X, X_INV, Y, Y_INV, Z, Z_INV;

        static YawAxis fromCode(int code) {
            YawAxis[] values = values();
            return code >= 0 && code < values.length ? values[code] : UNDECIDED;
        }
    }

    public record FirmwareVersion(int major, int minor, int engineering) {
        @Override
        public String toString() {
            return major + "." + minor + "." + engineering;
        }
    }

    /**
     * One bulk read of the localizer. Velocities and pose are in the field frame (+x forward at
     * reset, +y left, CCW positive).
     */
    public record LocalizerData(
        boolean transferOk,
        boolean crcOk,
        LocalizerStatus status,
        int xMm,
        int yMm,
        double headingRad,
        int vxMmPerSec,
        int vyMmPerSec,
        double headingVelocityRadPerSec
    ) {
        static final LocalizerData FAILED =
            new LocalizerData(false, false, LocalizerStatus.INVALID, 0, 0, 0, 0, 0, 0);

        /** True only for an intact transfer while the localizer is running. */
        public boolean isValid() {
            return transferOk && crcOk && status == LocalizerStatus.RUNNING;
        }
    }

    /** One bulk read of all eight encoders (counts and counts per velocity interval). */
    public record EncoderData(boolean transferOk, boolean crcOk, int[] positions, short[] velocities) {
        public boolean isValid() {
            return transferOk && crcOk;
        }
    }

    private final Bus bus;
    private boolean verified;

    /** Opens an OctoQuad at its default address on {@code port}. */
    public OctoQuad(I2C.Port port) {
        this(wpilibBus(new I2C(Objects.requireNonNull(port, "port"), I2C_ADDRESS)));
    }

    public OctoQuad(Bus bus) {
        this.bus = Objects.requireNonNull(bus, "bus");
    }

    /** Adapts WPILib's I2C (which returns true on ABORT) to {@link Bus} (true on success). */
    public static Bus wpilibBus(I2C i2c) {
        return new Bus() {
            @Override
            public boolean read(int register, byte[] buffer) {
                return !i2c.read(register, buffer.length, buffer);
            }

            @Override
            public boolean write(int register, byte[] data) {
                byte[] out = new byte[data.length + 1];
                out[0] = (byte) register;
                System.arraycopy(data, 0, out, 1, data.length);
                return !i2c.writeBulk(out);
            }

            @Override
            public void close() {
                i2c.close();
            }
        };
    }

    @Override
    public void close() throws Exception {
        bus.close();
    }

    // ---- Identity -------------------------------------------------------------------------------

    /** Returns the chip ID, or -1 if the read failed. Should be {@link #CHIP_ID}. */
    public int getChipId() {
        byte[] buf = new byte[1];
        return bus.read(REG_CHIP_ID, buf) ? buf[0] & 0xFF : -1;
    }

    /** Returns the firmware version, or null if the read failed. */
    public FirmwareVersion getFirmwareVersion() {
        byte[] buf = new byte[3];
        if (!bus.read(REG_FIRMWARE_MAJOR, buf)) {
            return null;
        }
        return new FirmwareVersion(buf[0] & 0xFF, buf[1] & 0xFF, buf[2] & 0xFF);
    }

    /**
     * Checks the chip ID and firmware major version, reporting a Driver Station warning on mismatch.
     * Runs automatically before the first command; retries on later calls until it succeeds.
     *
     * @return whether the device was found with a supported firmware
     */
    public boolean verify() {
        if (verified) {
            return true;
        }
        int chipId = getChipId();
        if (chipId != (CHIP_ID & 0xFF)) {
            DriverStationErrors.reportWarning(String.format(
                "OctoQuad: bad CHIP_ID (got 0x%X, expected 0x%X); check I2C wiring", chipId, CHIP_ID), false);
            return false;
        }
        FirmwareVersion fw = getFirmwareVersion();
        if (fw == null) {
            return false;
        }
        if (fw.major() != SUPPORTED_FW_MAJOR) {
            DriverStationErrors.reportWarning(String.format(
                "OctoQuad: firmware %s is not supported (need major version %d); reflash the device",
                fw, SUPPORTED_FW_MAJOR), false);
        }
        verified = true;
        return true;
    }

    // ---- Encoders -------------------------------------------------------------------------------

    /** Reverses an encoder channel. Required for the localizer to know pod directions. */
    public boolean setEncoderReversed(int channel, boolean reversed) {
        checkChannel(channel);
        verify();
        if (!bus.write(REG_COMMAND, new byte[] {CMD_READ_PARAM, PARAM_ENCODER_DIRECTIONS})) {
            return false;
        }
        byte[] current = new byte[1];
        if (!bus.read(REG_COMMAND_DAT_0, current)) {
            return false;
        }
        byte bits = reversed ? (byte) (current[0] | (1 << channel)) : (byte) (current[0] & ~(1 << channel));
        return bus.write(REG_COMMAND, new byte[] {CMD_SET_PARAM, PARAM_ENCODER_DIRECTIONS, bits});
    }

    public boolean resetAllEncoders() {
        verify();
        return bus.write(REG_COMMAND, new byte[] {CMD_RESET_ENCODERS, (byte) 0xFF});
    }

    public EncoderData readAllEncoders() {
        verify();
        byte[] raw = new byte[ENCODER_DATA_LENGTH + 2];
        if (!bus.read(REG_ENCODER_0_POSITION, raw)) {
            return new EncoderData(false, false, new int[NUM_ENCODERS], new short[NUM_ENCODERS]);
        }
        ByteBuffer buf = ByteBuffer.wrap(raw).order(ENDIAN);
        int[] positions = new int[NUM_ENCODERS];
        short[] velocities = new short[NUM_ENCODERS];
        for (int i = 0; i < NUM_ENCODERS; i++) {
            positions[i] = buf.getInt();
        }
        for (int i = 0; i < NUM_ENCODERS; i++) {
            velocities[i] = buf.getShort();
        }
        boolean crcOk = buf.getShort() == crc16Profibus(raw, ENCODER_DATA_LENGTH);
        return new EncoderData(true, crcOk, positions, velocities);
    }

    // ---- Localizer ------------------------------------------------------------------------------
    // Parameters below take effect on the next resetLocalizerAndCalibrateImu().

    public boolean setLocalizerTicksPerMm(double xTicksPerMm, double yTicksPerMm) {
        if (!(xTicksPerMm > 0) || !(yTicksPerMm > 0)) {
            throw new IllegalArgumentException("ticks per mm must be positive");
        }
        return setFloatParam(PARAM_LOCALIZER_X_TICKS_PER_MM, xTicksPerMm)
            & setFloatParam(PARAM_LOCALIZER_Y_TICKS_PER_MM, yTicksPerMm);
    }

    /** Moves the reported tracking point (e.g. to the robot center). See the OctoQuad docs. */
    public boolean setLocalizerTcpOffsetMm(double xMm, double yMm) {
        return setFloatParam(PARAM_LOCALIZER_TCP_OFFSET_X_MM, xMm)
            & setFloatParam(PARAM_LOCALIZER_TCP_OFFSET_Y_MM, yMm);
    }

    public boolean setLocalizerImuHeadingScalar(double scalar) {
        return setFloatParam(PARAM_LOCALIZER_IMU_HEADING_SCALAR, scalar);
    }

    public boolean setLocalizerPorts(int xChannel, int yChannel) {
        checkChannel(xChannel);
        checkChannel(yChannel);
        return setByteParam(PARAM_LOCALIZER_PORT_X, xChannel) & setByteParam(PARAM_LOCALIZER_PORT_Y, yChannel);
    }

    public boolean setLocalizerVelocityIntervalMs(int ms) {
        if (ms < 1 || ms > 255) {
            throw new IllegalArgumentException("velocity interval must be 1-255 ms, got " + ms);
        }
        return setByteParam(PARAM_LOCALIZER_VEL_INTVL, ms);
    }

    /**
     * Zeroes the pose and recalibrates the IMU; the robot must be still. Poll
     * {@link #getLocalizerStatus()} (or {@link LocalizerData#status()}) for RUNNING.
     */
    public boolean resetLocalizerAndCalibrateImu() {
        verify();
        return bus.write(REG_COMMAND, new byte[] {CMD_RESET_LOCALIZER});
    }

    public LocalizerStatus getLocalizerStatus() {
        verify();
        byte[] buf = new byte[1];
        return bus.read(REG_LOCALIZER_STATUS, buf) ? LocalizerStatus.fromCode(buf[0] & 0xFF) : LocalizerStatus.INVALID;
    }

    /** Which IMU axis the localizer auto-selected for yaw. */
    public YawAxis getLocalizerYawAxis() {
        verify();
        byte[] buf = new byte[1];
        return bus.read(REG_LOCALIZER_YAW_AXIS, buf) ? YawAxis.fromCode(buf[0] & 0xFF) : YawAxis.UNDECIDED;
    }

    /** Bulk-reads status, velocity and pose in one transfer, checked by CRC. */
    public LocalizerData readLocalizerData() {
        verify();
        byte[] raw = new byte[LOCALIZER_DATA_LENGTH + 2];
        if (!bus.read(REG_LOCALIZER_STATUS, raw)) {
            return LocalizerData.FAILED;
        }
        return parseLocalizerData(raw);
    }

    static LocalizerData parseLocalizerData(byte[] raw) {
        ByteBuffer buf = ByteBuffer.wrap(raw).order(ENDIAN);
        LocalizerStatus status = LocalizerStatus.fromCode(buf.get() & 0xFF);
        short vx = buf.getShort();
        short vy = buf.getShort();
        short vh = buf.getShort();
        short x = buf.getShort();
        short y = buf.getShort();
        short h = buf.getShort();
        boolean crcOk = buf.getShort() == crc16Profibus(raw, LOCALIZER_DATA_LENGTH);
        return new LocalizerData(true, crcOk, status, x, y, h * HEADING_SCALAR, vx, vy, vh * HEADING_VELOCITY_SCALAR);
    }

    /** Teleports the localizer. Position is stored as int16 mm, so it must be within +/-32.767 m. */
    public boolean setLocalizerPose(double xMm, double yMm, double headingRad) {
        verify();
        ByteBuffer buf = ByteBuffer.allocate(6).order(ENDIAN);
        buf.putShort(toInt16(xMm, "xMm"));
        buf.putShort(toInt16(yMm, "yMm"));
        buf.putShort(encodeHeading(headingRad));
        return bus.write(REG_LOCALIZER_X, buf.array());
    }

    public boolean setLocalizerHeading(double headingRad) {
        verify();
        ByteBuffer buf = ByteBuffer.allocate(2).order(ENDIAN);
        buf.putShort(encodeHeading(headingRad));
        return bus.write(REG_LOCALIZER_H, buf.array());
    }

    // ---- Misc -----------------------------------------------------------------------------------

    /** Persists parameters across power cycles. Avoid calling every boot; flash has limited writes. */
    public boolean saveParametersToFlash() {
        verify();
        return bus.write(REG_COMMAND, new byte[] {CMD_WRITE_PARAMS_TO_FLASH});
    }

    /** Resets encoders, localizer, and all parameters to defaults. */
    public boolean resetEverything() {
        verify();
        return bus.write(REG_COMMAND, new byte[] {CMD_RESET_EVERYTHING});
    }

    private boolean setFloatParam(byte param, double value) {
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException("parameter " + param + " must be finite");
        }
        verify();
        ByteBuffer buf = ByteBuffer.allocate(6).order(ENDIAN);
        buf.put(CMD_SET_PARAM).put(param).putFloat((float) value);
        return bus.write(REG_COMMAND, buf.array());
    }

    private boolean setByteParam(byte param, int value) {
        verify();
        return bus.write(REG_COMMAND, new byte[] {CMD_SET_PARAM, param, (byte) value});
    }

    private static short encodeHeading(double headingRad) {
        return (short) Math.round(MathUtil.angleModulus(headingRad) / HEADING_SCALAR);
    }

    private static short toInt16(double value, String name) {
        long rounded = Math.round(value);
        if (rounded < Short.MIN_VALUE || rounded > Short.MAX_VALUE) {
            throw new IllegalArgumentException(name + " out of int16 range: " + value);
        }
        return (short) rounded;
    }

    private static void checkChannel(int channel) {
        if (channel < 0 || channel >= NUM_ENCODERS) {
            throw new IllegalArgumentException("encoder channel must be 0-7, got " + channel);
        }
    }

    /** CRC-16/PROFIBUS (poly 0x1DCF, init 0xFFFF, xorout 0xFFFF) over the first {@code length} bytes. */
    static short crc16Profibus(byte[] data, int length) {
        int crc = 0xFFFF;
        for (int i = 0; i < length; i++) {
            crc ^= (data[i] & 0xFF) << 8;
            for (int bit = 0; bit < 8; bit++) {
                crc = (crc & 0x8000) != 0 ? (crc << 1) ^ 0x1DCF : crc << 1;
            }
            crc &= 0xFFFF;
        }
        return (short) (crc ^ 0xFFFF);
    }
}
