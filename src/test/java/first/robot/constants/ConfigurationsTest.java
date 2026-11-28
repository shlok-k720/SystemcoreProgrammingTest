package first.robot.constants;

import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.imu.OnboardIMU;

import first.robot.constants.configurations.DriverConfig;
import first.robot.constants.configurations.MecanumConfig;
import first.util.a301.Direction;
import first.util.config.Configurator;
import first.util.config.vars.Variables;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ConfigurationsTest {

    private static final List<String> DRIVER_PATHS = List.of(
        "driverControllerPort", "doFieldCentric", "translationalScaling", "rotationalScaling");
    private static final List<Configurator<DriverConfig.Settings>> DRIVER_FIELDS = List.of(
        c -> c.driverControllerPort = 2,
        c -> c.doFieldCentric = false,
        c -> c.translationalScaling = 0.25,
        c -> c.rotationalScaling = 0.75);
    private static final List<Configurator<DriverConfig.Settings>> NULL_DRIVER_FIELDS = List.of(
        c -> c.driverControllerPort = null,
        c -> c.doFieldCentric = null,
        c -> c.translationalScaling = null,
        c -> c.rotationalScaling = null);

    private static final List<String> MECANUM_PATHS = List.of(
        "frontLeft.canPort", "frontLeft.direction",
        "frontRight.canPort", "frontRight.direction",
        "backLeft.canPort", "backLeft.direction",
        "backRight.canPort", "backRight.direction",
        "doMaxPowerScaling", "imuMountOrientation");
    private static final List<Configurator<MecanumConfig.Settings>> MECANUM_FIELDS = List.of(
        c -> c.frontLeft.canPort = CANPort.CAN_D13,
        c -> c.frontLeft.direction = Direction.REVERSE,
        c -> c.frontRight.canPort = CANPort.CAN_D12,
        c -> c.frontRight.direction = Direction.FORWARD,
        c -> c.backLeft.canPort = CANPort.CAN_D11,
        c -> c.backLeft.direction = Direction.REVERSE,
        c -> c.backRight.canPort = CANPort.CAN_D10,
        c -> c.backRight.direction = Direction.FORWARD,
        c -> c.doMaxPowerScaling = false,
        c -> c.imuMountOrientation = OnboardIMU.MountOrientation.FLAT);
    private static final List<Configurator<MecanumConfig.Settings>> NULL_MECANUM_FIELDS = List.of(
        c -> c.frontLeft.canPort = null,
        c -> c.frontLeft.direction = null,
        c -> c.frontRight.canPort = null,
        c -> c.frontRight.direction = null,
        c -> c.backLeft.canPort = null,
        c -> c.backLeft.direction = null,
        c -> c.backRight.canPort = null,
        c -> c.backRight.direction = null,
        c -> c.doMaxPowerScaling = null,
        c -> c.imuMountOrientation = null);

    @Test
    void constantsHaveExpectedExplicitConfiguration() {
        Constants constants = Constants.getInstance();
        assertSame(constants, Constants.getInstance());
        assertEquals(1, constants.driver.driverControllerPort());
        assertTrue(constants.driver.doFieldCentric());
        assertEquals(1.0, constants.driver.translationalScaling());
        assertEquals(1.0, constants.driver.rotationalScaling());

        MecanumConfig mecanum = constants.mecanum;
        assertEquals(CANPort.CAN_D10, mecanum.frontLeftMotorPort());
        assertEquals(CANPort.CAN_D11, mecanum.frontRightMotorPort());
        assertEquals(CANPort.CAN_D12, mecanum.backLeftMotorPort());
        assertEquals(CANPort.CAN_D13, mecanum.backRightMotorPort());
        assertEquals(Direction.FORWARD, mecanum.frontLeftMotorDirection());
        assertEquals(Direction.FORWARD, mecanum.frontRightMotorDirection());
        assertEquals(Direction.FORWARD, mecanum.backLeftMotorDirection());
        assertEquals(Direction.FORWARD, mecanum.backRightMotorDirection());
        assertTrue(mecanum.doMaxPowerScaling());
        assertEquals(OnboardIMU.MountOrientation.FLAT, mecanum.imuMountOrientation());
    }

    @Test
    void customDriverHasRecordValueSemantics() {
        DriverConfig driver = new DriverConfig(2, false, 0.25, 0.75);
        assertTrue(DriverConfig.class.isRecord());
        assertEquals(2, driver.driverControllerPort());
        assertFalse(driver.doFieldCentric());
        assertEquals(0.25, driver.translationalScaling());
        assertEquals(0.75, driver.rotationalScaling());
        DriverConfig equal = new DriverConfig(2, false, 0.25, 0.75);
        assertEquals(driver, equal);
        assertEquals(driver.hashCode(), equal.hashCode());
        assertNotEquals(driver, new DriverConfig(3, false, 0.25, 0.75));
        assertNotEquals(driver, new DriverConfig(2, true, 0.25, 0.75));
        assertNotEquals(driver, new DriverConfig(2, false, 0.5, 0.75));
        assertNotEquals(driver, new DriverConfig(2, false, 0.25, 0.5));
    }

    @Test
    void customMecanumHasRecordValueSemantics() {
        MecanumConfig mecanum = customMecanum(false);
        assertTrue(MecanumConfig.class.isRecord());
        assertEquals(CANPort.CAN_D13, mecanum.frontLeftMotorPort());
        assertEquals(CANPort.CAN_D12, mecanum.frontRightMotorPort());
        assertEquals(CANPort.CAN_D11, mecanum.backLeftMotorPort());
        assertEquals(CANPort.CAN_D10, mecanum.backRightMotorPort());
        assertEquals(Direction.REVERSE, mecanum.frontLeftMotorDirection());
        assertEquals(Direction.FORWARD, mecanum.frontRightMotorDirection());
        assertEquals(Direction.REVERSE, mecanum.backLeftMotorDirection());
        assertEquals(Direction.FORWARD, mecanum.backRightMotorDirection());
        assertFalse(mecanum.doMaxPowerScaling());
        assertEquals(OnboardIMU.MountOrientation.FLAT, mecanum.imuMountOrientation());
        MecanumConfig equal = customMecanum(false);
        assertEquals(mecanum, equal);
        assertEquals(mecanum.hashCode(), equal.hashCode());
        assertNotEquals(mecanum, customMecanum(true));
    }

    @Test
    void mecanumStillAllowsNullEnumComponents() {
        MecanumConfig mecanum = new MecanumConfig(
            null, null, null, null, null, null, null, null, false, null);
        assertNull(mecanum.frontLeftMotorPort());
        assertNull(mecanum.frontRightMotorPort());
        assertNull(mecanum.backLeftMotorPort());
        assertNull(mecanum.backRightMotorPort());
        assertNull(mecanum.frontLeftMotorDirection());
        assertNull(mecanum.frontRightMotorDirection());
        assertNull(mecanum.backLeftMotorDirection());
        assertNull(mecanum.backRightMotorDirection());
        assertFalse(mecanum.doMaxPowerScaling());
        assertNull(mecanum.imuMountOrientation());
    }

    @Test
    void driverRejectsNegativePort() {
        IllegalArgumentException exception = assertThrows(IllegalArgumentException.class,
            () -> new DriverConfig(-1, true, 1.0, 1.0));
        assertTrue(exception.getMessage().contains("driverControllerPort"));
    }

    @Test
    void driverRejectsInvalidScalings() {
        double[] invalid = {
            0.0, -0.0, -0.1, Math.nextUp(1.0), Double.NaN,
            Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY
        };
        for (double scaling : invalid) {
            IllegalArgumentException translational = assertThrows(IllegalArgumentException.class,
                () -> new DriverConfig(1, true, scaling, 1.0));
            assertTrue(translational.getMessage().contains("translationalScaling"));
            IllegalArgumentException rotational = assertThrows(IllegalArgumentException.class,
                () -> new DriverConfig(1, true, 1.0, scaling));
            assertTrue(rotational.getMessage().contains("rotationalScaling"));
        }
    }

    @Test
    void driverAcceptsValidBoundaries() {
        DriverConfig lower = new DriverConfig(0, false, Double.MIN_VALUE, Double.MIN_VALUE);
        assertEquals(0, lower.driverControllerPort());
        assertEquals(Double.MIN_VALUE, lower.translationalScaling());
        assertEquals(Double.MIN_VALUE, lower.rotationalScaling());
        DriverConfig upper = new DriverConfig(Integer.MAX_VALUE, true, 1.0, 1.0);
        assertEquals(Integer.MAX_VALUE, upper.driverControllerPort());
        assertEquals(1.0, upper.translationalScaling());
        assertEquals(1.0, upper.rotationalScaling());
    }

    @Test
    void callbackConfiguresAllDriverFields() {
        DriverConfig driver = DriverConfig.configure(this::populateDriver);
        assertEquals(new DriverConfig(2, false, 0.25, 0.75), driver);
    }

    @Test
    void callbackMapsEveryWheelAndGlobalSetting() {
        for (OnboardIMU.MountOrientation orientation : OnboardIMU.MountOrientation.values()) {
            MecanumConfig mecanum = MecanumConfig.configure(c -> {
                populateMecanum(c);
                c.imuMountOrientation = orientation;
            });
            assertEquals(new MecanumConfig(
                CANPort.CAN_D13, CANPort.CAN_D12, CANPort.CAN_D11, CANPort.CAN_D10,
                Direction.REVERSE, Direction.FORWARD, Direction.REVERSE, Direction.FORWARD,
                false, orientation), mecanum);
        }
    }

    @Test
    void eachWheelDirectionMapsIndependently() {
        for (int index = 0; index < 4; index++) {
            int reversedWheel = index;
            MecanumConfig mecanum = MecanumConfig.configure(c -> {
                populateMecanum(c);
                MecanumConfig.WheelSettings[] wheels = {
                    c.frontLeft, c.frontRight, c.backLeft, c.backRight
                };
                for (MecanumConfig.WheelSettings wheel : wheels) {
                    wheel.direction = Direction.FORWARD;
                }
                wheels[reversedWheel].direction = Direction.REVERSE;
            });
            Direction[] directions = {
                mecanum.frontLeftMotorDirection(), mecanum.frontRightMotorDirection(),
                mecanum.backLeftMotorDirection(), mecanum.backRightMotorDirection()
            };
            for (int wheel = 0; wheel < directions.length; wheel++) {
                assertEquals(wheel == reversedWheel ? Direction.REVERSE : Direction.FORWARD,
                    directions[wheel]);
            }
        }
    }

    @Test
    void emptyCallbacksAreRejected() {
        assertMissingField("driverControllerPort", assertThrows(NullPointerException.class,
            () -> DriverConfig.configure(c -> {})));
        assertMissingField("frontLeft.canPort", assertThrows(NullPointerException.class,
            () -> MecanumConfig.configure(c -> {})));
    }

    @Test
    void everyDriverFieldMustBeExplicitlyConfiguredAndNonNull() {
        for (int index = 0; index < DRIVER_FIELDS.size(); index++) {
            int field = index;
            assertMissingField(DRIVER_PATHS.get(field), assertThrows(NullPointerException.class,
                () -> DriverConfig.configure(c -> populateExcept(c, DRIVER_FIELDS, field))));
            assertMissingField(DRIVER_PATHS.get(field), assertThrows(NullPointerException.class,
                () -> DriverConfig.configure(c -> {
                    populateDriver(c);
                    NULL_DRIVER_FIELDS.get(field).configure(c);
                })));
        }
    }

    @Test
    void everyMecanumFieldMustBeExplicitlyConfiguredAndNonNull() {
        for (int index = 0; index < MECANUM_FIELDS.size(); index++) {
            int field = index;
            assertMissingField(MECANUM_PATHS.get(field), assertThrows(NullPointerException.class,
                () -> MecanumConfig.configure(c -> populateExcept(c, MECANUM_FIELDS, field))));
            assertMissingField(MECANUM_PATHS.get(field), assertThrows(NullPointerException.class,
                () -> MecanumConfig.configure(c -> {
                    populateMecanum(c);
                    NULL_MECANUM_FIELDS.get(field).configure(c);
                })));
        }
    }

    @Test
    void fullyConfiguredCallbacksAcceptZeroPortAndFalseFlags() {
        assertEquals(new DriverConfig(0, false, 0.25, 0.75), DriverConfig.configure(c -> {
            populateDriver(c);
            c.driverControllerPort = 0;
        }));
        assertFalse(MecanumConfig.configure(this::populateMecanum).doMaxPowerScaling());
    }

    @Test
    void recordsDoNotRetainMutableSettings() {
        AtomicReference<DriverConfig.Settings> driverSettings = new AtomicReference<>();
        AtomicReference<MecanumConfig.Settings> mecanumSettings = new AtomicReference<>();
        DriverConfig driver = DriverConfig.configure(c -> {
            populateDriver(c);
            driverSettings.set(c);
        });
        MecanumConfig mecanum = MecanumConfig.configure(c -> {
            populateMecanum(c);
            mecanumSettings.set(c);
        });

        driverSettings.get().driverControllerPort = -1;
        driverSettings.get().doFieldCentric = true;
        driverSettings.get().translationalScaling = null;
        driverSettings.get().rotationalScaling = null;
        MecanumConfig.Settings settings = mecanumSettings.get();
        for (MecanumConfig.WheelSettings wheel :
            new MecanumConfig.WheelSettings[] {
                settings.frontLeft, settings.frontRight, settings.backLeft, settings.backRight
            }) {
            wheel.canPort = null;
            wheel.direction = null;
        }
        settings.doMaxPowerScaling = true;
        settings.imuMountOrientation = null;

        assertEquals(new DriverConfig(2, false, 0.25, 0.75), driver);
        assertEquals(customMecanum(false), mecanum);
    }

    @Test
    void eachCallbackGetsFreshIndependentSettings() {
        AtomicReference<DriverConfig.Settings> firstDriver = new AtomicReference<>();
        AtomicReference<MecanumConfig.Settings> firstMecanum = new AtomicReference<>();
        DriverConfig.configure(c -> {
            assertDriverInitiallyUnconfigured(c);
            firstDriver.set(c);
            populateDriver(c);
            c.driverControllerPort = 9;
        });
        MecanumConfig.configure(c -> {
            assertMecanumInitiallyUnconfigured(c);
            firstMecanum.set(c);
            populateMecanum(c);
            c.frontRight.direction = Direction.REVERSE;
        });
        DriverConfig driver = DriverConfig.configure(c -> {
            assertNotSame(firstDriver.get(), c);
            assertDriverInitiallyUnconfigured(c);
            populateDriver(c);
        });
        MecanumConfig mecanum = MecanumConfig.configure(c -> {
            assertNotSame(firstMecanum.get(), c);
            assertMecanumInitiallyUnconfigured(c);
            for (MecanumConfig.WheelSettings first : wheels(firstMecanum.get())) {
                for (MecanumConfig.WheelSettings second : wheels(c)) {
                    assertNotSame(first, second);
                }
            }
            populateMecanum(c);
        });
        assertEquals(new DriverConfig(2, false, 0.25, 0.75), driver);
        assertEquals(customMecanum(false), mecanum);
    }

    @Test
    void driverCallbackUsesCanonicalValidation() {
        IllegalArgumentException port = assertThrows(IllegalArgumentException.class,
            () -> DriverConfig.configure(c -> {
                populateDriver(c);
                c.driverControllerPort = -1;
            }));
        assertEquals("driverControllerPort must be nonnegative", port.getMessage());
        double[] invalid = {
            0.0, -0.0, -0.1, Math.nextUp(1.0), Double.NaN,
            Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY
        };
        for (double scaling : invalid) {
            IllegalArgumentException translational = assertThrows(IllegalArgumentException.class,
                () -> DriverConfig.configure(c -> {
                    populateDriver(c);
                    c.translationalScaling = scaling;
                }));
            assertEquals("translationalScaling must be in (0, 1]", translational.getMessage());
            IllegalArgumentException rotational = assertThrows(IllegalArgumentException.class,
                () -> DriverConfig.configure(c -> {
                    populateDriver(c);
                    c.rotationalScaling = scaling;
                }));
            assertEquals("rotationalScaling must be in (0, 1]", rotational.getMessage());
        }
    }

    @Test
    void callbackExceptionsPropagateUnchanged() {
        IllegalStateException failure = new IllegalStateException("callback failed");
        assertSame(failure, assertThrows(IllegalStateException.class,
            () -> DriverConfig.configure(c -> { throw failure; })));
        assertSame(failure, assertThrows(IllegalStateException.class,
            () -> MecanumConfig.configure(c -> { throw failure; })));
    }

    @Test
    void nullCallbacksAreRejected() {
        assertThrows(NullPointerException.class, () -> DriverConfig.configure(null));
        assertThrows(NullPointerException.class, () -> MecanumConfig.configure(null));
    }

    @Test
    void creatingConfigurationsDoesNotRegisterVariablesOrModifiers() {
        synchronized (Variables.variables) {
            synchronized (Variables.modifiers) {
                var variablesBefore = new HashSet<>(Variables.variables);
                var modifiersBefore = new HashSet<>(Variables.modifiers);
                Constants.getInstance();
                new DriverConfig(2, false, 0.5, 0.5);
                customMecanum(false);
                DriverConfig.configure(this::populateDriver);
                MecanumConfig.configure(this::populateMecanum);
                assertEquals(variablesBefore, Variables.variables);
                assertEquals(modifiersBefore, Variables.modifiers);
            }
        }
    }

    private void populateDriver(DriverConfig.Settings settings) {
        populateExcept(settings, DRIVER_FIELDS, -1);
    }

    private void populateMecanum(MecanumConfig.Settings settings) {
        populateExcept(settings, MECANUM_FIELDS, -1);
    }

    private <T> void populateExcept(T settings, List<Configurator<T>> fields, int omitted) {
        for (int index = 0; index < fields.size(); index++) {
            if (index != omitted) {
                fields.get(index).configure(settings);
            }
        }
    }

    private void assertMissingField(String path, NullPointerException exception) {
        assertEquals(path + " was not explicitly configured", exception.getMessage());
    }

    private void assertDriverInitiallyUnconfigured(DriverConfig.Settings settings) {
        assertNull(settings.driverControllerPort);
        assertNull(settings.doFieldCentric);
        assertNull(settings.translationalScaling);
        assertNull(settings.rotationalScaling);
    }

    private void assertMecanumInitiallyUnconfigured(MecanumConfig.Settings settings) {
        assertEquals(4, Set.of(
            settings.frontLeft, settings.frontRight, settings.backLeft, settings.backRight).size());
        for (MecanumConfig.WheelSettings wheel : wheels(settings)) {
            assertNull(wheel.canPort);
            assertNull(wheel.direction);
        }
        assertNull(settings.doMaxPowerScaling);
        assertNull(settings.imuMountOrientation);
    }

    private MecanumConfig.WheelSettings[] wheels(MecanumConfig.Settings settings) {
        return new MecanumConfig.WheelSettings[] {
            settings.frontLeft, settings.frontRight, settings.backLeft, settings.backRight
        };
    }

    private MecanumConfig customMecanum(boolean doMaxPowerScaling) {
        return new MecanumConfig(
            CANPort.CAN_D13, CANPort.CAN_D12, CANPort.CAN_D11, CANPort.CAN_D10,
            Direction.REVERSE, Direction.FORWARD, Direction.REVERSE, Direction.FORWARD,
            doMaxPowerScaling, OnboardIMU.MountOrientation.FLAT);
    }
}
