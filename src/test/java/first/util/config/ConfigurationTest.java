package first.util.config;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

class ConfigurationTest {

    @Test
    void constructorAppliesDefaultsBeforeConfigurator() {
        TestConfiguration configuration = new TestConfiguration(value -> {
            assertEquals(10, value.speed);
            assertEquals("default", value.mode);
            assertEquals(1, value.defaultsCalls);
            value.speed = 20;
        });

        assertEquals(20, configuration.speed);
        assertEquals("default", configuration.mode);
        assertEquals(1, configuration.defaultsCalls);
    }

    @Test
    void configureAndReturnPreservesIdentityWithoutResettingDefaults() {
        TestConfiguration configuration = new TestConfiguration(value -> {});
        configuration.speed = 99;
        Configurator<TestConfiguration> configurator = value -> {
            assertSame(configuration, value);
            assertEquals(99, value.speed);
            value.mode = "configured";
        };

        assertSame(configuration, configurator.configureAndReturn(configuration));
        assertEquals("configured", configuration.mode);
        assertEquals(1, configuration.defaultsCalls);
    }

    @Test
    void configResetsDefaultsAndReturnsSameInstance() {
        TestConfiguration configuration = new TestConfiguration(value -> {});
        configuration.speed = 99;
        configuration.mode = "changed";

        assertSame(configuration, configuration.config(value -> {
            assertEquals(10, value.speed);
            assertEquals("default", value.mode);
            assertEquals(2, value.defaultsCalls);
            value.speed = 30;
        }));
        assertEquals(30, configuration.speed);
        assertEquals("default", configuration.mode);
    }

    @Test
    void noArgumentConfigReusesStoredConfigurator() {
        TestConfiguration configuration = new TestConfiguration(value -> {
            assertEquals(10, value.speed);
            value.speed = 40;
        });
        configuration.speed = 99;
        configuration.mode = "changed";

        assertSame(configuration, configuration.config());
        assertEquals(40, configuration.speed);
        assertEquals("default", configuration.mode);
        assertEquals(2, configuration.defaultsCalls);
    }

    @Test
    void interfaceImplementationResetsDefaultsAndPreservesIdentity() {
        InterfaceConfiguration configuration = new InterfaceConfiguration();
        configuration.speed = 99;
        IConfiguration<InterfaceConfiguration> contract = configuration;

        assertSame(configuration, contract.config(value -> {
            assertSame(configuration, value);
            assertEquals(10, value.speed);
            assertEquals(1, value.defaultsCalls);
            value.speed = 50;
        }));
        assertEquals(50, configuration.speed);

        configuration.speed = 99;
        assertSame(configuration, contract.config(value -> assertEquals(10, value.speed)));
        assertEquals(10, configuration.speed);
        assertEquals(2, configuration.defaultsCalls);
    }

    private static final class TestConfiguration extends Configuration<TestConfiguration> {
        // No field initializers: defaults() runs during superclass construction.
        int speed;
        String mode;
        int defaultsCalls;

        TestConfiguration(Configurator<TestConfiguration> configurator) {
            super(configurator);
        }

        @Override
        public void defaults() {
            speed = 10;
            mode = "default";
            defaultsCalls++;
        }
    }

    private static final class InterfaceConfiguration implements IConfiguration<InterfaceConfiguration> {
        int speed;
        int defaultsCalls;

        @Override
        public void defaults() {
            speed = 10;
            defaultsCalls++;
        }
    }
}