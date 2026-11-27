package first.util.config;

/**
 * Customizes an existing object without implicitly restoring defaults.
 *
 * @param <T> the object type to configure
 */
@FunctionalInterface
public interface Configurator<T> {
    /**
     * Applies customizations to the supplied object.
     *
     * @param t the object to customize; null handling depends on the implementation
     */
    void configure(T t);
    /**
     * Applies {@link #configure(Object)} and returns the same object.
     *
     * @param t the object to customize
     * @return {@code t}, preserving its identity
     */
    default T configureAndReturn(T t) {
        configure(t);
        return t;
    }

}