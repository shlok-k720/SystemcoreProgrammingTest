package first.util.config;

/**
 * A configuration that can reset defaults before applying customizations.
 *
 * <p>The unchecked cast in {@link #config(Configurator)} assumes this instance
 * is a {@code T}. Implementations should use their own type as {@code T};
 * the recursive generic bound does not itself enforce this relationship.
 *
 * @param <T> the concrete, self-referential configuration type
 */
@FunctionalInterface
public interface IConfiguration<T extends IConfiguration<T>> {
    /**
     * Restores default settings, discarding prior customizations.
     *
     * <p>When used with {@link Configuration}, this is called during superclass
     * construction; do not depend on subclass-initialized fields.
     */
    void defaults();

    /**
     * Resets defaults, then customizes and returns this instance.
     * The supplied configurator is not stored by this default implementation.
     *
     * @param configurator the customization applied after resetting defaults
     * @return this configuration, not a copy
     * @throws NullPointerException if {@code configurator} is null, after defaults run
     * @throws ClassCastException if this instance does not satisfy the assumed self type
     */
    default IConfiguration<T> config(Configurator<T> configurator) {
        defaults();
        return configurator.configureAndReturn((T) this);
    }

}