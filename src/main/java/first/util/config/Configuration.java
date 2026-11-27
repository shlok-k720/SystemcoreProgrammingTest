package first.util.config;

import first.util.config.vars.Validator;
import first.util.config.vars.Var;

/**
 * Base configuration that applies defaults followed by a stored configurator.
 *
 * <p>Both {@link #defaults()} and the configurator run during superclass
 * construction, before subclass field initializers and constructor bodies.
 * Initialize configuration fields in {@code defaults()}; later field
 * initializers can overwrite defaults or configured values.
 *
 * <p>The unchecked self-type casts assume that this instance is both a
 * {@code T} and a {@code Configuration<T>}; the generic bound alone does not
 * enforce the former. Subclasses should use their own type as {@code T}.
 *
 * @param <T> the concrete, self-referential configuration type
 */
public abstract class Configuration<T extends IConfiguration<T>> implements IConfiguration<T> {
    /** The replaceable configurator reused by {@link #config()}. */
    protected Configurator<T> configurator;
    /**
     * Stores the configurator and immediately resets defaults and applies it.
     *
     * @param configurator the customization to apply after defaults
     * @throws NullPointerException if {@code configurator} is null
     * @throws ClassCastException if the self-type assumption is violated
     */
    public Configuration(Configurator<T> configurator) {
        this.configurator = configurator;
        config();
    }

    /**
     * Resets defaults and reapplies the currently stored configurator.
     *
     * @return this configuration, not a new instance
     * @throws NullPointerException if the stored configurator is null
     * @throws ClassCastException if the self-type assumption is violated
     */
    protected Configuration<T> config() {
        return (Configuration<T>) config(configurator);
    }

    /**
     * Creates a new configuration variable with the specified name, initial value, and validators.
     * @param <I> the type of the configuration variable
     * @param name the name of the variable
     * @param value the initial value of the variable
     * @param validators the validators to apply to the variable
     * @return the created configuration variable
     */

    @SafeVarargs
    protected final <I> Var<I> var(String name, I value, Validator<I>... validators) {
        return new Var<>(name, value, validators);
    }
}