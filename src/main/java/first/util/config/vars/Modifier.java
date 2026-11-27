package first.util.config.vars;

/**
 * A temporary override of a {@link Var}: {@link #apply()} sets the var to
 * the override value, {@link #revert()} restores the value the var had
 * when this modifier was created. Ported from the FTChimera team's vars
 * system (without dashboard upload, which is not part of this library:
 * the ftc module's {@code DashboardVars} was deleted; consumers that need
 * dashboard upload provide their own).
 *
 * <p>Both operations go through {@link Var#set(Object)}, so a locked var
 * or a value that fails validation still throws. The original value is a
 * reference captured at construction, not a deep copy or a snapshot taken
 * at each application. Operations and the applied flag are not synchronized.
 *
 * @param <T> the overridden value type
 */
public class Modifier<T> {
    volatile Var<T> var;
    T value;
    T original;
    private boolean applied;

    /**
     * Captures the variable's current value and stores an unapplied override.
     * Direct construction does not register the modifier; use {@link Var#at(Object)}
     * for registration. No value is written or validated here.
     *
     * @param variable the variable to override
     * @param value the override value reference, possibly null
     * @throws NullPointerException if {@code variable} is null
     */
    public Modifier(Var<T> variable, T value) {
        this.var = variable;
        this.value = value;
        this.original = var.get();
    }

    /**
     * Sets the var to the override value, marking applied only after success.
     * May be called repeatedly; provider and validator exceptions propagate.
     *
     * @throws IllegalStateException if the variable is locked
     * @throws IllegalArgumentException if validation rejects the override
     * @throws NullPointerException if a validator is null or cannot evaluate null
     */
    public void apply() {
        this.var.set(value);
        applied = true;
    }

    /**
     * Restores the value the var had when this modifier was created, marking
     * unapplied only after success. Works even if never applied; provider and
     * validator exceptions propagate.
     *
     * @throws IllegalStateException if the variable is locked
     * @throws IllegalArgumentException if validation rejects the original value
     * @throws NullPointerException if a validator is null or cannot evaluate null
     */
    public void revert() {
        this.var.set(original);
        applied = false;
    }

    /**
     * Returns the value the var had when this modifier was created.
     *
     * @return the original value reference, possibly null
     */
    public T getOriginal() {
        return original;
    }

    /**
     * Returns the override value this modifier applies.
     *
     * @return the override value reference, possibly null
     */
    public T getValue() {
        return value;
    }

    /**
     * Reports the last successful apply/revert state, not whether the variable
     * currently equals the override. A failed operation leaves the flag unchanged.
     *
     * @return true after a successful apply, false initially or after a successful revert
     */
    public boolean applied() {
        return applied;
    }

    /**
     * Returns the variable targeted by this modifier.
     *
     * @return the backing variable
     */
    public Var<T> getVar() {
        return var;
    }
}