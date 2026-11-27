package first.util.config.vars;

import java.util.Set;

/**
 * Disposal for {@link Variables}: nulls and locks a variable, and drops
 * its modifiers. Ported from the FTChimera team's vars system, with two
 * fixes: {@link #clearModifiers(Set, Var)} uses {@code removeIf} (the
 * original removed from the set while streaming over it), and
 * {@link #collect(Var)} unlocks the var first so collecting an already
 * final var works.
 *
 * <p>Note: {@link #collect(Var)} still sets the value to null, so a var
 * with a non-null validator refuses collection (that is the validator
 * doing its job). Numeric validators may throw when unboxing null. This
 * is explicit disposal, not JVM garbage collection, and is not atomic.
 */
public class GarbageCollector {
    /** Creates a stateless variable-disposal helper. */
    public GarbageCollector() {}

    /**
     * Unlocks a variable, writes null through its normal validation/provider
     * path, then locks it. Does not unregister it or remove modifiers.
     * If the write fails, the variable remains unlocked; provider exceptions
     * propagate and no rollback is attempted.
     *
     * @param var the variable to clear and lock
     * @throws IllegalArgumentException if a validator rejects null
     * @throws NullPointerException if {@code var} or a validator is null,
     *         or a validator cannot evaluate null
     */
    public void collect(Var<?> var) {
        var.makeMutable();
        var.set(null);
        var.makeFinal();
    }

    /**
     * Removes modifiers targeting the exact variable instance without reverting
     * them or changing the variable's value. Caller must arrange any necessary
     * synchronization for the supplied set.
     *
     * @param modifiers the mutable set from which to remove matching modifiers
     * @param var the target compared by identity; null matches null targets
     * @throws NullPointerException if the set or an encountered modifier is null
     * @throws UnsupportedOperationException if matching entries cannot be removed
     */
    public void clearModifiers(Set<Modifier<?>> modifiers, Var<?> var) {
        modifiers.removeIf(modifier -> modifier.getVar() == var);
    }
}