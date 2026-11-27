package first.util.config.vars;

import java.util.Collections;
import java.util.HashSet;
import java.util.Set;

/**
 * The global registry of variables: every named {@link Var} registers
 * itself here on construction, and {@link Var#at(Object)} registers its
 * {@link Modifier}. Unnamed vars are not automatically registered. Ported from the
 * FTChimera team's vars system. (There is no dashboard registration in
 * this library: the ftc module's {@code DashboardVars} was deleted;
 * consumers that need dashboard upload provide their own.)
 *
 * <p>The initial sets are synchronized wrappers: variables are usually created
 * on one thread and read from another (an OpMode, a dashboard callback).
 * Iteration, including streams, requires external synchronization on the
 * particular set being traversed. Public fields are replaceable, and compound
 * disposal operations and variable contents are not made thread-safe by the sets.
 *
 * <p>The implicit public constructor creates no separate registry; all state
 * and operations are static.
 */
public class Variables {
    /** The replaceable helper used by {@link #finalizeVariable(Var)}. */
    public static GarbageCollector garbageCollector = new GarbageCollector();
    /**
     * The replaceable variable registry, initially a synchronized, mutable set.
     * Synchronize on the current set during iteration.
     */
    public static Set<Var<?>> variables =
            Collections.synchronizedSet(new HashSet<Var<?>>());
    /**
     * The replaceable modifier registry, initially a synchronized, mutable set.
     * Synchronize on the current set during iteration.
     */
    public static Set<Modifier<?>> modifiers =
            Collections.synchronizedSet(new HashSet<Modifier<?>>());

    /**
     * Registers a variable (called by every named {@link Var} constructor).
     * Explicit calls may also register unnamed variables; duplicates follow set semantics.
     *
     * @param var the variable to register; the initial set also permits null
     * @throws NullPointerException if the registry field is null
     * @throws UnsupportedOperationException if the replacement set disallows insertion
     */
    public static void add(Var<?> var) {
        variables.add(var);
    }

    /**
     * Registers a modifier (called by {@link Var#at(Object)}).
     *
     * @param modifier the modifier to register; the initial set also permits null
     * @throws NullPointerException if the registry field is null
     * @throws UnsupportedOperationException if the replacement set disallows insertion
     */
    public static void addModifier(Modifier<?> modifier) {
        modifiers.add(modifier);
    }

    /**
     * Disposes of a variable: clears its modifiers, nulls and locks it,
     * and removes it from the registry.
    * Works for unnamed or unregistered variables too. Disposal is not atomic:
    * a failed null write leaves modifiers removed, the variable unlocked,
    * and its registry entry retained. Provider and validator exceptions propagate.
    *
    * @param var the variable to dispose of
    * @throws IllegalArgumentException if a validator rejects null
    * @throws NullPointerException if {@code var}, a required registry/helper,
    *         or an encountered modifier/validator is null, or a validator cannot evaluate null
    * @throws UnsupportedOperationException if a registry disallows required removals
     */
    public static void finalizeVariable(Var<?> var) {
        garbageCollector.clearModifiers(modifiers, var);
        garbageCollector.collect(var);
        variables.remove(var);
    }
}