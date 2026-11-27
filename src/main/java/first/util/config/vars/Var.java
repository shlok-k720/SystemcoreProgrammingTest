package first.util.config.vars;

import java.util.Arrays;
import java.util.Collection;
import java.util.Collections;

/**
 * A read/write variable: a value that can be read with {@link #get()} and
 * changed with {@link #set(Object)}. It is a {@link VarProvider}, so it can
 * be used anywhere a {@link ValGetter} or a {@link ValSetter} is expected.
 *
 * <p>A {@code Var} either owns its value ({@link #Var(Object)}) or delegates
 * to another provider ({@link #Var(VarProvider)}), for example a field on a
 * mechanism or a dashboard-tunable value. Use {@link Val} for a value that
 * should only be read.
 *
 * <p>Named variables (built with {@link #Var(String, Object, Validator[])})
 * carry a {@link Section} (dashboard category + name) and register
 * themselves in {@link Variables}. {@link #set(Object)} enforces the
 * mutability lock first, then the {@link Validator}s. A null name omits
 * section metadata and registration, but any supplied validators still apply.
 * Constructors without a name argument install no validators.
 *
 * <p>Initial values, including provider values, are not validated. The lock
 * only blocks writes through this wrapper, not changes to a mutable value
 * or writes through another provider alias. Reads, writes, and lock changes
 * are not synchronized and do not guarantee thread safety.
 *
 * <pre>
 * Var&lt;Double&gt; kP = new Var&lt;&gt;(0.1);
 * kP.set(0.15);
 * double gain = kP.get();
 *
 * Var&lt;Double&gt; maxSpeed = new Var&lt;&gt;("Max speed", 0.8, Validator.inRange(0.0, 1.0));
 * Modifier&lt;Double&gt; slow = maxSpeed.at(0.4); // temporary override, revertible
 * </pre>
 *
 * @param <T> the value type
 */
public class Var<T> implements VarProvider<T> {
    private T value;
    private final VarProvider<T> provider;
    private final Validation<T> validation;
    private boolean mutable;

    /** The dashboard section (category + name), or null when unnamed. */
    public final Section section;

    /** Creates an unnamed, mutable variable initially holding null. */
    public Var() {
        this((T) null);
    }

    /**
     * Creates an unnamed, mutable variable holding an unvalidated value.
     *
     * @param value the initial value reference, possibly null
     */
    public Var(T value) {
        this(null, value, null, Collections.<Validator<T>>emptyList());
    }

    /**
     * A variable delegating to {@code provider}: {@link #get()} and
     * {@link #set(Object)} read and write through it, so this variable is
     * another name for the same underlying value.
    *
    * @param provider the backing source and sink; null uses internal storage
    *        initially holding null
     */
    public Var(VarProvider<T> provider) {
        this(null, null, provider, Collections.<Validator<T>>emptyList());
    }

    /**
     * A named, field-backed variable. The name becomes the dashboard
     * section name (category {@link Section#VARIABLES_CATEGORY}), and the
     * variable registers itself in {@link Variables}. The initial value is
     * not validated; {@link #set(Object)} validates every later value
     * against {@code validators}.
    *
    * @param name the section name; null omits metadata and registration
    * @param value the unvalidated initial value, possibly null
    * @param validators the later-write checks; null entries fail on writing
    * @throws NullPointerException if the validators array is null
     */
    @SafeVarargs
    public Var(String name, T value, Validator<T>... validators) {
        this(name, value, null, Arrays.asList(validators));
    }

    /**
     * A named, provider-backed variable: like
     * {@link #Var(String, Object, Validator[])} but reads and writes
    * through {@code provider}. The provider's current value is not validated
    * or changed during construction.
    *
    * @param name the section name; null omits metadata and registration
    * @param provider the backing source and sink; null uses internal storage
    *        initially holding null
    * @param validators the later-write checks; null entries fail on writing
    * @throws NullPointerException if the validators array is null
     */
    @SafeVarargs
    public Var(String name, VarProvider<T> provider, Validator<T>... validators) {
        this(name, null, provider, Arrays.asList(validators));
    }

    private Var(String name, T value, VarProvider<T> provider,
                Collection<Validator<T>> validators) {
        this.section = name == null ? null : new Section(Section.VARIABLES_CATEGORY, name, false);
        this.validation = new Validation<>(validators);
        this.value = value;
        this.provider = provider;
        this.mutable = true;
        if (name != null) {
            Variables.add(this);
        }
    }

    /**
     * Reads the current section name.
     *
     * @return the name, or null when unnamed or the section name was set to null
     */
    public String getName() {
        return section == null ? null : section.name;
    }

    /**
     * Reads the provider or internal storage without validation, even when locked.
     * Provider read failures propagate.
     *
     * @return the current value reference, possibly null
     */
    @Override
    public T get() {
        return provider != null ? provider.get() : value;
    }

    /**
     * Checks the lock, validates the candidate, then writes to the provider
     * or internal storage. Provider write failures propagate.
     *
     * @param value the candidate value, possibly null if validators permit it
     * @throws IllegalStateException if this wrapper is locked
     * @throws IllegalArgumentException if any validator returns false
     * @throws NullPointerException if a validator is null or cannot evaluate null
     */
    @Override
    public void set(T value) {
        if (!mutable) {
            throw new IllegalStateException("Cannot modify an immutable Var");
        }
        validation.validate(value);
        if (provider != null) {
            provider.set(value);
        } else {
            this.value = value;
        }
    }

    /**
     * Locks the variable: {@link #set(Object)} throws until {@link #makeMutable()}.
     * This does not lock the backing provider or freeze the value object.
     */
    public void makeFinal() {
        this.mutable = false;
    }

    /** Unlocks the variable. */
    public void makeMutable() {
        this.mutable = true;
    }

    /**
     * Reports whether writes through this wrapper are unlocked.
     *
     * @return true if unlocked; validation or provider failures may still prevent writes
     */
    public boolean isMutable() {
        return mutable;
    }

    /**
     * A temporary override of this variable: {@link Modifier#apply()} sets
     * it to {@code value}, {@link Modifier#revert()} restores the value it
     * had when this was called. The modifier is registered in
    * {@link Variables}, even for an unnamed variable. Creation reads the
    * original value but neither validates nor writes the override.
    *
    * @param value the temporary override value
    * @return a registered, initially unapplied modifier holding the original reference
     */
    public Modifier<T> at(T value) {
        Modifier<T> modifier = new Modifier<>(this, value);
        Variables.addModifier(modifier);
        return modifier;
    }

    /**
     * Formats the current value using one read; provider read failures propagate.
     *
     * @return {@code Var(} followed by the current value and {@code )}
     */
    @Override
    public String toString() {
        return "Var(" + get() + ")";
    }
}