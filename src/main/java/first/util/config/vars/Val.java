package first.util.config.vars;

/**
 * A read-only variable: a value read through a {@link ValGetter}.
 *
 * <p>A {@code Val} is either a constant ({@link #Val(Object)}) or a live
 * view of some other source ({@link #Val(ValGetter)}), for example a sensor
 * reading or a value computed from other config. It never changes the
 * source — for a read/write variable, see {@link Var}.
 * Read-only access does not make a mutable value immutable or guarantee
 * thread safety; live reads depend on the supplied getter.
 *
 * <pre>
 * Val&lt;Double&gt; maxSpeed = new Val&lt;&gt;(0.8);
 * Val&lt;Double&gt; liveSpeed = new Val&lt;&gt;(drive::getSpeed);
 * double speed = liveSpeed.get();
 * </pre>
 *
 * @param <T> the value type
 */
public class Val<T> implements ValGetter<T> {
    private final ValGetter<T> getter;

    /**
     * A constant value: {@link #get()} always returns {@code value}.
     *
     * @param value the constant value reference, possibly null
     */
    public Val(T value) {
        this(() -> value);
    }

    /**
     * A live view: {@link #get()} returns whatever {@code getter} returns
     * at the time it is called.
     *
     * @param getter the source queried on every read; null fails on reading
     */
    public Val(ValGetter<T> getter) {
        this.getter = getter;
    }

    /**
     * Reads the source without caching or validating its result.
     *
     * @return the current source value, possibly null
     * @throws NullPointerException if the getter is null
     */
    @Override
    public T get() {
        return getter.get();
    }

    /**
     * Formats the value by reading the source once; read failures propagate.
     *
     * @return {@code Val(} followed by the current value and {@code )}
     * @throws NullPointerException if the getter is null
     */
    @Override
    public String toString() {
        return "Val(" + get() + ")";
    }
}