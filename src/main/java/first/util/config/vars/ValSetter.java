package first.util.config.vars;

import java.util.function.Consumer;

/**
 * A value sink usable as a {@link Consumer}, with {@link #set(Object)} as
 * its functional operation. Validation and concurrency depend on the sink.
 *
 * @param <T> the accepted value type
 */
@FunctionalInterface
public interface ValSetter<T> extends Consumer<T> {
    /**
     * Writes a value to the underlying destination.
     *
     * @param t the value to write; null handling depends on the implementation
     */
    void set(T t);
    /**
     * Delegates to {@link #set(Object)}, propagating any write failure.
     *
     * @param t the value to write
     */
    @Override
    default void accept(T t) {
        set(t);
    }
}