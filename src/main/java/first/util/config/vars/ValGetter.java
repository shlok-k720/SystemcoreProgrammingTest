package first.util.config.vars;

import java.util.function.Supplier;

/**
 * A value source usable as a {@link Supplier}; inherited {@link #get()} reads
 * its current value. Null handling and concurrency depend on the source.
 *
 * @param <T> the supplied value type
 */
@FunctionalInterface
public interface ValGetter<T> extends Supplier<T> {
}