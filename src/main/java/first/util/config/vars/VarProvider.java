package first.util.config.vars;

/**
 * A combined value source and sink for provider-backed {@link Var}s.
 * Inherited {@link #get()} and {@link #set(Object)} access the underlying
 * value; validation, null handling, and concurrency depend on the provider.
 *
 * @param <T> the value type read and written
 */
public interface VarProvider<T> extends ValGetter<T>, ValSetter<T> {
}