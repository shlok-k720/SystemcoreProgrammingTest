package first.util.config.vars;

import java.util.Collection;
import java.util.Collections;
import java.util.HashSet;
import java.util.Set;

/**
 * A set of {@link Validator}s checked together. {@link #validate(Object)}
 * throws {@link IllegalArgumentException} listing every validator that
 * failed. Ported from the FTChimera team's vars system.
 * Checks are unordered, and validator exceptions propagate immediately.
 *
 * @param <T> the value type to validate
 */
public class Validation<T> {
    /**
     * The active checks: initially an unmodifiable, deduplicated copy of the
     * constructor collection. The field itself is replaceable; replacement
     * and iteration are not synchronized.
     */
    public Set<Validator<T>> validators;

    /**
     * Copies the supplied checks into an unmodifiable set without checking values.
     *
     * @param validators the checks to copy; null entries fail when evaluated
     * @throws NullPointerException if the collection is null
     */
    public Validation(Collection<Validator<T>> validators) {
        this.validators = Collections.unmodifiableSet(new HashSet<>(validators));
    }

    /**
     * Evaluates every check and reports all that return false. An empty set
     * accepts any value, including null; exceptions from checks are not aggregated.
     *
     * @param value the candidate value, possibly null if the checks permit it
     * @throws IllegalArgumentException if one or more checks return false
     * @throws NullPointerException if the active set or a check is null,
     *         or a check cannot evaluate null
     */
    public void validate(T value) {
        Set<Validator<T>> failed = new HashSet<>();
        for (Validator<T> validator : validators) {
            if (!validator.validate(value)) {
                failed.add(validator);
            }
        }
        if (!failed.isEmpty()) {
            throw new IllegalArgumentException("Validation failed: " + failed);
        }
    }
}