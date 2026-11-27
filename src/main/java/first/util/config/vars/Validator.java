package first.util.config.vars;

import java.util.Objects;

/**
 * A single check on a value, used by {@link Validation} and enforced by
 * {@link Var#set(Object)}. Ported from the FTChimera team's vars system.
 *
 * <p>Numeric factories unbox their inputs and throw
 * {@link NullPointerException} when evaluating null. NaN fails ordered
 * comparisons but passes {@link #nonZero()}; infinities follow normal
 * floating-point comparisons.
 *
 * @param <T> the candidate value type
 */
@FunctionalInterface
public interface Validator<T> {
    /**
     * Tests a candidate value without changing it.
     *
     * @param value the value to check; null handling depends on the check
     * @return true if the value passes, false if it fails
     */
    boolean validate(T value);

    /**
     * Creates a strictly positive numeric check.
     *
     * @return a check accepting values greater than zero
     */
    static Validator<Double> positive() {
        return v -> v > 0.0;
    }

    /**
     * Creates a nonnegative numeric check.
     *
     * @return a check accepting values greater than or equal to zero
     */
    static Validator<Double> nonnegative() {
        return v -> v >= 0.0;
    }

    /**
     * Creates a strictly negative numeric check.
     *
     * @return a check accepting values less than zero
     */
    static Validator<Double> negative() {
        return v -> v < 0.0;
    }

    /**
     * Creates a nonpositive numeric check.
     *
     * @return a check accepting values less than or equal to zero
     */
    static Validator<Double> nonpositive() {
        return v -> v <= 0.0;
    }

    /**
     * Creates a check rejecting null references.
     *
     * @param <T> the candidate value type
     * @return a check accepting every non-null value
     */
    static <T> Validator<T> nonnull() {
        return Objects::nonNull;
    }

    /**
     * Creates an inclusive range check without validating the bounds.
     * Reversed or NaN bounds cause every candidate to fail.
     *
     * @param min the inclusive lower bound
     * @param max the inclusive upper bound
     * @return a check accepting values between both bounds, inclusive
     */
    static Validator<Double> inRange(double min, double max) {
        return v -> v >= min && v <= max;
    }

    /**
     * Creates a check rejecting positive and negative zero.
     *
     * @return a check accepting values unequal to zero, including NaN
     */
    static Validator<Double> nonZero() {
        return v -> v != 0.0;
    }
}