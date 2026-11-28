package first.util.a301;

import com.revrobotics.spark.A301;

public enum Direction {
    FORWARD,
    REVERSE;
    public boolean isForward() {
        return this == FORWARD;
    }
    
    public boolean isReverse() {
        return this == REVERSE;
    }

    public Direction opposite() {
        return this == FORWARD ? REVERSE : FORWARD;
    }

    public boolean isOpposite(Direction other) {
        return this.opposite() == other;
    }

    public boolean isSame(Direction other) {
        return this == other;
    }

    public boolean isInverted() {
        return isReverse();
    }

    public boolean setDirection(A301 motor) {
        if (motor == null) return false;
        motor.setInverted(isInverted());
        return true;
    }
}
