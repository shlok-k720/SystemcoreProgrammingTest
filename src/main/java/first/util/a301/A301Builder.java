package first.util.a301;

import org.wpilib.hardware.bus.CANPort;

import com.revrobotics.spark.A301;

public class A301Builder {
    private A301 toReturn;

    public A301Builder(CANPort canPort) {
        toReturn = new A301(canPort);
    }

    public A301Builder setDirection(Direction direction) {
        if (direction != null) {
            direction.setDirection(toReturn);
        }
        return this;
    }

    public A301Builder setInverted(boolean inverted) {
        toReturn.setInverted(inverted);
        return this;
    }

    public A301 build() {
        return toReturn;
    }
}
