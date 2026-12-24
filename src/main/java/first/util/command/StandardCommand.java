package first.util.command;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;

public abstract class StandardCommand implements Command {

    abstract void init();

    abstract void loop();

    abstract boolean isDone();

    abstract void end();

    @Override
    public void run(Coroutine coroutine) {
        init();
        do {
            loop();
            coroutine.yield();
        } while (!isDone());
        end();
    }
}
