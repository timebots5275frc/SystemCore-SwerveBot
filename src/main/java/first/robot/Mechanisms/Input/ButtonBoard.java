package first.robot.Mechanisms.Input;

import org.wpilib.driverstation.Joystick;
import org.wpilib.command3.Trigger;

public class ButtonBoard {

    private final Joystick board;

    public ButtonBoard(int port) {
        board = new Joystick(port);
    }

    public Trigger button(int number) {
        return new Trigger(() -> board.getRawButton(number));
    }

    public boolean isPressed(int number) {
        return board.getRawButton(number);
    }
}