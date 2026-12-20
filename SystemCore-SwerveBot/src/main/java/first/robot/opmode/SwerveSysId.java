package first.robot.opmode;

import first.robot.Robot;

import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.sysid.SysIdRoutine;

@Utility(name = "Swerve SysId")
public class SwerveSysId implements OpMode {

    public SwerveSysId(Robot robot) {

        new Trigger(robot.xboxController::getAButton).whileTrue(
            robot.swerveDrive.sysIdQuasistatic(
                SysIdRoutine.Direction.FORWARD
            )
        );

        new Trigger(robot.xboxController::getBButton).whileTrue(
            robot.swerveDrive.sysIdQuasistatic(
                SysIdRoutine.Direction.REVERSE
            )
        );

        new Trigger(robot.xboxController::getXButton).whileTrue(
            robot.swerveDrive.sysIdDynamic(
                SysIdRoutine.Direction.FORWARD
            )
        );

        new Trigger(robot.xboxController::getYButton).whileTrue(
            robot.swerveDrive.sysIdDynamic(
                SysIdRoutine.Direction.REVERSE
            )
        );
    }
}