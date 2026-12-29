package first.robot.opmode;

import first.robot.Robot;
import first.robot.Constants.ButtonConstants;

import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.sysid.SysIdRoutine;

@Utility(name = "Swerve SysId")
public class SwerveSysId implements OpMode {

    public SwerveSysId(Robot robot) {

        robot.buttonBoard.button(ButtonConstants.QUASI_FORWARD).whileTrue(
            robot.swerveDrive.sysIdQuasistatic(
                SysIdRoutine.Direction.FORWARD
            )
        );

        robot.buttonBoard.button(ButtonConstants.QUASI_REVERSE).whileTrue(
            robot.swerveDrive.sysIdQuasistatic(
                SysIdRoutine.Direction.REVERSE
            )
        );

        robot.buttonBoard.button(ButtonConstants.DYNAMIC_FORWARD).whileTrue(
            robot.swerveDrive.sysIdDynamic(
                SysIdRoutine.Direction.FORWARD
            )
        );

        robot.buttonBoard.button(ButtonConstants.DYNAMIC_REVERSE).whileTrue(
            robot.swerveDrive.sysIdDynamic(
                SysIdRoutine.Direction.REVERSE
            )
        );
    }
}