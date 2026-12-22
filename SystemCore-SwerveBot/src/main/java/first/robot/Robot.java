// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.Joystick;
import org.wpilib.driverstation.XboxController;
import org.wpilib.framework.OpModeRobot;

import com.ctre.phoenix6.hardware.Pigeon2;

import first.robot.Constants.InputConstants;
import first.robot.Constants.PigeonConstants;
import first.robot.Constants.SwerveDriveConstants;
import first.robot.CustomTypes.RobotLog;
import first.robot.Mechanisms.GlobalPose.SwerveGlobalRobotPoseEstimatorSubsystem;
import first.robot.Mechanisms.Input.ButtonBoard;
import first.robot.Mechanisms.Input.Input;
import first.robot.Mechanisms.SwerveDrive.SwerveDrive;
import first.robot.Mechanisms.Vision.VisionSubsystem;


/**
 * The methods in this class are called automatically as described in the OpModeRobot documentation.
 * OpMode classes anywhere in the package (or sub-packages) where this class is located are
 * automatically registered to display in the Driver Station. If you change the name of this class
 * or the package after creating this project, you must also update the Main.java file in the
 * project.
 */
public class Robot extends OpModeRobot {

  public final Scheduler scheduler;

  public final Pigeon2 pigeon;
  public final SwerveDrive swerveDrive;
  public final Input input;

  public final Joystick joystick;
  public final XboxController xboxController;
  public final ButtonBoard buttonBoard;

  public final VisionSubsystem vision;

  public final SwerveGlobalRobotPoseEstimatorSubsystem poseEstimator;
 

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    RobotLog.start();
    

    scheduler = Scheduler.getDefault();

    pigeon = new Pigeon2(PigeonConstants.PIGEON_2_ID, SwerveDriveConstants.DRIVE_CAN_BUS);
    swerveDrive = new SwerveDrive(pigeon);

    joystick = new Joystick(InputConstants.JOYSTICK_PORT);
    xboxController = new XboxController(InputConstants.XBOX_CONTROLLER_PORT);
    buttonBoard = new ButtonBoard(InputConstants.BUTTON_BOARD_PORT);
    
    input = new Input(joystick, xboxController);

    vision = new VisionSubsystem(pigeon);

    poseEstimator = new SwerveGlobalRobotPoseEstimatorSubsystem(vision, pigeon, swerveDrive.getKinematics(), () -> swerveDrive.getModulePositions());

  }

  /** This function is called exactly once when the DS first connects. */
  @Override
  public void driverStationConnected() {}

  /**
   * This function is called periodically anytime when no opmode is selected, including when the
   * Driver Station is disconnected.
   */
  @Override
  public void nonePeriodic() {}

  @Override
  public void robotPeriodic() {
       final long loopStart = System.nanoTime();

        /*
         * Runs everything: reads the buttons, runs each scheduled command for one step, and
         * calls every periodic that a mechanism registered (which is where their logging is).
         */
        scheduler.run();

        /* LOGGING: robot-wide numbers, last, so the loop time covers the whole loop's work */
        RobotLog.periodic((System.nanoTime() - loopStart) / 1e6);      // nanoseconds -> milliseconds
  }
}
