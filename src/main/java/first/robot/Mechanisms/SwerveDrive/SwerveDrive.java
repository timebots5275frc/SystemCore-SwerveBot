package first.robot.Mechanisms.SwerveDrive;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.sysid.SysIdRoutine;

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.


import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.sysid.SysIdRoutineLog;
import org.wpilib.telemetry.TelemetryTable;

import com.ctre.phoenix6.hardware.Pigeon2;

import first.robot.Constants.SwerveDriveConstants;
import first.robot.CustomTypes.RobotLog;
import first.robot.CustomTypes.Math.Vector2;
import first.robot.Mechanisms.Input.Input;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Volts;



/**
 * Four-module swerve drivetrain. Turns joystick-style speeds into wheel speeds and
 * angles for each {@link SwerveModule}, and tracks the robot's position with odometry
 * (wheel distances + Pigeon 2 gyro heading).
 *
 * <p><b>Module order:</b> anything that is an array of modules (kinematics, module
 * states, module positions) uses the same order everywhere:
 * left front (LF), right front (RF), right rear (RR), left rear (LR).
 */
public class SwerveDrive implements Mechanism  {

  TelemetryTable table = RobotLog.table("SwerveDrive");

  //#region Hardware and kinematics (field initialization order matters, don't reorder)

  // Wheel positions relative to the robot center (meters, +X forward, +Y left)
  private final Translation2d leftFrontWheelLocation  = new Translation2d(SwerveDriveConstants.ROBOT_SWERVE_LOCATIONS.LEFT_FRONT_WHEEL_X,  SwerveDriveConstants.ROBOT_SWERVE_LOCATIONS.LEFT_FRONT_WHEEL_Y);
  private final Translation2d rightFrontWheelLocation = new Translation2d(SwerveDriveConstants.ROBOT_SWERVE_LOCATIONS.RIGHT_FRONT_WHEEL_X, SwerveDriveConstants.ROBOT_SWERVE_LOCATIONS.RIGHT_FRONT_WHEEL_Y);
  private final Translation2d rightRearWheelLocation  = new Translation2d(SwerveDriveConstants.ROBOT_SWERVE_LOCATIONS.RIGHT_REAR_WHEEL_X,  SwerveDriveConstants.ROBOT_SWERVE_LOCATIONS.RIGHT_REAR_WHEEL_Y);
  private final Translation2d leftRearWheelLocation   = new Translation2d(SwerveDriveConstants.ROBOT_SWERVE_LOCATIONS.LEFT_REAR_WHEEL_X,   SwerveDriveConstants.ROBOT_SWERVE_LOCATIONS.LEFT_REAR_WHEEL_Y);

  // The four modules (drive motor data, steer motor data, steer encoder CAN ID, name)
  private final SwerveModule leftFrontSwerveModule  = new SwerveModule(table,SwerveDriveConstants.LEFT_FRONT_DRIVE_MOTOR_DATA,  SwerveDriveConstants.LEFT_FRONT_STEER_MOTOR_DATA,  SwerveDriveConstants.LEFT_FRONT_STEER_ENCODER_ID, SwerveDriveConstants.DRIVE_CAN_BUS,  "LF");
  private final SwerveModule rightFrontSwerveModule = new SwerveModule(table,SwerveDriveConstants.RIGHT_FRONT_DRIVE_MOTOR_DATA, SwerveDriveConstants.RIGHT_FRONT_STEER_MOTOR_DATA, SwerveDriveConstants.RIGHT_FRONT_STEER_ENCODER_ID, SwerveDriveConstants.DRIVE_CAN_BUS, "RF");
  private final SwerveModule rightRearSwerveModule  = new SwerveModule(table,SwerveDriveConstants.RIGHT_REAR_DRIVE_MOTOR_DATA,  SwerveDriveConstants.RIGHT_REAR_STEER_MOTOR_DATA,  SwerveDriveConstants.RIGHT_REAR_STEER_ENCODER_ID, SwerveDriveConstants.DRIVE_CAN_BUS,  "RR");
  private final SwerveModule leftRearSwerveModule   = new SwerveModule(table,SwerveDriveConstants.LEFT_REAR_DRIVE_MOTOR_DATA,   SwerveDriveConstants.LEFT_REAR_STEER_MOTOR_DATA,   SwerveDriveConstants.LEFT_REAR_STEER_ENCODER_ID, SwerveDriveConstants.DRIVE_CAN_BUS,   "LR");
    
  // Gyro: provides the robot heading (yaw)
  Pigeon2 pigeon2Gyro;

  // Converts between chassis motion and per-wheel states
  public final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(leftFrontWheelLocation, rightFrontWheelLocation, rightRearWheelLocation, leftRearWheelLocation);

  // Module positions captured at startup
  public final SwerveModulePosition[] startingSwerveModulePositions = new SwerveModulePosition[] {leftFrontSwerveModule.getPosition(), rightFrontSwerveModule.getPosition(), rightRearSwerveModule.getPosition(), leftRearSwerveModule.getPosition()};

  // Tracks the robot's field position from the gyro heading and wheel distances
  private final SwerveDriveOdometry m_odometry;

  // Most recent module positions fed to odometry (refreshed every loop in updateOdometry())
  SwerveModulePosition[] currentSwerveModulePositions = startingSwerveModulePositions;

  /** When true, field-relative driving is disabled and the robot drives robot-relative instead. */
  private boolean flip;
  //#endregion

  //#region SysID 
  private final SysIdRoutine driveSysId = new SysIdRoutine(
      SysIdRoutine.Config.defaults(),

      new SysIdRoutine.SysIdMechanism(
          volts -> {
              double voltage = volts.in(Volts);

              // Hold all steering modules straight
              leftFrontSwerveModule.holdSteerAtZero();
              rightFrontSwerveModule.holdSteerAtZero();
              rightRearSwerveModule.holdSteerAtZero();
              leftRearSwerveModule.holdSteerAtZero();

              // Apply open-loop voltage to drive motors
              leftFrontSwerveModule.setDriveVoltage(voltage);
              rightFrontSwerveModule.setDriveVoltage(voltage);
              rightRearSwerveModule.setDriveVoltage(voltage);
              leftRearSwerveModule.setDriveVoltage(voltage);
          },

          log -> {
              logModule(log, "drive-lf", leftFrontSwerveModule);
              logModule(log, "drive-rf", rightFrontSwerveModule);
              logModule(log, "drive-rr", rightRearSwerveModule);
              logModule(log, "drive-lr", leftRearSwerveModule);
          },

          this,
          "SwerveDrive"
      )
  );

  /** Creates the drivetrain. Field-relative driving is enabled by default. */
  public SwerveDrive(Pigeon2 pigeon2Gyro) {
    this.pigeon2Gyro = pigeon2Gyro;
    flip = false;
    
    m_odometry = new SwerveDriveOdometry(kinematics, this.getHeading(), startingSwerveModulePositions);

    //reset pigeon and odometry to 0 at startup
    resetPigeon();
    resetOdometry();

    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  /** Runs every loop: updates odometry and publishes the heading, positions, and pose. */

  public void periodic() {
    updateOdometry();

    table.log("Heading", getHeading().getDegrees());
    table.log("positions", currentSwerveModulePositions[0].distance + " " + currentSwerveModulePositions[1].distance + " " + currentSwerveModulePositions[2].distance + " " + currentSwerveModulePositions[3].distance + " ");
    table.log("left front pos", currentSwerveModulePositions[0].distance);
    table.log("Odometry Pos", getOdometryPosition().toString());
    table.log("Odometry Rot", m_odometry.getPose().getRotation().toString());
    
    leftFrontSwerveModule.periodic();
    leftRearSwerveModule.periodic();
    rightFrontSwerveModule.periodic();
    rightRearSwerveModule.periodic();
  }

  //#region Driving

  public Command driveCommand(Input input) {
    return runRepeatedly(() -> {drive(input.getSquaredDriveInput().x, input.getSquaredDriveInput().y, input.getSquaredDriveTurn(), input.getFieldRelative());}).named("Drive Command");
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xSpeed        Speed of the robot in the x direction (forward), Normalized (-1.0 -> 1.0).
   * @param ySpeed        Speed of the robot in the y direction (sideways, left positive), (-1.0 -> 1.0).
   * @param rot           Angular rate of the robot (counter-clockwise positive), (-1.0 -> 1.0).
   * @param fieldRelative Whether the provided x and y speeds are relative to the
   *                      field.
   */
  @SuppressWarnings("ParameterName")
  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {

    xSpeed *= SwerveDriveConstants.MAX_DRIVE_SPEED;
    ySpeed *= SwerveDriveConstants.MAX_DRIVE_SPEED;
    rot *= SwerveDriveConstants.MAX_TWIST_RATE * -1;
    // Field-relative driving can be overridden by the flip toggle (see flipFieldRelative())
    boolean useFieldRelative = fieldRelative && !flip;

    // Field-relative: "forward" is away from the driver station regardless of robot heading.
    // Robot-relative: "forward" is the direction the robot faces.
    ChassisVelocities speeds = new ChassisVelocities(xSpeed, ySpeed, rot);

    // if using field relative then we have to convert the movement into robot relative according to its heading
    if (useFieldRelative) {speeds = speeds.toRobotRelative(getHeading());}
        

    // Convert chassis motion to a speed + angle for each wheel
    SwerveModuleVelocity[] swerveModuleStates = kinematics.toSwerveModuleVelocities(speeds);

    // If any wheel would exceed the max speed, scale all of them down together
    SwerveDriveKinematics.desaturateWheelVelocities(swerveModuleStates, SwerveDriveConstants.MAX_DRIVE_SPEED);
    

    
    leftFrontSwerveModule.setDesiredState(swerveModuleStates[0], true);
    rightFrontSwerveModule.setDesiredState(swerveModuleStates[1], true);
    rightRearSwerveModule.setDesiredState(swerveModuleStates[2], true);
    leftRearSwerveModule.setDesiredState(swerveModuleStates[3], true);
  }

  /** Toggles forcing robot-relative driving (useful if the gyro is misbehaving). */
  public void flipFieldRelative() { flip = !flip; }

  /**
   * Sets the swerve ModuleStates directly (e.g. from a path-following command).
   * Order must be LF, RF, RR, LR.
   *
   * @param desiredStates The desired SwerveModule states.
   */
  public void setModuleStates(SwerveModuleVelocity[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelVelocities(desiredStates, SwerveDriveConstants.MAX_DRIVE_SPEED);

    leftFrontSwerveModule.setDesiredState(desiredStates[0], true);
    rightFrontSwerveModule.setDesiredState(desiredStates[1], true);
    rightRearSwerveModule.setDesiredState(desiredStates[2], true);
    leftRearSwerveModule.setDesiredState(desiredStates[3], true);
  }

  /** Points every wheel straight ahead at zero speed (useful for calibrating the encoder zeros). */
  public void alignWheels() {
    SwerveModuleVelocity desiredStates = new SwerveModuleVelocity(0, new Rotation2d(0));

    leftFrontSwerveModule.setDesiredState(desiredStates, true);
    rightFrontSwerveModule.setDesiredState(desiredStates, true);
    rightRearSwerveModule.setDesiredState(desiredStates, true);
    leftRearSwerveModule.setDesiredState(desiredStates, true);
  }
  //#endregion

  //#region Odometry

  /**
   * Reads the current position of every module, in the order LF, RF, RR, LR.
   *
   * @return a new array with each module's driven distance and steering angle
   */
  public SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
        leftFrontSwerveModule.getPosition(),
        rightFrontSwerveModule.getPosition(),
        rightRearSwerveModule.getPosition(),
        leftRearSwerveModule.getPosition()
    };
  }

  /**
   * Returns the currently-estimated pose of the robot.
   *
   * @return The pose.
   */
  public Pose2d getPose() {
    return m_odometry.getPose();
  }

  /** @return the odometry X/Y position (meters) as a {@link Vector2}, without rotation. */
  public Vector2 getOdometryPosition()
  {
    Pose2d pose = m_odometry.getPose();
    return new Vector2(pose.getX(), pose.getY());
  }

  /**
   * Updates the field relative position of the robot using the gyro heading and a fresh
   * reading of every module. Called every loop from {@link #periodic()}, so odometry stays
   * current no matter how the modules are being driven (drive(), setModuleStates(), etc.).
   */
  public void updateOdometry() {
    currentSwerveModulePositions = getModulePositions();
    m_odometry.update(this.getHeading(), currentSwerveModulePositions);
  }

  /**
   * Resets the odometry Position and Angle to 0.
   */
  public void resetOdometry() {
    System.out.println("resetOdometry");
    m_odometry.resetPosition(this.getHeading(), getModulePositions(), new Pose2d(0, 0, new Rotation2d(0)));
  }

  /**
   * Resets the odometry to the specified pose, using the current gyro heading and module positions.
   *
   * <p>Note: this does not change the gyro itself. If the pose's rotation should also be what the
   * gyro reports (e.g. so field-relative driving matches), call {@link #setGyroYaw(double)} too.
   *
   * @param pose The pose to which to set the odometry.
   */
  public void resetOdometryWithPose2d(Pose2d pose) {
    System.out.println("resetOdometryWithPose2d");
    m_odometry.resetPosition(this.getHeading(), getModulePositions(), pose);
  }
  //#endregion

  //#region Gyro

  /** Zeroes the gyro yaw. Note: this does not reset odometry. */
  public void resetPigeon() {
    pigeon2Gyro.setYaw(0);
  }

  /** @param degrees the yaw value (degrees) the gyro should now report */
  public void setGyroYaw(double degrees) {
    pigeon2Gyro.setYaw(degrees);
  }

  /**
   * Returns the heading of the robot from the Pigeon 2 (counter-clockwise positive).
   *
   * @return the robot's heading as a Rotation2d
   */
  public Rotation2d getHeading() {
    return Rotation2d.fromDegrees(pigeon2Gyro.getYaw().getValueAsDouble());
  }

  /** @return the raw gyro yaw in degrees */
  public double getGyroYawInDegrees() { return pigeon2Gyro.getYaw().getValueAsDouble(); }
  //#endregion


  public SwerveDriveKinematics getKinematics() {
    return kinematics;
  }
  //#endregion


  //#region Sysid
  private static void logModule(SysIdRoutineLog log, String name, SwerveModule m) {
    log.motor(name)
        .voltage(Volts.of(m.getDriveAppliedVoltage()))
        .linearPosition(Meters.of(m.getPosition().distance))
        .linearVelocity(MetersPerSecond.of(m.getState().velocity));
  }

  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
      return driveSysId.quasistatic(direction);
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
      return driveSysId.dynamic(direction);
  }
  
}