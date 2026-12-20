package first.robot.Mechanisms.SwerveDrive;

import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;

import first.robot.Constants.SwerveDriveConstants;
import first.robot.CustomTypes.Helpers;
import first.robot.CustomTypes.MotorData;

import org.wpilib.command3.Mechanism;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.MathUtil;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;



/**
 * One swerve module: a drive motor (SPARK MAX), a steer motor (SPARK MAX), and a
 * CANcoder that measures the wheel's absolute steering angle.
 *
 * <p>Control structure:
 * <ul>
 *   <li><b>Steering:</b> a single position PID on the SPARK MAX ({@code kPosition}), using
 *       the steer motor's built-in encoder converted to wheel degrees. The CANcoder is read
 *       once at startup (and on {@link #resyncSteerEncoder()}) to seed that encoder with the
 *       wheel's true angle. Position wrapping makes the SPARK take the shortest way around.</li>
 *   <li><b>Driving:</b> a single velocity PID on the SPARK MAX
 *       ({@link #driveMotorController}), fed with the motor RPM that corresponds to
 *       the desired wheel speed.</li>
 * </ul>
 *
 * <p>The CANcoder zero offset is not applied in code; it must be set on the
 * CANcoder itself (e.g. in Phoenix Tuner X) with the wheel pointing straight forward.
 */
public class SwerveModule implements Mechanism {

    // ------------------------------------------------------------------ Hardware

    public SparkMax driveMotor;
    private SparkMax steerMotor;
    private CANcoder steerAngleEncoder; // absolute wheel angle, in rotations

    /** Short module name ("LF", "RF", "RR", "LR"), used as a prefix for dashboard keys. */
    private String name;

    // ------------------------------------------------------------------ Controllers

    /** Steering loop (SPARK MAX): holds a wheel angle in degrees using the built-in encoder. */
    private SparkClosedLoopController steerMotorPositionController;

    /** Drive loop (SPARK Flex): holds the drive motor RPM. */
    private SparkClosedLoopController driveMotorController;

    //#region Setup ------------------------------------------------------------------ Setup


    /**
     * @param driveMotorData motor configuration (ID, limits, PID) for the drive motor
     * @param steerMotorData motor configuration (ID, limits, PID) for the steer motor
     * @param steerEncoderId CAN ID of the steering CANcoder
     * @param n              short name of this module, e.g. "LF"
     */
    public SwerveModule(MotorData driveMotorData, MotorData steerMotorData, int steerEncoderId, CANBus steerEncoderBus, String n) {
        this.name = n;

        // Absolute steering angle encoder
        steerAngleEncoder = new CANcoder(steerEncoderId, steerEncoderBus);

        // Drive motor + its onboard closed-loop controller
        var drive = Helpers.InstantiateMax(driveMotorData);
        driveMotor = drive.getMotor();
        driveMotorController = drive.getMotorController();

        // Steer motor + its onboard closed-loop controller, configured for position control in
        // WHEEL DEGREES. STEER_GEAR_RATIO is wheel rotations per motor rotation (like DRIVE_GEAR_RATIO),
        // so degrees per motor rotation = 360 * ratio. Gains come from steerMotorData's PID.
        var steer = Helpers.InstantiateMaxPosition(
            steerMotorData,
            360.0 * SwerveDriveConstants.STEER_GEAR_RATIO,
            SwerveDriveConstants.STEER_MOTOR_INVERTED,
            -180, 180);
        steerMotor = steer.getMotor();
        steerMotorPositionController = steer.getMotorController();

        // Wait (briefly) for the CANcoder's first reading, then seed the steer motor's encoder with it.
        // Without the wait, a not-yet-published reading of 0 would start every wheel misaligned.
        steerAngleEncoder.getAbsolutePosition().waitForUpdate(0.25);
        resyncSteerEncoder();
    }

    /**
     * Copies the CANcoder's absolute angle into the steer motor's built-in encoder. Runs at
     * startup. It can also be called while the robot is disabled and sitting still to remove
     * any drift between the motor encoder and the true wheel angle.
     */
    public void resyncSteerEncoder() {
        steerMotor.getEncoder().setPosition(steerAngleEncoder.getAbsolutePosition().getValueAsDouble() * 360.0);
    }

    // ------------------------------------------------------------------ State

    /**
     * Returns the wheel's steering angle from the steer motor's built-in encoder, wrapped to
     * -180..180 degrees (the encoder itself keeps counting past +/-180).
     */
    private Rotation2d getSteerAngle() {
        return Rotation2d.fromDegrees(MathUtil.inputModulus(steerMotor.getEncoder().getPosition().get(), -180, 180));
    }

    /**
     * Returns the current state of the module.
     *
     * @return the current wheel speed (m/s) and steering angle
     */
    public SwerveModuleVelocity getState() {
        double driveSpeed = speedFromDriveRpm(driveMotor.getEncoder().getVelocity().get());

        return new SwerveModuleVelocity(driveSpeed, getSteerAngle());
    }

    /**
     * Returns how far the wheel has driven and its current steering angle. Used by odometry.
     *
     * <p>The distance is negated to match {@link #speedFromDriveRpm(double)} (the drive
     * direction is flipped by the gearing), so driving backward reduces the distance.
     *
     * @return the module's position (signed meters driven + steering angle)
     */
    public SwerveModulePosition getPosition() {
        double distance = -driveMotor.getEncoder().getPosition().get() * SwerveDriveConstants.DRIVE_GEAR_RATIO * SwerveDriveConstants.WHEEL_CIRCUMFERENCE;

        return new SwerveModulePosition(distance, getSteerAngle());
    }

    //#region Control ------------------------------------------------------------------ Control

    /**
     * Sets the desired state for the module.
     *
     * @param desiredState desired wheel speed (m/s) and steering angle
     * @param logValues    true to publish debugging values to SmartDashboard
     */
    public void setDesiredState(SwerveModuleVelocity desiredState, boolean logValues) {

        Rotation2d currentAngle = getSteerAngle();

        // Copy first, because optimize() modifies the object it's called on
        // (callers such as alignWheels() reuse one state object across modules)
        SwerveModuleVelocity state = new SwerveModuleVelocity(desiredState.velocity, desiredState.angle);

        // Optimize the state to avoid rotating the wheel more than 90 degrees
        // (it may flip the angle by 180 and reverse the wheel speed instead)
        state.optimize(currentAngle);

        // Steering: command the wheel angle (degrees) directly. The SPARK runs the position PID.
        steerMotorPositionController.setSetpoint(state.angle.getDegrees(), SparkMax.ControlType.kPosition);

        // Driving: convert wheel speed (m/s) to motor RPM
        double driveMotorRpm = driveRpmFromSpeed(state.velocity);

        if (logValues) {
            //Drive
            // double driveSpeed = driveMotor.getEncoder().getVelocity();
            // SmartDashboard.putNumber("Swerve/" + name + "/DriveSpeedMetersPerSecond", state.speedMetersPerSecond);
            // SmartDashboard.putNumber("Swerve/" + name + "/DriveMotorRpmCommand", driveMotorRpm);
            // SmartDashboard.putNumber("Swerve/" + name + "/DriveMotorSpeed", driveSpeed);
            // //Steer
            //     //Target
            // SmartDashboard.putNumber("Swerve/" + name + "/SteerTargetDeg", state.angle.getDegrees());
            // SmartDashboard.putNumber("Swerve/" + name + "/SteerTargetRot", state.angle.getRotations());
            // SmartDashboard.putNumber("Swerve/" + name + "/SteerDesiredState",desiredState.angle.getDegrees()); // before optimization
            //     //SparkMax Encoder
            // SmartDashboard.putNumber("Swerve/" + name + "/SteerMaxDeg", MathUtil.inputModulus(steerMotor.getEncoder().getPosition(), -180, 180));
            //     //CANcoder
            // SmartDashboard.putNumber("Swerve/" + name + "/SteerCANDeg", steerAngleEncoder.getAbsolutePosition().getValueAsDouble() * 360);
            // SmartDashboard.putNumber("Swerve/" + name + "/SteerCANPos", steerAngleEncoder.getAbsolutePosition().getValueAsDouble());
        }

        driveMotorController.setSetpoint(driveMotorRpm, SparkMax.ControlType.kVelocity);
    }

    //#region coversion ------------------------------------------------------------------ Conversions

    /**
     * Returns the required motor RPM from the desired wheel speed in meters/second.
     *
     * @param speedMetersPerSecond desired wheel speed
     * @return RPM of the drive motor 
     */
    public double driveRpmFromSpeed(double speedMetersPerSecond) {
        double rpm = speedMetersPerSecond * 60.0 / SwerveDriveConstants.WHEEL_CIRCUMFERENCE / SwerveDriveConstants.DRIVE_GEAR_RATIO;
        return -rpm;  
    }

    /**
     * Returns the wheel speed in meters/second calculated from the drive motor RPM.
     *
     * @param rpm drive motor RPM
     * @return wheel speed in m/s (negated to account for the direction flip from the gearing)
     */
    public double speedFromDriveRpm(double rpm) {
        double speedMetersPerSecond = rpm * SwerveDriveConstants.DRIVE_GEAR_RATIO * SwerveDriveConstants.WHEEL_CIRCUMFERENCE / 60.0;
        return -1 * speedMetersPerSecond; // Rotation reversed due to gears.
    }

    //#region Getters
    public SparkMax getDriveMotor() {
        return driveMotor;
    }
    public SparkMax getSteerMotor() {
        return steerMotor;
    }


    //#region sysId-only methods

    /**
     * SysId only: open-loop voltage to the drive motor. Negated so that a POSITIVE voltage
     * moves the wheel forward, matching getPosition()/getState(), which already negate
     * for the gearing.
     */
    public void setDriveVoltage(double volts) {
        driveMotor.setVoltage(-volts);
    }

    /** SysId only: hold the wheel straight ahead using the normal steer position loop. */
    public void holdSteerAtZero() {
        steerMotorPositionController.setSetpoint(0, SparkMax.ControlType.kPosition);
    }

    /** SysId only: voltage actually applied to the drive motor, sign-corrected like setDriveVoltage(). */
    public double getDriveAppliedVoltage() {
        return -driveMotor.getAppliedOutput().get() * driveMotor.getBusVoltage().get();
    }
    //#endregion    
}