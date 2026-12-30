package first.robot.Mechanisms.GlobalPose;

import java.util.function.Supplier;

import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.VecBuilder;

import com.ctre.phoenix6.hardware.Pigeon2;

import first.robot.Mechanisms.Vision.VisionSubsystem;



public class SwerveGlobalRobotPoseEstimatorSubsystem extends GlobalRobotPoseSubsystem<SwerveModulePosition[], SwerveDrivePoseEstimator> {

  private final Supplier<SwerveModulePosition[]> modulePositions;

  /**
   * @param kinematics      swerve kinematics (module translations from robot center)
   * @param modulePositions supplies current module positions (drive distance in meters + steer angle),
   *                        in the same order the kinematics was constructed with
   */
  public SwerveGlobalRobotPoseEstimatorSubsystem(VisionSubsystem vision,Pigeon2 gyro,SwerveDriveKinematics kinematics,Supplier<SwerveModulePosition[]> modulePositions) {
    super(vision, gyro,
      new SwerveDrivePoseEstimator(
        kinematics,
        gyro.getRotation2d(),
        modulePositions.get(),
        new Pose2d(),
        VecBuilder.fill(0.05, 0.05, Math.toRadians(5)),    // odometry std devs (x, y, theta)
        VecBuilder.fill(0.5, 0.5, Math.toRadians(30))));   // default vision std devs

    this.modulePositions = modulePositions;
  }

  @Override
  protected SwerveModulePosition[] getWheelPositions() {
    return modulePositions.get();
  }
}