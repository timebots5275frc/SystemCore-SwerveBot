package first.robot.Mechanisms.GlobalPose;

import java.util.List;

import org.wpilib.command3.Scheduler;
import org.wpilib.math.estimator.PoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.TelemetryTable;

import com.ctre.phoenix6.hardware.Pigeon2;

import first.robot.CustomTypes.RobotLog;
import first.robot.Mechanisms.Vision.VisionMeasurement;
import first.robot.Mechanisms.Vision.VisionSubsystem;



/**
 * @param <W> wheel positions type (e.g. DifferentialDriveWheelPositions)
 * @param <E> the matching PoseEstimator (e.g. DifferentialDrivePoseEstimator)
 */
public abstract class GlobalRobotPoseSubsystem<W, E extends PoseEstimator<W>> {

  protected final VisionSubsystem vision;
  protected final Pigeon2 gyro;
  protected final E poseEstimator;

  private final Field2d field = new Field2d();

  private final TelemetryTable table = RobotLog.table("PoseEstimator");

  protected GlobalRobotPoseSubsystem(VisionSubsystem vision, Pigeon2 gyro, E poseEstimator) {
    this.vision = vision;
    this.gyro = gyro;
    this.poseEstimator = poseEstimator;
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  /** Current wheel distances (meters) in the estimator's native type. */
  protected abstract W getWheelPositions();

  
  public void periodic() {
    // 1. Odometry
    poseEstimator.update(gyro.getRotation2d(), getWheelPositions());

    // 2. Vision
    
    List<VisionMeasurement> measurements = vision.getMeasurements();
    for (VisionMeasurement m : measurements) {
      poseEstimator.addVisionMeasurement(m.pose(), m.timestampSeconds(), m.stdDevs());
    }

    // 3. Telemetry
    field.setRobotPose(getPose());
    log();
  }

  private void log() {
    table.log("Field", field);
  }

  //* Returns the Pose */ 
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Re-zeroes the estimator to the given pose. Wire this to PathPlanner/Choreo's resetPose. */
  public void resetPose(Pose2d pose) {
    poseEstimator.resetPosition(gyro.getRotation2d(), getWheelPositions(), pose);
  }
}