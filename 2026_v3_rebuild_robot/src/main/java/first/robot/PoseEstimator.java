package first.robot;

import first.robot.mechanisms.SwerveDrive;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.shape.Rectangle2d;

/**
 * 查詢與修正機器人的位置。
 *
 * <p>位置由 CTRE 在底盤裡計算，這裡只是統一的入口，不另外算一份，避免出現兩個不同的位置。
 */
@Logged
public class PoseEstimator {
  private final SwerveDrive swerveDrive;

  public PoseEstimator(SwerveDrive swerveDrive) {
    this.swerveDrive = swerveDrive;
  }

  /** 第二階段的 Limelight 從這裡送入位置。參數說明見 {@link SwerveDrive#addVisionMeasurement}。 */
  public void visionUpdate(Pose2d estimatedPose, double timestamp, Matrix<N3, N1> stdDevs) {
    swerveDrive.addVisionMeasurement(estimatedPose, timestamp, stdDevs);
  }

  public Pose2d getEstimatedPose() {
    return swerveDrive.getPose();
  }

  /** 機器人中心是否在指定的長方形區域內。 */
  public boolean inZone(Rectangle2d bounds) {
    return bounds.contains(getEstimatedPose().getTranslation());
  }
}
