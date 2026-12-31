package first.robot.mechanisms;

import first.robot.constants.DriveConstants;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;

/** 把搖桿數值（-1～1）換算成速度。只有數學，不碰硬體，所以可以單獨測試。 */
final class DriveInput {
  private DriveInput() {}

  /**
   * 平移：死區和平方曲線都用「推桿的總長度」計算，不是 X、Y 分開算，所以斜著推時方向不會被吸到正前方，斜向也不會比直走快。
   *
   * @return 速度（公尺/秒），X 往前、Y 往左
   */
  static Translation2d translation(double x, double y, double scale) {
    double length = Math.hypot(x, y);
    double shaped = MathUtil.applyDeadband(Math.min(length, 1.0), DriveConstants.DEADBAND);
    if (shaped == 0.0) {
      return Translation2d.ZERO;
    }
    return new Translation2d(x, y)
        .times(shaped * shaped * DriveConstants.MAX_SPEED * scale / length);
  }

  /**
   * @return 轉速（弧度/秒），逆時針為正
   */
  static double rotation(double input, double scale) {
    double shaped =
        MathUtil.applyDeadband(Math.clamp(input, -1.0, 1.0), DriveConstants.DEADBAND);
    return Math.copySign(shaped * shaped, shaped) * DriveConstants.MAX_ANGULAR_RATE * scale;
  }
}
