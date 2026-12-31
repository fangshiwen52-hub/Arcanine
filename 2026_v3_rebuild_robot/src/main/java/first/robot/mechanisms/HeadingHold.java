package first.robot.mechanisms;

import java.util.Optional;
import org.wpilib.math.geometry.Rotation2d;

/** 決定「現在要不要鎖車頭、鎖在哪個角度」。只有邏輯，不碰硬體，所以可以單獨測試。 */
final class HeadingHold {
  /** 車子真的停止旋轉（弧度/秒）才記住角度，不然放開搖桿後會被拉回去。 */
  private static final double SETTLED_RATE = 0.35;

  /** 重設後先等幾圈，讓里程計執行緒更新到新的角度。 */
  private static final int RESET_WAIT_LOOPS = 5;

  private Optional<Rotation2d> target = Optional.empty();
  private int waitLoops = 0;

  /** 忘記鎖定的角度。停用、重設車頭或座標時都要呼叫，否則會突然轉回舊角度。 */
  void reset() {
    target = Optional.empty();
    waitLoops = RESET_WAIT_LOOPS;
  }

  /**
   * 每圈呼叫一次。
   *
   * @return 要鎖定的角度；空的代表這一圈不鎖，照搖桿轉
   */
  Optional<Rotation2d> update(
      boolean translating, boolean rotating, Rotation2d heading, double measuredRate) {
    if (waitLoops > 0) {
      waitLoops--;
      return Optional.empty();
    }
    if (rotating || !translating) {
      target = Optional.empty(); // 原地不動時不鎖，避免停著的時候輪子一直微微抖動
    } else if (target.isEmpty() && Math.abs(measuredRate) < SETTLED_RATE) {
      target = Optional.of(heading);
    }
    return target;
  }
}
