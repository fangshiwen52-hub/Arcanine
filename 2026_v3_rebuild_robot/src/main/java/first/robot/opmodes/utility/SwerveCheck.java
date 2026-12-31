package first.robot.opmodes.utility;

import first.robot.Robot;
import first.robot.opmodes.CommandOpMode;
import org.wpilib.opmode.Utility;

/**
 * 檢查四個輪子的方向，第一次上機先架高輪子用這個模式。按住才會動，方向以車子自己為準。
 *
 * <ul>
 *   <li>十字鍵上、下、左、右：往那個方向慢速前進，四個輪子應該平行且同方向轉
 *   <li>右肩鍵：逆時針旋轉，左肩鍵：順時針旋轉
 * </ul>
 */
@Utility(name = "Swerve Check")
public class SwerveCheck extends CommandOpMode {
  private static final double SPEED = 0.5; // 公尺/秒
  private static final double RATE = 1.0; // 弧度/秒

  public SwerveCheck(Robot robot) {
    var driver = robot.controller;
    var drive = robot.swerveDrive;
    on(driver.dpadUp()).whileTrue(drive.driveRobotCentric(SPEED, 0, 0));
    on(driver.dpadDown()).whileTrue(drive.driveRobotCentric(-SPEED, 0, 0));
    on(driver.dpadLeft()).whileTrue(drive.driveRobotCentric(0, SPEED, 0));
    on(driver.dpadRight()).whileTrue(drive.driveRobotCentric(0, -SPEED, 0));
    on(driver.rightBumper()).whileTrue(drive.driveRobotCentric(0, 0, RATE));
    on(driver.leftBumper()).whileTrue(drive.driveRobotCentric(0, 0, -RATE));
  }
}
