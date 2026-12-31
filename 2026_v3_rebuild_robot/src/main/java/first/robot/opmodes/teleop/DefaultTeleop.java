package first.robot.opmodes.teleop;

import first.robot.Robot;
import first.robot.opmodes.CommandOpMode;
import org.wpilib.command3.Command;
import org.wpilib.opmode.Teleop;

/**
 * 手動模式。
 *
 * <ul>
 *   <li>左搖桿：移動；右搖桿左右：旋轉
 *   <li>按住左肩鍵：慢速
 *   <li>按住 X（左邊的按鈕）：輪子鎖成 X 形
 *   <li>Back：把車頭現在的方向設為正前方（車頭先朝向操作手的正前方再按）
 * </ul>
 */
@Teleop
public class DefaultTeleop extends CommandOpMode {
  public DefaultTeleop(Robot robot) {
    var controller = robot.controller;

    // 搖桿往前、往左都是負值，所以加負號
    setDefaultCommand(
        robot.swerveDrive,
        robot.swerveDrive.driveFieldCentric(
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX(),
            controller.leftBumper()));

    on(controller.faceLeft()).whileTrue(robot.swerveDrive.brakeX());
    on(controller.back())
        .onTrue(
            Command.noRequirements(_ -> robot.swerveDrive.resetForward()).named("ResetForward"));
  }
}
