package first.robot;

import first.robot.mechanisms.SwerveDrive;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;

/** 機器人本體：每個機構只在這裡 new 一次，OpMode 透過這個物件取用。 */
@Logged
public class Robot extends OpModeRobot {
  public final SwerveDrive swerveDrive = new SwerveDrive();
  public final PoseEstimator poseEstimator = new PoseEstimator(swerveDrive);
  public final CommandGamepad controller = new CommandGamepad(0); // 操作底盤的手把在 Port 0

  // 存成欄位，Epilogue 才會記錄排程器
  private final Scheduler scheduler = Scheduler.getDefault();

  public Robot() {
    swerveDrive.setDefaultCommand(swerveDrive.idle());
  }

  /** 整個專案只能在這裡呼叫一次 scheduler.run()。底盤的位置由 CTRE 自己更新，這裡不用再算。 */
  @Override
  public void robotPeriodic() {
    scheduler.run();
    Epilogue.update(this);
  }
}
