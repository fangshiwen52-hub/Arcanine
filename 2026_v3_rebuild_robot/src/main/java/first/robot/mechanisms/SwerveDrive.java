package first.robot.mechanisms;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.alerts.AlertableCollection;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.TargetDirectionPerspectiveValue;
import first.robot.constants.DriveConstants;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

/**
 * Swerve 底盤：全專案唯一能控制這八顆馬達的類別。
 *
 * <p>輪子的閉迴路和里程計由 CTRE 的 SwerveDrivetrain 在自己的執行緒裡跑，這裡負責把它包成 v3 的機構和命令。
 *
 * <p>座標是 2027 的新規定：場地中心是原點，+X 朝藍方牆，角度 0 度也朝藍方牆。
 */
public class SwerveDrive implements Mechanism {
  private static final double SIM_PERIOD_SECONDS = 0.004;

  private final SwerveDrivetrain<TalonFX, TalonFX, CANcoder, Pigeon2> swerve =
      new SwerveDrivetrain<>(
          TalonFX::new,
          TalonFX::new,
          CANcoder::new,
          Pigeon2::new,
          DriveConstants.DRIVETRAIN,
          DriveConstants.FRONT_LEFT,
          DriveConstants.FRONT_RIGHT,
          DriveConstants.BACK_LEFT,
          DriveConstants.BACK_RIGHT);

  // Velocity：輪速閉迴路，電池電壓下降時速度仍然一致
  private final SwerveRequest.FieldCentric fieldCentric =
      new SwerveRequest.FieldCentric().withDriveRequestType(DriveRequestType.Velocity);
  private final SwerveRequest.FieldCentricFacingAngle facingAngle =
      new SwerveRequest.FieldCentricFacingAngle()
          .withDriveRequestType(DriveRequestType.Velocity)
          .withHeadingPID(
              DriveConstants.HEADING_KP, DriveConstants.HEADING_KI, DriveConstants.HEADING_KD)
          .withMaxAbsRotationalRate(DriveConstants.MAX_ANGULAR_RATE)
          // 目標角度用場地座標，不隨聯盟翻轉；平移方向仍以操作手視角為準
          .withTargetDirectionPerspective(TargetDirectionPerspectiveValue.RedAlliance);
  private final SwerveRequest.RobotCentric robotCentric =
      new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.Velocity);
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();

  private final AlertableCollection deviceAlerts = new AlertableCollection("Swerve");
  private final HeadingHold headingHold = new HeadingHold();
  private Translation2d limitedVelocity = Translation2d.ZERO; // 加速度限制後的速度，操作手視角
  private boolean hasOperatorForward = false;
  private Notifier simNotifier; // 要留著參考，不然模擬執行緒會被回收
  private double lastSimTime;

  public SwerveDrive() {
    for (var module : swerve.getModules()) {
      deviceAlerts
          .withAlertable(module.getDriveMotor())
          .withAlertable(module.getSteerMotor())
          .withAlertable(module.getEncoder());
    }
    deviceAlerts.withAlertable(swerve.getPigeon());

    setDefaultCommand(idle());
    Scheduler.getDefault().addPeriodic(this::update);
    if (Utils.isSimulation()) {
      startSimulation();
    }
  }

  // ---------------- 命令 ----------------

  /** 預設指令：不出力，馬達用煞車模式停住。覆寫官方的 idle()，因為內建版本只占住機構，不會停馬達。 */
  @Override
  public Command idle() {
    return runRepeatedly(this::stopMotors)
        .withPriority(Command.LOWEST_PRIORITY)
        .named("SwerveDrive.Idle");
  }

  /**
   * 場地座標駕駛，不會自己結束。沒有推轉向搖桿時自動鎖住車頭，直線才不會越開越歪。
   *
   * @param forward 往前（遠離操作手）為正，-1～1
   * @param left 往左為正，-1～1
   * @param rotate 逆時針為正，-1～1
   * @param slow true 時用慢速模式
   */
  public Command driveFieldCentric(
      DoubleSupplier forward, DoubleSupplier left, DoubleSupplier rotate, BooleanSupplier slow) {
    return run(coroutine -> {
          prepareToDrive();
          while (true) {
            double scale = slow.getAsBoolean() ? DriveConstants.SLOW_SCALE : 1.0;
            Translation2d velocity =
                limitAcceleration(
                    DriveInput.translation(forward.getAsDouble(), left.getAsDouble(), scale));
            double rate = DriveInput.rotation(rotate.getAsDouble(), scale);

            Optional<Rotation2d> hold =
                headingHold.update(
                    velocity.getNorm() > 0.05, rate != 0.0, getHeading(), getVelocity().omega);
            if (hold.isPresent()) {
              driveFacingAngle(velocity, hold.get());
            } else {
              swerve.setControl(
                  fieldCentric
                      .withVelocityX(velocity.getX())
                      .withVelocityY(velocity.getY())
                      .withRotationalRate(rate));
            }
            coroutine.yield();
          }
        })
        .whenCanceled(this::stopMotors)
        .named("SwerveDrive.FieldCentric");
  }

  /**
   * 邊移動邊把車頭對準指定角度，不會自己結束。
   *
   * @param heading 場地座標的角度，0 度朝藍方牆
   */
  public Command driveFacing(
      DoubleSupplier forward, DoubleSupplier left, Supplier<Rotation2d> heading) {
    return run(coroutine -> {
          prepareToDrive();
          while (true) {
            Translation2d velocity =
                limitAcceleration(
                    DriveInput.translation(forward.getAsDouble(), left.getAsDouble(), 1.0));
            driveFacingAngle(velocity, heading.get());
            coroutine.yield();
          }
        })
        .whenCanceled(this::stopMotors)
        .named("SwerveDrive.FacingAngle");
  }

  /** 以固定速度朝車子自己的方向移動，不會自己結束。給檢查輪子方向用。單位：公尺/秒、弧度/秒。 */
  public Command driveRobotCentric(double vx, double vy, double omega) {
    return runRepeatedly(
            () ->
                swerve.setControl(
                    robotCentric.withVelocityX(vx).withVelocityY(vy).withRotationalRate(omega)))
        .whenCanceled(this::stopMotors)
        .named("SwerveDrive.RobotCentric");
  }

  /** 四個輪子轉成 X 形，被推時不容易移動。不會自己結束。 */
  public Command brakeX() {
    return runRepeatedly(() -> swerve.setControl(brake))
        .whenCanceled(this::stopMotors)
        .named("SwerveDrive.BrakeX");
  }

  // ---------------- 查詢與定位接口 ----------------

  /** 目前位置。第一階段只靠輪速和陀螺儀，會慢慢累積誤差。 */
  public Pose2d getPose() {
    return swerve.getState().Pose;
  }

  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  /** 目前速度，以車子自己的方向為準。 */
  public ChassisVelocities getVelocity() {
    return swerve.getState().Velocity;
  }

  /** 重設位置，給自動模式開始時使用。 */
  public void resetPose(Pose2d pose) {
    swerve.resetPose(pose);
    headingHold.reset();
  }

  /** 把車頭現在的方向當成「操作手的正前方」。 */
  public void resetForward() {
    swerve.seedFieldCentric();
    headingHold.reset();
  }

  /**
   * 送入視覺位置。第二階段由 {@code PoseEstimator.visionUpdate} 呼叫。
   *
   * @param timestampSeconds 影像拍攝的時間，不是收到的時間
   * @param stdDevs X、Y（公尺）、角度（弧度）的不確定度，越大越不相信
   */
  public void addVisionMeasurement(
      Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    swerve.addVisionMeasurement(pose, timestampSeconds, stdDevs);
  }

  // ---------------- 內部 ----------------

  /** 每圈執行（停用時也會），由排程器呼叫。 */
  private void update() {
    // 聯盟決定操作手的正前方。啟用中不更改，避免開到一半方向突然相反。
    if (!hasOperatorForward || RobotState.isDisabled()) {
      MatchState.getAlliance()
          .ifPresent(
              alliance -> {
                swerve.setOperatorForwardDirection(alliance);
                hasOperatorForward = true;
              });
    }
    if (RobotState.isDisabled()) {
      headingHold.reset(); // 停用時車子可能被搬動，不能記住舊角度
    }

    deviceAlerts.report();
    var state = swerve.getStateCopy();
    Telemetry.log("Drive/State", state, state.getStruct());
    Telemetry.log("Drive/HeadingDegrees", state.Pose.getRotation().getDegrees());
    Telemetry.log("Drive/FailedDaqs", state.FailedDaqs);
    Telemetry.log("Drive/BatteryVoltage", RobotController.getBatteryVoltage());
  }

  /** 從車子現在的實際速度開始限制加速度，接手其他命令時才不會頓一下。 */
  private void prepareToDrive() {
    headingHold.reset();
    var field = getVelocity().toFieldRelative(getHeading());
    limitedVelocity =
        new Translation2d(field.vx, field.vy)
            .rotateBy(swerve.getOperatorForwardDirection().unaryMinus());
  }

  private Translation2d limitAcceleration(Translation2d requested) {
    limitedVelocity =
        MathUtil.slewRateLimit(
            limitedVelocity,
            requested,
            OpModeRobot.DEFAULT_PERIOD,
            DriveConstants.MAX_ACCELERATION);
    return limitedVelocity;
  }

  private void driveFacingAngle(Translation2d velocity, Rotation2d fieldHeading) {
    swerve.setControl(
        facingAngle
            .withVelocityX(velocity.getX())
            .withVelocityY(velocity.getY())
            .withTargetDirection(fieldHeading));
  }

  private void stopMotors() {
    swerve.setControl(idleRequest);
  }

  private void startSimulation() {
    lastSimTime = Utils.getCurrentTimeSeconds();
    simNotifier =
        new Notifier(
            () -> {
              double now = Utils.getCurrentTimeSeconds();
              swerve.updateSimState(now - lastSimTime, RobotController.getBatteryVoltage());
              lastSimTime = now;
            });
    simNotifier.startPeriodic(SIM_PERIOD_SECONDS);
  }
}
