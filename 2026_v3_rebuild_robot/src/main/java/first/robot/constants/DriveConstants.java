package first.robot.constants;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants.PigeonArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import org.wpilib.hardware.bus.CANPort;

/**
 * 底盤的所有數字。硬體數據（CAN ID、offset、齒輪比、增益、限流）沿用 2026 機器人的機構數據；標「可調」的是新的駕駛手感參數。
 */
public final class DriveConstants {
  private DriveConstants() {}

  /** swerve 接在 Systemcore 的哪個 CAN 埠。13 個 swerve 裝置必須都在同一個埠；換埠只改這一行。 */
  public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_S0);

  // ---- 駕駛手感（可調） ----

  /** 手動最高速度（公尺/秒）。12 V 理論極速是 5.12，留一點電壓餘裕，速度閉迴路才控得住四個輪子。 */
  public static final double MAX_SPEED = 4.25;

  /** 手動最高轉速（弧度/秒），沿用 2026 的每秒 1 圈。 */
  public static final double MAX_ANGULAR_RATE = 2.0 * Math.PI;

  /** 平移的最大加速度（公尺/秒²），沿用 2026 自動路徑的 8.0。會翻、打滑或電壓掉太多就調小。 */
  public static final double MAX_ACCELERATION = 8.0;

  /** 慢速模式的比例。 */
  public static final double SLOW_SCALE = 0.35;

  public static final double DEADBAND = 0.1;

  /** 車頭鎖定的 PID，沿用 2026 SwerveWithAim 的數值。左右抖動就先降 kP。 */
  public static final double HEADING_KP = 12.0;

  public static final double HEADING_KI = 0.0;
  public static final double HEADING_KD = 0.3;

  // ---- 以下是硬體數據 ----

  private static final Slot0Configs STEER_GAINS =
      new Slot0Configs()
          .withKP(100)
          .withKI(0)
          .withKD(0.5)
          .withKS(0.1)
          .withKV(2.49)
          .withKA(0)
          .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
  private static final Slot0Configs DRIVE_GAINS =
      new Slot0Configs().withKP(0.1).withKI(0).withKD(0).withKS(0).withKV(0.124);

  // 驅動馬達的 stator 上限由 SLIP_CURRENT 設定。supply 上限沒有另外設定，會使用 Phoenix 6 的出廠預設值。
  private static final double SLIP_CURRENT_AMPS = 120;
  private static final TalonFXConfiguration DRIVE_CONFIGS = new TalonFXConfiguration();
  private static final TalonFXConfiguration STEER_CONFIGS =
      new TalonFXConfiguration()
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  .withStatorCurrentLimit(Amps.of(60))
                  .withStatorCurrentLimitEnable(true));

  private static final boolean INVERT_LEFT_SIDE = false;
  private static final boolean INVERT_RIGHT_SIDE = true;
  private static final double MODULE_OFFSET_INCHES = 10.875; // 車中心到輪子的前後、左右距離

  public static final SwerveDrivetrainConstants<Pigeon2Configuration> DRIVETRAIN =
      new SwerveDrivetrainConstants<Pigeon2Configuration>()
          .withNetwork(CAN_BUS)
          .withPigeonType(PigeonArrangement.Pigeon2)
          .withPigeonId(51);

  private static final SwerveModuleConstantsFactory<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      MODULE_FACTORY =
          new SwerveModuleConstantsFactory<
                  TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
              .withDriveMotorGearRatio(6.026785714285714)
              .withSteerMotorGearRatio(26.09090909090909)
              .withCouplingGearRatio(3.857142857142857)
              .withWheelRadius(Inches.of(2.0))
              .withSteerMotorGains(STEER_GAINS)
              .withDriveMotorGains(DRIVE_GAINS)
              .withSteerMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
              .withDriveMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
              .withSlipCurrent(Amps.of(SLIP_CURRENT_AMPS))
              .withSpeedAt12Volts(MetersPerSecond.of(5.12))
              .withDriveMotorType(DriveMotorArrangement.TalonFX_Integrated_KrakenX60)
              .withSteerMotorType(SteerMotorArrangement.TalonFX_Integrated_KrakenX60)
              // 沒有 Phoenix Pro 授權時，會自動退回 RemoteCANcoder，程式不用改
              .withFeedbackSource(SteerFeedbackType.FusedCANcoder)
              .withDriveMotorInitialConfigs(DRIVE_CONFIGS)
              .withSteerMotorInitialConfigs(STEER_CONFIGS)
              .withEncoderInitialConfigs(new CANcoderConfiguration())
              // 以下四個只有模擬會用到
              .withSteerInertia(KilogramSquareMeters.of(0.01))
              .withDriveInertia(KilogramSquareMeters.of(0.01))
              .withSteerFrictionVoltage(Volts.of(0.2))
              .withDriveFrictionVoltage(Volts.of(0.2));

  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FRONT_LEFT = module(2, 1, 0, -0.484375, true, true);
  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FRONT_RIGHT = module(32, 31, 30, 0.077392578125, true, false);
  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BACK_LEFT = module(12, 11, 10, -0.35888671875, false, true);
  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BACK_RIGHT = module(22, 21, 20, -0.286865234375, false, false);

  private static SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      module(
          int steerId,
          int driveId,
          int encoderId,
          double offsetRotations,
          boolean front,
          boolean left) {
    return MODULE_FACTORY.createModuleConstants(
        steerId,
        driveId,
        encoderId,
        Rotations.of(offsetRotations),
        Inches.of(front ? MODULE_OFFSET_INCHES : -MODULE_OFFSET_INCHES),
        Inches.of(left ? MODULE_OFFSET_INCHES : -MODULE_OFFSET_INCHES),
        left ? INVERT_LEFT_SIDE : INVERT_RIGHT_SIDE,
        false, // 轉向馬達反轉
        false); // CANcoder 反轉
  }
}
