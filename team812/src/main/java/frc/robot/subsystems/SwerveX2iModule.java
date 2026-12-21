// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.function.Supplier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;
import frc.robot.Constants.RioConstants;

/**
 * WestCoast Products (WCP) Swerve X2i module powered by two CTRE Kraken X60 (TalonFX)
 * motors and an on-axis CTRE CANcoder using Phoenix 6.
 */
public class SwerveX2iModule {
  private static final int kConfigRetryAttempts = 5;
  private static final boolean kUseTorqueCurrentFOC =
      RioConstants.kUsePhoenixPro && RioConstants.kUseTorqueCurrentFOC;

  private final TalonFX m_drivingMotor;
  private final TalonFX m_turningMotor;
  private final CANcoder m_turningEncoder;

  private final StatusSignal<Angle> m_drivePosition;
  private final StatusSignal<AngularVelocity> m_driveVelocity;
  private final StatusSignal<Angle> m_steerPosition;
  private final StatusSignal<AngularVelocity> m_steerVelocity;
  private final StatusSignal<Angle> m_cancoderAbsolutePosition;
  private final StatusSignal<Angle> m_cancoderPosition;
  private final StatusSignal<AngularVelocity> m_cancoderVelocity;

  private final VelocityVoltage m_driveVelocityVoltageRequest =
      new VelocityVoltage(0.0).withEnableFOC(RioConstants.kUsePhoenixPro);
  private final PositionVoltage m_steerPositionVoltageRequest =
      new PositionVoltage(0.0).withEnableFOC(RioConstants.kUsePhoenixPro);
  private final VelocityTorqueCurrentFOC m_driveVelocityTorqueFOCRequest =
      new VelocityTorqueCurrentFOC(0.0);
  private final PositionTorqueCurrentFOC m_steerPositionTorqueFOCRequest =
      new PositionTorqueCurrentFOC(0.0);

  private final Rotation2d m_chassisAngularOffset;
  private final double m_encoderOffsetRotations;
  private final double m_driveInvertSign;
  private final double m_turnInvertSign;
  private final double m_cancoderDirectionSign;
  private final int m_turningEncoderCANId;
  private boolean m_encoderFaultReported = false;

  private SwerveModuleState m_desiredState = new SwerveModuleState();
  private SwerveModuleState m_correctedDesiredState = new SwerveModuleState();

  private final TalonFXSimState m_drivingSimState;
  private final TalonFXSimState m_turningSimState;
  private final CANcoderSimState m_turningEncoderSimState;

  /**
   * Constructs and configures a WCP Swerve X2i module on {@link CANConstants#kSwerveCanBus}.
   *
   * @param drivingCANId CAN ID of the drive Kraken X60 (TalonFX)
   * @param turningCANId CAN ID of the steer Kraken X60 (TalonFX)
   * @param turningEncoderCANId CAN ID of the module CANcoder
   * @param chassisAngularOffsetRadians angular offset of the module relative to the chassis (radians)
   * @param encoderOffsetRotations CANcoder magnet offset (rotations)
   * @param driveInverted drive motor inversion setting
   */
  public SwerveX2iModule(
      int drivingCANId,
      int turningCANId,
      int turningEncoderCANId,
      double chassisAngularOffsetRadians,
      double encoderOffsetRotations,
      InvertedValue driveInverted) {
    m_chassisAngularOffset = Rotation2d.fromRadians(chassisAngularOffsetRadians);
    m_encoderOffsetRotations = encoderOffsetRotations;
    m_turningEncoderCANId = turningEncoderCANId;
    m_driveInvertSign = (driveInverted == InvertedValue.Clockwise_Positive) ? -1.0 : 1.0;
    m_turnInvertSign =
        (DriveConstants.kTurningMotorInverted == InvertedValue.Clockwise_Positive) ? -1.0 : 1.0;
    m_cancoderDirectionSign =
        (DriveConstants.kCancoderSensorDirection == SensorDirectionValue.Clockwise_Positive)
            ? -1.0
            : 1.0;

    m_drivingMotor = new TalonFX(drivingCANId, CANConstants.kSwerveCanBus);
    m_turningMotor = new TalonFX(turningCANId, CANConstants.kSwerveCanBus);
    m_turningEncoder = new CANcoder(turningEncoderCANId, CANConstants.kSwerveCanBus);

    // Configure CANcoder first so remote/fused feedback on the steer TalonFX has valid settings.
    CANcoderConfiguration cancoderConfig = new CANcoderConfiguration();
    cancoderConfig.MagnetSensor.SensorDirection = DriveConstants.kCancoderSensorDirection;
    cancoderConfig.MagnetSensor.MagnetOffset = encoderOffsetRotations;
    cancoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    applyConfigWithRetries(
        "CANcoder " + turningEncoderCANId,
        () -> m_turningEncoder.getConfigurator().apply(cancoderConfig));

    // Configure drive Kraken X60 (TalonFX).
    TalonFXConfiguration driveConfig = new TalonFXConfiguration();
    driveConfig.MotorOutput.Inverted = driveInverted;
    driveConfig.MotorOutput.NeutralMode = ModuleConstants.kDrivingMotorNeutralMode;
    driveConfig.MotorOutput.DutyCycleNeutralDeadband = ModuleConstants.kNeutralDeadband;
    driveConfig.Voltage.PeakForwardVoltage = ModuleConstants.kDrivingPeakVoltage;
    driveConfig.Voltage.PeakReverseVoltage = -ModuleConstants.kDrivingPeakVoltage;
    driveConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod =
        ModuleConstants.kDrivingClosedLoopRampPeriodSeconds;
    driveConfig.ClosedLoopRamps.TorqueClosedLoopRampPeriod =
        ModuleConstants.kDrivingClosedLoopRampPeriodSeconds;
    driveConfig.Feedback.SensorToMechanismRatio = ModuleConstants.kDrivingMotorReduction;
    if (kUseTorqueCurrentFOC) {
      driveConfig.Slot0.kS = ModuleConstants.kDrivingTorqueFOC_S;
      driveConfig.Slot0.kV = ModuleConstants.kDrivingTorqueFOC_V;
      driveConfig.Slot0.kA = ModuleConstants.kDrivingTorqueFOC_A;
      driveConfig.Slot0.kP = ModuleConstants.kDrivingTorqueFOC_P;
      driveConfig.Slot0.kI = ModuleConstants.kDrivingTorqueFOC_I;
      driveConfig.Slot0.kD = ModuleConstants.kDrivingTorqueFOC_D;
    } else {
      driveConfig.Slot0.kS = ModuleConstants.kDrivingS;
      driveConfig.Slot0.kV = ModuleConstants.kDrivingV;
      driveConfig.Slot0.kA = ModuleConstants.kDrivingA;
      driveConfig.Slot0.kP = ModuleConstants.kDrivingP;
      driveConfig.Slot0.kI = ModuleConstants.kDrivingI;
      driveConfig.Slot0.kD = ModuleConstants.kDrivingD;
    }
    driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    driveConfig.CurrentLimits.StatorCurrentLimit = ModuleConstants.kDrivingStatorCurrentLimitAmps;
    driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveConfig.CurrentLimits.SupplyCurrentLimit = ModuleConstants.kDrivingSupplyCurrentLimitAmps;
    driveConfig.CurrentLimits.SupplyCurrentLowerLimit =
        ModuleConstants.kDrivingSupplyCurrentLowerLimitAmps;
    driveConfig.CurrentLimits.SupplyCurrentLowerTime =
        ModuleConstants.kDrivingSupplyCurrentLowerTimeSeconds;
    if (RioConstants.kUsePhoenixPro) {
      driveConfig.TorqueCurrent.PeakForwardTorqueCurrent =
          ModuleConstants.kDrivingPeakTorqueCurrentAmps;
      driveConfig.TorqueCurrent.PeakReverseTorqueCurrent =
          -ModuleConstants.kDrivingPeakTorqueCurrentAmps;
    }
    applyConfigWithRetries(
        "Drive TalonFX " + drivingCANId,
        () -> m_drivingMotor.getConfigurator().apply(driveConfig));

    // Configure steer Kraken X60 (TalonFX).
    TalonFXConfiguration steerConfig = new TalonFXConfiguration();
    steerConfig.MotorOutput.Inverted = DriveConstants.kTurningMotorInverted;
    steerConfig.MotorOutput.NeutralMode = ModuleConstants.kTurningMotorNeutralMode;
    steerConfig.MotorOutput.DutyCycleNeutralDeadband = ModuleConstants.kNeutralDeadband;
    steerConfig.Voltage.PeakForwardVoltage = ModuleConstants.kTurningPeakVoltage;
    steerConfig.Voltage.PeakReverseVoltage = -ModuleConstants.kTurningPeakVoltage;
    steerConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod =
        ModuleConstants.kTurningClosedLoopRampPeriodSeconds;
    steerConfig.ClosedLoopRamps.TorqueClosedLoopRampPeriod =
        ModuleConstants.kTurningClosedLoopRampPeriodSeconds;
    steerConfig.Feedback.FeedbackRemoteSensorID = turningEncoderCANId;
    steerConfig.Feedback.FeedbackSensorSource = RioConstants.kUsePhoenixPro
        ? FeedbackSensorSourceValue.FusedCANcoder
        : FeedbackSensorSourceValue.RemoteCANcoder;
    steerConfig.Feedback.RotorToSensorRatio = ModuleConstants.kTurningMotorReduction;
    steerConfig.Feedback.SensorToMechanismRatio = 1.0;
    steerConfig.ClosedLoopGeneral.ContinuousWrap = true;
    if (kUseTorqueCurrentFOC) {
      steerConfig.Slot0.kS = ModuleConstants.kTurningTorqueFOC_S;
      steerConfig.Slot0.kP = ModuleConstants.kTurningTorqueFOC_P;
      steerConfig.Slot0.kI = ModuleConstants.kTurningTorqueFOC_I;
      steerConfig.Slot0.kD = ModuleConstants.kTurningTorqueFOC_D;
    } else {
      steerConfig.Slot0.kS = ModuleConstants.kTurningS;
      steerConfig.Slot0.kP = ModuleConstants.kTurningP;
      steerConfig.Slot0.kI = ModuleConstants.kTurningI;
      steerConfig.Slot0.kD = ModuleConstants.kTurningD;
    }
    steerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    steerConfig.CurrentLimits.StatorCurrentLimit = ModuleConstants.kTurningStatorCurrentLimitAmps;
    steerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    steerConfig.CurrentLimits.SupplyCurrentLimit = ModuleConstants.kTurningSupplyCurrentLimitAmps;
    steerConfig.CurrentLimits.SupplyCurrentLowerLimit =
        ModuleConstants.kTurningSupplyCurrentLowerLimitAmps;
    steerConfig.CurrentLimits.SupplyCurrentLowerTime =
        ModuleConstants.kTurningSupplyCurrentLowerTimeSeconds;
    if (RioConstants.kUsePhoenixPro) {
      steerConfig.TorqueCurrent.PeakForwardTorqueCurrent =
          ModuleConstants.kTurningPeakTorqueCurrentAmps;
      steerConfig.TorqueCurrent.PeakReverseTorqueCurrent =
          -ModuleConstants.kTurningPeakTorqueCurrentAmps;
    }
    applyConfigWithRetries(
        "Steer TalonFX " + turningCANId,
        () -> m_turningMotor.getConfigurator().apply(steerConfig));

    // Cache status signals.
    m_drivePosition = m_drivingMotor.getPosition();
    m_driveVelocity = m_drivingMotor.getVelocity();
    m_steerPosition = m_turningMotor.getPosition();
    m_steerVelocity = m_turningMotor.getVelocity();
    m_cancoderAbsolutePosition = m_turningEncoder.getAbsolutePosition();
    m_cancoderPosition = m_turningEncoder.getPosition();
    m_cancoderVelocity = m_turningEncoder.getVelocity();

    // Set update frequencies FIRST, then optimize bus utilization to keep roboRIO 2 CAN traffic low
    // while keeping RemoteCANcoder/FusedCANcoder feedback signals active.
    BaseStatusSignal.setUpdateFrequencyForAll(
        RioConstants.kSwerveStatusSignalFrequencyHz,
        m_drivePosition,
        m_driveVelocity,
        m_steerPosition,
        m_steerVelocity,
        m_cancoderAbsolutePosition,
        m_cancoderPosition,
        m_cancoderVelocity);
    ParentDevice.optimizeBusUtilizationForAll(m_drivingMotor, m_turningMotor, m_turningEncoder);

    m_drivingMotor.setPosition(0.0);

    // Initialize simulation handles.
    m_drivingSimState = m_drivingMotor.getSimState();
    m_turningSimState = m_turningMotor.getSimState();
    m_turningEncoderSimState = m_turningEncoder.getSimState();
    if (RobotBase.isSimulation()) {
      m_drivingSimState.setMotorType(TalonFXSimState.MotorType.KrakenX60);
      m_turningSimState.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    }

    refreshSignals();
    Rotation2d initialAngle = getAngle();
    m_desiredState = new SwerveModuleState(0.0, initialAngle);
    m_correctedDesiredState =
        new SwerveModuleState(0.0, initialAngle.plus(m_chassisAngularOffset));
  }

  private static void applyConfigWithRetries(String deviceName, Supplier<StatusCode> applyCall) {
    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int attempt = 1; attempt <= kConfigRetryAttempts; attempt++) {
      status = applyCall.get();
      if (status.isOK()) {
        return;
      }
    }
    DriverStation.reportError(
        "Failed to configure " + deviceName + " after " + kConfigRetryAttempts
            + " attempts: " + status.toString(),
        false);
  }

  /**
   * Returns true if this module's CANcoder is reporting valid data (always true in simulation).
   */
  public boolean isEncoderHealthy() {
    return RobotBase.isSimulation() || m_cancoderAbsolutePosition.getStatus().isOK();
  }

  /** Refreshes all cached Phoenix 6 status signals for this module. */
  public void refreshSignals() {
    BaseStatusSignal.refreshAll(
        m_drivePosition,
        m_driveVelocity,
        m_steerPosition,
        m_steerVelocity,
        m_cancoderAbsolutePosition,
        m_cancoderPosition,
        m_cancoderVelocity);
    boolean healthy = isEncoderHealthy();
    SmartDashboard.putBoolean("Swerve/CANcoder_" + m_turningEncoderCANId + "_OK", healthy);
    if (!healthy && !m_encoderFaultReported) {
      m_encoderFaultReported = true;
      DriverStation.reportWarning(
          "CANcoder " + m_turningEncoderCANId + " offline ("
              + m_cancoderAbsolutePosition.getStatus() + ") - module output disabled for safety.",
          false);
    } else if (healthy) {
      m_encoderFaultReported = false;
    }
  }

  /**
   * Returns the current chassis-relative wheel angle using latency-compensated CANcoder position.
   *
   * @return The current module angle relative to the chassis.
   */
  public Rotation2d getAngle() {
    double angleRotations = BaseStatusSignal.getLatencyCompensatedValueAsDouble(
        m_cancoderAbsolutePosition, m_cancoderVelocity);
    return Rotation2d.fromRotations(angleRotations).minus(m_chassisAngularOffset);
  }

  /**
   * Returns the current state (wheel velocity and angle) of the module.
   *
   * @return The current state of the module.
   */
  public SwerveModuleState getState() {
    double wheelVelocityRps = m_driveVelocity.getValueAsDouble();
    return new SwerveModuleState(
        wheelVelocityRps * ModuleConstants.kWheelCircumferenceMeters,
        getAngle());
  }

  /**
   * Returns the current position (latency-compensated wheel distance and angle) of the module.
   *
   * @return The current position of the module.
   */
  public SwerveModulePosition getPosition() {
    double wheelPositionRotations = BaseStatusSignal.getLatencyCompensatedValueAsDouble(
        m_drivePosition, m_driveVelocity);
    return new SwerveModulePosition(
        wheelPositionRotations * ModuleConstants.kWheelCircumferenceMeters,
        getAngle());
  }

  /**
   * Sets the desired state for the module.
   *
   * @param desiredState Desired state with speed (m/s) and chassis-relative angle.
   */
  public void setDesiredState(SwerveModuleState desiredState) {
    // Safety guard: refuse to drive if setpoint is non-finite or CANcoder is disconnected on a real robot.
    if (desiredState == null
        || desiredState.angle == null
        || !Double.isFinite(desiredState.speedMetersPerSecond)
        || !Double.isFinite(desiredState.angle.getRadians())
        || !isEncoderHealthy()) {
      stop();
      return;
    }

    Rotation2d currentAngle = getAngle().plus(m_chassisAngularOffset);
    SwerveModuleState correctedDesiredState = new SwerveModuleState(
        desiredState.speedMetersPerSecond,
        desiredState.angle.plus(m_chassisAngularOffset));

    // Optimize the reference state to avoid spinning further than 90 degrees, then scale drive speed
    // by the cosine of the heading error to reduce scrub during rapid direction changes.
    correctedDesiredState.optimize(currentAngle);
    correctedDesiredState.cosineScale(currentAngle);

    double desiredAngleRotations = correctedDesiredState.angle.getRotations();
    double desiredWheelRps = MathUtil.clamp(
        correctedDesiredState.speedMetersPerSecond / ModuleConstants.kWheelCircumferenceMeters,
        -ModuleConstants.kDriveWheelFreeSpeedRps,
        ModuleConstants.kDriveWheelFreeSpeedRps);

    // Always command steer position so setX() and wheelsStraightAhead() work at 0 m/s.
    if (kUseTorqueCurrentFOC) {
      m_turningMotor.setControl(
          m_steerPositionTorqueFOCRequest.withPosition(desiredAngleRotations));
      m_drivingMotor.setControl(
          m_driveVelocityTorqueFOCRequest.withVelocity(desiredWheelRps));
    } else {
      m_turningMotor.setControl(
          m_steerPositionVoltageRequest.withPosition(desiredAngleRotations));
      m_drivingMotor.setControl(
          m_driveVelocityVoltageRequest.withVelocity(desiredWheelRps));
    }

    m_correctedDesiredState = correctedDesiredState;
    m_desiredState = desiredState;
  }

  /** Zeroes the drive encoder position. */
  public void resetEncoders() {
    m_drivingMotor.setPosition(0.0);
  }

  /** No-op: absolute CANcoder orientation is maintained via its magnet offset. */
  public void zeroOrientation() {}

  /** Commands zero speed while holding the module's last desired steering angle. */
  public void quiesce() {
    setDesiredState(new SwerveModuleState(0.0, m_desiredState.angle));
  }

  /**
   * Syncs the stored desired angle to the module's current physical CANcoder angle.
   * Prevents wheels from snapping unexpectedly when re-enabling after being moved while disabled.
   */
  public void syncDesiredAngleToCurrent() {
    if (!isEncoderHealthy()) {
      return;
    }
    Rotation2d current = getAngle();
    m_desiredState = new SwerveModuleState(0.0, current);
    m_correctedDesiredState = new SwerveModuleState(0.0, current.plus(m_chassisAngularOffset));
  }

  /** Returns the last desired state commanded to this module. */
  public SwerveModuleState getDesiredState() {
    return m_desiredState;
  }

  /** Stops both the driving and turning motors. */
  public void stop() {
    m_drivingMotor.stopMotor();
    m_turningMotor.stopMotor();
  }

  /**
   * Advances simplified kinematic simulation state for the TalonFX motors and CANcoder.
   *
   * @param timestep Simulation loop period in seconds.
   */
  public void pseudoSimulationPeriodic(double timestep) {
    double batteryVoltage = RobotController.getBatteryVoltage();
    m_drivingSimState.setSupplyVoltage(batteryVoltage);
    m_turningSimState.setSupplyVoltage(batteryVoltage);
    m_turningEncoderSimState.setSupplyVoltage(batteryVoltage);

    double wheelRps =
        m_correctedDesiredState.speedMetersPerSecond / ModuleConstants.kWheelCircumferenceMeters;
    double driveRotorRps = wheelRps * ModuleConstants.kDrivingMotorReduction * m_driveInvertSign;
    m_drivingSimState.addRotorPosition(driveRotorRps * timestep);
    m_drivingSimState.setRotorVelocity(driveRotorRps);

    double steerAngleRotations = m_correctedDesiredState.angle.getRotations();
    double rawCancoderRotations =
        m_cancoderDirectionSign * (steerAngleRotations - m_encoderOffsetRotations);
    m_turningEncoderSimState.setRawPosition(rawCancoderRotations);
    m_turningEncoderSimState.setVelocity(0.0);
    m_turningSimState.setRawRotorPosition(
        steerAngleRotations * ModuleConstants.kTurningMotorReduction * m_turnInvertSign);
    m_turningSimState.setRotorVelocity(0.0);
  }
}
