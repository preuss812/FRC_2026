// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.studica.frc.AHRS.NavXComType;

import choreo.trajectory.SwerveSample;
import edu.preuss.sensors.AHRSInvertable;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;
import frc.robot.Constants.RioConstants;
import frc.robot.RobotContainer;
import frc.robot.Utilities;
import frc.utils.DrivingConfig;
import frc.utils.HeadingHold;
import frc.utils.ModifiedSlewRateLimiter;


public class DriveSubsystemSRX extends SubsystemBase {
  private static final double kLoopPeriodSeconds = 0.02; // 50 Hz TimedRobot loop period

  // Create SwerveX2iModules (WCP Swerve X2i + Kraken X60 + CANcoder)
  private final SwerveX2iModule m_frontLeft = new SwerveX2iModule(
      DriveConstants.kFrontLeftDrivingCanId,
      DriveConstants.kFrontLeftTurningCanId,
      DriveConstants.kFrontLeftTurningEncoderCanId,
      DriveConstants.kFrontLeftChassisAngularOffset,
      DriveConstants.kFrontLeftEncoderOffsetRotations,
      DriveConstants.kFrontLeftDriveInverted);

  private final SwerveX2iModule m_frontRight = new SwerveX2iModule(
      DriveConstants.kFrontRightDrivingCanId,
      DriveConstants.kFrontRightTurningCanId,
      DriveConstants.kFrontRightTurningEncoderCanId,
      DriveConstants.kFrontRightChassisAngularOffset,
      DriveConstants.kFrontRightEncoderOffsetRotations,
      DriveConstants.kFrontRightDriveInverted);

  private final SwerveX2iModule m_rearLeft = new SwerveX2iModule(
      DriveConstants.kRearLeftDrivingCanId,
      DriveConstants.kRearLeftTurningCanId,
      DriveConstants.kRearLeftTurningEncoderCanId,
      DriveConstants.kBackLeftChassisAngularOffset,
      DriveConstants.kRearLeftEncoderOffsetRotations,
      DriveConstants.kRearLeftDriveInverted);

  private final SwerveX2iModule m_rearRight = new SwerveX2iModule(
      DriveConstants.kRearRightDrivingCanId,
      DriveConstants.kRearRightTurningCanId,
      DriveConstants.kRearRightTurningEncoderCanId,
      DriveConstants.kBackRightChassisAngularOffset,
      DriveConstants.kRearRightEncoderOffsetRotations,
      DriveConstants.kRearRightDriveInverted);

  // The gyro sensor (null when RioConstants.kUseGyro is false for offseason drive-base testing)
  public final AHRSInvertable m_gyro = RioConstants.kUseGyro
      ? new AHRSInvertable(NavXComType.kUSB1).setInverted(true)
      : null;
  private double m_noGyroHeadingDegrees = 0.0;
  // Ignores short USB dropouts so the driving frame does not flip back and forth.
  private final Debouncer m_gyroConnectedDebouncer = new Debouncer(0.25, Debouncer.DebounceType.kBoth);
  private boolean m_gyroConnected = false;

  private final HeadingHold m_headingHold = new HeadingHold(
      DriveConstants.kHeadingHoldP,
      DriveConstants.kHeadingHoldMaxOmega,
      DriveConstants.kHeadingHoldDeadbandRad,
      DriveConstants.kHeadingHoldSettledRate,
      DriveConstants.kHeadingHoldGiveUpErrorRad);

  private SwerveModuleState[] m_statesMeasured =
  new SwerveModuleState[] {
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState()
  };

  private SwerveModuleState[] m_statesRequested = m_statesMeasured;

  @SuppressWarnings("unused")
  private ChassisSpeeds m_speedsMeasured = new ChassisSpeeds();

  // Slew rate filter variables for controlling lateral acceleration. These always describe the motion
  // that was last commanded (as a fraction of the current max speeds), whichever drive method was used.
  private double m_currentRotation = 0.0;
  private double m_currentXSpeed = 0.0;
  private double m_currentYSpeed = 0.0;
  private boolean m_currentIsFieldRelative = false; // frame of m_currentXSpeed / m_currentYSpeed

  private double m_magIncreaseRateLimit = DriveConstants.kMagnitudeIncreaseSlewRate;
  private double m_magDecreaseRateLimit = DriveConstants.kMagnitudeDecreaseSlewRate;
  private ModifiedSlewRateLimiter m_rotLimiter;

  // Odometry class for tracking robot pose
  SwerveDriveOdometry m_odometry = new SwerveDriveOdometry(
      DriveConstants.kDriveKinematics,
      getRotation(),
      new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_rearLeft.getPosition(),
          m_rearRight.getPosition()
      });

  private ChassisSpeeds m_robotCentricChassisSpeeds = new ChassisSpeeds();

  /** Driving modes, in the order {@link #cycleDrivingMode} steps through them. */
  public enum DrivingMode {
    SPEED,
    FULL_SPEED,
    AGILE,
    PRECISION
  }
  // Default driving mode and associated constants to SPEED mode.
  private DrivingMode drivingMode;
  private double maxSpeedMetersPerSecond;
  private double maxAngularSpeed;
  public DrivingConfig defaultAutoConfig;
  public DrivingConfig debugAutoConfig;
  public DrivingConfig circleAutoConfig;
  public DrivingConfig aggressiveAutoConfig;


  private final boolean debug = false;

  /** Creates a new DriveSubsystemSRXSRX. */
  public DriveSubsystemSRX() {
    setDrivingMode(DrivingMode.SPEED); // Default driving mode is speed mode.

    // set up some known-good PID configurations for automatic and semi-automatic driving.
    defaultAutoConfig = new DrivingConfig()
    .setMaxThrottle(1)
    .setMaxRotation(1)
    .setLinearP(0.25)
    .setLinearIZone(Units.inchesToMeters(4.0))
    .setLinearTolerance(Units.inchesToMeters(2.0))
    .setAngularP(0.5)
    .setAngularIZone(Units.degreesToRadians(10.0))
    .setAngularTolerance(Units.degreesToRadians(2.0));

    debugAutoConfig = new DrivingConfig()
      .setMaxThrottle(0.2)
      .setMaxRotation(0.2)
      .setLinearP(0.1)
      .setLinearIZone(Units.inchesToMeters(4.0))
      .setLinearTolerance(Units.inchesToMeters(2.0))
      .setAngularP(0.5)
      .setAngularIZone(Units.degreesToRadians(10.0))
      .setAngularTolerance(Units.degreesToRadians(2.0));

  circleAutoConfig = new DrivingConfig()
    .setMaxThrottle(0.8)
    .setMaxRotation(0.8)
    .setLinearP(1.00)
    .setLinearIZone(Units.inchesToMeters(4.0))
    .setLinearTolerance(Units.inchesToMeters(0.0))
    .setAngularP(0.5)
    .setAngularIZone(Units.degreesToRadians(10.0))
    .setAngularTolerance(Units.degreesToRadians(2.0));
  
  aggressiveAutoConfig = new DrivingConfig()
    .setMaxThrottle(1.0)
    .setMaxRotation(1.0)
    .setLinearP(0.40)
    .setLinearIZone(Units.inchesToMeters(4.0))
    .setLinearTolerance(Units.inchesToMeters(2.0))
    .setAngularP(2.0)
    .setAngularD(0.16)
    .setAngularIZone(Units.degreesToRadians(2.0))
    .setAngularTolerance(Units.degreesToRadians(2.0));
    // TODO Do we need to reset the gyro here?
  }
// TODO: This seems redundant to the code below in periodic.  Perhaps should refactor.
  public SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
        };
  }

  @Override
  public void periodic() {
    // Refresh cached Phoenix 6 status signals before reading module positions for odometry.
    m_frontLeft.refreshSignals();
    m_frontRight.refreshSignals();
    m_rearLeft.refreshSignals();
    m_rearRight.refreshSignals();

    if (m_gyro != null) {
      m_gyroConnected = m_gyroConnectedDebouncer.calculate(m_gyro.isConnected());
      SmartDashboard.putBoolean("Gyro Connected", m_gyroConnected);
    }

    // Update the odometry in the periodic block
    if (debug) {
      SmartDashboard.putNumber("gyro_angle", getHeading());
      Utilities.toSmartDashboard("DriveTrain", this.getPose()); 
      SmartDashboard.putNumber("Robot X", this.getPose().getX()); 
      SmartDashboard.putNumber("Robot Y", this.getPose().getY()); 
    }

    m_odometry.update(
        getRotation(),
        new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
        });
  }

  /**
   * Returns the currently-estimated pose of the robot.
   *
   * @return The pose.
   */
  public Pose2d getPose() {
    return m_odometry.getPoseMeters();
  }

  /**
   * Resets the odometry to the specified pose.
   *
   * @param pose The pose to which to set the odometry.
   */
  public void resetOdometry(Pose2d pose) {
    m_odometry.resetPosition(
        getRotation(),
        new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
        },
        pose);
  }
  /**
   * Method to drive the robottaking into account the alliance color.
   * The drive subsystem and swerve module are using the blue alliance field coordinate system.
   * That means that possitive x is moving away from the blue alliance wall and driver station.
   * When we are the red alliance we want the robot to move away from the red alliance wall and driver station.
   * This method will rotate the joystick inputs 180 degrees if we are in the red alliance.
   * @param xSpeed - the x joystick input -1.0..1.0
   * @param ySpeed - the y joystick input -1.0..1.0
   * @param rot    - the rotation joystick input -1.0..1.0
   * @param fieldRelative - true/false if the x and y coordinates are relative to the field (true) or relative to the robot (false)
   * @param rateLimit - true/false if the slew rate limiting is enabled.
   */
  public void allianceRelativeDrive(double xSpeed, double ySpeed, double rot, boolean fieldRelative, boolean rateLimit) {
      if (!isGyroHealthy()) {
        // Without a working gyro, drive robot-relative without Red-alliance axis inversion.
        drive(xSpeed, ySpeed, rot, false, rateLimit);
        return;
      }

      if (AllianceConfigurationSubsystem.isBlueAlliance())
        drive(xSpeed, ySpeed, rot, fieldRelative, rateLimit); // The coordinates are fine if the 
      else
        drive(-xSpeed, -ySpeed, rot, fieldRelative, rateLimit); // Rotate the joystick inputs 180 degrees if we are on the Red Alliance.
  }

  /**
   * Driver (stick) driving: same as {@link #allianceRelativeDrive} with rate limiting, plus heading
   * hold, which keeps the robot from slowly turning while translating with the turn stick centered.
   * Heading hold needs a working gyro; without one this is identical to allianceRelativeDrive.
   */
  public void teleopDrive(double xSpeed, double ySpeed, double rot) {
    boolean gyroHealthy = isGyroHealthy();
    double sign = (gyroHealthy && !AllianceConfigurationSubsystem.isBlueAlliance()) ? -1.0 : 1.0;
    updateCommandedSpeeds(sign * xSpeed, sign * ySpeed, rot, gyroHealthy, true);

    boolean translating = Math.hypot(m_currentXSpeed, m_currentYSpeed) * maxSpeedMetersPerSecond
        > DriveConstants.kHeadingHoldMinSpeedMps;
    boolean turning = rot != 0.0 || m_currentRotation != 0.0;
    double holdOmega = m_headingHold.calculate(
        getRotation().getRadians(), gyroHealthy && translating && !turning, kLoopPeriodSeconds);

    driveAtCommandedSpeeds(holdOmega, gyroHealthy);
  }

  /** Forgets the held heading; call when the driver takes over from another command. */
  public void resetHeadingHold() {
    m_headingHold.reset();
  }

  /** True when a gyro is configured and is actually talking to us. */
  public boolean isGyroHealthy() {
    return m_gyro != null && (m_gyroConnected || RobotBase.isSimulation());
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xSpeed        Speed of the robot in the x direction (forward).
   * @param ySpeed        Speed of the robot in the y direction (sideways).
   * @param rot           Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y speeds are relative to the
   *                      field.  Only true is tested.
   * @param rateLimit     Whether to enable rate limiting for smoother control. True is recommended.
   */
  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative, boolean rateLimit) {
    updateCommandedSpeeds(xSpeed, ySpeed, rot, fieldRelative, rateLimit);
    driveAtCommandedSpeeds(0.0, fieldRelative);
  }

  /** Moves the stored normalized speeds toward the request, applying the slew limits if asked. */
  private void updateCommandedSpeeds(
      double xSpeed, double ySpeed, double rot, boolean fieldRelative, boolean rateLimit) {
    // Sanitize non-finite inputs and clamp joystick vector magnitude to 1.0 (prevents 1.414x diagonal overspeed).
    double safeX = Double.isFinite(xSpeed) ? xSpeed : 0.0;
    double safeY = Double.isFinite(ySpeed) ? ySpeed : 0.0;
    double safeRot = Double.isFinite(rot) ? MathUtil.clamp(rot, -1.0, 1.0) : 0.0;
    double requestedMag = Math.hypot(safeX, safeY);
    if (requestedMag > 1.0) {
      safeX /= requestedMag;
      safeY /= requestedMag;
      requestedMag = 1.0;
    }
    alignCommandedFrame(fieldRelative);

    if (rateLimit) {
      // Vector (Euclidean) translation slew-rate limiting keeps diagonal acceleration straight
      // instead of bending X and Y independently.
      double currentMag = Math.hypot(m_currentXSpeed, m_currentYSpeed);
      double dx = safeX - m_currentXSpeed;
      double dy = safeY - m_currentYSpeed;
      double deltaMag = Math.hypot(dx, dy);
      // Brake at the braking rate whenever the change opposes the current motion. Comparing magnitudes
      // alone made slamming the stick into reverse stop slower than just letting go.
      boolean braking = requestedMag <= currentMag
          || dx * m_currentXSpeed + dy * m_currentYSpeed < 0.0;
      double activeRateLimit = braking ? m_magDecreaseRateLimit : m_magIncreaseRateLimit;
      double maxStep = activeRateLimit * kLoopPeriodSeconds;

      if (deltaMag > maxStep && deltaMag > 1e-9) {
        double scale = maxStep / deltaMag;
        m_currentXSpeed += dx * scale;
        m_currentYSpeed += dy * scale;
      } else {
        m_currentXSpeed = safeX;
        m_currentYSpeed = safeY;
      }
      m_currentRotation = m_rotLimiter.calculate(safeRot);
    } else {
      // Direct pass-through without slew rate limiting.
      m_currentXSpeed = safeX;
      m_currentYSpeed = safeY;
      m_currentRotation = safeRot;
      m_rotLimiter.reset(safeRot); // otherwise the next rate-limited call resumes from an old turn rate
    }
  }

  /** Sends the stored normalized speeds, plus an optional extra rotation (rad/s), to the modules. */
  private void driveAtCommandedSpeeds(double extraOmega, boolean fieldRelative) {
    // Convert the commanded speeds into the correct units (meters/sec and radians/sec) for the drivetrain
    double xSpeedDelivered = m_currentXSpeed * maxSpeedMetersPerSecond;
    double ySpeedDelivered = m_currentYSpeed * maxSpeedMetersPerSecond;
    double rotDelivered = m_currentRotation * maxAngularSpeed + extraOmega;

    // Just after switching to a slower mode the robot is still slowing down from a higher speed, so let the
    // wheel speed cap follow it down instead of chopping the speed in a single loop.
    double wheelSpeedLimit =
        Math.max(maxSpeedMetersPerSecond, Math.hypot(xSpeedDelivered, ySpeedDelivered));
    driveChassis(xSpeedDelivered, ySpeedDelivered, rotDelivered, fieldRelative, wheelSpeedLimit);
  }

  /** Re-expresses the stored translation when switching between robot- and field-relative driving. */
  private void alignCommandedFrame(boolean fieldRelative) {
    boolean useFieldRelative = fieldRelative && RioConstants.kUseGyro;
    if (useFieldRelative != m_currentIsFieldRelative) {
      Rotation2d heading = getRotation();
      Translation2d current = new Translation2d(m_currentXSpeed, m_currentYSpeed)
          .rotateBy(useFieldRelative ? heading : heading.unaryMinus());
      m_currentXSpeed = current.getX();
      m_currentYSpeed = current.getY();
      m_currentIsFieldRelative = useFieldRelative;
    }
  }

  /*
   * Drive the robot using meters per second and radians per second.
   */
  public void drive(double vxMetersPerSec, double vyMetersPerSec, double omegaRadiansPerSec, boolean fieldRelative) {
    if (!Double.isFinite(vxMetersPerSec)
        || !Double.isFinite(vyMetersPerSec)
        || !Double.isFinite(omegaRadiansPerSec)) {
      stop();
      return;
    }

    // Remember what was commanded so stick driving resumes from it instead of from a stale speed.
    m_currentXSpeed = vxMetersPerSec / maxSpeedMetersPerSecond;
    m_currentYSpeed = vyMetersPerSec / maxSpeedMetersPerSecond;
    m_currentRotation = omegaRadiansPerSec / maxAngularSpeed;
    m_currentIsFieldRelative = fieldRelative && RioConstants.kUseGyro;
    m_rotLimiter.reset(m_currentRotation);

    driveChassis(vxMetersPerSec, vyMetersPerSec, omegaRadiansPerSec, fieldRelative, maxSpeedMetersPerSecond);
  }

  private void driveChassis(
      double vxMetersPerSec,
      double vyMetersPerSec,
      double omegaRadiansPerSec,
      boolean fieldRelative,
      double wheelSpeedLimit) {
    // When zero motion is commanded, hold the wheels calmly at their current angles (no sudden snap to 0 deg).
    if (Math.abs(vxMetersPerSec) < 1e-4
        && Math.abs(vyMetersPerSec) < 1e-4
        && Math.abs(omegaRadiansPerSec) < 1e-4) {
      m_robotCentricChassisSpeeds = new ChassisSpeeds();
      quiesce();
      return;
    }

    boolean useFieldRelative = fieldRelative && RioConstants.kUseGyro;

    // Calculate the Chassis Speeds and discretize over the 20 ms loop to eliminate second-order
    // path skew when translating and rotating simultaneously.
    ChassisSpeeds chassisSpeeds = useFieldRelative
      ? ChassisSpeeds.fromFieldRelativeSpeeds(
        vxMetersPerSec
        ,vyMetersPerSec
        ,omegaRadiansPerSec
        ,getRotation())
      : new ChassisSpeeds(vxMetersPerSec, vyMetersPerSec, omegaRadiansPerSec);
    chassisSpeeds = ChassisSpeeds.discretize(chassisSpeeds, kLoopPeriodSeconds);

    if (debug) {
      SmartDashboard.putNumber("ChassisSpeeds vx", chassisSpeeds.vxMetersPerSecond);
      SmartDashboard.putNumber("ChassisSpeeds vy", chassisSpeeds.vyMetersPerSecond);
      SmartDashboard.putNumber("ChassisSpeeds or", chassisSpeeds.omegaRadiansPerSecond);
    }

    // Calculate the swerve module states from the chassis speeds
    var swerveModuleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(chassisSpeeds);
        
    // Remember the latest chassis speeds to support simulation.
    m_robotCentricChassisSpeeds = chassisSpeeds;
      
    // Enforce the maximum speed of the robot
    SwerveDriveKinematics.desaturateWheelSpeeds(
        swerveModuleStates, wheelSpeedLimit);

    // A wheel that is barely moving has no meaningful direction, so keep its angle instead of twitching.
    holdAngleIfSlow(swerveModuleStates[0], m_frontLeft);
    holdAngleIfSlow(swerveModuleStates[1], m_frontRight);
    holdAngleIfSlow(swerveModuleStates[2], m_rearLeft);
    holdAngleIfSlow(swerveModuleStates[3], m_rearRight);

    // Set the swerve module states
    setModuleStates(swerveModuleStates);

  }

  private static void holdAngleIfSlow(SwerveModuleState state, SwerveX2iModule module) {
    if (Math.abs(state.speedMetersPerSecond) < ModuleConstants.kMinDriveSpeedForSteeringMps) {
      state.speedMetersPerSecond = 0.0;
      state.angle = module.getDesiredState().angle;
    }
  }

  /**
   * Sets the wheels into an X formation to prevent movement.
   */
  public void setX() {
    m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
  }

  /**
   * Sets the wheels to point straight ahead.
   */
  public void wheelsStraightAhead() {
    m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(0)));
    m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(0)));
    m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(0)));
    m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(0)));
  }

  /**
   * Sets the wheels into an X formation to prevent movement.
   * I think this is the wrong one and setX is the one that should be used.
   */
  public void wheels45() {
    m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
  }

  /**
   * Sets the swerve ModuleStates.
   *
   * @param desiredStates The desired SwerveModule states.
   */
  public void setModuleStates(SwerveModuleState[] desiredStates) {
    m_frontLeft.setDesiredState(desiredStates[0]);
    m_frontRight.setDesiredState(desiredStates[1]);
    m_rearLeft.setDesiredState(desiredStates[2]);
    m_rearRight.setDesiredState(desiredStates[3]);
    m_statesRequested = desiredStates;
  }

  /** Returns the module states last requested, after wheel speed limiting. */
  public SwerveModuleState[] getRequestedModuleStates() {
    return m_statesRequested;
  }

  /** Resets the drive encoders to currently read a position of 0. */
  public void resetEncoders() {
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
  }

  /** Zeroes the heading of the robot. */
  public void zeroHeading() {
    m_headingHold.reset();
    if (m_gyro != null) {
      m_gyro.reset();
    } else {
      m_noGyroHeadingDegrees = 0.0;
    }
  }

  /**
   * Returns the heading of the robot.
   *
   * @return the robot's heading in degrees, from -180 to 180
   */
  public double getHeading() {
    return m_gyro != null ? m_gyro.getDegrees() : m_noGyroHeadingDegrees;
  }

  /**
   * Returns the rotation of the robot.
   *
   * @return the robot's rotation as Rotation2d.
   */
  public Rotation2d getRotation() {
    return m_gyro != null ? m_gyro.getRotation() : Rotation2d.fromDegrees(m_noGyroHeadingDegrees);
  }

  /**
   * Reset the gyro angle as specified, presumably to align the drivetrain to the field.
   * @param desiredAngle
   * @return
   */
  public double setAngleDegrees(double desiredAngle) {
    m_headingHold.reset();
    if (m_gyro != null) {
      return m_gyro.setAngle(desiredAngle);  // Return the new angle for chaining
    }
    m_noGyroHeadingDegrees = MathUtil.inputModulus(desiredAngle, -180.0, 180.0);
    return m_noGyroHeadingDegrees;
  }

  public void quiesce() {
    m_frontLeft.quiesce();
    m_frontRight.quiesce();
    m_rearLeft.quiesce();
    m_rearRight.quiesce();
  }

  /**
   * Immediately stops all 4 swerve modules, syncs stored wheel angles to current physical angles,
   * and resets slew rate limiters to zero. Called on disable/test transitions so nothing snaps
   * unexpectedly when re-enabling.
   */
  public void stop() {
    m_frontLeft.stop();
    m_frontRight.stop();
    m_rearLeft.stop();
    m_rearRight.stop();
    m_frontLeft.refreshSignals();
    m_frontRight.refreshSignals();
    m_rearLeft.refreshSignals();
    m_rearRight.refreshSignals();
    m_frontLeft.syncDesiredAngleToCurrent();
    m_frontRight.syncDesiredAngleToCurrent();
    m_rearLeft.syncDesiredAngleToCurrent();
    m_rearRight.syncDesiredAngleToCurrent();
    m_currentXSpeed = 0.0;
    m_currentYSpeed = 0.0;
    m_currentRotation = 0.0;
    m_robotCentricChassisSpeeds = new ChassisSpeeds();
    m_headingHold.reset();
    if (m_rotLimiter != null) {
      m_rotLimiter.reset(0.0);
    }
  }

  /**
   * setDrivingMode - Select the driving mode for the robot.  The driving mode is SPEED, PRECISION, AGILE or FULL_SPEED.
   * in PRECISION mode the robot will drive and accelerate more slowly and with more control.
   * In AGILE mode the top speed is lower than SPEED but the robot reaches it, and stops, almost instantly.
   * FULL_SPEED mode has no speed cap below what the motors can do, and accelerates, brakes and spins as hard as the tires allow.
   * @param drivingMode - SPEED, PRECISION, AGILE or FULL_SPEED
   * @return the previous drivingMode
   */
  public DrivingMode setDrivingMode(DrivingMode drivingMode) {
    DrivingMode result = this.drivingMode;
    this.drivingMode = drivingMode;
    double previousMaxSpeed = maxSpeedMetersPerSecond;
    double previousMaxAngularSpeed = maxAngularSpeed;
    if (drivingMode == DrivingMode.SPEED) {
      maxSpeedMetersPerSecond = DriveConstants.kMaxSpeedMetersPerSecond;
      maxAngularSpeed = DriveConstants.kMaxAngularSpeed;

      rescaleCommandedSpeeds(previousMaxSpeed, previousMaxAngularSpeed);

      m_magIncreaseRateLimit = DriveConstants.kMagnitudeIncreaseSlewRate;
      m_magDecreaseRateLimit = DriveConstants.kMagnitudeDecreaseSlewRate;
      m_rotLimiter = new ModifiedSlewRateLimiter(
          DriveConstants.kRotationalIncreaseSlewRate,
          DriveConstants.kRotationalDecreaseSlewRate,
          m_currentRotation);

      SmartDashboard.putString("DriveMode", "SPEED");
    } else if (drivingMode == DrivingMode.FULL_SPEED) {
      maxSpeedMetersPerSecond = DriveConstants.kMaxSpeedMetersPerSecondFull;
      maxAngularSpeed = DriveConstants.kMaxAngularSpeedFull;
      rescaleCommandedSpeeds(previousMaxSpeed, previousMaxAngularSpeed);

      m_magIncreaseRateLimit = DriveConstants.kMagnitudeSlewRateFull;
      m_magDecreaseRateLimit = DriveConstants.kMagnitudeSlewRateFull;
      m_rotLimiter = new ModifiedSlewRateLimiter(
          DriveConstants.kRotationalSlewRateFull,
          DriveConstants.kRotationalSlewRateFull,
          m_currentRotation);

      SmartDashboard.putString("DriveMode", "FULL_SPEED");
    } else if (drivingMode == DrivingMode.AGILE) {
      maxSpeedMetersPerSecond = DriveConstants.kMaxSpeedMetersPerSecondAgile;
      maxAngularSpeed = DriveConstants.kMaxAngularSpeedAgile;
      rescaleCommandedSpeeds(previousMaxSpeed, previousMaxAngularSpeed);

      m_magIncreaseRateLimit = DriveConstants.kMagnitudeSlewRateAgile;
      m_magDecreaseRateLimit = DriveConstants.kMagnitudeSlewRateAgile;
      m_rotLimiter = new ModifiedSlewRateLimiter(
          DriveConstants.kRotationalSlewRateAgile,
          DriveConstants.kRotationalSlewRateAgile,
          m_currentRotation);
      SmartDashboard.putString("DriveMode", "AGILE");
    } else /* if (drivingMode == DrivingMode.PRECISION) */ {
      maxSpeedMetersPerSecond = DriveConstants.kMaxSpeedMetersPerSecondPM;
      maxAngularSpeed = DriveConstants.kMaxAngularSpeedPM;

      rescaleCommandedSpeeds(previousMaxSpeed, previousMaxAngularSpeed);

      m_magIncreaseRateLimit = DriveConstants.kMagnitudeIncreaseSlewRatePM;
      m_magDecreaseRateLimit = DriveConstants.kMagnitudeDecreaseSlewRatePM;
      m_rotLimiter = new ModifiedSlewRateLimiter(
          DriveConstants.kRotationalIncreaseSlewRatePM,
          DriveConstants.kRotationalDecreaseSlewRatePM,
          m_currentRotation);
      SmartDashboard.putString("DriveMode", "PRECISION");
    }
    return result;
  }
  
  /** Switches to the next driving mode, going back to the first after the last. */
  public void cycleDrivingMode() {
    DrivingMode[] modes = DrivingMode.values();
    setDrivingMode(modes[(drivingMode.ordinal() + 1) % modes.length]);
  }

  /** Keeps the real speed (m/s, rad/s) unchanged when the max speeds change, so the robot can't jerk. */
  private void rescaleCommandedSpeeds(double previousMaxSpeed, double previousMaxAngularSpeed) {
    m_currentXSpeed *= previousMaxSpeed / maxSpeedMetersPerSecond;
    m_currentYSpeed *= previousMaxSpeed / maxSpeedMetersPerSecond;
    m_currentRotation *= previousMaxAngularSpeed / maxAngularSpeed;
  }

  /**
   * getDrivingMode
   * @return the current drivingMode: SPEED, PRECISION, AGILE or FULL_SPEED
   */
  public DrivingMode getDrivingMode() {
    return drivingMode;
  }
  
  public void followTrajectory(SwerveSample sample, PIDController[] pidControllers, double speedFactor) {
    // Get the current pose of the robot
    Pose2d pose; // = getPose();
    pose = RobotContainer.m_poseEstimatorSubsystem.getCurrentPose();
    // TODO: reactivate and tune the PID controllers and move to a better location.
    
    // Generate the next speeds for the robot
    ChassisSpeeds speeds = new ChassisSpeeds(
      sample.vx * speedFactor + pidControllers[0].calculate(pose.getX(), sample.x),
      sample.vy * speedFactor + pidControllers[1].calculate(pose.getY(), sample.y),
      sample.omega * speedFactor + pidControllers[2].calculate(pose.getRotation().getRadians(), sample.heading)
    );

    // Drive the robot at the calculated speeds    
    drive(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond, true);

  }

  public void driveFieldRelative(ChassisSpeeds speeds) {
    drive(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond, true);
  }

  // Allow simulation to access the latest chassis speeds to approximate robot motion.
  public ChassisSpeeds getRobotCentricChassisSpeeds() {
    return m_robotCentricChassisSpeeds;
  }

  // Allow simulation to access the latest chassis speeds to approximate robot motion.
  public ChassisSpeeds getFieldCentricChassisSpeeds() {
    return ChassisSpeeds.fromRobotRelativeSpeeds(
      m_robotCentricChassisSpeeds.vxMetersPerSecond
      ,m_robotCentricChassisSpeeds.vyMetersPerSecond
      ,m_robotCentricChassisSpeeds.omegaRadiansPerSecond
      ,getRotation()
    );
  }

  @Override
  public void simulationPeriodic() {
    double timestep = 20e-3;
    ChassisSpeeds chassisSpeeds = getFieldCentricChassisSpeeds(); // only using this for robot rotation.
    m_frontLeft.pseudoSimulationPeriodic(timestep);
    m_frontRight.pseudoSimulationPeriodic(timestep);
    m_rearLeft.pseudoSimulationPeriodic(timestep);
    m_rearRight.pseudoSimulationPeriodic(timestep);
    if (m_gyro != null) {
      m_gyro.iterate(chassisSpeeds.omegaRadiansPerSecond, timestep);
    } else {
      m_noGyroHeadingDegrees = MathUtil.inputModulus(
          m_noGyroHeadingDegrees + Units.radiansToDegrees(chassisSpeeds.omegaRadiansPerSecond * timestep),
          -180.0,
          180.0);
    }
  }
}
