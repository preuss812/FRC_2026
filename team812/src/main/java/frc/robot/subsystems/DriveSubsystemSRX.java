// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.studica.frc.AHRS.NavXComType;

import choreo.trajectory.SwerveSample;
import edu.preuss.sensors.AHRSInvertable;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.RioConstants;
import frc.robot.RobotContainer;
import frc.robot.Utilities;
import frc.utils.DrivingConfig;
import frc.utils.ModifiedSlewRateLimiter;


public class DriveSubsystemSRX extends SubsystemBase {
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

  private SwerveModuleState[] m_statesMeasured =
  new SwerveModuleState[] {
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState()
  };

  @SuppressWarnings("unused")
  private SwerveModuleState[] m_statesRequested = m_statesMeasured;

  @SuppressWarnings("unused")
  private ChassisSpeeds m_speedsMeasured = new ChassisSpeeds();

  // Slew rate filter variables for controlling lateral acceleration
  private double m_currentRotation = 0.0;
  private double m_currentXSpeed = 0.0;
  private double m_currentYSpeed = 0.0;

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

  public enum DrivingMode {
    SPEED,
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
      if (!RioConstants.kUseGyro) {
        // Without a gyro, drive robot-relative without Red-alliance axis inversion.
        drive(xSpeed, ySpeed, rot, false, rateLimit);
        return;
      }

      if (AllianceConfigurationSubsystem.isBlueAlliance())
        drive(xSpeed, ySpeed, rot, fieldRelative, rateLimit); // The coordinates are fine if the 
      else
        drive(-xSpeed, -ySpeed, rot, fieldRelative, rateLimit); // Rotate the joystick inputs 180 degrees if we are on the Red Alliance.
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

    if (rateLimit) {
      // Vector (Euclidean) translation slew-rate limiting keeps diagonal acceleration straight
      // instead of bending X and Y independently.
      double dt = 0.02; // 50 Hz TimedRobot loop period
      double currentMag = Math.hypot(m_currentXSpeed, m_currentYSpeed);
      double dx = safeX - m_currentXSpeed;
      double dy = safeY - m_currentYSpeed;
      double deltaMag = Math.hypot(dx, dy);
      double activeRateLimit = (requestedMag > currentMag)
          ? m_magIncreaseRateLimit
          : m_magDecreaseRateLimit;
      double maxStep = activeRateLimit * dt;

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
    }

    // Convert the commanded speeds into the correct units (meters/sec and radians/sec) for the drivetrain
    double xSpeedDelivered = m_currentXSpeed * maxSpeedMetersPerSecond;
    double ySpeedDelivered = m_currentYSpeed * maxSpeedMetersPerSecond;
    double rotDelivered = m_currentRotation * maxAngularSpeed;

    drive(xSpeedDelivered, ySpeedDelivered, rotDelivered, fieldRelative);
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
    chassisSpeeds = ChassisSpeeds.discretize(chassisSpeeds, 0.02);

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
        swerveModuleStates, maxSpeedMetersPerSecond);

    // Set the swerve module states
    setModuleStates(swerveModuleStates);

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

  /** Resets the drive encoders to currently read a position of 0. */
  public void resetEncoders() {
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
  }

  /** Zeroes the heading of the robot. */
  public void zeroHeading() {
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
    if (m_rotLimiter != null) {
      m_rotLimiter.reset(0.0);
    }
  }

  /**
   * setDrivingMode - Select the driving mode for the robot.  The driving mode is either SPEED or PRECISION.
   * in PRECISION mode the robot will drive and accelerate more slowly and with more control.
   * @param drivingMode - SPEED or PRECISION
   * @return the previous drivingMode
   */
  public DrivingMode setDrivingMode(DrivingMode drivingMode) {
    DrivingMode result = this.drivingMode;
    this.drivingMode = drivingMode;
    if (drivingMode == DrivingMode.SPEED) {
      maxSpeedMetersPerSecond = DriveConstants.kMaxSpeedMetersPerSecond;
      maxAngularSpeed = DriveConstants.kMaxAngularSpeed;

      m_magIncreaseRateLimit = DriveConstants.kMagnitudeIncreaseSlewRate;
      m_magDecreaseRateLimit = DriveConstants.kMagnitudeDecreaseSlewRate;
      m_rotLimiter = new ModifiedSlewRateLimiter(
          DriveConstants.kRotationalIncreaseSlewRate,
          DriveConstants.kRotationalDecreaseSlewRate,
          m_currentRotation);

      SmartDashboard.putString("DriveMode", "SPEED");
    } else /* if (drivingMode == DrivingMode.PRECISION) */ {
      maxSpeedMetersPerSecond = DriveConstants.kMaxSpeedMetersPerSecondPM;
      maxAngularSpeed = DriveConstants.kMaxAngularSpeedPM;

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
  
  /**
   * getDrivingMode
   * @return the current drivingMode either SPEED or PRECISION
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
