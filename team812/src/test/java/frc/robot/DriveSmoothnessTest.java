package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.DriveSubsystemSRX;
import frc.robot.subsystems.DriveSubsystemSRX.DrivingMode;
import frc.utils.StickShaper;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class DriveSmoothnessTest {
  private static final double DT = 0.02;
  private DriveSubsystemSRX m_drive;

  @BeforeEach
  void setUp() {
    assertTrue(HAL.initialize(500, 0));
    m_drive = new DriveSubsystemSRX();
    m_drive.stop();
  }

  private double vx() {
    return m_drive.getRobotCentricChassisSpeeds().vxMetersPerSecond;
  }

  private double omega() {
    return m_drive.getRobotCentricChassisSpeeds().omegaRadiansPerSecond;
  }

  private void runTeleop(int loops, double x, double y, double rot) {
    for (int i = 0; i < loops; i++) {
      m_drive.teleopDrive(x, y, rot);
    }
  }

  private int loopsUntilStopped(double stick) {
    runTeleop(60, 1.0, 0.0, 0.0);
    assertEquals(DriveConstants.kMaxSpeedMetersPerSecond, vx(), 1e-6);
    int loops = 0;
    while (vx() > 1e-6 && loops < 200) {
      m_drive.teleopDrive(stick, 0.0, 0.0);
      loops++;
    }
    m_drive.stop();
    return loops;
  }

  @Test
  void reversingTheStickStopsAsFastAsLettingGo() {
    int release = loopsUntilStopped(0.0);
    int reverse = loopsUntilStopped(-1.0);
    assertTrue(Math.abs(release - reverse) <= 1, "release=" + release + " reverse=" + reverse);
  }

  @Test
  void switchingModesWhileMovingNeverJumps() {
    runTeleop(60, 1.0, 0.0, 0.0);
    double maxStep = 1.05 * DT * Math.max(
        DriveConstants.kMagnitudeDecreaseSlewRatePM * DriveConstants.kMaxSpeedMetersPerSecondPM,
        DriveConstants.kMagnitudeIncreaseSlewRate * DriveConstants.kMaxSpeedMetersPerSecond);
    for (DrivingMode mode : new DrivingMode[] {DrivingMode.PRECISION, DrivingMode.SPEED}) {
      m_drive.setDrivingMode(mode);
      for (int i = 0; i < 80; i++) {
        double before = vx();
        runTeleop(1, 1.0, 0.0, 0.0);
        assertTrue(Math.abs(vx() - before) <= maxStep, mode + " jumped " + before + " -> " + vx());
      }
      double expected = mode == DrivingMode.SPEED
          ? DriveConstants.kMaxSpeedMetersPerSecond
          : DriveConstants.kMaxSpeedMetersPerSecondPM;
      assertEquals(expected, vx(), 1e-6);
    }
  }

  @Test
  void agileModeReachesItsLowerTopSpeedAndStopsAlmostInstantly() {
    m_drive.setDrivingMode(DrivingMode.AGILE);
    assertTrue(DriveConstants.kMaxSpeedMetersPerSecondAgile < DriveConstants.kMaxSpeedMetersPerSecond);
    runTeleop(6, 1.0, 0.0, 0.0); // 0.12 s
    assertEquals(DriveConstants.kMaxSpeedMetersPerSecondAgile, vx(), 1e-6);
    runTeleop(12, -1.0, 0.0, 0.0);
    assertEquals(-DriveConstants.kMaxSpeedMetersPerSecondAgile, vx(), 1e-6);
    runTeleop(6, 0.0, 0.0, 0.0);
    assertEquals(0.0, vx(), 1e-6);
    runTeleop(6, 0.0, 0.0, 1.0);
    assertEquals(DriveConstants.kMaxAngularSpeedAgile, omega(), 1e-6);
  }

  @Test
  void leavingAgileRestoresTheGentleModes() {
    runTeleop(60, 1.0, 0.0, 0.0);
    m_drive.setDrivingMode(DrivingMode.AGILE);
    runTeleop(10, 1.0, 0.0, 0.0);
    assertEquals(DriveConstants.kMaxSpeedMetersPerSecondAgile, vx(), 1e-6);
    m_drive.setDrivingMode(DrivingMode.SPEED);
    double before = vx();
    runTeleop(1, 1.0, 0.0, 0.0);
    assertEquals(before + DT * DriveConstants.kMagnitudeIncreaseSlewRate
        * DriveConstants.kMaxSpeedMetersPerSecond, vx(), 1e-6);
    m_drive.setDrivingMode(DrivingMode.PRECISION);
    runTeleop(80, 1.0, 0.0, 0.0);
    assertEquals(DriveConstants.kMaxSpeedMetersPerSecondPM, vx(), 1e-6);
  }

  /** Speeds the wheels are really asked for, after the wheel speed cap. */
  private ChassisSpeeds requestedByWheels() {
    return DriveConstants.kDriveKinematics.toChassisSpeeds(m_drive.getRequestedModuleStates());
  }

  @Test
  void fullSpeedModeAcceleratesBrakesAndSpinsAsHardAsConfigured() {
    double top = ModuleConstants.kDriveWheelFreeSpeedMetersPerSecond;
    double step = DT * DriveConstants.kMaxAccelFull;
    m_drive.setDrivingMode(DrivingMode.FULL_SPEED);
    runTeleop(1, 1.0, 0.0, 0.0);
    assertEquals(step, vx(), 1e-6);
    runTeleop(20, 1.0, 0.0, 0.0); // 0.42 s
    assertEquals(top, vx(), 1e-6);
    runTeleop(1, 0.0, 0.0, 0.0);
    assertEquals(top - step, vx(), 1e-6);
    m_drive.stop();
    runTeleop(6, 0.0, 0.0, 1.0); // 0.12 s
    assertEquals(DriveConstants.kMaxAngularSpeedFull, omega(), 1e-6);

    // Even doing everything at once, no wheel may be asked for more than the motor can do.
    for (int i = 0; i < 40; i++) {
      runTeleop(1, 1.0, 0.0, 1.0);
      for (SwerveModuleState state : m_drive.getRequestedModuleStates()) {
        assertTrue(Math.abs(state.speedMetersPerSecond) <= top + 1e-6);
      }
    }
  }

  @Test
  void droppingFromFullSpeedToSpeedModeSlowsAtTheNormalBrakingRate() {
    double top = ModuleConstants.kDriveWheelFreeSpeedMetersPerSecond;
    double brakeStep = DT * DriveConstants.kMagnitudeDecreaseSlewRate * DriveConstants.kMaxSpeedMetersPerSecond;
    m_drive.setDrivingMode(DrivingMode.FULL_SPEED);
    runTeleop(40, 1.0, 0.0, 0.0);
    m_drive.setDrivingMode(DrivingMode.SPEED);
    runTeleop(1, 1.0, 0.0, 0.0);
    assertEquals(top - brakeStep, vx(), 1e-6);
    assertEquals(top - brakeStep, requestedByWheels().vxMetersPerSecond, 1e-6);
    runTeleop(60, 1.0, 0.0, 0.0);
    assertEquals(DriveConstants.kMaxSpeedMetersPerSecond, vx(), 1e-6);
  }

  @Test
  void speedModeKeepsItsWheelSpeedCapAndGentleTurning() {
    runTeleop(60, 1.0, 0.0, 0.0);
    runTeleop(1, 1.0, 0.0, 1.0);
    assertEquals(DT * DriveConstants.kRotationalIncreaseSlewRate * DriveConstants.kMaxAngularSpeed, omega(), 1e-6);
    runTeleop(80, 1.0, 0.0, 1.0);
    for (SwerveModuleState state : m_drive.getRequestedModuleStates()) {
      assertTrue(Math.abs(state.speedMetersPerSecond) <= DriveConstants.kMaxSpeedMetersPerSecond + 1e-6);
    }
  }

  @Test
  void cyclingStepsThroughEveryModeInOrderAndLoops() {
    assertEquals(DrivingMode.SPEED, m_drive.getDrivingMode());
    for (int loop = 0; loop < 2; loop++) {
      for (DrivingMode expected : new DrivingMode[] {
          DrivingMode.FULL_SPEED, DrivingMode.AGILE, DrivingMode.PRECISION, DrivingMode.SPEED}) {
        m_drive.cycleDrivingMode();
        assertEquals(expected, m_drive.getDrivingMode());
      }
    }
  }

  @Test
  void switchingModesWhileSpinningNeverJumps() {
    runTeleop(80, 0.0, 0.0, 1.0);
    double before = omega();
    assertEquals(DriveConstants.kMaxAngularSpeed, before, 1e-6);
    m_drive.setDrivingMode(DrivingMode.PRECISION);
    runTeleop(1, 0.0, 0.0, 1.0);
    double maxStep =
        1.05 * DT * DriveConstants.kRotationalDecreaseSlewRatePM * DriveConstants.kMaxAngularSpeedPM;
    assertTrue(before - omega() <= maxStep, before + " -> " + omega());
    runTeleop(80, 0.0, 0.0, 1.0);
    assertEquals(DriveConstants.kMaxAngularSpeedPM, omega(), 1e-6);
  }

  @Test
  void stickDrivingResumesFromTheLastCommandedSpeedNotAStaleOne() {
    runTeleop(60, 1.0, 0.0, 0.0);
    m_drive.drive(0.5, 0.0, 0.0, false); // e.g. a D-pad button takes over
    runTeleop(1, 0.0, 0.0, 0.0);
    assertTrue(vx() <= 0.5, "lurched to " + vx());

    m_drive.stop();
    runTeleop(60, 0.0, 0.0, 1.0);
    m_drive.drive(0.0, 0.0, 0.0, true, false); // how commands end
    runTeleop(1, 0.0, 0.0, 0.0);
    assertEquals(0.0, omega(), 1e-9);
  }

  @Test
  void robotGoesExactlyWhereTheStickPointsWithNoSnappingToFixedDirections() {
    for (double push : new double[] {0.15, 0.2, 0.3, 0.6, 1.0}) {
      for (int deg = 0; deg < 360; deg += 5) {
        double a = Math.toRadians(deg);
        Translation2d stick = StickShaper.shapeTranslation(
            push * Math.cos(a), push * Math.sin(a),
            OIConstants.kDriveDeadband, OIConstants.kTranslationCurve);
        m_drive.stop();
        runTeleop(60, stick.getX(), stick.getY(), 0.0);
        ChassisSpeeds s = m_drive.getRobotCentricChassisSpeeds();
        double driven = Math.atan2(s.vyMetersPerSecond, s.vxMetersPerSecond);
        assertEquals(0.0, Math.toDegrees(MathUtil.angleModulus(driven - a)), 0.01,
            "stick push " + push + " at " + deg + " deg");
      }
    }
  }

  @Test
  void teleopWithoutAGyroMatchesPlainDriving() {
    DriveSubsystemSRX plain = new DriveSubsystemSRX();
    plain.stop();
    for (int i = 0; i < 100; i++) {
      double rot = i < 50 ? 0.0 : 0.4;
      m_drive.teleopDrive(0.7, -0.3, rot);
      plain.allianceRelativeDrive(0.7, -0.3, rot, true, true);
      ChassisSpeeds a = m_drive.getRobotCentricChassisSpeeds();
      ChassisSpeeds b = plain.getRobotCentricChassisSpeeds();
      assertEquals(b.vxMetersPerSecond, a.vxMetersPerSecond, 1e-9);
      assertEquals(b.vyMetersPerSecond, a.vyMetersPerSecond, 1e-9);
      assertEquals(b.omegaRadiansPerSecond, a.omegaRadiansPerSecond, 1e-9);
    }
  }
}
