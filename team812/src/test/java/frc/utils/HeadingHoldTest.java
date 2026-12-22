package frc.utils;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.MathUtil;
import frc.robot.Constants.DriveConstants;
import java.util.ArrayDeque;
import org.junit.jupiter.api.Test;

class HeadingHoldTest {
  private static final double DT = 0.02;

  private static HeadingHold create() {
    return new HeadingHold(
        DriveConstants.kHeadingHoldP,
        DriveConstants.kHeadingHoldMaxOmega,
        DriveConstants.kHeadingHoldDeadbandRad,
        DriveConstants.kHeadingHoldSettledRate,
        DriveConstants.kHeadingHoldGiveUpErrorRad);
  }

  /** Drives 5 s with a constant unwanted drift and 100 ms of actuator delay; returns peak |error|. */
  private static double peakError(double startRad, double driftRadPerSec, double gyroSign) {
    HeadingHold hold = create();
    ArrayDeque<Double> delay = new ArrayDeque<>();
    for (int i = 0; i < 5; i++) {
      delay.add(0.0);
    }
    double turned = 0.0;
    double peak = 0.0;
    for (int i = 0; i < 250; i++) {
      double measured = MathUtil.angleModulus(startRad + gyroSign * turned);
      delay.add(hold.calculate(measured, true, DT));
      turned += (delay.remove() + driftRadPerSec) * DT;
      peak = Math.max(peak, Math.abs(turned));
    }
    return Math.toDegrees(peak);
  }

  @Test
  void cancelsDriftIncludingAcrossThe180DegreeWrap() {
    double drift = Math.toRadians(8.0); // would be 40 degrees without the hold
    assertTrue(peakError(0.0, drift, 1.0) < 5.0);
    assertTrue(peakError(Math.toRadians(179.5), drift, 1.0) < 5.0);
    assertTrue(peakError(Math.toRadians(-179.5), -drift, 1.0) < 5.0);
  }

  @Test
  void waitsForRotationToSettleBeforeCapturingHeading() {
    HeadingHold hold = create();
    double heading = 0.0;
    for (int i = 0; i < 10; i++) {
      assertEquals(0.0, hold.calculate(heading, true, DT));
      assertFalse(hold.isHolding());
      heading += Math.toRadians(60.0) * DT;
    }
    hold.calculate(heading, true, DT);
    hold.calculate(heading, true, DT);
    assertTrue(hold.isHolding());
    assertEquals(0.0, hold.calculate(heading, true, DT));
  }

  @Test
  void correctionPointsBackAndIsLimited() {
    HeadingHold hold = create();
    hold.calculate(0.0, true, DT);
    hold.calculate(0.0, true, DT);
    assertTrue(hold.calculate(Math.toRadians(5.0), true, DT) < 0.0);
    assertTrue(hold.calculate(Math.toRadians(-5.0), true, DT) > 0.0);
    assertTrue(Math.abs(hold.calculate(Math.toRadians(19.0), true, DT)) <= DriveConstants.kHeadingHoldMaxOmega);
  }

  @Test
  void givesUpAfterABigErrorUntilTheDriverTurnsOrStops() {
    HeadingHold hold = create();
    hold.calculate(0.0, true, DT);
    hold.calculate(0.0, true, DT);
    for (int i = 0; i < 50; i++) {
      assertEquals(0.0, hold.calculate(Math.toRadians(25.0), true, DT));
    }
    hold.calculate(Math.toRadians(25.0), false, DT);
    hold.calculate(Math.toRadians(25.0), true, DT);
    hold.calculate(Math.toRadians(25.0), true, DT);
    assertTrue(hold.isHolding());
  }

  @Test
  void backwardsGyroCannotSpinTheRobotUp() {
    // The hold pushes the wrong way until it gives up near 20 degrees, then only the drift remains.
    assertTrue(peakError(0.0, Math.toRadians(1.0), -1.0) < 35.0);
  }
}
