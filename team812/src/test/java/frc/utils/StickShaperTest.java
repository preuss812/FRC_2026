package frc.utils;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Translation2d;
import org.junit.jupiter.api.Test;

class StickShaperTest {
  @Test
  void translationKeepsDirectionAndReachesExactlyFullSpeed() {
    for (int deg = 0; deg < 360; deg += 7) {
      double a = Math.toRadians(deg);
      Translation2d full = StickShaper.shapeTranslation(Math.cos(a), Math.sin(a), 0.1, 0.4);
      assertEquals(1.0, full.getNorm(), 1e-9);
      // Per-axis deadbands fail this: small off-axis components get erased.
      Translation2d half = StickShaper.shapeTranslation(0.5 * Math.cos(a), 0.5 * Math.sin(a), 0.1, 0.4);
      assertEquals(Math.cos(a), half.getX() / half.getNorm(), 1e-9);
      assertEquals(Math.sin(a), half.getY() / half.getNorm(), 1e-9);
      assertTrue(half.getNorm() < 0.5);
    }
    assertEquals(1.0, StickShaper.shapeTranslation(1.0, 1.0, 0.1, 0.4).getNorm(), 1e-9);
  }

  @Test
  void deadbandIsZeroThenRampsContinuouslyAndMonotonically() {
    assertEquals(Translation2d.kZero, StickShaper.shapeTranslation(0.06, -0.06, 0.1, 0.4));
    assertTrue(StickShaper.shapeTranslation(0.101, 0.0, 0.1, 0.4).getX() < 0.005);
    double previous = 0.0;
    for (double v = 0.0; v <= 1.0; v += 0.01) {
      double shaped = StickShaper.shapeAxis(v, 0.1, 0.5);
      assertTrue(shaped >= previous);
      assertEquals(-shaped, StickShaper.shapeAxis(-v, 0.1, 0.5), 1e-12);
      previous = shaped;
    }
    assertEquals(1.0, StickShaper.shapeAxis(1.0, 0.1, 0.5), 1e-12);
  }

  @Test
  void nonFiniteInputsAreZero() {
    assertEquals(Translation2d.kZero, StickShaper.shapeTranslation(Double.NaN, 1.0, 0.1, 0.4));
    assertEquals(0.0, StickShaper.shapeAxis(Double.NaN, 0.1, 0.4));
  }
}
