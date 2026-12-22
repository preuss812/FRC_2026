package frc.utils;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * Turns raw joystick values into smooth drive requests.
 *
 * <p>Translation uses a round (radial) deadband, so slightly-off-axis driving does not snap onto the
 * X or Y axis the way a per-axis deadband does. Both translation and rotation then get a gentle curve
 * that gives finer control near center and still reaches exactly 1.0 at full stick.
 */
public final class StickShaper {
  private StickShaper() {}

  /**
   * Shapes a translation stick. Direction is preserved and the result's magnitude never exceeds 1.0.
   *
   * @param x stick X request
   * @param y stick Y request
   * @param deadband radius around center that is treated as zero, [0, 1)
   * @param curve 0.0 = linear, 1.0 = fully cubic
   */
  public static Translation2d shapeTranslation(double x, double y, double deadband, double curve) {
    if (!Double.isFinite(x) || !Double.isFinite(y)) {
      return Translation2d.kZero;
    }
    double magnitude = Math.hypot(x, y);
    double shaped = shapeAxis(Math.min(magnitude, 1.0), deadband, curve);
    if (shaped == 0.0) {
      return Translation2d.kZero;
    }
    return new Translation2d(x / magnitude * shaped, y / magnitude * shaped);
  }

  /** Shapes a single axis (e.g. rotation) with a deadband and the same curve; output is in [-1, 1]. */
  public static double shapeAxis(double value, double deadband, double curve) {
    if (!Double.isFinite(value)) {
      return 0.0;
    }
    double v = MathUtil.applyDeadband(MathUtil.clamp(value, -1.0, 1.0), deadband);
    return (1.0 - curve) * v + curve * v * v * v;
  }
}
