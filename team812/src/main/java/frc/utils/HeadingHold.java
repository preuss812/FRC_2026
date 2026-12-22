package frc.utils;

import edu.wpi.first.math.MathUtil;

/**
 * Keeps the robot pointing the same way while the driver translates without touching the turn stick.
 *
 * <p>The heading is captured only after the robot has stopped rotating, so letting go of the turn
 * stick never makes the robot swing back. If the error gets large (hard hit, or a gyro that reads
 * backwards) the hold gives up until the driver next turns or stops, rather than fighting.
 */
public class HeadingHold {
  private final double m_kP;
  private final double m_maxOmega;
  private final double m_deadbandRad;
  private final double m_settledRate;
  private final double m_giveUpErrorRad;

  private double m_previousHeading = Double.NaN;
  private double m_target = Double.NaN;
  private boolean m_gaveUp = false;

  /**
   * @param kP rad/s of correction per rad of error
   * @param maxOmega largest correction (rad/s)
   * @param deadbandRad error that is ignored (rad)
   * @param settledRate heading is captured once rotation is slower than this (rad/s)
   * @param giveUpErrorRad hold is released when the error exceeds this (rad)
   */
  public HeadingHold(
      double kP, double maxOmega, double deadbandRad, double settledRate, double giveUpErrorRad) {
    m_kP = kP;
    m_maxOmega = maxOmega;
    m_deadbandRad = deadbandRad;
    m_settledRate = settledRate;
    m_giveUpErrorRad = giveUpErrorRad;
  }

  /** Forgets the held heading. */
  public void reset() {
    m_previousHeading = Double.NaN;
    m_target = Double.NaN;
    m_gaveUp = false;
  }

  /** Returns true while a heading is being held. */
  public boolean isHolding() {
    return !Double.isNaN(m_target);
  }

  /**
   * Call once per loop.
   *
   * @param headingRad measured heading, counter-clockwise positive (rad)
   * @param allowed true only when the driver is translating and not turning
   * @param dt loop period (s)
   * @return rotation to add (rad/s, counter-clockwise positive)
   */
  public double calculate(double headingRad, boolean allowed, double dt) {
    if (!allowed || !Double.isFinite(headingRad)) {
      reset();
      return 0.0;
    }
    if (m_gaveUp) {
      return 0.0;
    }

    if (!isHolding()) {
      double rate = MathUtil.angleModulus(headingRad - m_previousHeading) / dt;
      m_previousHeading = headingRad;
      // The first sample has no previous heading, so rate is NaN and this comparison is false.
      if (Math.abs(rate) < m_settledRate) {
        m_target = headingRad;
      }
      return 0.0;
    }

    double error = MathUtil.angleModulus(m_target - headingRad);
    if (Math.abs(error) > m_giveUpErrorRad) {
      m_target = Double.NaN;
      m_gaveUp = true;
      return 0.0;
    }
    // Subtracting the deadband makes the correction fade in from zero instead of switching on and off.
    return MathUtil.clamp(
        m_kP * Math.signum(error) * Math.max(0.0, Math.abs(error) - m_deadbandRad),
        -m_maxOmega,
        m_maxOmega);
  }
}
