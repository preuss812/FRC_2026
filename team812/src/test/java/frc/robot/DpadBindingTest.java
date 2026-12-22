package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeFalse;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.junit.jupiter.api.Test;

/** Drives the real RobotContainer bindings from a simulated controller. */
class DpadBindingTest {
  private static ChassisSpeeds press(XboxControllerSim pad, int pov) {
    pad.setPOV(pov);
    pad.notifyNewData();
    DriverStation.refreshData();
    for (int i = 0; i < 3; i++) {
      CommandScheduler.getInstance().run();
    }
    return RobotContainer.m_robotDrive.getRobotCentricChassisSpeeds();
  }

  // D-Pad driving is only bound while there is no gyro.
  @Test
  void eachDpadDirectionDrivesTheRobotAndReleaseStopsIt() {
    assumeFalse(Constants.RioConstants.kUseGyro);
    assertTrue(HAL.initialize(500, 0));
    new RobotContainer();
    XboxControllerSim pad = new XboxControllerSim(RobotContainer.m_driverController);
    pad.setPOV(-1);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(true);
    pad.notifyNewData();
    DriverStation.refreshData();

    double[][] cases = {{0, 1, 0}, {180, -1, 0}, {270, 0, 1}, {90, 0, -1}};
    for (double[] c : cases) {
      ChassisSpeeds s = press(pad, (int) c[0]);
      assertEquals(c[1], s.vxMetersPerSecond, 1e-6);
      assertEquals(c[2], s.vyMetersPerSecond, 1e-6);
      s = press(pad, -1);
      assertTrue(Math.hypot(s.vxMetersPerSecond, s.vyMetersPerSecond) < 0.95, "must slow down after release");
    }
  }
}
