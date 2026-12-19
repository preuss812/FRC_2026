/*----------------------------------------------------------------------------*/
/* Copyright (c) 2017-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.robot;

import java.util.Optional;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.ModuleConstants;
import frc.robot.Constants.RioConstants;
import frc.robot.subsystems.DriveSubsystemSRX.DrivingMode;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends TimedRobot {
  private Command m_autonomousCommand;

  private RobotContainer m_robotContainer;
  public static NetworkTable nttable;
  private static boolean debug = true;
  private static boolean usingCameraServer = false; // Set to true to enable the usb camera plugged into the roboRIO.
  public static SendableChooser<Integer> autoChooser = new SendableChooser<>();
  public static Timer m_timer = new Timer();
  public static final Optional<Trajectory<SwerveSample>> m_leftTrenchGather = Choreo.loadTrajectory("LeftTrenchGather");
  public static final Optional<Trajectory<SwerveSample>> m_leftTrenchReturn = Choreo.loadTrajectory("LeftTrenchReturn");
  public static final Optional<Trajectory<SwerveSample>> m_leftTrenchReturnBump = Choreo.loadTrajectory("LeftTrenchReturnBump");
  public static final Optional<Trajectory<SwerveSample>> m_leftTrenchBumpGather = Choreo.loadTrajectory("LeftTrenchBumpGather");
  public static final Optional<Trajectory<SwerveSample>> m_leftTrenchGather2 = Choreo.loadTrajectory("LeftTrenchGather2");
  public static final Optional<Trajectory<SwerveSample>> m_leftBumpGather = Choreo.loadTrajectory("LeftBumpGather");
  public static final Optional<Trajectory<SwerveSample>> m_leftBumpReturn = Choreo.loadTrajectory("LeftBumpReturn");
  public static final Optional<Trajectory<SwerveSample>> m_leftBumpGather2 = Choreo.loadTrajectory("LeftBumpGather2");
  public static final Optional<Trajectory<SwerveSample>> m_depotCenterShoot = Choreo.loadTrajectory("DepotCenterShoot");
  public static final Optional<Trajectory<SwerveSample>> m_centerShoot = Choreo.loadTrajectory("CenterShoot");
  public static final Optional<Trajectory<SwerveSample>> m_rightTrenchGather = ChoreoUtils.mirrorY(m_leftTrenchGather);
  public static final Optional<Trajectory<SwerveSample>> m_rightTrenchReturn = ChoreoUtils.mirrorY(m_leftTrenchReturn);
  public static final Optional<Trajectory<SwerveSample>> m_rightTrenchReturnBump = ChoreoUtils.mirrorY(m_leftTrenchReturnBump);
  public static final Optional<Trajectory<SwerveSample>> m_rightTrenchGather2 = ChoreoUtils.mirrorY(m_leftTrenchGather2);
  public static final Optional<Trajectory<SwerveSample>> m_rightTrenchBumpGather = ChoreoUtils.mirrorY(m_leftTrenchBumpGather);
  public static final Optional<Trajectory<SwerveSample>> m_rightBumpGather = ChoreoUtils.mirrorY(m_leftBumpGather);
  public static final Optional<Trajectory<SwerveSample>> m_rightBumpReturn = ChoreoUtils.mirrorY(m_leftBumpReturn);
  public static final Optional<Trajectory<SwerveSample>> m_rightBumpGather2 = ChoreoUtils.mirrorY(m_leftBumpGather2);

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  @Override
  public void robotInit() {
    RobotController.setBrownoutVoltage(RioConstants.kBrownoutVoltage);

    if (RioConstants.kEnableDataLogging) {
      DataLogManager.start();
      DriverStation.startDataLog(DataLogManager.getLog());
    }

    SmartDashboard.putNumber("RIO2 Brownout Voltage (V)", RioConstants.kBrownoutVoltage);
    SmartDashboard.putString("Swerve X2i Ratio", ModuleConstants.kDriveRatio.name());
    SmartDashboard.putBoolean("Phoenix Pro Enabled", RioConstants.kUsePhoenixPro);
    String phoenixControlMode = !RioConstants.kUsePhoenixPro
        ? "Free Non-FOC Voltage"
        : (RioConstants.kUseTorqueCurrentFOC ? "Pro TorqueCurrentFOC" : "Pro FOC Voltage");
    SmartDashboard.putString("Phoenix Control Mode", phoenixControlMode);
    SmartDashboard.putBoolean("Gyro Enabled", RioConstants.kUseGyro);

    // Instantiate our RobotContainer.  This will perform all our button bindings, and put our
    // autonomous chooser on the dashboard.
    NetworkTableInstance ntinst = NetworkTableInstance.getDefault();
    nttable = ntinst.getTable("0team812");

    if (usingCameraServer) {
      CameraServer.startAutomaticCapture(0); // 2024 forward facing camera for driverstation
    }

    m_robotContainer = new RobotContainer();
    if (debug) SmartDashboard.putData(CommandScheduler.getInstance()); // This puts running commands on the shuffleboard.

  }

  /**
   * This function is called every robot packet, no matter the mode. Use this for items like
   * diagnostics that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>This runs after the mode specific periodic functions, but before
   * LiveWindow and SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    
    // Runs the Scheduler.  This is responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods.  This must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.
    CommandScheduler.getInstance().run();
    SmartDashboard.putNumber("Battery Voltage", RobotController.getBatteryVoltage());
    SmartDashboard.putBoolean("Browned Out", RobotController.isBrownedOut());
    var canStatus = RobotController.getCANStatus();
    SmartDashboard.putNumber("CAN Bus Utilization %", canStatus.percentBusUtilization * 100.0);
    SmartDashboard.putNumber("CAN Errors", canStatus.transmitErrorCount + canStatus.receiveErrorCount);
    // In a periodic method (e.g., robotPeriodic() or teleopPeriodic())
  }

  /**
   * This function is called once each time the robot enters Disabled mode.
   */
  @Override
  public void disabledInit() {
    RobotContainer.m_robotDrive.stop();
  }

  @Override
  public void disabledPeriodic() {
  }

  /**
   * This autonomous runs the autonomous command selected by your {@link RobotContainer} class.
   */
  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    // schedule the autonomous command (example)
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
    // For debug, reset the autonomous timer so we can see if autonomous completes in the alloted time.
    m_timer.reset();
    m_timer.start();
  }

  /**
   * This function is called periodically during autonomous.
   */
  @Override
  public void autonomousPeriodic() {
    // Display countdown to the end of autonomous for testing purposes.
    SmartDashboard.putNumber("Autonomous Time Left", 20 - DriverStation.getMatchTime());
  }

  @Override
  public void teleopInit() {
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
    // Reset the timer for teleop.
    m_timer.reset();
    m_timer.start();
    // Sync wheel angles & reset slew limiters so nothing twitches on enable, then enter SPEED mode.
    RobotContainer.m_robotDrive.stop();
    RobotContainer.m_robotDrive.setDrivingMode(DrivingMode.SPEED);
  }

  /**
   * This function is called periodically during operator control.
   */
  @Override
  public void teleopPeriodic() {
    // Display a countdown to the end of the match for testing purposes. 160 seconds is the typical length of a match, but this can be adjusted as needed.
    SmartDashboard.putNumber("Match Time", DriverStation.getMatchTime());
  }

  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
    RobotContainer.m_robotDrive.stop();
  }

  /**
   * This function is called periodically during test mode.
   */
  @Override
  public void testPeriodic() {
  }
}
