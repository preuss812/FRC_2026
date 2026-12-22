/*----------------------------------------------------------------------------*/
/* Copyright (c) 2018-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.robot;

import com.revrobotics.jni.CANCommonJNI;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.XboxController.Button;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.POVButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.commands.AgitateIntakeCommand;
import frc.robot.commands.DriveCircle;
import frc.robot.commands.DriveCircleThrottle;
import frc.robot.commands.DriveFacingHub;
import frc.robot.commands.DriveRobotCommand;
import frc.robot.commands.DriveWithoutVisionCommand;
import frc.robot.commands.FaceHubCommand;
import frc.robot.commands.FireAtWillCommand;
import frc.robot.commands.FireAtWillWithShakingCommand;
import frc.robot.commands.GotoPoseCommand;
import frc.robot.commands.ShakeIntakeWithPauseCommand;
import frc.robot.commands.IntakeFuelCommand;
import frc.robot.commands.LightLEDStickCommand;
import frc.robot.commands.LowerIntakeCommand;
import frc.robot.commands.MoveFuelInBellyCommand;
import frc.robot.commands.PointCameraTowardHubCommand;
import frc.robot.commands.PrepareToShootCommand;
import frc.robot.commands.RaiseIntakeCommand;
import frc.robot.commands.RandomRobotPositionCommand;
import frc.robot.commands.ResetDriveTrainCommand;
import frc.robot.commands.ReverseShooterFeederCommand;
import frc.robot.commands.ReverseTheShooterFeederIndexerCommand;
import frc.robot.commands.RotateRobotCommand;
import frc.robot.commands.RotateRobotG2PCommand;
import frc.robot.commands.ShakeTheIntakeCommand;
import frc.robot.commands.ShakeThingsUpCommand;
import frc.robot.commands.SimSetRobotPoseCommand;
import frc.robot.commands.SpinIndexerCommand;
import frc.robot.commands.UnloadFuelCommand;
import frc.robot.subsystems.AllianceConfigurationSubsystem;
import frc.robot.subsystems.BellySubsystem;
import frc.robot.subsystems.DriveSubsystemSRX;
import frc.robot.subsystems.DriveSubsystemSRX.DrivingMode;
import frc.robot.subsystems.IndexerSubsystem;
import frc.robot.subsystems.IntakeDeploymentSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.PoseEstimatorSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.utils.PoseEstimatorCamera;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot
 * (including subsystems, commands, and button mappings) should be declared
 * here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  // private final ExampleSubsystem m_exampleSubsystem = new ExampleSubsystem();
  // private final ExampleCommand m_autoCommand = new
  // ExampleCommand(m_exampleSubsystem);
  //private final DriveTrain m_DriveTrain = new DriveTrain();
  // The robot's subsystems
  public final static DriveSubsystemSRX m_robotDrive = new DriveSubsystemSRX();
  public static final PoseEstimatorCamera m_atagCamera = new PoseEstimatorCamera("atag812", VisionConstants.ROBOT_TO_APRIL_CAMERA,200.0/219.0 );
  public static final PoseEstimatorCamera m_rearAtagCamera = new PoseEstimatorCamera("rearAtag812", VisionConstants.ROBOT_TO_REAR_APRIL_CAMERA, 200.0/197.0 );
  public static final PoseEstimatorCamera[] cameras = new PoseEstimatorCamera[]{m_atagCamera, m_rearAtagCamera};
  public static final PoseEstimatorSubsystem m_poseEstimatorSubsystem = new PoseEstimatorSubsystem( cameras, m_robotDrive);
  public final static AllianceConfigurationSubsystem m_allianceConfigurationSubsystem = new AllianceConfigurationSubsystem(m_robotDrive, m_poseEstimatorSubsystem);
  private static  boolean isSimulation = !Robot.isReal();
  //public static PreussDriveSimulation m_preussDriveSimulation = new PreussDriveSimulation(m_poseEstimatorSubsystem);
  private static final boolean debug = true; // To enable debugging in this module, change false to true.
  public static ShooterSubsystem m_ShooterSubsystem = new ShooterSubsystem(CANConstants.kShooterMotor, CANConstants.kFollowerMotor, CANConstants.kFeederMotor);
  public static IntakeSubsystem m_IntakeSubsystem = new IntakeSubsystem(CANConstants.kIntakeMotor, CANConstants.kIntakeMoterPlus);
  public static IntakeDeploymentSubsystem m_IntakeDeploymentSubsystem = new IntakeDeploymentSubsystem(CANConstants.kIntakeDeploymentMotor);
  public static IndexerSubsystem m_IndexerSubsystem = new IndexerSubsystem(CANConstants.kIndexerMotor);
  public static BellySubsystem m_BellySubsystem = new BellySubsystem(CANConstants.kBellyMotor1, CANConstants.kBellyMotor2);
  public static PowerDistribution m_powerDistribution = new PowerDistribution(1, ModuleType.kRev);
  private static boolean m_raisingIntake = true;
  /*

  
  public static PingResponseUltrasonicSubsystem m_pingResponseUltrasonicSubsystem =
    new PingResponseUltrasonicSubsystem(
      UltrasonicConstants.kPingChannel,
      UltrasonicConstants.kEchoChannel,
      UltrasonicConstants.kOffsetToBumper
    );
  */

  // Controller definitions
  public static final Joystick leftJoystick = new Joystick(OIConstants.kLeftJoystick);
  public static final Joystick rightJoystick = new Joystick(OIConstants.kRightJoystick);
  public static XboxController m_driverController = new XboxController(OIConstants.kDriverControllerPort);
  //public static double startingHeading;

  /*
  double POV_to_double(int pov) {
    double result;
    if (pov == -1) {
      result = 0.0;
    } else if (pov == 0) {
      result = 0.5;
    } else if (pov == 180) {
      result = -0.5;
    } else {
      result = 0.0;
    }
    if (debug) {
      SmartDashboard.putNumber("POV", pov);
      SmartDashboard.putNumber("POV_Out", result);
    }
    return result;
  }
  */

  /**
   * Convenience function to create xbox-direction pad rotate buttons.
   * Comprehends alliance to turn to driver's field perspective.
   * @param heading
   * @return xbox-dPad button for turning to the specified heading.
   */
  POVButton dPadButton(int heading) {
    POVButton button = new POVButton(m_driverController, heading);
    button.onTrue(
      new RotateRobotCommand(
          m_robotDrive, 
          Units.degreesToRadians(-heading),
          false
        ).withTimeout(2.0)
    ).debounce(0.2);
    return button;
  }

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {    

    // By default this is not a simulation.
    // For convenience, set the simulation mode to true if this is not linux (ie if it is MacOS or Windows).
    RobotContainer.isSimulation = !Robot.isReal();
    //SmartDashboard.putNumber("FW RPM", 0.0);
    // Configure the button bindings
    configureButtonBindings();

    // Configure default commands

    // The xBox controller left stick controls translation of the robot.
    // The xBox controller right stick controls the direction the robot is facing (spinning).
    m_robotDrive.setDefaultCommand(
      new RunCommand(
        () -> m_robotDrive.allianceRelativeDrive(
            -MathUtil.applyDeadband(m_driverController.getLeftY(), OIConstants.kDriveDeadband),
            -MathUtil.applyDeadband(m_driverController.getLeftX(), OIConstants.kDriveDeadband),
            -MathUtil.applyDeadband(m_driverController.getRightX(), OIConstants.kDriveDeadband),
            true,  true),
        m_robotDrive)
    );

    // When the intake is deployed, keep it lowered and clamped against the hard stop whenever
    // no other command is using it (e.g. after shaking, shooting, or when teleop starts after auto).
    m_IntakeDeploymentSubsystem.setDefaultCommand(
      new ConditionalCommand(
        new LowerIntakeCommand(m_IntakeDeploymentSubsystem),
        Commands.idle(m_IntakeDeploymentSubsystem),
        m_IntakeDeploymentSubsystem::isHoldDown
      )
    );


    /*
    // The XBox right trigger will control the indexer motor turning it on when the trigger is > 50%.
    m_IndexerSubsystem.setDefaultCommand(
      new ConditionalCommand(
        new InstantCommand(() -> m_IndexerSubsystem.runMotor(IndexerConstants.indexerPercentOutput), m_IndexerSubsystem),
        new InstantCommand(() -> m_IndexerSubsystem.runMotor(0.0), m_IndexerSubsystem),
        () -> (m_driverController.getRightTriggerAxis() > 0.5)
      )
    );
    */

  }

  /**
   * Use this method to define your button->command mappings. Buttons can be
   * created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing
   * it to a
   * {@link edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  public static void setRaisingIntake(boolean newValue) {
     m_raisingIntake = newValue; 
  }

  public static boolean getRaisingIntake() {
    return m_raisingIntake;
  }

  private void configureButtonBindings() {

    /**
     * Use this method to define your button->command mappings. Buttons can be
     * created by
     * instantiating a {@link edu.wpi.first.wpilibj.GenericHID} or one of its
     * subclasses ({@link
     * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then calling
     * passing it to a
     * {@link JoystickButton}.
     */
    
    // Xbox A button drives in a circle
    
      // Xbox Y button resets the robot coorinate system
    new JoystickButton(m_driverController, Button.kY.value).onTrue(new ResetDriveTrainCommand(this));

    // X button reverses and the forwards the intake to try and dislodge stuck fuel.
    new JoystickButton(m_driverController, Button.kX.value).whileTrue(
      new AgitateIntakeCommand(m_IntakeSubsystem)
      );

    // Xbox start button puts thte robot in fast/speed driving mode.
    new JoystickButton(m_driverController, Button.kStart.value).onTrue(
      new InstantCommand(()->m_robotDrive.setDrivingMode(DrivingMode.SPEED))
    );
    
    // Xbox start button puts thte robot in slow/precision driving mode.
    new JoystickButton(m_driverController, Button.kBack.value).onTrue(
      new InstantCommand(()->m_robotDrive.setDrivingMode(DrivingMode.PRECISION))
    );

    // Right bumper puts the robot in a mode where the left stick controls translation but the robot automatically faces the hub.
    new JoystickButton(m_driverController, Button.kRightBumper.value)
    .onTrue(
        new PrepareToShootCommand(m_ShooterSubsystem, m_poseEstimatorSubsystem)
    );

  new JoystickButton(m_driverController, Button.kLeftBumper.value)
    .onTrue(
        new DriveFacingHub(m_robotDrive, m_poseEstimatorSubsystem, m_driverController)
    );

    // A button starts the intake and leavs it running
    new JoystickButton(m_driverController, Button.kA.value).onTrue(
      new IntakeFuelCommand(m_IntakeSubsystem)
    );

    // B button stops the intake.
    
   /* didnot work
    new JoystickButton(m_driverController, Button.kB.value).onTrue(
      new ConditionalCommand(
        new LowerIntakeCommand(m_IntakeDeploymentSubsystem),
        new RaiseIntakeCommand(m_IntakeDeploymentSubsystem),
        ()-> getRaisingIntake()
      )
    );
    */
    new JoystickButton(m_driverController, Button.kB.value).onTrue(
      //new ToggleIntakeUpDownCommand(m_IntakeDeploymentSubsystem)
      new InstantCommand(() -> m_IntakeSubsystem.stop(), m_IntakeSubsystem)
    );


    
    // Left bumper raises the intake.
    //new JoystickButton(m_driverController, Button.kLeftBumper.value).onTrue(
     // new RaiseIntakeCommand(m_IntakeDeploymentSubsystem)
    //);


    // Left trigger lowers the intake.
    Trigger leftTriggerButton = new Trigger(() -> m_driverController.getLeftTriggerAxis() >= 0.5);
    leftTriggerButton.whileTrue(
      new IntakeFuelCommand(m_IntakeSubsystem)
    );

    // Right trigger shoots but running the indexer
    Trigger rightTriggerButton = new Trigger(() -> m_driverController.getRightTriggerAxis() >= 0.5);
    rightTriggerButton.whileTrue(
      new ParallelCommandGroup(
        new SpinIndexerCommand(m_IndexerSubsystem),
        new MoveFuelInBellyCommand(m_BellySubsystem)
      )
    );

    // D-Pad (POV) drift-free straight / cardinal drive test buttons (hold to move at 1.0 m/s, release to stop)
    new POVButton(m_driverController, 0).whileTrue(
      new RunCommand(() -> m_robotDrive.drive(1.0, 0.0, 0.0, false), m_robotDrive)
          .finallyDo(m_robotDrive::quiesce)
    );
    new POVButton(m_driverController, 180).whileTrue(
      new RunCommand(() -> m_robotDrive.drive(-1.0, 0.0, 0.0, false), m_robotDrive)
          .finallyDo(m_robotDrive::quiesce)
    );
    new POVButton(m_driverController, 270).whileTrue(
      new RunCommand(() -> m_robotDrive.drive(0.0, 1.0, 0.0, false), m_robotDrive)
          .finallyDo(m_robotDrive::quiesce)
    );
    new POVButton(m_driverController, 90).whileTrue(
      new RunCommand(() -> m_robotDrive.drive(0.0, -1.0, 0.0, false), m_robotDrive)
          .finallyDo(m_robotDrive::quiesce)
    );

    /*
    // Left Joystick button 11 drives to apriltag 19.  This is just for testing.
    new JoystickButton(leftJoystick, 11).whileTrue(
      new GotoPoseCommand(m_robotDrive, m_poseEstimatorSubsystem, DriveConstants.robotFrontAtPose(m_poseEstimatorSubsystem.getAprilTagPose(19), 0.0) , m_robotDrive.debugAutoConfig)
      );
      Utilities.toSmartDashboard("April Tag 19 pose: ", m_poseEstimatorSubsystem.getAprilTagPose(19));
      Utilities.toSmartDashboard("A19 Robot: ", DriveConstants.robotFrontAtPose(m_poseEstimatorSubsystem.getAprilTagPose(19), 0.0) );
    */

    new JoystickButton(leftJoystick, 1).whileTrue(new UnloadFuelCommand(m_IntakeSubsystem));
    new JoystickButton(leftJoystick, 2).whileTrue(new MoveFuelInBellyCommand(m_BellySubsystem));
    new JoystickButton(leftJoystick, 3).onTrue(new LightLEDStickCommand(m_powerDistribution, true));
    new JoystickButton(leftJoystick, 4).onTrue(new LightLEDStickCommand(m_powerDistribution, false));

    new JoystickButton(leftJoystick, 6).whileTrue(new FireAtWillWithShakingCommand(m_ShooterSubsystem, m_IndexerSubsystem, null));

    // Left Joystick buttons 7,8,9,10 control the shooter and feeder speed for testing. 7 is stop, 8 is 3000 RPM, 9 is current target RPM - 50, 10 is current target RPM + 50.
    new JoystickButton(leftJoystick, 7).onTrue(
      new InstantCommand(() -> m_ShooterSubsystem.stop(), m_ShooterSubsystem)
    );
    new JoystickButton(leftJoystick, 8).onTrue(
      new InstantCommand(() -> m_ShooterSubsystem.setFixedRPM(1000), m_ShooterSubsystem)
    );
    new JoystickButton(leftJoystick, 9).onTrue(   
      new InstantCommand(() -> m_ShooterSubsystem.setFixedRPM(m_ShooterSubsystem.getShooterTargetRPM() - 25.0))
    );
    new JoystickButton(leftJoystick, 10).onTrue(

      new InstantCommand(() -> m_ShooterSubsystem.setFixedRPM(m_ShooterSubsystem.getShooterTargetRPM() + 25.0))
    );
    new JoystickButton(leftJoystick, 11).onTrue(
      new InstantCommand(() -> m_ShooterSubsystem.incrementShooterCorrection(-50.0)) // 50 RPM slower or about 6 inches shorter.
    );
    new JoystickButton(leftJoystick, 12).onTrue(
      new InstantCommand(() -> m_ShooterSubsystem.incrementShooterCorrection(50.0)) // 50 RPM faster or about 6 inches shorter.
    );


    // Right Joystick bindings
    new JoystickButton(rightJoystick, 7).onTrue(
      new LowerIntakeCommand(m_IntakeDeploymentSubsystem)
    );
    new JoystickButton(rightJoystick, 8).onTrue(
      new RaiseIntakeCommand(m_IntakeDeploymentSubsystem)
    );
    new JoystickButton(rightJoystick, 9).onTrue(
      new InstantCommand(()->m_IntakeSubsystem.runMotor(IntakeConstants.pickupFuelSpeed), m_IntakeSubsystem)
    );
    new JoystickButton(rightJoystick, 10).onTrue(
      new InstantCommand(()->m_IntakeSubsystem.stop(), m_IntakeSubsystem)
    );
    new JoystickButton(rightJoystick, 11).onTrue(
      new PrepareToShootCommand(m_ShooterSubsystem, m_poseEstimatorSubsystem)
    );
    new JoystickButton(rightJoystick, 12).onTrue(
      new InstantCommand(() -> m_ShooterSubsystem.stop(), m_ShooterSubsystem)
    ); 
    // Left trigger lowers the intake.
    new JoystickButton(rightJoystick, 1).whileTrue(
      new ParallelCommandGroup(
        new SpinIndexerCommand(m_IndexerSubsystem),
        new MoveFuelInBellyCommand(m_BellySubsystem)
      )
    );

    /*
    new JoystickButton(rightJoystick, 2).whileTrue(
      new RunCommand(() -> m_robotDrive.setX(), m_robotDrive)
    );
    */

    // Shake the robot to facilitate ball movement.
    new JoystickButton(rightJoystick, 3).whileTrue(new ShakeIntakeWithPauseCommand(m_IntakeDeploymentSubsystem));
    // reverse the shooter to clear stuck fuel.
    new JoystickButton(rightJoystick, 4).whileTrue(new RunCommand(() -> m_robotDrive.setX(), m_robotDrive));
    new JoystickButton(rightJoystick, 5).whileTrue(
        new ShakeTheIntakeCommand(m_IntakeDeploymentSubsystem)
        //new AgitateIntakeCommand(m_IntakeSubsystem)
    );
    new JoystickButton(rightJoystick, 6).whileTrue(new ReverseTheShooterFeederIndexerCommand(m_ShooterSubsystem, m_IndexerSubsystem));

    // POV buttons to point robot to a given heading where 0 is
    // straight downfield from the driver's perspective.
    // These change depending on blue or red alliance.
    POVButton   dPad0 = dPadButton(0);
    POVButton  dPad45 = dPadButton(45);
    POVButton  dPad90 = dPadButton(90);
    POVButton dPad135 = dPadButton(135);
    POVButton dPad180 = dPadButton(180);
    POVButton dPad225 = dPadButton(225);
    POVButton dPad270 = dPadButton(270);
    POVButton dPad315 = dPadButton(315);
    //Pose2d AT31 = m_poseEstimatorSubsystem.getAprilTagPose(31);
    //Pose2d nearAT31 = new Pose2d(AT31.getX() + Units.inchesToMeters(36), AT31.getY(), new Rotation2d(0.0));
  
    //SmartDashboard.putData("G31", new GotoPoseCommand(m_robotDrive, m_poseEstimatorSubsystem, nearAT31, null));

    /* Debugging below */
    if (isSimulation()) {
      SmartDashboard.putData("Circle", new DriveCircleThrottle(m_robotDrive, m_poseEstimatorSubsystem, m_robotDrive.circleAutoConfig, 1.0));
      SmartDashboard.putData("DCG2P", new DriveCircle(m_robotDrive, m_poseEstimatorSubsystem, m_robotDrive.circleAutoConfig, 1.145916));
      //SmartDashboard.putData("Choreo1", new DriveChoreoPathCommand(m_robotDrive, m_poseEstimatorSubsystem, "CenterShoot", m_robotDrive.circleAutoConfig, 0.1, 0.0));
      SmartDashboard.putData("Y", new ResetDriveTrainCommand(this));
      SmartDashboard.putData("Z", new SimSetRobotPoseCommand(m_robotDrive, m_poseEstimatorSubsystem, new Pose2d(5.5 + 0.145916,4, Rotation2d.kZero)));
      SmartDashboard.putData("R", new RandomRobotPositionCommand(m_robotDrive, m_poseEstimatorSubsystem));
      SmartDashboard.putData("PR", new PointCameraTowardHubCommand(m_robotDrive, m_poseEstimatorSubsystem));
      SmartDashboard.putData("DR", new DriveRobotCommand(m_robotDrive, m_poseEstimatorSubsystem, new Pose2d(2,1,new Rotation2d(0)), false, null));
      SmartDashboard.putData("NV", new DriveWithoutVisionCommand(m_robotDrive, m_poseEstimatorSubsystem, new Pose2d(2,1,new Rotation2d(0)), null));
      SmartDashboard.putData("R0", new RotateRobotCommand(m_robotDrive, Units.degreesToRadians(0),false));
      SmartDashboard.putData("R90", new RotateRobotCommand(m_robotDrive, Units.degreesToRadians(90),false));
      SmartDashboard.putData("R180", new RotateRobotCommand(m_robotDrive, Units.degreesToRadians(180),false));
      SmartDashboard.putData("RG", new RotateRobotG2PCommand(m_robotDrive, m_poseEstimatorSubsystem, Units.degreesToRadians(180),false, null));
      SmartDashboard.putData("RR", new InstantCommand(()->m_robotDrive.drive(0.0, 0.0, 0.1, true)));
      SmartDashboard.putData(
        "G1", new GotoPoseCommand(m_robotDrive, m_poseEstimatorSubsystem, new Pose2d(6, 4, new Rotation2d(Math.PI)), null));
      SmartDashboard.putData(
        "G2", new GotoPoseCommand(m_robotDrive,  m_poseEstimatorSubsystem, new Pose2d(12, 6, new Rotation2d(0)), null));
        SmartDashboard.putData("FW", new FireAtWillCommand(
          m_ShooterSubsystem,
          m_IndexerSubsystem,
          m_poseEstimatorSubsystem
        ));
        //Utilities.toSmartDashboard("April17", m_poseEstimatorSubsystem.getAprilTagPose((17)));
        //Utilities.toSmartDashboard("April31", m_poseEstimatorSubsystem.getAprilTagPose((31)));
        //SmartDashboard.putData("OP", new GotoPoseCommand(m_robotDrive, m_poseEstimatorSubsystem, DriveConstants.robotFrontAtPose(m_poseEstimatorSubsystem.getAprilTagPose(19), 0.0) , m_robotDrive.defaultAutoConfig));
        //SmartDashboard.putData("A29", new GotoPoseCommand(m_robotDrive, m_poseEstimatorSubsystem, DriveConstants.robotRearAtPose(m_poseEstimatorSubsystem.getAprilTagPose(29), 0.0) , m_robotDrive.defaultAutoConfig));
        //SmartDashboard.putData("A29L", new GotoPoseCommand(m_robotDrive, m_poseEstimatorSubsystem, DriveConstants.robotLeftAtPose(m_poseEstimatorSubsystem.getAprilTagPose(29), 0.0) , m_robotDrive.defaultAutoConfig));
        //SmartDashboard.putData("A29R", new GotoPoseCommand(m_robotDrive, m_poseEstimatorSubsystem, DriveConstants.robotRightAtPose(m_poseEstimatorSubsystem.getAprilTagPose(29), 0.0) , m_robotDrive.defaultAutoConfig));
        //SmartDashboard.putData("RTest", new ShooterTest(m_ShooterSubsystem, m_poseEstimatorSubsystem));     
        //SmartDashboard.putData("RI", new RaiseIntakeCommand(m_IntakeDeploymentSubsystem));
        //SmartDashboard.putData("LI", new LowerIntakeCommand(m_IntakeDeploymentSubsystem));
        SmartDashboard.putData("PS", new PrepareToShootCommand(m_ShooterSubsystem, m_poseEstimatorSubsystem));
        SmartDashboard.putData("FH", new FaceHubCommand(m_robotDrive, m_poseEstimatorSubsystem));
        //SmartDashboard.putData("AR", new InstantCommand(() -> alignGyroRotationToFieldRotation(RotationConstants.rotate180), m_robotDrive));
        SmartDashboard.putData("RS", new ReverseTheShooterFeederIndexerCommand(m_ShooterSubsystem, m_IndexerSubsystem));
        SmartDashboard.putData("S+", new InstantCommand(() -> m_ShooterSubsystem.incrementShooterCorrection(50.0)));
        SmartDashboard.putData("S-", new InstantCommand(() -> m_ShooterSubsystem.incrementShooterCorrection(-50.0)));
        SmartDashboard.putData("SS", new InstantCommand(() -> m_ShooterSubsystem.stop(), m_ShooterSubsystem));
        //SmartDashboard.putData("PS", new PrepareToShootCommand(m_ShooterSubsystem, m_poseEstimatorSubsystem));
        //Pose2d OneMeter = new Pose2d(1.0, 0.0, new Rotation2d(0.0));
        //SmartDashboard.putData("DB", new DriveWithoutVisionCommand(m_robotDrive, m_poseEstimatorSubsystem, OneMeter, null));
    } // (isSimulation()
    

} // (configureButtonBindings)

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return new Autonomous(this);
  }
   
  // Function to align the PoseEstimator pose and the DriveTrain pose.
  // This assumes that the PoseEstimator has a really good estimate.
  // In other words, that it has a recent, accurate view of an Apriltag.
  public void alignDriveTrainToPoseEstimator() {
    m_robotDrive.setAngleDegrees(m_poseEstimatorSubsystem.getCurrentPose().getRotation().getDegrees());
    m_robotDrive.resetOdometry(m_poseEstimatorSubsystem.getCurrentPose());
  }

  /**
   * alignGyroRotationToFieldRotation
   * This function sets the gyro angle based on the alliance (blue or red)
   * The robot should be facing down-field when this command is called.
   * It will set the drive train's location to match the pose estimator.
   * This is based on the hope that the pose estimator has a good fix on the robot position.
   */
  public void alignGyroRotationToFieldRotation() {
    m_robotDrive.setAngleDegrees(AllianceConfigurationSubsystem.robotToFieldRotation().getDegrees());
    m_robotDrive.resetOdometry(
      new Pose2d(
          m_poseEstimatorSubsystem.getCurrentPose().getTranslation()
        , AllianceConfigurationSubsystem.robotToFieldRotation()
      )
    );
  }

  public void alignGyroRotationToFieldRotation(Rotation2d allianceRotation) {
    m_robotDrive.setAngleDegrees(AllianceConfigurationSubsystem.robotToFieldRotation().getDegrees() + allianceRotation.getDegrees());
    m_robotDrive.resetOdometry(
      new Pose2d(
          m_poseEstimatorSubsystem.getCurrentPose().getTranslation()
        , AllianceConfigurationSubsystem.robotToFieldRotation().plus(allianceRotation)
      )
    );
  }
   
  /**
   * isSimulation - return true if this is a simulation or false if the robot is running.
   * @return true if this is a simulation, false if this is running a real robot.
   */
  public static boolean isSimulation() {
    return isSimulation;
  }

  /*
  public static double startingHeading() {
    return startingHeading;
  }
  */

/**
 * setRobotPose - update the gyro, drivetrain and pose estimated to the supplied pose.
 * 
 * Typically this is used one time at the beginning of autonomous or during simulation
 * to place the robot into known locations on the field.
 * @param pose
 */
  public static void setRobotPose(Pose2d pose) {
    m_robotDrive.setAngleDegrees(pose.getRotation().getDegrees());
    m_robotDrive.resetOdometry(pose);
    m_poseEstimatorSubsystem.setCurrentPose(pose);
  }

  public static void setLED(boolean on) {
    m_powerDistribution.setSwitchableChannel(on);
    if (isSimulation())
      SmartDashboard.putBoolean("LED", on);
  }
}