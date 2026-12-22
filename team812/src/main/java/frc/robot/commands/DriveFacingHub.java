// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.AllianceConfigurationSubsystem;
import frc.robot.subsystems.DriveSubsystemSRX;
import frc.robot.subsystems.PoseEstimatorSubsystem;
import frc.utils.PreussAutoDrive;
import frc.utils.StickShaper;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */

public class DriveFacingHub extends Command {
  /** Creates a new FaceHub. */
  private final DriveSubsystemSRX m_DriveSubsystemSRX;
  private final PoseEstimatorSubsystem m_PoseEstimatorSubsystem;
  private final XboxController m_XboxController;
  private final PreussAutoDrive m_preussAutoDrive;
  public DriveFacingHub(DriveSubsystemSRX driveSubsystemSRX, PoseEstimatorSubsystem poseEstimatorSubsystem, XboxController xboxController) {
    // Use addRequirements() here to declare subsystem dependencies.
    m_DriveSubsystemSRX = driveSubsystemSRX;
    m_PoseEstimatorSubsystem = poseEstimatorSubsystem;
    m_XboxController = xboxController;
    m_preussAutoDrive = new PreussAutoDrive(driveSubsystemSRX, poseEstimatorSubsystem, driveSubsystemSRX.defaultAutoConfig);
    addRequirements(driveSubsystemSRX);
  }
  

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    m_preussAutoDrive.reset();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if (!m_DriveSubsystemSRX.isGyroHealthy()) {
      return;
    }
    Translation2d stick = StickShaper.shapeTranslation(
        -m_XboxController.getLeftY(),
        -m_XboxController.getLeftX(),
        OIConstants.kDriveDeadband,
        OIConstants.kTranslationCurve);
    double x = stick.getX();
    double y = stick.getY();
    double currentRotation = m_PoseEstimatorSubsystem.getCurrentPose().getRotation().getRadians();
    double desiredRotation;
    Pose2d robotPose = m_PoseEstimatorSubsystem.getCurrentPose();
    // If the robot is not in the scoring zone, point directly down field, otherwise point at the hub.
    if (AllianceConfigurationSubsystem.isBlueAlliance() && robotPose.getX() >= FieldConstants.blueHubCenterX) {
      desiredRotation = Math.PI;
    } else if (AllianceConfigurationSubsystem.isRedAlliance() && robotPose.getX() <= FieldConstants.redHubCenterX) {
        desiredRotation = 0.0;
    } else {
      desiredRotation = AllianceConfigurationSubsystem.robotFrontFacingHub().getRadians();
    }
    double rotationError = MathUtil.angleModulus(currentRotation - desiredRotation);
    double rotationPercent = m_preussAutoDrive.calculateClampedRotation(rotationError);
    m_DriveSubsystemSRX.allianceRelativeDrive(x, y, rotationPercent, true, true);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return !m_DriveSubsystemSRX.isGyroHealthy() || Math.abs(m_XboxController.getRightX()) > 0.1;
  }
}
