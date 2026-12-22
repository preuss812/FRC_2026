/*----------------------------------------------------------------------------*/
/* Copyright (c) 2018-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.robot;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants.  This class should not be used for any other purpose.  All constants should be
 * declared globally (i.e. public static).  Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
    /**
     * roboRIO 2.0 platform configuration constants.
     */
    public static final class RioConstants {
        // roboRIO 2.0 supports software-configurable Stage 2 brownout voltage (default is 6.75V).
        // Lowering to 6.3V prevents premature brownouts during Kraken X60 swerve acceleration peaks
        // while remaining safely above Stage 3 reboot voltage (~4.5V).
        public static final double kBrownoutVoltage = 6.3;

        // Enable WPILib DataLogManager logging to the roboRIO 2 microSD card (NetworkTables + DS data).
        public static final boolean kEnableDataLogging = true;

        // Phoenix 6 status signal update rate (Hz) on the roboRIO 2 built-in 1 Mbps CAN bus.
        // 100 Hz provides 2x oversampling over the 50 Hz (20 ms) TimedRobot loop without saturating CAN.
        public static final double kSwerveStatusSignalFrequencyHz = 100.0;
        // CANcoder position/velocity rate (Hz). The steer motors close their loop on these over CAN, so
        // slower updates mean later (shakier) steering corrections. Drop to 100 if CAN use exceeds ~70%.
        public static final double kSteerFeedbackFrequencyHz = 200.0;

        // Set to true ONLY after purchasing and activating Phoenix Pro licenses on all 8 Kraken X60s
        // and 4 CANcoders in Phoenix Tuner X.
        // - false (default / unupgraded free Phoenix 6): non-FOC VelocityVoltage + PositionVoltage + RemoteCANcoder
        // - true  (upgraded Phoenix Pro): enables Kraken X60 FOC (+32% stall torque: 9.37 vs 7.09 N*m),
        //         FusedCANcoder on steer, and higher FOC stator/torque current limits.
        public static final boolean kUsePhoenixPro = false;

        // Only used when kUsePhoenixPro is true:
        // - false: FOC VelocityVoltage (same Voltage-based PID units, easiest plug-and-play upgrade)
        // - true:  VelocityTorqueCurrentFOC (direct Amp-based torque control for maximum acceleration response)
        public static final boolean kUseTorqueCurrentFOC = false;

        // Set to false when testing an offseason swerve drive base without a gyro connected.
        // When false: skips NavX USB initialization (no serial disconnect spam) and drives robot-relative.
        // Set to true once a NavX gyro is connected to re-enable field-relative driving and real heading.
        public static final boolean kUseGyro = false;
    }

    public static final class CANConstants {
        // roboRIO 2 built-in CAN bus ("rio"). Change to new CANBus("canivore") if a CANivore is added.
        public static final CANBus kSwerveCanBus = CANBus.roboRIO();

        // Swerve X2i CAN ID map (FRONT = RSL / roboRIO, BACK = Battery / Breakers):
        //   FL: Drive=36, Steer=31, CANcoder=38
        //   FR: Drive=32, Steer=34, CANcoder=39
        //   BL: Drive=37, Steer=35, CANcoder=41
        //   BR: Drive=30, Steer=33, CANcoder=40
        public static final int kSwerveRightRearRotate = 33;
        public static final int kSwerveRightRearDrive = 30;
        public static final int kSwerveRightRearCANCoder = 40;

        public static final int kSwerveRightFrontRotate = 34;
        public static final int kSwerveRightFrontDrive = 32;
        public static final int kSwerveRightFrontCANCoder = 39;

        public static final int kSwerveLeftRearRotate = 35;
        public static final int kSwerveLeftRearDrive = 37;
        public static final int kSwerveLeftRearCANCoder = 41;

        public static final int kSwerveLeftFrontRotate = 31;
        public static final int kSwerveLeftFrontDrive = 36;
        public static final int kSwerveLeftFrontCANCoder = 38;

        //public static final int kShooterMotor2 = 40;// unused

        //public static final int kElbowMotor2 = 44;
        public static final int kIntakeMotor = 43;
        public static final int kFollowerMotor = 44; // -1 => there is no follower motor. 44 is the assigned value for the follower motor if we had one.
        public static final int kIntakeMoterPlus = 40; // Added on 2026-10-08 by Bao and Calvin
        public static final int kShooterMotor = 45;
        public static final int kFeederMotor = 46;
        public static final int kIndexerMotor = 47;
        //public static final int kShooterElevationMotor = 41;
        public static final int kIntakeDeploymentMotor = 48;
        public static final int kBellyMotor1 = 50;
        public static final int kBellyMotor2 = 51;

        public static final int kPDP = 0; // was 50 until 3/12/2024
        //public static final int kPCM = 51;
    }

    
    public static final class OIConstants {
        public static final int kLeftJoystick = 0;
        public static final int kRightJoystick = 1;
        public static final int kControlBox = 2;
        

        // Controlbox interfaces
        public static final int kControlBoxPotX = 0;
        public static final int kControlBoxPotY = 1;
        public static final int[] kControlBox3WaySwitch = {1,2}; // 3 position switch, see truth table below
        public static final int kControlBoxTottleButton = 3; // normally closed (1), pressed is open (0)
        public static final int kControlBoxSw1 = 4; // up is (0), down is (1) for all two position switches
        public static final int kControlBoxSw2 = 5;
        public static final int kControlBoxSw3 = 6;
        public static final int kControlBoxSw4 = 7;

        /* 
        kControlBox3WaySwitch implements the following states
           sw1   |   sw2   | 3-way position
        ---------+---------+---------------------
            0    |    0    | Left
            0    |    1    | Center
            1    |    0    | No such position
            1    |    1    | Right
        */

        // Xbox joystick constants
        public static final int kXboxAButton = 1;
        public static final int kXboxBButton = 2;
        public static final int kXboxXButton = 3;
        public static final int kXboxYButton = 4;
        public static final int kXboxLBumper = 5;
        public static final int kXboxRBumper = 6;
        public static final int kXboxSelect = 7;
        public static final int kXboxStart = 8;
        public static final int kXboxLTrigger = 9;
        public static final int kXboxRTrigger = 10;

        public static final int kDriverControllerPort = 2;
        public static final double kDriveDeadband = 0.10;
        // Stick curves: 0.0 = linear, 1.0 = fully cubic. Higher = finer control near center; full stick is unchanged.
        public static final double kTranslationCurve = 0.4;
        public static final double kRotationCurve = 0.5;
    }

    /**
     * Define analog ports used on the RoboRio
     */
    public static final class AnalogIOConstants {
        /*
        * no pneumatics this year:
        public   static final int kPressureTransducer = 0;
        public static final int kPressureOffset = -20;
        public static final int kPressureRange = 200;
        */
        public static final int kShooterElevationEncoder = 0;
    }

    public static final class PidConstants {
        public static final double kProportionalDriveStraight = 0.05;
     
        public static final double kShooterElevation_kP = 0.2;
        public static final double kShooterElevation_kI = 0.0005;
        public static final double kShooterElevation_IntegralZone=15;
        public static final double kShooterElevation_kD = 0.0;
        public static final double kShooterElevation_kF = 0.0;
        /*
        public static final double kArmExtension_kP = 0.3; //3.0;
        public static final double kArmExtension_kI = 0.0;
        public static final double kArmExtension_kD = 0.0;
        public static final double kArmExtension_kF = 0.0;
        public static final double kArmExtension_rampRate = 0.5;
        public static final double kPorportionalBalanceForward = 0.05;
        public static final double kProportionalBalanceBackward = 0.05;
        */
        
        
        /*
        public static final double kShooter_kP = 2.7; // TODO are these needed and tuned?
        public static final double kShooter_kI = 0.0;
        public static final double kShooter_kD = 0.0;
        public static final double kShooter_kF = 0.0;
        */
    }
    
    // Define locations on the field that may be useful for semi-automatic driving.
    public static final class FieldConstants {
        // All units in Meters.
        // These values are derived from april tag locations and field drawings in the game manual or cad drawings.
        public static final double fieldLength = Units.inchesToMeters(651.22); // This is X
        public static final double fieldWidth = Units.inchesToMeters(317.69); // This is Y

        // Handy values
        public static final double xMin = 0.00;
        public static final double xMax = fieldLength; // Meters 
        public static final double yMin = 0.00;
        public static final double yMax = fieldWidth; // Meters
        public static final double xCenter = (xMax - xMin)/2.0;
        public static final double yCenter = (yMax - yMin)/2.0;
        public static final double xSquareSize = xMax/8;
        public static final double ySquareSize = yMax/4;
        public static final double blueHubCenterX = Units.inchesToMeters(182.11);
        public static final Translation2d blueHubCenter = new Translation2d(blueHubCenterX, yCenter);
        public static final Translation2d redHubCenter = BlueToRedTranslation(blueHubCenter);
        public static final double redHubCenterX = redHubCenter.getX();
        public static final double hubToStart = Units.inchesToMeters(88.0);
        
        // Handy X coordinates:
        public static final double blueStartLine =  Units.inchesToMeters(156.61);
        public static final double redStartLine = xMax - blueStartLine;   

        // Helper functions to translate Blue coordinates to Red coordinates.
        // This is most likely to be used for creating red alliance autonomous routines
        // from blue alliance autonomous routines.  For 2025 this is a rotation about the center
        // of the field of play.  In 2024 this was a mirroring of the field about the center of the field.

        /**
         * Transform a Translation2d for the blue alliance to the complementary Translation2d for the red alliance.
         * @param blueRotation - the Translation2d for the robot in the blue alliance.
         * @return - the Translation2d for the robot in the red alliance.
         */
        public static Translation2d BlueToRedTranslation(Translation2d blueTranslation) {
            return new Translation2d(xMax - blueTranslation.getX(), yMax - blueTranslation.getY());
        }

        /**
         * Transform a Rotation2d for the blue alliance to the complementary Rotation2d for the red alliance.
         * @param blueRotation - the Rotation2d for the robot in the blue alliance.
         * @return - the Rotation2d for the robot in the red alliance.
         */
        public static Rotation2d BlueToRedRotation(Rotation2d blueRotation) {
            return blueRotation.rotateBy(new Rotation2d(Math.PI));
        }

        /**
         * Transform a Pose2d for the blue alliance to the complementary Pose2d for the red alliance.
         * @param bluePose - The Pose2d for the robot in the blue alliance.
         * @return         - The Pose2d for the robot in the red alliance.
         */
        public static Pose2d BlueToRedPose(Pose2d bluePose) {
            return new Pose2d(BlueToRedTranslation(bluePose.getTranslation()), BlueToRedRotation(bluePose.getRotation()));
        }

        // Field Coordinate transformations for alliances.
        public static int BlueAlliance = 0;
        public static int RedAlliance = 1;
        public static Pose2d blueToRedTransform = new Pose2d(xMax, yMax, new Rotation2d(Math.PI));

        public static int[] complementaryAprilTag = new int[] {
            0, // Artifact of zero indexing.
            17, // 1
            18, // 2
            19, // 3
            20, // 4
            21,
            22,
            23,
            24,
            25,
            26,
            27,
            28,  
            29,
            30,
            31,
            32,
            1,
            2,
            3,
            4,
            5,
            6,  
            7,
            8,
            9,
            10,
            11,
            12,
            13,
            14,
            15,
            16 
        };

        
    }
    
    public static final class BrakeConstants {
        public static final String kNotBraking = "NotBraking";
        public static final String kUnknown    = "Unknown";
        public static final String kBraking    = "Braking";
    }

    public static final class VisionConstants {
        /**
        * Physical location of the camera on the robot, relative to the center of the robot.
        * Distance in meters, angles in radians
        */

        public static final int NO_TAG_FOUND = -1;
        public static final int MIN_FIDUCIAL_ID = 1;
        public static final int MAX_FIDUCIAL_ID = 32;
        public static final double maximumAmbiguity = 0.2;
        

        public static double rearCameraXOffsetToRobot = Units.inchesToMeters(-12.0);
        public static double rearCameraYOffsetToRobot = Units.inchesToMeters(8.75);
        public static double rearCameraHeightToGround = Units.inchesToMeters(13.5);
        public static double rearCameraRoll  = Units.degreesToRadians(0.0);
        public static double rearCameraPitch = Units.degreesToRadians(0.0); 
        public static double rearCameraYaw   = Units.degreesToRadians(180.0); // Rear facing camera.
        public static final double rearCameraHeading = Units.degreesToRadians(180.0); // Rear facing camera
        public static final Transform3d REAR_APRIL_CAMERA_TO_ROBOT = new Transform3d(
            new Translation3d(rearCameraXOffsetToRobot,rearCameraYOffsetToRobot,rearCameraHeightToGround),
            new Rotation3d(rearCameraRoll, rearCameraPitch, rearCameraYaw)
        );
        public static final Transform3d ROBOT_TO_REAR_APRIL_CAMERA = REAR_APRIL_CAMERA_TO_ROBOT.inverse();


        public static double aprilCameraXOffsetToRobot = Units.inchesToMeters(-3.0);
        public static double aprilCameraYOffsetToRobot = Units.inchesToMeters(9.0);
        public static double aprilCameraHeightToGround = Units.inchesToMeters(20.5);
        public static double aprilCameraRoll  = Units.degreesToRadians(0.0);
        public static double aprilCameraPitch = Units.degreesToRadians(0.0); 
        public static double aprilCameraYaw   = Units.degreesToRadians(0.0); // Front facing camera.
        public static final double aprilCameraHeading = Units.degreesToRadians(0); // Front facing camera
        public static final Transform3d APRIL_CAMERA_TO_ROBOT = new Transform3d(
            new Translation3d(aprilCameraXOffsetToRobot,aprilCameraYOffsetToRobot,aprilCameraHeightToGround),
            new Rotation3d(aprilCameraRoll, aprilCameraPitch, aprilCameraYaw)
        );
        public static final Transform3d ROBOT_TO_APRIL_CAMERA = APRIL_CAMERA_TO_ROBOT.inverse();


        public enum AprilTag {
            UNKNOWN(0),
            RED_OUTPOST(13),
            RED_TOWER(15),
            BLUE_OUTPOST(29),
            BLUE_TOWER(31);
            
            
            private int id;
            private AprilTag(int id) {
                this.id = id;
            }
            public int id() {return id; }

        }
    
    }

    public static final class RotationConstants {
        public static final Rotation2d zero = new Rotation2d(0);
        public static final Rotation2d rotate90 = new Rotation2d(Math.PI/2.0);
        public static final Rotation2d rotate180 = new Rotation2d(Math.PI);
        public static final Rotation2d rotate270 = new Rotation2d(Math.PI*3.0/2.0);

    }

    // DriveConstants and ModuleConstants configured for WestCoast Products (WCP)
    // Swerve X2i modules powered by CTRE Kraken X60 (TalonFX) motors and CTRE CANcoders.
    public static final class DriveConstants {
        public static final double kMaxSpeedMetersPerSecond = 3.0; // Safe initial cap for offseason testing; raise to 4.8-5.2 m/s for competition (X2 12T free speed ~5.62 m/s)
        public static final double kMaxAngularSpeed = 1.25 * Math.PI; // radians per second (smooth bring-up cap; raise to 2-3*PI once tuned)
    
        public static final double kDirectionSlewRate = 1.2; // radians per second
        public static final double kMagnitudeIncreaseSlewRate = 1.5; // normalized speed per second (0 -> 100% in ~0.67s; protects gears & battery)
        public static final double kMagnitudeDecreaseSlewRate = 3.0; // normalized speed per second (crisp braking)
        public static final double kRotationalIncreaseSlewRate = 1.2; // normalized rot per second
        public static final double kRotationalDecreaseSlewRate = 3.0; // normalized rot per second

        // Driving Parameters for PRECISION DrivingMode.  This is a slower mode for more precise positioning.
        public static final double kMaxSpeedMetersPerSecondPM = 1.6; // Limit how violently swerve works in precision mode
        public static final double kMaxAngularSpeedPM = 0.75 * Math.PI; // radians per second
    
        public static final double kDirectionSlewRatePM = 0.6; // radians per second
        public static final double kMagnitudeIncreaseSlewRatePM = 0.8; // normalized speed per second
        public static final double kMagnitudeDecreaseSlewRatePM = 3.6; // normalized speed per second
        public static final double kRotationalIncreaseSlewRatePM = 0.6; // normalized rot per second
        public static final double kRotationalDecreaseSlewRatePM = 4.0;
        
        // Driving Parameters for AGILE DrivingMode: lower top speed, but full speed (or a full stop) in ~0.1 s.
        // That asks for more than the tires can grip, so acceleration is limited by traction and the drive
        // motor current limits instead of by the code. If the wheels slip a lot, lower the slew rates.
        public static final double kMaxSpeedMetersPerSecondAgile = 2.0;
        public static final double kMaxAngularSpeedAgile = kMaxAngularSpeed; // radians per second
        public static final double kMagnitudeSlewRateAgile = 10.0; // normalized speed per second, speeding up and braking
        public static final double kRotationalSlewRateAgile = 10.0; // normalized rot per second

        // Driving Parameters for FULL_SPEED DrivingMode: no speed cap below what the motors can physically do.
        // This is the no-load wheel speed, so the real robot tops out somewhat lower. The code asks for about
        // twice the acceleration the tires can grip, so traction and the motor current limits decide.
        // If the robot slips, tips or browns out, lower kMaxAccelFull (SPEED mode uses 4.5 up / 9 braking).
        public static final double kMaxAccelFull = 20.0; // m/s^2, speeding up and braking
        public static final double kMaxSpeedMetersPerSecondFull = ModuleConstants.kDriveWheelFreeSpeedMetersPerSecond;
        public static final double kMagnitudeSlewRateFull = kMaxAccelFull / kMaxSpeedMetersPerSecondFull; // normalized speed per second
        public static final double kMaxAngularSpeedFull = 4.0 * Math.PI; // radians per second (720 deg/s; the motors' no-load limit is ~885)
        public static final double kRotationalSlewRateFull = 10.0; // normalized rot per second

        // Heading hold (driver translating with the turn stick centered). Only active with a working gyro.
        public static final double kHeadingHoldP = 3.0; // rad/s of correction per rad of heading error
        public static final double kHeadingHoldMaxOmega = 1.0; // rad/s
        public static final double kHeadingHoldDeadbandRad = Units.degreesToRadians(0.5);
        public static final double kHeadingHoldSettledRate = Units.degreesToRadians(10.0); // rad/s
        public static final double kHeadingHoldGiveUpErrorRad = Units.degreesToRadians(20.0);
        public static final double kHeadingHoldMinSpeedMps = 0.05;

        // Chassis configuration
        public static final double kTrackWidth = Units.inchesToMeters(20.25); 
        // Distance between centers of right and left wheels on robot
        public static final double kWheelBase = Units.inchesToMeters(20.25);
        // Distance between front and back wheels on robot

        public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
            new Translation2d(kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

        // Angular offsets of the modules relative to the chassis in radians (keep 0 when using CANcoder magnet offsets below)
        public static final double kFrontLeftChassisAngularOffset = 0.0;
        public static final double kFrontRightChassisAngularOffset = 0.0;
        public static final double kBackLeftChassisAngularOffset = 0.0;
        public static final double kBackRightChassisAngularOffset = 0.0;

        // CANcoder absolute magnet offsets in rotations [-0.5, 0.5).
        // Measured with wheels straight forward at MagnetOffset=0:
        //   FL (38): raw -0.372 -> offset +0.372
        //   FR (39): raw -0.129 -> offset +0.129
        //   BL (41): raw -0.069 -> offset +0.069
        //   BR (40): raw -0.322 -> offset +0.322
        public static final double kFrontLeftEncoderOffsetRotations = 0.372;
        public static final double kFrontRightEncoderOffsetRotations = 0.129;
        public static final double kRearLeftEncoderOffsetRotations = 0.069;
        public static final double kRearRightEncoderOffsetRotations = 0.322;

        // Per-module drive motor inversions (verified on chassis: FR/CANcoder 39 flipped to match FL/BL/BR).
        public static final InvertedValue kFrontLeftDriveInverted = InvertedValue.CounterClockwise_Positive;
        public static final InvertedValue kFrontRightDriveInverted = InvertedValue.CounterClockwise_Positive;
        public static final InvertedValue kRearLeftDriveInverted = InvertedValue.CounterClockwise_Positive;
        public static final InvertedValue kRearRightDriveInverted = InvertedValue.Clockwise_Positive;

        // Swerve X2i steering motor & CANcoder directions (positive must rotate the wheel CCW when viewed from above).
        public static final InvertedValue kTurningMotorInverted = InvertedValue.Clockwise_Positive;
        public static final SensorDirectionValue kCancoderSensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    
        // Kraken X60 (TalonFX) & CANcoder CAN IDs
        public static final int kFrontLeftDrivingCanId = CANConstants.kSwerveLeftFrontDrive;
        public static final int kRearLeftDrivingCanId = CANConstants.kSwerveLeftRearDrive;
        public static final int kFrontRightDrivingCanId = CANConstants.kSwerveRightFrontDrive;
        public static final int kRearRightDrivingCanId = CANConstants.kSwerveRightRearDrive;
    
        public static final int kFrontLeftTurningCanId = CANConstants.kSwerveLeftFrontRotate;
        public static final int kRearLeftTurningCanId = CANConstants.kSwerveLeftRearRotate;
        public static final int kFrontRightTurningCanId = CANConstants.kSwerveRightFrontRotate;
        public static final int kRearRightTurningCanId = CANConstants.kSwerveRightRearRotate;

        public static final int kFrontLeftTurningEncoderCanId = CANConstants.kSwerveLeftFrontCANCoder;
        public static final int kRearLeftTurningEncoderCanId = CANConstants.kSwerveLeftRearCANCoder;
        public static final int kFrontRightTurningEncoderCanId = CANConstants.kSwerveRightFrontCANCoder;
        public static final int kRearRightTurningEncoderCanId = CANConstants.kSwerveRightRearCANCoder;

        public static final boolean kGyroReversed = false;

        public static final double kBackToCenterDistance = Units.inchesToMeters(17.5); //was 15.0 until 3/5/2024
        public static final double kFrontToCenterDistance = Units.inchesToMeters(17.5); //was 15.0 until 3/5/2024
        public static final double kBumperWidth = 0; //TODO Restore Units.inchesToMeters(4.25);
        public static final double kRobotWidth = Units.inchesToMeters(27.18)+kBumperWidth*2.0; // Frame width plus 2 bumpers.
        public static final double kRobotLength = Units.inchesToMeters(27.0)+kBumperWidth*2.0; // Frame length plus 2 bumpers.
        public static final double kApproximateStartingY = FieldConstants.yMax - Units.inchesToMeters(36.0); // Meters (ie near the amp)
        public static final double kStartingOrientation = 0.0; // Starting orientation in radians (ie robot back against the alliance wall)
        public static final Translation2d robotCenterToFrontBumper = new Translation2d(kRobotLength/2, 0);
        public static final Translation2d robotCenterToLeftBumper = new Translation2d(0, kRobotWidth/2);
        public static final Translation2d robotCenterToRearBumper = new Translation2d(-(kRobotLength/2), 0);
                public static final Translation2d robotCenterToRightBumper = new Translation2d(0, -kRobotWidth/2);

        
        /**
         * Returns the translation of the robot's center to the center of the front bumper.
         * @param rotation (radians)
         * @return (x,y) (meters) the translation of the robot's center to the center of the front bumper
         */
        public static final Translation2d rotatedRobotFrontBumper(Rotation2d rotation, double offset) {
            return robotCenterToFrontBumper.plus(new Translation2d(offset, 0.0)).rotateBy(rotation);
        }

        /**
         * Returns the translation of the robot's center to the center of the rear bumper.
         * @param rotation (radians)
         * @return (x,y) (meters) the translation of the robot's center to the center of the rear bumper
         */
        public static final Translation2d rotatedRobotRearBumper(Rotation2d rotation, double offset) {
            return robotCenterToRearBumper.minus(new Translation2d(offset, 0)).rotateBy(rotation.plus(RotationConstants.rotate180));
        }

        /**
         * Returns the translation of the robot's center to the center of the left bumper.
         * @param rotation (radians)
         * @return (x,y) (meters) the translation of the robot's center to the center of the left bumper
         */
        public static final Translation2d rotatedRobotLeftBumper(Rotation2d rotation, double offset) {
            return robotCenterToLeftBumper.plus(new Translation2d(offset, 0.0)).rotateBy(rotation.plus(RotationConstants.rotate270));
        }

/**
         * Returns the translation of the robot's center to the center of the right bumper.
         * @param rotation (radians)
         * @return (x,y) (meters) the translation of the robot's center to the center of the right bumper
         */
        public static final Translation2d rotatedRobotRightBumper(Rotation2d rotation, double offset) {
            return robotCenterToRightBumper.plus(new Translation2d(offset, 0.0)).rotateBy(rotation.plus(RotationConstants.rotate90));
        }


        /**
         * Return a pose for the robot to be backing up to the pose with the center of it's rear bumper touching the pose.
         * @param pose - The pose you want to back up to.  Persumably, an AprilTag's pose.
         * @param offset - (meters) the distance to be away from the pose.
         * @return - The pose of the robot backed up to the pose with the center of it's rear bumper aligned to the pose.
         */
        public static Pose2d robotRearAtPose(Pose2d pose, double offset) {
            Translation2d position = pose.getTranslation().plus(rotatedRobotFrontBumper(pose.getRotation(), offset));
            Rotation2d rotation = pose.getRotation(); // .rotateBy(rotate180);
            return new Pose2d(position, rotation);
        }
    
        /**
         * Return a pose for the robot to be facing the pose with the center of it's front bumper touching the pose.
         * @param pose - The pose you want to face. Persumably, an AprilTag's pose.
         * @param offset - (meters) the distance to be away from the pose.
         * @return - The pose of the robot facing the pose with the center of it's front bumper aligned to the pose.
         */
        public static Pose2d robotFrontAtPose(Pose2d pose, double offset) {
            Translation2d position = pose.getTranslation().plus(rotatedRobotFrontBumper(pose.getRotation(), offset));
            Rotation2d rotation = pose.getRotation().rotateBy(RotationConstants.rotate180);
            return new Pose2d(position, rotation);
        }

         /**
         * Return a pose for the robot to be at the pose with the center of it's left bumper touching the pose.
         * @param pose - The pose you want to face. Persumably, an AprilTag's pose.
         * @param offset - (meters) the distance to be away from the pose.
         * @return - The pose of the robot facing the pose with the center of it's left bumper aligned to the pose.
         */
        public static Pose2d robotLeftAtPose(Pose2d pose, double offset) {
            Translation2d position = pose.getTranslation().plus(rotatedRobotLeftBumper(pose.getRotation(), offset));
            Rotation2d rotation = pose.getRotation().rotateBy(RotationConstants.rotate90);  // +90 to face left
            return new Pose2d(position, rotation);
        }

        /**
         * Return a pose for the robot to be at the pose with the center of it's right bumper touching the pose.
         * @param pose - The pose you want to face. Persumably, an AprilTag's pose.
         * @param offset - (meters) the distance to be away from the pose.
         * @return - The pose of the robot facing the pose with the center of it's right bumper aligned to the pose.
         */
        public static Pose2d robotRightAtPose(Pose2d pose, double offset) {
            Translation2d position = pose.getTranslation().plus(rotatedRobotRightBumper(pose.getRotation(), offset));
            Rotation2d rotation = pose.getRotation().rotateBy(RotationConstants.rotate270); // +270 to face right
            return new Pose2d(position, rotation);
        }
    }

    /**
     * WestCoast Products (WCP) Swerve X2i module constants with CTRE Kraken X60 (TalonFX) motors
     * and on-axis CTRE CANcoders.
     */
    public static final class ModuleConstants {
        /**
         * Official WCP Swerve X2 / X2i drive gear ratio kits (X1-X4) paired with 10T, 11T, or 12T motor pinions.
         * Formula: (54 / pinionTeeth) * (stage2Driven / stage2Driving) * (45 / 15)
         */
        public enum SwerveX2iDriveRatio {
            X1_10T((54.0 / 10.0) * (18.0 / 38.0) * (45.0 / 15.0)), // 7.67:1 (~4.16 m/s @ 6000 RPM)
            X1_11T((54.0 / 11.0) * (18.0 / 38.0) * (45.0 / 15.0)), // 6.98:1 (~4.57 m/s @ 6000 RPM)
            X1_12T((54.0 / 12.0) * (18.0 / 38.0) * (45.0 / 15.0)), // 6.39:1 (~4.99 m/s @ 6000 RPM)
            X2_10T((54.0 / 10.0) * (16.0 / 38.0) * (45.0 / 15.0)), // 6.82:1 (~4.68 m/s @ 6000 RPM)
            X2_11T((54.0 / 11.0) * (16.0 / 38.0) * (45.0 / 15.0)), // 6.20:1 (~5.15 m/s @ 6000 RPM)
            X2_12T((54.0 / 12.0) * (16.0 / 38.0) * (45.0 / 15.0)), // 5.68:1 (~5.62 m/s @ 6000 RPM)
            X3_10T((54.0 / 10.0) * (16.0 / 40.0) * (45.0 / 15.0)), // 6.48:1 (~4.93 m/s @ 6000 RPM)
            X3_11T((54.0 / 11.0) * (16.0 / 40.0) * (45.0 / 15.0)), // 5.89:1 (~5.42 m/s @ 6000 RPM)
            X3_12T((54.0 / 12.0) * (16.0 / 40.0) * (45.0 / 15.0)), // 5.40:1 (~5.91 m/s @ 6000 RPM)
            X4_10T((54.0 / 10.0) * (14.0 / 40.0) * (45.0 / 15.0)), // 5.67:1 (~5.63 m/s @ 6000 RPM)
            X4_11T((54.0 / 11.0) * (14.0 / 40.0) * (45.0 / 15.0)), // 5.15:1 (~6.19 m/s @ 6000 RPM)
            X4_12T((54.0 / 12.0) * (14.0 / 40.0) * (45.0 / 15.0)); // 4.73:1 (~6.75 m/s @ 6000 RPM)

            public final double gearRatio;

            SwerveX2iDriveRatio(double gearRatio) {
                this.gearRatio = gearRatio;
            }
        }

        // Select the gear kit and pinion installed on your WCP Swerve X2i modules.
        public static final SwerveX2iDriveRatio kDriveRatio = SwerveX2iDriveRatio.X2_12T;

        // Swerve X2i physical dimensions & gear reductions
        public static final double kWheelDiameterMeters = Units.inchesToMeters(4.0); // WCP Swerve X2i 4" x 2" wheel
        public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
        public static final double kDrivingMotorReduction = kDriveRatio.gearRatio;
        public static final double kTurningMotorReduction = 12.1; // Constant 12.1:1 across all Swerve X2/X2i configs (10T pinion)

        // Kraken X60 free speed calculations
        public static final double kDrivingMotorFreeSpeedRps = RioConstants.kUsePhoenixPro
            ? KrakenX60Constants.kFreeSpeedRpsFOC
            : KrakenX60Constants.kFreeSpeedRps;
        public static final double kDriveWheelFreeSpeedRps = kDrivingMotorFreeSpeedRps / kDrivingMotorReduction;
        public static final double kDriveWheelFreeSpeedMetersPerSecond = kDriveWheelFreeSpeedRps * kWheelCircumferenceMeters;

        // Drive Kraken X60 Slot 0 gains for Voltage control (used for free non-FOC and Pro FOC VelocityVoltage).
        // Units: kS in Volts, kV in Volts / (wheel rot/s), kA in Volts / (wheel rot/s^2), kP in Volts / (wheel rot/s error).
        public static final double kDrivingS = 0.15;
        public static final double kDrivingV = 12.0 / kDriveWheelFreeSpeedRps;
        public static final double kDrivingA = 0.0;
        public static final double kDrivingP = 0.4; // 0.15 let the four wheels drift apart in speed; back off if the drive buzzes
        public static final double kDrivingI = 0.0;
        public static final double kDrivingD = 0.0;

        // Drive Kraken X60 Slot 0 gains for Phoenix Pro VelocityTorqueCurrentFOC (used only when
        // RioConstants.kUsePhoenixPro && RioConstants.kUseTorqueCurrentFOC are both true).
        // Units: kS in Amps, kV in Amps / (wheel rot/s), kP in Amps / (wheel rot/s error).
        public static final double kDrivingTorqueFOC_S = 5.0;
        public static final double kDrivingTorqueFOC_V = 0.12;
        public static final double kDrivingTorqueFOC_A = 0.0;
        public static final double kDrivingTorqueFOC_P = 6.0;
        public static final double kDrivingTorqueFOC_I = 0.0;
        public static final double kDrivingTorqueFOC_D = 0.0;

        // Steer Kraken X60 Slot 0 gains for Phoenix 6 PositionVoltage (SensorToMechanismRatio = 1.0, ContinuousWrap = true).
        // Units: kS in Volts, kP in Volts / azimuth rotation error, kD in Volts / (azimuth rot/s).
        public static final double kTurningS = 0.10;
        // 18 was too weak to overcome floor friction for the last ~2-3 deg, so wheels sat slightly off-angle.
        // A model of this loop settles cleanly at 36 and starts to overshoot around 50. If a wheel
        // buzzes or shakes on the robot, lower kP toward 25-30 first.
        public static final double kTurningP = 36.0;
        public static final double kTurningI = 0.0;
        public static final double kTurningD = 0.6;

        // Voltage caps, neutral deadband, and anti-spike closed-loop ramp for hardware safety
        public static final double kDrivingPeakVoltage = 12.0;
        public static final double kTurningPeakVoltage = 8.0; // Crisp azimuth voltage cap with floor-scrub headroom
        public static final double kDrivingClosedLoopRampPeriodSeconds = 0.02; // 20 ms ramp softens instantaneous Kraken inrush spikes
        public static final double kTurningClosedLoopRampPeriodSeconds = 0.02; // 20 ms ramp smooths azimuth step responses
        public static final double kNeutralDeadband = 0.01; // 1% deadband prevents motor hum/jitter at zero setpoint

        // Steer Kraken X60 Slot 0 gains for Phoenix Pro PositionTorqueCurrentFOC (used when
        // RioConstants.kUsePhoenixPro && RioConstants.kUseTorqueCurrentFOC are both true).
        // Units: kS in Amps, kP in Amps / azimuth rotation error, kD in Amps / (azimuth rot/s).
        public static final double kTurningTorqueFOC_S = 3.0;
        public static final double kTurningTorqueFOC_P = 250.0;
        public static final double kTurningTorqueFOC_I = 0.0;
        public static final double kTurningTorqueFOC_D = 12.0;

        // Neutral modes
        public static final NeutralModeValue kDrivingMotorNeutralMode = NeutralModeValue.Brake;
        public static final NeutralModeValue kTurningMotorNeutralMode = NeutralModeValue.Brake;

        // Phoenix 6 Current Limits (Stator limits wheel slip & voltage sag; Supply limits protect 40A PDH breakers & roboRIO 2).
        // Phoenix Pro FOC unlocks higher peak stator/torque current safely while still respecting the 40A continuous supply limit.
        public static final double kDrivingStatorCurrentLimitAmps = RioConstants.kUsePhoenixPro ? 100.0 : 80.0;
        public static final double kDrivingPeakTorqueCurrentAmps = 100.0; // Used when Phoenix Pro TorqueCurrentFOC is active
        public static final double kDrivingSupplyCurrentLimitAmps = 60.0;
        public static final double kDrivingSupplyCurrentLowerLimitAmps = 40.0;
        public static final double kDrivingSupplyCurrentLowerTimeSeconds = 0.5;

        public static final double kTurningStatorCurrentLimitAmps = RioConstants.kUsePhoenixPro ? 50.0 : 40.0;
        public static final double kTurningPeakTorqueCurrentAmps = 50.0; // Used when Phoenix Pro TorqueCurrentFOC is active
        public static final double kTurningSupplyCurrentLimitAmps = 30.0; // Short burst limit for azimuth
        public static final double kTurningSupplyCurrentLowerLimitAmps = 20.0; // Sustained limit (safe even on 20A/30A PDH breakers)
        public static final double kTurningSupplyCurrentLowerTimeSeconds = 0.5;

        // Threshold below which small steering commands are held steady to avoid jitter when stationary (m/s)
        public static final double kMinDriveSpeedForSteeringMps = 0.01;
      }

      public static final class AutoConstants {
        public static final double kAutoSlowdown = 1.0; // 1.0 is full speed, 0.5 is half speed, etc.
        public static final double kMaxSpeedMetersPerSecond = DriveConstants.kMaxSpeedMetersPerSecond*kAutoSlowdown;
        public static final double kMaxAccelerationMetersPerSecondSquared = DriveConstants.kMagnitudeIncreaseSlewRate*kAutoSlowdown;
        public static final double kMaxAngularSpeedRadiansPerSecond = Math.PI; //DriveConstants.kMaxAngularSpeed;
        public static final double kMaxAngularSpeedRadiansPerSecondSquared = Math.PI; //2.0; // TODO Undo - DriveConstants.kRotationalIncreaseSlewRate;
    
        public static final double kPXController = 1;
        public static final double kPYController = 1;
        public static final double kPThetaController = 1;
        public static final double kRotationSpeed = -0.05;
        public static final double kShooterTimout = 4.5;
    
        // Constraint for the motion profiled robot angle controller
        public static final TrapezoidProfile.Constraints kThetaControllerConstraints = new TrapezoidProfile.Constraints(
            kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);

        public static final int kRobotMakesThePlan = 0;
        public static final int kDriveOffTheLineAndStop = 1;
        public static final int kDoNothing = 2;
      }
    
      public static final class KrakenX60Constants {
        public static final double kFreeSpeedRpm = 6000.0;
        public static final double kFreeSpeedRpmFOC = 5800.0;
        public static final double kFreeSpeedRps = kFreeSpeedRpm / 60.0;
        public static final double kFreeSpeedRpsFOC = kFreeSpeedRpmFOC / 60.0;
        public static final double kStallTorqueNm = 7.09;
        public static final double kStallTorqueNmFOC = 9.37;
        public static final double kStallCurrentAmps = 366.0;
        public static final double kStallCurrentAmpsFOC = 483.0;
      }

      public static final class NeoMotorConstants {
        public static final double kFreeSpeedRpm = 5676;
      }

    public static final class ColorConstants {
        /* Name: Construction Cone Orange
            URL:  https://www.computerhope.com/cgi-bin/htmlcolor.pl?c=F87431
            RGB:  248, 116, 49
            HSL:  20.20-deg, 93.43%, 58.24%
            HEX: #F87431

            wpilib/util/Color
            https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj/util/Color.html
            There are two constructor signatures available, one for
            Integer values and nother for Double values. If you send a
            Double, the values must be adjusted to a 0 to 1 range from
            0 to 255 when passed as integers. Doubles are used so that we 
            can better control precision if needed.
        */

        public static final double kColorConfidenceThreshold = 0.90;
        public static final int    kColorProximityThreshold  = 300; // higher closer, lower is further away
    }

    public static final class UltrasonicConstants {
        public static final int kUltrasonicAnalogPort = 3;
        public static int kPingChannel = 0;
        public static int kEchoChannel = 1;
        public static double kOffsetToBumper = 0.157; // Meters
    }

    public static final class FeederConstants {
        public static final double maxRPM = 6784.0; // Neo Vortex
        public static final double a = ShooterConstants.a;
        public static final double b = ShooterConstants.b;
        public static final double c = ShooterConstants.c;
        public static final double d = ShooterConstants.d;
        public static final double RPMTolerance = 75;
        public static final double RPMToVolts = 442.5;
        public static final double kP = 0.0001;
        public static final double kI = 0.0; // 0.0003/FeederConstants.maxRPM;
        public static final double kD = 0.0;
        public static final double minOutputPercent = -0.8;
        public static final double maxOutputPercent = 0.8;
        public static final double kV = 12.0/maxRPM * 3000.0 / 2900.0; // Docs say 1.0 should be 12.0 but emperically 12.0 is not right.
                public static final boolean inverted = false;
        public static final double shooterFactor = 1; //0.70; // The feeder needs to run slower than the shooter to prevent jamming.  This factor is multiplied by the shooter output to determine the feeder output.
        }

    public static final class IndexerConstants {
        public static final double minOutputPercent = -0.8;
        public static final double maxOutputPercent = 0.8;
        public static final double maxRPM = 6784.0; // Neo Vortex
        public static final double indexerPercentOutput = 0.4;
        public static final int currentLimit = 60;
    }
    
    public static final class ShooterConstants {
        /* - these were from simulation and did not match real world testing.
        public static final double a = 2.61;
        public static final double b = -26.01;
        public static final double c = 388.7;
        public static final double d = 498;
        */
        // Coefficients from Mar 7th emperical results.
        public static final double a = -35.46628;
        public static final double b = 377.17263;
        public static final double c = -883.33910;
        public static final double d = 3063.16870;
        public static final double RPMTolerance = 75;
        public static final double RPMToVolts = 442.5;
        public static final double kP = 0.0006; //0.0006;
        public static final double kI = 0.0; //0.0003/FeederConstants.maxRPM;
        public static final double kD = 0.0;
        public static final double minOutputPercent = -0.8;
        public static final double maxOutputPercent = 0.8;
        public static final double maxRPM = 6784.0; // Neo Vortex
        public static final double kV = 12.0/maxRPM * 3000.0 / 2900.0 * 2600/2555; // Docs say 1.0 should be 12.0 but emperically 12.0 is not right.
        public static final double kS = 0.0;
        public static final double rotationTolerance = Units.degreesToRadians(2.0);
        public static final int currentLimit = 60;
        public enum ShooterMode {IDLE, AUTO_RANGING, UNJAMMING, FIXED_SPEED };
        public static final boolean inverted = true;
        public static final boolean followerInverted = true;

    }

    public static final class IntakeConstants {
        public static final double pickupFuelSpeed = 0.75;
        public static final double ejectFuelSpeed = -0.75;
        public static final int currentLimit = 60; // Stall limit in Amps to protect 40A PDP breaker during jams
        public static final int freeCurrentLimit = 80; // REV recommended Vortex current limit (Amps) for dynamic intaking torque
        public static final double agitateReversedTime = 0.1; // seconds to reverse intake if stuck
        public static final double agitateForwardTime = 0.5; // seconds to run intake forward after reversing
    }

    public static final class IntakeDeploymentConstants {
        public static final double kIntakeDeploymentUpRPM = 1100;
        public static final double kIntakeDeploymentUpSlowlyRPM = 100;
        public static final double kIntakeDeploymentDownRPM = -800;
        public static final double kIntakeDeploymentShakeUpRPM = -800;
        public static final double kIntakeDeploymentShakeDownRPM = 400;
        public static final double kIntakeDeploymentLoweredPosition = -8.0;
        public static final double kIntakeDeploymentExtraRotations = 2.5; // Number of extra motor rotations past limit switch (tune between 2.0 and 3.0)
        public static final double kIntakeDeploymentSlowDownRPM = -400; // Actively drives down with power to take out arm slop
        public static final double kIntakeDeploymentStallCurrentAmps = 35.0; // Current threshold when hard stop physically stops rotation
        public static final double kIntakeDeploymentLockdownTimeout = 1.0; // Safety timeout (seconds) after hitting limit switch
        public static final int currentLimit = 60; // Amps (restored to 60A so motor has full torque to lift arm against gravity)
        public static final double kP = 0.0004;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double minOutputPercent = -0.80;
        public static final double maxOutputPercent = 0.80;
        public static final double maxRPM = 6784.0; // Neo Vortex
        public static final double kV = 12.0/maxRPM; // Docs say 1.0 should be 12.0 but emperically 12.0 is not right.
        public static final int shakeCycles = 20; // number of periods to move in the same direction before reversing.
        // Constants to convert position in rotations to position in degrees.  These are based on emperical measurements of the mechanism.
        public static final double maxPosition = 9.8;
        public static final double minPosition = 0.0;
        public static final double minRotation = Units.degreesToRadians(0.0);
        public static final double maxRotation = Units.degreesToRadians(90.0);
        public static final double positionToRotationFactor = (maxRotation - minRotation) / (maxPosition - minPosition);
        public static final double maxFeedForwardPercent = 0.3; // The mximum percent output to use for feed forward.
    }

    public static final class BellyConstants {
        public static final double kP = 0.0001;
        public static final double kI = 0.0; // 0.0003/FeederConstants.maxRPM;
        public static final double kD = 0.0;
        public static final double minOutputPercent = -0.8;
        public static final double maxOutputPercent = 0.8;
        public static final double maxRPM = 6784.0; // Neo Vortex
        public static final double kV = 12.0/maxRPM; // Docs say 1.0 should 
        public static final double feedFuelRPM = -600;
    }
   
    
}

