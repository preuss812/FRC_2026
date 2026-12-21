package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.HashSet;
import java.util.Set;

import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;
import frc.robot.Constants.ModuleConstants.SwerveX2iDriveRatio;
import frc.robot.Constants.RioConstants;
import frc.robot.subsystems.DriveSubsystemSRX;
import frc.robot.subsystems.SwerveX2iModule;

class SwerveX2iConstantsTest {
    private static final double EPSILON = 1e-6;
    private static final double RATIO_TOLERANCE = 1e-4;

    @Test
    void swerveX2iGearRatiosMatchPublishedValues() {
        assertEquals(12, SwerveX2iDriveRatio.values().length, "Expected 12 WCP Swerve X2i drive ratios");

        assertEquals(7.6737, SwerveX2iDriveRatio.X1_10T.gearRatio, RATIO_TOLERANCE);
        assertEquals(6.9761, SwerveX2iDriveRatio.X1_11T.gearRatio, RATIO_TOLERANCE);
        assertEquals(6.3947, SwerveX2iDriveRatio.X1_12T.gearRatio, RATIO_TOLERANCE);

        assertEquals(6.8211, SwerveX2iDriveRatio.X2_10T.gearRatio, RATIO_TOLERANCE);
        assertEquals(6.2010, SwerveX2iDriveRatio.X2_11T.gearRatio, RATIO_TOLERANCE);
        assertEquals(5.6842, SwerveX2iDriveRatio.X2_12T.gearRatio, RATIO_TOLERANCE);

        assertEquals(6.48, SwerveX2iDriveRatio.X3_10T.gearRatio, EPSILON);
        assertEquals(5.8909, SwerveX2iDriveRatio.X3_11T.gearRatio, RATIO_TOLERANCE);
        assertEquals(5.40, SwerveX2iDriveRatio.X3_12T.gearRatio, EPSILON);

        assertEquals(5.67, SwerveX2iDriveRatio.X4_10T.gearRatio, EPSILON);
        assertEquals(5.1545, SwerveX2iDriveRatio.X4_11T.gearRatio, RATIO_TOLERANCE);
        assertEquals(4.725, SwerveX2iDriveRatio.X4_12T.gearRatio, EPSILON);
    }

    @Test
    void moduleMechanicalConstantsMatchSwerveX2iSpec() {
        assertEquals(12.1, ModuleConstants.kTurningMotorReduction, EPSILON);
        assertEquals(Units.inchesToMeters(4.0), ModuleConstants.kWheelDiameterMeters, EPSILON);
        assertEquals(
            ModuleConstants.kDriveRatio.gearRatio,
            ModuleConstants.kDrivingMotorReduction,
            EPSILON
        );
    }

    @Test
    void driveFeedforwardMatchesNominalVoltageAtFreeSpeed() {
        assertEquals(
            12.0,
            ModuleConstants.kDrivingV * ModuleConstants.kDriveWheelFreeSpeedRps,
            EPSILON
        );
    }

    @Test
    void rio2ConstantsAreWithinSafeOperatingBounds() {
        assertTrue(
            RioConstants.kBrownoutVoltage >= 5.5 && RioConstants.kBrownoutVoltage <= 6.75,
            "kBrownoutVoltage must be between 5.5V and 6.75V, got " + RioConstants.kBrownoutVoltage
        );
        assertTrue(
            RioConstants.kSwerveStatusSignalFrequencyHz >= 50.0,
            "kSwerveStatusSignalFrequencyHz must be >= 50.0 Hz, got "
                + RioConstants.kSwerveStatusSignalFrequencyHz
        );
    }

    @Test
    void phoenixProFlagsDefaultToFreePhoenix6() {
        assertFalse(
            RioConstants.kUsePhoenixPro,
            "kUsePhoenixPro should default to false (free Phoenix 6 out of the box)"
        );
        assertFalse(
            RioConstants.kUseTorqueCurrentFOC,
            "kUseTorqueCurrentFOC should default to false"
        );
        assertEquals(80.0, ModuleConstants.kDrivingStatorCurrentLimitAmps, EPSILON);
        assertEquals(40.0, ModuleConstants.kTurningStatorCurrentLimitAmps, EPSILON);
    }

    @Test
    void phoenixProTorqueCurrentFocParametersAreValid() {
        assertTrue(ModuleConstants.kDrivingPeakTorqueCurrentAmps > 0.0);
        assertTrue(ModuleConstants.kTurningPeakTorqueCurrentAmps > 0.0);

        assertTrue(ModuleConstants.kDrivingTorqueFOC_S > 0.0);
        assertTrue(ModuleConstants.kDrivingTorqueFOC_V > 0.0);
        assertTrue(ModuleConstants.kDrivingTorqueFOC_A >= 0.0);
        assertTrue(ModuleConstants.kDrivingTorqueFOC_P > 0.0);
        assertTrue(ModuleConstants.kDrivingTorqueFOC_I >= 0.0);
        assertTrue(ModuleConstants.kDrivingTorqueFOC_D >= 0.0);

        assertTrue(ModuleConstants.kTurningTorqueFOC_S > 0.0);
        assertTrue(ModuleConstants.kTurningTorqueFOC_P > 0.0);
        assertTrue(ModuleConstants.kTurningTorqueFOC_I >= 0.0);
        assertTrue(ModuleConstants.kTurningTorqueFOC_D > 0.0);
    }

    @Test
    void swerveCanIdsAreUniqueAndMatchPhysicalLayout() {
        // Verify exact physical swerve layout (FRONT = RSL/roboRIO, BACK = Battery/Breakers)
        assertEquals(36, DriveConstants.kFrontLeftDrivingCanId);
        assertEquals(31, DriveConstants.kFrontLeftTurningCanId);
        assertEquals(38, DriveConstants.kFrontLeftTurningEncoderCanId);

        assertEquals(32, DriveConstants.kFrontRightDrivingCanId);
        assertEquals(34, DriveConstants.kFrontRightTurningCanId);
        assertEquals(39, DriveConstants.kFrontRightTurningEncoderCanId);

        assertEquals(37, DriveConstants.kRearLeftDrivingCanId);
        assertEquals(35, DriveConstants.kRearLeftTurningCanId);
        assertEquals(41, DriveConstants.kRearLeftTurningEncoderCanId);

        assertEquals(30, DriveConstants.kRearRightDrivingCanId);
        assertEquals(33, DriveConstants.kRearRightTurningCanId);
        assertEquals(40, DriveConstants.kRearRightTurningEncoderCanId);

        int[] swerveIds = {
            DriveConstants.kFrontLeftDrivingCanId,
            DriveConstants.kFrontRightDrivingCanId,
            DriveConstants.kRearLeftDrivingCanId,
            DriveConstants.kRearRightDrivingCanId,
            DriveConstants.kFrontLeftTurningCanId,
            DriveConstants.kFrontRightTurningCanId,
            DriveConstants.kRearLeftTurningCanId,
            DriveConstants.kRearRightTurningCanId,
            DriveConstants.kFrontLeftTurningEncoderCanId,
            DriveConstants.kFrontRightTurningEncoderCanId,
            DriveConstants.kRearLeftTurningEncoderCanId,
            DriveConstants.kRearRightTurningEncoderCanId
        };

        Set<Integer> uniqueSwerveIds = new HashSet<>();
        for (int id : swerveIds) {
            assertTrue(uniqueSwerveIds.add(id), "Duplicate swerve CAN ID detected: " + id);
        }
        assertEquals(12, uniqueSwerveIds.size());

        // All REV mechanism controllers must have unique IDs among themselves (note: CTRE CANcoder 40
        // and legacy REV SparkMax kIntakeMoterPlus 40 use distinct CAN manufacturer/device-type IDs).
        int[] revMechanismIds = {
            CANConstants.kIntakeMoterPlus,
            CANConstants.kIntakeMotor,
            CANConstants.kFollowerMotor,
            CANConstants.kShooterMotor,
            CANConstants.kFeederMotor,
            CANConstants.kIndexerMotor,
            CANConstants.kIntakeDeploymentMotor,
            CANConstants.kBellyMotor1,
            CANConstants.kBellyMotor2
        };

        Set<Integer> uniqueRevIds = new HashSet<>();
        for (int id : revMechanismIds) {
            assertTrue(uniqueRevIds.add(id), "Duplicate REV mechanism CAN ID detected: " + id);
        }

        // Power distribution IDs must not collide with any swerve device ID
        assertFalse(uniqueSwerveIds.contains(CANConstants.kPDP));
        assertFalse(uniqueSwerveIds.contains(1)); // REV PDH CAN ID instantiated in RobotContainer
    }

    @Test
    void driveKinematicsRoundTripsSampleChassisSpeeds() {
        ChassisSpeeds input = new ChassisSpeeds(2.0, -1.0, 1.5);
        SwerveModuleState[] states = DriveConstants.kDriveKinematics.toSwerveModuleStates(input);
        ChassisSpeeds output = DriveConstants.kDriveKinematics.toChassisSpeeds(states);

        assertEquals(input.vxMetersPerSecond, output.vxMetersPerSecond, EPSILON);
        assertEquals(input.vyMetersPerSecond, output.vyMetersPerSecond, EPSILON);
        assertEquals(input.omegaRadiansPerSecond, output.omegaRadiansPerSecond, EPSILON);
    }

    @Test
    void hardwareSafetyLimitsProtectMotorsAndBreakers() {
        assertTrue(
            DriveConstants.kMaxSpeedMetersPerSecond > 0.0
                && DriveConstants.kMaxSpeedMetersPerSecond <= ModuleConstants.kDriveWheelFreeSpeedMetersPerSecond,
            "Max teleop speed must not exceed wheel free speed"
        );
        assertTrue(
            ModuleConstants.kTurningPeakVoltage > 0.0 && ModuleConstants.kTurningPeakVoltage <= 10.0,
            "Steer peak voltage should be capped safely for bring-up"
        );
        assertTrue(
            ModuleConstants.kDrivingPeakVoltage > 0.0 && ModuleConstants.kDrivingPeakVoltage <= 12.0,
            "Drive peak voltage must not exceed 12V"
        );
        assertTrue(
            ModuleConstants.kDrivingSupplyCurrentLowerLimitAmps <= 40.0
                && ModuleConstants.kDrivingSupplyCurrentLowerLimitAmps
                    <= ModuleConstants.kDrivingSupplyCurrentLimitAmps,
            "Continuous drive supply current limit must protect 40A PDH breakers and be <= burst limit"
        );
        assertTrue(
            ModuleConstants.kTurningSupplyCurrentLimitAmps <= 30.0
                && ModuleConstants.kTurningSupplyCurrentLowerLimitAmps <= 20.0
                && ModuleConstants.kTurningSupplyCurrentLowerLimitAmps
                    <= ModuleConstants.kTurningSupplyCurrentLimitAmps,
            "Steer supply current limits must protect 20A/30A/40A PDH breakers"
        );
        assertTrue(
            ModuleConstants.kDrivingClosedLoopRampPeriodSeconds >= 0.0
                && ModuleConstants.kDrivingClosedLoopRampPeriodSeconds <= 0.25
        );
        assertTrue(
            ModuleConstants.kNeutralDeadband > 0.0 && ModuleConstants.kNeutralDeadband <= 0.05
        );
    }

    @Test
    void swerveModuleHandlesNormalAndFaultInputsSafelyInSimulation() {
        assertTrue(HAL.initialize(500, 0), "WPILib HAL should initialize cleanly");

        SwerveX2iModule module = new SwerveX2iModule(
            DriveConstants.kFrontLeftDrivingCanId,
            DriveConstants.kFrontLeftTurningCanId,
            DriveConstants.kFrontLeftTurningEncoderCanId,
            0.0,
            0.0,
            InvertedValue.CounterClockwise_Positive
        );

        // Normal drive command & simulation step
        module.refreshSignals();
        module.setDesiredState(new SwerveModuleState(2.0, Rotation2d.fromDegrees(45.0)));
        module.pseudoSimulationPeriodic(0.02);
        module.refreshSignals();

        SwerveModulePosition pos = module.getPosition();
        SwerveModuleState state = module.getState();
        assertTrue(Double.isFinite(pos.distanceMeters));
        assertTrue(Double.isFinite(pos.angle.getRadians()));
        assertTrue(Double.isFinite(state.speedMetersPerSecond));

        // Safety guards: null, NaN, and Infinity must never throw or leave non-finite state
        module.setDesiredState(null);
        module.setDesiredState(new SwerveModuleState(Double.NaN, Rotation2d.kZero));
        module.setDesiredState(new SwerveModuleState(Double.POSITIVE_INFINITY, Rotation2d.kZero));
        module.setDesiredState(new SwerveModuleState(1.0, Rotation2d.fromRadians(Double.NaN)));

        // Excessive speed request should clamp cleanly without throwing
        module.setDesiredState(new SwerveModuleState(1000.0, Rotation2d.fromDegrees(-90.0)));
        module.quiesce();
        module.resetEncoders();
        module.stop();
    }

    @Test
    void driveSubsystemVectorSlewDiscretizeAndZeroHoldWorkSafely() {
        assertTrue(HAL.initialize(500, 0), "WPILib HAL should initialize cleanly");

        DriveSubsystemSRX drive = new DriveSubsystemSRX();
        drive.stop();

        // 1. Zero input must command 0 chassis speed and never throw
        drive.drive(0.0, 0.0, 0.0, false, true);
        ChassisSpeeds zeroSpeeds = drive.getRobotCentricChassisSpeeds();
        assertEquals(0.0, zeroSpeeds.vxMetersPerSecond, EPSILON);
        assertEquals(0.0, zeroSpeeds.vyMetersPerSecond, EPSILON);
        assertEquals(0.0, zeroSpeeds.omegaRadiansPerSecond, EPSILON);

        // 2. Diagonal corner (1.0, 1.0) must normalize and accelerate strictly along 45 deg (vx == vy)
        for (int i = 0; i < 60; i++) {
            drive.drive(1.0, 1.0, 0.0, false, true);
            ChassisSpeeds s = drive.getRobotCentricChassisSpeeds();
            assertEquals(s.vxMetersPerSecond, s.vyMetersPerSecond, 1e-6,
                "Vector slew limiting must keep diagonal acceleration strictly straight");
            double speed = Math.hypot(s.vxMetersPerSecond, s.vyMetersPerSecond);
            assertTrue(speed <= DriveConstants.kMaxSpeedMetersPerSecond + 1e-6,
                "Diagonal joystick input must never exceed max speed, got " + speed);
        }

        // 3. Releasing sticks must brake smoothly all the way back to exact zero
        for (int i = 0; i < 30; i++) {
            drive.drive(0.0, 0.0, 0.0, false, true);
        }
        ChassisSpeeds stopped = drive.getRobotCentricChassisSpeeds();
        assertEquals(0.0, stopped.vxMetersPerSecond, EPSILON);
        assertEquals(0.0, stopped.vyMetersPerSecond, EPSILON);

        // 4. Simultaneous translate + rotate uses discretization cleanly without NaN
        drive.drive(1.5, 0.5, 1.2, false);
        ChassisSpeeds discretized = drive.getRobotCentricChassisSpeeds();
        assertTrue(Double.isFinite(discretized.vxMetersPerSecond));
        assertTrue(Double.isFinite(discretized.vyMetersPerSecond));
        assertEquals(1.2, discretized.omegaRadiansPerSecond, EPSILON);

        // 5. setX() and wheelsStraightAhead() still work cleanly at 0 m/s
        drive.setX();
        drive.wheelsStraightAhead();

        // 6. Non-finite inputs must stop safely without throwing
        drive.drive(Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, false, true);
        drive.drive(Double.NaN, 0.0, 0.0, false);
        ChassisSpeeds afterFault = drive.getRobotCentricChassisSpeeds();
        assertEquals(0.0, afterFault.vxMetersPerSecond, EPSILON);
        assertEquals(0.0, afterFault.vyMetersPerSecond, EPSILON);
        assertEquals(0.0, afterFault.omegaRadiansPerSecond, EPSILON);

        drive.stop();
    }
}
