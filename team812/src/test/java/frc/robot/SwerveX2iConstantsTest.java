package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.HashSet;
import java.util.Set;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;
import frc.robot.Constants.ModuleConstants.SwerveX2iDriveRatio;
import frc.robot.Constants.RioConstants;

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
    void swerveCanIdsAreUniqueAndDoNotCollideWithMechanisms() {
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

        int[] mechanismAndPowerIds = {
            CANConstants.kIntakeMoterPlus,
            CANConstants.kIntakeMotor,
            CANConstants.kFollowerMotor,
            CANConstants.kShooterMotor,
            CANConstants.kFeederMotor,
            CANConstants.kIndexerMotor,
            CANConstants.kIntakeDeploymentMotor,
            CANConstants.kBellyMotor1,
            CANConstants.kBellyMotor2,
            CANConstants.kPDP,
            1 // REV PDH CAN ID instantiated in RobotContainer
        };

        for (int id : mechanismAndPowerIds) {
            assertFalse(
                uniqueSwerveIds.contains(id),
                "Swerve CAN ID collision with mechanism/power CAN ID: " + id
            );
        }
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
}
