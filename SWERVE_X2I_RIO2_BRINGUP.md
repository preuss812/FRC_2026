# Team 812 Bring-Up Guide: roboRIO 2.0 + WCP Swerve X2i + Kraken X60

This guide covers bringing up the 2027 drivetrain transition from roboRIO 1 / MAXSwerve to **roboRIO 2.0**, **WCP Swerve X2i** modules, **CTRE Kraken X60 (TalonFX)** motors, and **CTRE CANcoders**.

All tunable values referenced below live in `team812/src/main/java/frc/robot/Constants.java`.

---

## 1. roboRIO 2.0 Setup

1. **Image the roboRIO 2.0** using the **WPILib 2026 roboRIO Imaging Tool**:
   - Select the latest **2026** image compatible with GradleRIO `2026.2.1` (e.g., `FRC_roboRIO2_2026_vX.Y.Z`).
   - Set **Team Number** to **812** and click **Reformat**.
2. **Verify Firmware & Libraries**:
   - Confirm Phoenix 6 firmware is up to date on all 8 Kraken X60s and 4 CANcoders using **Phoenix Tuner X** (matching Phoenix 6 `26.3.1`).
   - Update REVLib firmware on mechanism controllers if prompted in REV Hardware Client.
3. **Brownout Voltage (`RioConstants.kBrownoutVoltage`)**:
   - Configured in software to **`6.3 V`** (lowered from the roboRIO 2 default of `6.75 V`).
   - This prevents premature Stage 2 brownouts during high-current Kraken X60 acceleration peaks while staying safely above the Stage 3 reboot threshold (`~4.5 V`).
   - Monitor battery voltage and brownout events in Driver Station logs after hard acceleration tests.
4. **SD Card Data Logging (`RioConstants.kEnableDataLogging`)**:
   - Insert a FAT32-formatted microSD card (recommended >= 8 GB) into the roboRIO 2.0.
   - `kEnableDataLogging = true` enables WPILib `DataLogManager` to record `.wpilog` files (NetworkTables + Driver Station data) to the microSD card automatically.
   - Verify a new `.wpilog` file appears under `/U/logs` (or via AdvantageScope) after booting the robot.
5. **CAN Utilization Monitoring**:
   - `RioConstants.kSwerveStatusSignalFrequencyHz` is set to **`100.0 Hz`** for the built-in 1 Mbps `"rio"` CAN bus (2x oversampling over the 50 Hz `TimedRobot` loop).
   - Check CAN bus utilization in **Driver Station** or **Phoenix Tuner X** while driving and running all mechanisms simultaneously.
   - Keep utilization comfortably below **~70%**. If it climbs above 70%, either reduce `kSwerveStatusSignalFrequencyHz` (e.g., to `50.0` Hz) or install a CANivore (see Section 6).

---

## 2. CAN ID Map

All swerve devices sit on `CANConstants.kSwerveCanBus` (`CANBus.roboRIO()` by default). Mechanism motors remain on their existing REV CAN IDs.

| CAN ID | Device | Subsystem / Role | Constant |
|---:|---|---|---|
| **1** | REV PDH | Power Distribution Hub | Instantiated in `RobotContainer.java` (`kPDP = 0` in `CANConstants` is legacy) |
| **30** | Kraken X60 (TalonFX) | Back Right **Drive** (BR edge) | `CANConstants.kSwerveRightRearDrive` |
| **31** | Kraken X60 (TalonFX) | Front Left **Steer / Rotate** (FL edge) | `CANConstants.kSwerveLeftFrontRotate` |
| **32** | Kraken X60 (TalonFX) | Front Right **Steer / Rotate** (FR edge) | `CANConstants.kSwerveRightFrontRotate` |
| **33** | Kraken X60 (TalonFX) | Back Right **Steer / Rotate** (BR edge) | `CANConstants.kSwerveRightRearRotate` |
| **34** | Kraken X60 (TalonFX) | Front Right **Drive** (FR edge) | `CANConstants.kSwerveRightFrontDrive` |
| **35** | Kraken X60 (TalonFX) | Back Left **Steer / Rotate** (BL edge) | `CANConstants.kSwerveLeftRearRotate` |
| **36** | Kraken X60 (TalonFX) | Front Left **Drive** (Front edge) | `CANConstants.kSwerveLeftFrontDrive` |
| **37** | Kraken X60 (TalonFX) | Back Left **Drive** (Back edge) | `CANConstants.kSwerveLeftRearDrive` |
| **38** | CTRE CANcoder | Front Left **Azimuth** | `CANConstants.kSwerveLeftFrontCANCoder` |
| **39** | CTRE CANcoder | Front Right **Azimuth** | `CANConstants.kSwerveRightFrontCANCoder` |
| **40** | CTRE CANcoder | Back Right **Azimuth** *(separate CAN device type from REV ID 40)* | `CANConstants.kSwerveRightRearCANCoder` |
| **41** | CTRE CANcoder | Back Left **Azimuth** | `CANConstants.kSwerveLeftRearCANCoder` |
| **40** | REV Controller | Intake Motor Plus | `CANConstants.kIntakeMoterPlus` |
| **43** | REV Controller | Intake Motor | `CANConstants.kIntakeMotor` |
| **44** | REV Controller | Follower Motor (reserved) | `CANConstants.kFollowerMotor` |
| **45** | REV Controller | Shooter Motor | `CANConstants.kShooterMotor` |
| **46** | REV Controller | Feeder Motor | `CANConstants.kFeederMotor` |
| **47** | REV Controller | Indexer Motor | `CANConstants.kIndexerMotor` |
| **48** | REV Controller | Intake Deployment Motor | `CANConstants.kIntakeDeploymentMotor` |
| **50** | REV Controller | Belly Motor 1 | `CANConstants.kBellyMotor1` |
| **51** | REV Controller | Belly Motor 2 | `CANConstants.kBellyMotor2` |

> Assign each TalonFX and CANcoder its ID in **Phoenix Tuner X** before deploying robot code. Do not leave any new CTRE device at factory default ID `0`.

---

## 3. Selecting the Swerve X2i Gear Kit & Pinion

Open `Constants.java` and set `ModuleConstants.kDriveRatio` to match the physical WCP Swerve X2i gear kit and motor pinion installed on the robot (currently set to **`SwerveX2iDriveRatio.X2_12T`**):

```java
public static final SwerveX2iDriveRatio kDriveRatio = SwerveX2iDriveRatio.X2_12T;
```

Formula: `(54 / pinionTeeth) * (stage2Driven / stage2Driving) * (45 / 15)` with 4.0" wheels. Steering reduction is fixed at **`12.1:1`** across all Swerve X2i configs.

| Enum Value | Stage 2 Gears | Pinion | Gear Ratio | Free Speed @ 6000 RPM (non-FOC) | Free Speed @ 5800 RPM (FOC) |
|---|---:|---:|---:|---:|---:|
| `X1_10T` | 18T / 38T | 10T | 7.6737:1 | 4.16 m/s (13.65 ft/s) | 4.02 m/s |
| `X1_11T` | 18T / 38T | 11T | 6.9761:1 | 4.58 m/s (15.01 ft/s) | 4.42 m/s |
| `X1_12T` | 18T / 38T | 12T | 6.3947:1 | 4.99 m/s (16.38 ft/s) | 4.83 m/s |
| `X2_10T` | 16T / 38T | 10T | 6.8211:1 | 4.68 m/s (15.35 ft/s) | 4.52 m/s |
| `X2_11T` | 16T / 38T | 11T | 6.2010:1 | 5.15 m/s (16.89 ft/s) | 4.98 m/s |
| `X2_12T` *(default)* | 16T / 38T | 12T | 5.6842:1 | 5.62 m/s (18.42 ft/s) | 5.43 m/s |
| `X3_10T` | 16T / 40T | 10T | 6.4800:1 | 4.93 m/s (16.16 ft/s) | 4.76 m/s |
| `X3_11T` | 16T / 40T | 11T | 5.8909:1 | 5.42 m/s (17.78 ft/s) | 5.24 m/s |
| `X3_12T` | 16T / 40T | 12T | 5.4000:1 | 5.91 m/s (19.39 ft/s) | 5.71 m/s |
| `X4_10T` | 14T / 40T | 10T | 5.6700:1 | 5.63 m/s (18.47 ft/s) | 5.44 m/s |
| `X4_11T` | 14T / 40T | 11T | 5.1545:1 | 6.19 m/s (20.32 ft/s) | 5.99 m/s |
| `X4_12T` | 14T / 40T | 12T | 4.7250:1 | 6.76 m/s (22.16 ft/s) | 6.53 m/s |

`ModuleConstants.kDrivingV` and `kDriveWheelFreeSpeedRps` recompute automatically from `kDriveRatio` and `RioConstants.kUsePhoenixPro`. Also confirm `DriveConstants.kMaxSpeedMetersPerSecond` does not exceed the selected kit's free speed (lower to `~1.5 m/s` for initial lab testing).

---

## 4. Zeroing CANcoder Offsets

Zero all 4 azimuth offsets before enabling closed-loop steering:

1. Place the robot on **blocks** (wheels off the ground) and **disable** the robot.
2. Physically align all 4 wheels straight **forward (+X)** using a straightedge/board across the wheel pairs.
   - Ensure the bevel gears on all 4 modules face consistently (e.g., all inward or all outward symmetrically — record which way you choose, because it determines drive inversion).
3. Open **Phoenix Tuner X** and connect to the roboRIO.
4. For each CANcoder (`38`, `39`, `41`, `40`):
   - Make sure the Tuner X Magnet Offset is `0.0` (so you read the true raw position) **OR** read `Absolute Position` after zeroing the offset in Tuner X.
   - Record the raw `Absolute Position` in **rotations** (range `[-0.5, 0.5)`).
5. Enter the **negated** value for each module in `DriveConstants` (`Constants.java`):
   - CANcoder `38` (Front Left): `kFrontLeftEncoderOffsetRotations = -(rawFL)`
   - CANcoder `39` (Front Right): `kFrontRightEncoderOffsetRotations = -(rawFR)`
   - CANcoder `41` (Back Left): `kRearLeftEncoderOffsetRotations = -(rawRL)`
   - CANcoder `40` (Back Right): `kRearRightEncoderOffsetRotations = -(rawRR)`
6. Keep `kFrontLeftChassisAngularOffset` .. `kBackRightChassisAngularOffset` at `0.0` when using CANcoder magnet offsets.
7. Redeploy code and verify in SmartDashboard / AdvantageScope / Phoenix Tuner X that all 4 module angles read `0.0 ± 0.01` rotations when aligned straight forward.

---

## 5. Verifying Steering & Drive Inversions Safely (On Blocks)

**Keep the robot securely on blocks with clear space around all 4 wheels.**

### Step A — Check CANcoder Sensor Direction
1. While disabled, hand-rotate each wheel **counter-clockwise (CCW) when viewed from above**.
2. Confirm its CANcoder `Absolute Position` **increases**.
3. If it decreases, flip `DriveConstants.kCancoderSensorDirection` (between `CounterClockwise_Positive` and `Clockwise_Positive`).

### Step B — Check Steering Motor Inversion
1. Enable in a low-speed / test mode and command a small positive steering output (or gently push a wheel off zero and watch the controller return it to zero).
2. The wheel must rotate **CCW when viewed from above** for positive motor output and cleanly hold `0°` without oscillating or spinning away endlessly.
3. If a module runs away from its setpoint instead of correcting toward it, flip `DriveConstants.kTurningMotorInverted` (if all 4 behave the same) or verify that the CANcoder is paired to the matching steer TalonFX.

### Step C — Check Drive Motor Inversions
1. With all 4 wheels pointed straight forward (`0°`), command a gentle **+X (forward)** translation (e.g., `0.2` m/s).
2. Every wheel must spin so that the bottom of the tire moves **rearward** (propelling the robot **forward**).
3. If any module spins backward, toggle its corresponding constant in `DriveConstants`:
   - `kFrontLeftDriveInverted`
   - `kFrontRightDriveInverted`
   - `kRearLeftDriveInverted`
   - `kRearRightDriveInverted`
   (Defaults assume left/right mirrored bevel gears: `CounterClockwise_Positive` on left, `Clockwise_Positive` on right.)

### Step D — First Floor Check
1. Temporarily lower `DriveConstants.kMaxSpeedMetersPerSecond` to `1.5` m/s.
2. Put the robot on the floor in open space and test slowly:
   - Forward (`+X`), backward (`-X`)
   - Left strafe (`+Y`), right strafe (`-Y`)
   - CCW rotation (`+ω`), CW rotation (`-ω`)
3. **Offseason no-gyro mode (`RioConstants.kUseGyro = false`, default):** The drivetrain skips NavX initialization and automatically drives **robot-relative** (with no Red-alliance stick flip) so you can test the swerve base without a gyro installed. Once you install a NavX gyro, set `RioConstants.kUseGyro = true` to re-enable field-relative driving and verify `DriveConstants.kGyroReversed` before raising `kMaxSpeedMetersPerSecond`.

---

## 6. Optional Upgrades

### Phoenix Pro Upgrade Path (`RioConstants.kUsePhoenixPro` & `kUseTorqueCurrentFOC`)
No Phoenix Pro license is required out of the box. The codebase supports all three modes via two flags in `RioConstants`:

| Mode | `kUsePhoenixPro` | `kUseTorqueCurrentFOC` | Control Requests & Feedback | Stator / Torque Limits |
|---|:---:|:---:|---|---|
| **Free Phoenix 6 *(default)*** | `false` | `false` | Non-FOC `VelocityVoltage` / `PositionVoltage` + `RemoteCANcoder` | Drive `80 A`, Steer `40 A` |
| **Phoenix Pro FOC Voltage *(1-flag upgrade)*** | `true` | `false` | FOC `VelocityVoltage` / `PositionVoltage` + `FusedCANcoder` (+32% stall torque: `9.37` vs `7.09 N·m`, free speed `5800` vs `6000` RPM, same Voltage PID units) | Drive `100 A`, Steer `50 A` |
| **Phoenix Pro TorqueCurrentFOC *(optional)*** | `true` | `true` | `VelocityTorqueCurrentFOC` / `PositionTorqueCurrentFOC` + `FusedCANcoder` (direct Amp-based torque control using `kDrivingTorqueFOC_*` and `kTurningTorqueFOC_*`) | Drive `100 A` peak torque, Steer `50 A` peak torque |

- Keep both flags **`false`** until Phoenix Pro licenses are purchased and activated on **all 8 Kraken X60s and all 4 CANcoders** in Phoenix Tuner X.
- When upgrading later, start with `kUsePhoenixPro = true` and `kUseTorqueCurrentFOC = false` for a plug-and-play upgrade (`ModuleConstants.kDrivingMotorFreeSpeedRps`, `kDrivingV`, and stator limits update automatically).
- Only enable `kUseTorqueCurrentFOC = true` once you are ready to tune the Amp-based gains (`kDrivingTorqueFOC_S/V/A/P/I/D` and `kTurningTorqueFOC_S/P/I/D`) for maximum acceleration response.

### CANivore Upgrade (`CANConstants.kSwerveCanBus`)
- Default: `CANBus.roboRIO()` (1 Mbps built-in `"rio"` bus).
- If you add a CTRE CANivore for higher-rate odometry (e.g., 250 Hz) or to offload the roboRIO CAN bus:
  1. Wire the 8 TalonFXs, 4 CANcoders, and Pigeon (if applicable) onto the CANivore with a 120 Ω terminating resistor at the end of the chain.
  2. Name the bus (e.g., `"canivore"`) in Phoenix Tuner X.
  3. Change `CANConstants.kSwerveCanBus` to:
     ```java
     public static final CANBus kSwerveCanBus = new CANBus("canivore");
     ```
  4. You may then raise `RioConstants.kSwerveStatusSignalFrequencyHz` (e.g., to `250.0` Hz) and monitor utilization in Phoenix Tuner X.

---

## 7. Next Tuning Steps

Once driving reliably on the floor:

1. **Verify Chassis Geometry**:
   - Measure the center-to-center distance between left/right wheels (`DriveConstants.kTrackWidth`) and front/rear wheels (`DriveConstants.kWheelBase`). Both currently default to `Units.inchesToMeters(20.25)` — update if the new frame changed.
   - Update `kBumperWidth`, `kRobotWidth`, and `kRobotLength` to match final bumpers.
2. **Drive Characterization (SysId)**:
   - Run **WPILib SysId** (quasistatic + dynamic, forward + reverse) on a flat, high-traction surface to measure empirical drive gains (`kS`, `kV`, `kA`) for `VelocityVoltage`.
   - Enter measured values into `ModuleConstants.kDrivingS`, `kDrivingV`, `kDrivingA`, and tune `kDrivingP` (starting from `0.15`) using step-response plots in AdvantageScope.
   - Note: `kDrivingV` uses **wheel rotations/sec** (`Volts / (wheel rot/s)`) because `SensorToMechanismRatio = kDrivingMotorReduction`.
3. **Steer PID Tuning**:
   - Command 90° and 180° step changes in steering angle and log azimuth setpoint vs. measurement.
   - Tune `ModuleConstants.kTurningP` (default `36.0`), `kTurningD` (default `0.4`), and `kTurningS` (default `0.10`) for snappy convergence with minimal overshoot and no audible buzz. Steer voltage is capped at `kTurningPeakVoltage = 8.0 V` for bring-up safety (can be raised to `10–12 V` once steering direction and PID are verified).
4. **Restore Competition Limits**:
   - After validating steering, odometry, and driver control, raise `DriveConstants.kMaxSpeedMetersPerSecond` from the safe `3.0` m/s offseason default to your desired competition cap (e.g., `4.8`–`5.2` m/s for `X2_12T`), and `DriveConstants.kMaxAngularSpeed` from `2*PI` to `3*PI` rad/s if desired.
   - Re-verify current limits (`kDrivingStatorCurrentLimitAmps`: `80.0 A` free / `100.0 A` Pro; `kTurningStatorCurrentLimitAmps`: `40.0 A` free / `50.0 A` Pro; `kDrivingSupplyCurrentLimitAmps = 60.0` / `40.0` A after `0.5` s) against PDH breaker trip logs during sustained defense/pushing tests.
