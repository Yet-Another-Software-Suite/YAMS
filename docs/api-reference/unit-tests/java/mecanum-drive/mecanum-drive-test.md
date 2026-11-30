# MecanumDriveTest

**Group:** [mecanum-drive](./)\
**Source:** `vendordep/src/test/java/yams/mechs/MecanumDriveTest.java`

Drives a simulated four wheel mecanum drive (`yams.commands2.mecanum.MecanumDrive`) closed loop and open loop, and checks that it moves the way it is told, keeps its odometry, drives to a pose, publishes its telemetry, live tunes, and runs its commands.

## Setup

* Each drive is a 24 in by 22 in chassis with 6 in wheels on a 10.71:1 gearbox, with a drive kP of 0.4, a velocity feedforward for its motor and a 40 A stator current limit. It has a translation controller of kP 2 and a rotation controller of kP 4, and a maximum speed of 3.5 m/s and 360 deg/s.
* Parameterized tests run on 3 layouts: SPARK MAX, TalonFX and Nova drive motors. A Nova runs its closed loop on the SystemCore, so it checks that open loop driving stops the closed loop and closed loop driving starts it again.
* As in `SwerveDriveTest`, each layout's hardware is built once for the class and only the `MecanumDrive` is rebuilt per test, and each loop sleeps 20 ms so Phoenix, which simulates Talons in real time, can keep up. After each test the wheels are brought to a stop.

## Tests

Tests that are not parameterized use the SPARK MAX layout.

| Test                                                 | What it checks                                                                                                                                                                                                       |
| ---------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `telemetryAndSimRunWithoutCrash`                     | Telemetry and simulation run for 0.5 s without throwing. Runs on every layout.                                                                                                                                       |
| `drivesForwardClosedLoop`                            | 1 m/s forward for 2 s moves more than 1 m forward, less than 0.1 m sideways, turns less than 5°, and ends at 1 m/s (within 0.15). Runs on every layout.                                                             |
| `strafesLeftClosedLoop`                              | 1 m/s left for 2 s moves more than 1 m left (positive Y), less than 0.1 m forward, and turns less than 5°. Runs on every layout.                                                                                     |
| `spinsCounterclockwiseClosedLoop`                    | 2 rad/s spins at that speed (within 0.3), counterclockwise by the gyro, and moves less than 0.1 m. Runs on every layout.                                                                                            |
| `drivesOpenLoopAndBackToClosedLoop`                  | Open loop at half output drives forward with every wheel at a 0.5 duty cycle, then left, then counterclockwise. A closed loop command then starts every wheel's closed loop again and drives at 1 m/s. Runs on every layout. |
| `wheelVoltagesDriveWithoutTheClosedLoop`             | `setWheelVoltages` at 4 V gives every motor 4 V (within 0.25) and drives each wheel forward; `stop()` then brings them to rest with their closed loops. Runs on every layout.                                       |
| `fieldRelativeOpenLoopUsesTheOdometryRotation`       | Facing left, open loop toward the field's +X drives along the field's X and not its Y. Runs on every layout.                                                                                                         |
| `driveCartesianIKMatchesTheKinematicsDirections`     | `driveCartesianIK` duty cycles, through WPILib's `MecanumDriveKinematics`, give the commanded X, Y (left positive) and rotation (counterclockwise positive).                                                          |
| `driveCartesianIKNormalizesLikeWPILib`               | Duty cycles are scaled down only when one exceeds 1, inputs are clamped to [-1, 1], and the gyro angle turns field relative inputs into the robot's frame.                                                           |
| `driveCartesianAppliesTheDeadbandAndMaxOutput`       | Inputs inside the 0.02 default deadband give no output, `setMaxOutput(0.5)` halves every duty cycle, `setDeadband(0)` passes small inputs, and `stopMotor()` stops every wheel.                                      |
| `drivePolarDrivesAtTheAngle`                         | `drivePolar` at 90° sends the duty cycles for driving left.                                                                                                                                                          |
| `wheelVelocitiesAreDesaturatedKeepingTheDirection`   | With a 2 m/s maximum wheel speed, a diagonal under the chassis maximum is scaled so no wheel exceeds 2 m/s and the robot still drives diagonally.                                                                     |
| `needsFourMotorsAndWheelLocations`                   | A config missing a motor, or a wheel location, throws `IllegalArgumentException`.
| `configWheelsAreFixed`                               | The config holds the four wheels as an unmodifiable list, and a clone keeps them.                                                                                                                                                        |
| `feedforwardForcesNeedOnePerWheel`                   | One feedforward force throws `IllegalArgumentException`; four are applied.                                                                                                                                           |
| `resetOdometryLeavesTheGyro`                         | `resetOdometry` and `zeroGyro` set the pose heading and leave the gyro.                                                                                                                                              |
| `fieldRelativeSpeedsUseTheOdometryRotation`          | Facing left, field relative +X is robot relative right.                                                                                                                                                              |
| `visionMeasurementsCorrectThePose`                   | A trusted vision measurement moves the pose.                                                                                                                                                                         |
| `isNearChecksDistanceAndHeading`                     | `isNear` checks both tolerances, and `getDistanceFromPose` measures the distance.                                                                                                                                    |
| `commandsRequireTheSubsystem`                        | Every command, closed and open loop, requires the drive's subsystem.                                                                                                                                                 |
| `driveCommandCallsSpeedSupplier`                     | The drive command reads its supplier.                                                                                                                                                                                |
| `driveToPoseWithTolerancesEndsAtThePoseAndStops`     | Driving to a pose 0.75 m forward and 0.5 m left ends within the tolerances and stops.                                                                                                                                |
| `pidControllersAreOptional`                          | A drive without drive to pose controllers runs, and only `driveToPoseSetpoint` throws `MecanumDriveConfigurationException`.                                                                                          |
| `swerveInputStreamDrivesAMecanumDrive`               | A `SwerveInputStream` on a mecanum drive gives full stick as the drive's maximum speed, and heading control turns toward the heading.                                                                                |
| `telemetryTableHasTheDrive`                          | The drive's table has `.type` `MecanumDrive`, its pose, rotation, gyro, wheel and chassis speeds, and the front left motor's telemetry in a `motors` table.                                                                                         |
| `maximumWheelVelocityIsPublished`                    | `maxWheelVelocity` is published only when the drive has a maximum wheel speed.                                                                                                                                       |
| `wheelTuningDrivesAtTheVelocityThenTheVoltage`       | Live tuning drives every wheel at 1 m/s, spins the robot counterclockwise in place, drives at 4 V without the closed loop, and returns to the closed loop. Runs on every layout.                                     |
| `autoAlignTurnsDriveTuningOff`                       | Turning on auto-align turns wheel drive tuning off.                                                                                                                                                                  |
