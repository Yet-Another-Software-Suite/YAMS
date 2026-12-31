# MecanumDriveTest

**Group:** [mecanum-drive](./)\
**Source:** `vendordep/src/test/java/yams/mechs/MecanumDriveTest.java`

Drives a simulated four wheel mecanum drive (`yams.commands2.mecanum.MecanumDrive`), closed loop and open loop. Checks that it:

* moves the way it's told
* keeps its odometry, with its wheels or odometry pods
* drives to a pose
* publishes its telemetry, live tunes, and runs its commands

## Setup

* Each drive is a 24in by 22in chassis, with 6in wheels on a 10.71:1 gearbox.
  * Drive kP of 0.4, a velocity feedforward for its motor, and a 40A stator current limit.
  * A translation controller with kP 2, and a rotation controller with kP 4.
  * Maximum speeds of 3.5m/s and 360 deg/s.
* Parameterized tests run on 3 layouts: SPARK MAX, TalonFX and Nova drive motors. A Nova runs its closed loop on the SystemCore, so it checks that open loop driving stops the closed loop and closed loop driving starts it again.
* As in `SwerveDriveTest`, each layout's hardware is built once for the class, and only the `MecanumDrive` is rebuilt per test. Each loop sleeps 20ms, so Phoenix (which simulates Talons in real time) can keep up. After each test, the wheels are brought to a stop.

## Tests

Tests that are not parameterized use the SPARK MAX layout.

* **`telemetryAndSimRunWithoutCrash`**: Telemetry and simulation run for 0.5s without throwing. Runs on every layout.
* **`drivesForwardClosedLoop`**: 1m/s forward for 2s moves more than 1m forward, less than 0.1m sideways, turns less than 5°, and ends at 1m/s (within 0.15). Runs on every layout.
* **`strafesLeftClosedLoop`**: 1m/s left for 2s moves more than 1m left (positive Y), less than 0.1m forward, and turns less than 5°. Runs on every layout.
* **`spinsCounterclockwiseClosedLoop`**: 2rad/s spins at that speed (within 0.3), counterclockwise by the gyro, and moves less than 0.1m. Runs on every layout.
* **`drivesOpenLoopAndBackToClosedLoop`**: Open loop at half output drives forward with every wheel at a 0.5 duty cycle, then left, then counterclockwise. A closed loop command then starts every wheel's closed loop again and drives at 1m/s. Runs on every layout.
* **`wheelVoltagesDriveWithoutTheClosedLoop`**: `setWheelVoltages` at 4V gives every motor 4V (within 0.25) and drives each wheel forward; `stop()` then brings them to rest with their closed loops. Runs on every layout.
* **`fieldRelativeOpenLoopUsesTheOdometryRotation`**: Facing left, open loop toward the field's +X drives along the field's X and not its Y. Runs on every layout.
* **`driveCartesianIKMatchesTheKinematicsDirections`**: `driveCartesianIK` duty cycles, through WPILib's `MecanumDriveKinematics`, give the commanded X, Y (left positive) and rotation (counterclockwise positive).
* **`driveCartesianIKNormalizesLikeWPILib`**: Duty cycles are scaled down only when one exceeds 1, inputs are clamped to [-1, 1], and the gyro angle turns field relative inputs into the robot's frame.
* **`driveCartesianAppliesTheDeadbandAndMaxOutput`**: Inputs inside the 0.02 default deadband give no output, `setMaxOutput(0.5)` halves every duty cycle, `setDeadband(0)` passes small inputs, and `stopMotor()` stops every wheel.
* **`drivePolarDrivesAtTheAngle`**: `drivePolar` at 90° sends the duty cycles for driving left.
* **`wheelVelocitiesAreDesaturatedKeepingTheDirection`**: With a 2m/s maximum wheel speed, a diagonal under the chassis maximum is scaled so no wheel exceeds 2m/s and the robot still drives diagonally.
* **`needsFourMotorsAndWheelLocations`**: A config missing a motor, or a wheel location, throws `IllegalArgumentException`.
* **`configWheelsAreFixed`**: The config holds the four wheels as an unmodifiable list, and a clone keeps them.
* **`feedforwardForcesNeedOnePerWheel`**: One feedforward force throws `IllegalArgumentException`; four are applied.
* **`resetOdometryLeavesTheGyro`**: `resetOdometry` and `zeroGyro` set the pose heading and leave the gyro.
* **`odometryPodsTurnPodTravelIntoRobotMotion`**: Two pods with the gyro's turn, and three pods on their own, turn their readings back into the robot's motion. A pod 3in off center rolls back 1.5in times the turn as the robot turns in place, and that turn moves the robot nowhere.
* **`odometryPodsReadTheirEncoders`**: With a 32mm pod wheel and 500 pulses per revolution, an encoder at 1,250 pulses reads 2.5 wheel turns and one at -500 reads one turn back.
* **`threeOdometryPodsNeedTheForwardPodsApart`**: Three pods whose forward pods are the same distance from the center sideways throw `IllegalArgumentException`.
* **`odometryPodsTrackTheSimulatedPose`**: A drive with two pods, then three, each a WPILib `QuadratureEncoder` moved by `QuadratureEncoderSim`, strafes and turns from (1, 1, 30°) for 2s. Its pose stays with the simulated robot: within 1cm and 0.5° with three pods, and within 10cm and 5° with two, whose heading comes from the simulated gyro. The forward pod's encoder counts and reports its rate.
* **`fieldRelativeSpeedsUseTheOdometryRotation`**: Facing left, field relative +X is robot relative right.
* **`visionMeasurementsCorrectThePose`**: A trusted vision measurement moves the pose.
* **`isNearChecksDistanceAndHeading`**: `isNear` checks both tolerances, and `getDistanceFromPose` measures the distance.
* **`commandsRequireTheSubsystem`**: Every command, closed and open loop, requires the drive's subsystem.
* **`driveCommandCallsSpeedSupplier`**: The drive command reads its supplier.
* **`driveToPoseWithTolerancesEndsAtThePoseAndStops`**: Driving to a pose 0.75m forward and 0.5m left ends within the tolerances and stops.
* **`pidControllersAreOptional`**: A drive without drive to pose controllers runs, and only `driveToPoseSetpoint` throws `MecanumDriveConfigurationException`.
* **`swerveInputStreamDrivesAMecanumDrive`**: A `SwerveInputStream` on a mecanum drive gives full stick as the drive's maximum speed, and heading control turns toward the heading.
* **`telemetryTableHasTheDrive`**: The drive's table has `.type` `MecanumDrive`, its pose, rotation, gyro, wheel and chassis speeds, and the front left motor's telemetry in a `motors` table.
* **`maximumWheelVelocityIsPublished`**: `maxWheelVelocity` is published only when the drive has a maximum wheel speed.
* **`wheelTuningDrivesAtTheVelocityThenTheVoltage`**: Live tuning drives every wheel at 1m/s, spins the robot counterclockwise in place, drives at 4V without the closed loop, and returns to the closed loop. Runs on every layout.
* **`autoAlignTurnsDriveTuningOff`**: Turning on auto-align turns wheel drive tuning off.
* **`simIterateWaitsForTheDrivesLock`**: While the test holds the drive's lock, `simIterate` and `updateTelemetry` from another thread wait for it, and run once it is released.
* **`concurrentUseNeverLocksUp`**:
  * A `Notifier` steps the simulation every millisecond.
  * A vision thread calls `addVisionMeasurement` as fast as it can.
  * Another thread runs `updateTelemetry`, drives closed loop and open loop, reads the pose and wheels, resets odometry, and sets the vision standard deviations, 500 times.

  That loop finishes within 30s, the JVM finds no deadlocked threads, the `Notifier` and the vision thread keep running, and no thread throws.
