# SwerveDrive

**Namespace:** `yams::mechanisms::swerve`\
**Header:** `#include <yams/mechanisms/swerve/SwerveDrive.hpp>`\
**Template:** `template <size_t NumModules = 4>`\
**Java equivalent:** [Java SwerveDrive](../../java-reference/swerve/swerve-drive.md)\
**Doxygen:** [`SwerveDrive`](https://doxygen.yassrobotics.com/yams/classyams_1_1mechanisms_1_1swerve_1_1SwerveDrive.html)

`SwerveDrive<N>` manages a swerve drivetrain with `N` modules (default 4). The template parameter must match the number of modules passed to `SwerveDriveConfig::WithModules(...)`.

{% hint style="info" %}
The C++ API targets WPILib Commands v2 only (`wpi::cmd::CommandPtr`, `wpi::cmd::SubsystemBase`). WPILib has no C++ Commands v3, so there is no C++ equivalent of the Java `yams.commands3` bindings.
{% endhint %}

***

## Constructor

```cpp
explicit SwerveDrive(SwerveDriveConfig* config)
```

***

## Driving

* **`Drive`**: Continuously sets robot-relative speeds from a supplier. Runs indefinitely.
  * Signature: `wpi::cmd::CommandPtr Drive(std::function<wpi::math::ChassisVelocities()> robotRelativeSpeeds)`
* **`DriveToPose`**: Drives to a field-relative pose using the configured translation and rotation PID controllers.
  * Signature: `wpi::cmd::CommandPtr DriveToPose(wpi::math::Pose2d pose)`
* **`SetRobotRelativeChassisSpeeds`**: Sets speeds directly (call from periodic, not a command).
  * Signature: `void SetRobotRelativeChassisSpeeds(wpi::math::ChassisVelocities robotRelativeSpeeds)`
* **`SetFieldRelativeChassisSpeeds`**: Sets field-relative speeds, rotated by `GetRotation()`, the odometry rotation.
  * Signature: `void SetFieldRelativeChassisSpeeds(wpi::math::ChassisVelocities fieldRelativeSpeeds)`
* **`SetSwerveModuleStates`**: Commands module states directly.
  * Signature: `void SetSwerveModuleStates(wpi::util::array<wpi::math::SwerveModuleVelocity, NumModules> states)`
* **`SetSwerveModuleStates`**: Same, optionally forcing the states: forced, they are sent exactly as given, without optimization, the velocity deadband or cosine compensation, so even a slow speed such as 0.1 m/s is driven. Drive live tuning forces its setpoint.
  * Signature: `void SetSwerveModuleStates(wpi::util::array<wpi::math::SwerveModuleVelocity, NumModules> states, bool force)`
* **`LockPose`**: Commands every module to zero speed with its wheel pointed along its location vector (the X pattern) and clears the desired chassis speeds. Call it every loop (for example from a `Run` command) to hold the lock.
  * Signature: `void LockPose()`
* **`SetAzimuthAngles`**: Turns every module to `angle` with zero drive speed, skipping the velocity deadband that would hold the wheels where they are, and clears the desired chassis speeds. Used by the azimuth live tuning.
  * Signature: `void SetAzimuthAngles(wpi::math::Rotation2d angle)`
* **`GetStateFromRobotRelativeChassisSpeeds`**: Converts robot-relative speeds into module states, applying `SwerveDriveConfig::OptimizeRobotRelativeChassisSpeeds(...)` and the configured center of rotation.
  * Signature: `wpi::util::array<wpi::math::SwerveModuleVelocity, NumModules> GetStateFromRobotRelativeChassisSpeeds(wpi::math::ChassisVelocities robotRelativeSpeeds)`

***

## Odometry & pose

| Method                                | Signature                                                                                                | Description                                                                         |
| ------------------------------------- | -------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------- |
| `GetPose`                             | `wpi::math::Pose2d GetPose()`                                                                            | Current estimated robot pose from the pose estimator.                               |
| `ResetOdometry`                       | `void ResetOdometry(wpi::math::Pose2d pose)`                                                             | Resets the estimator to `pose`. The gyro is not changed.                            |
| `ZeroOdometryHeading`                 | `void ZeroOdometryHeading()`                                                                             | Resets the odometry heading to zero, keeping the position. The gyro is not changed. |
| `ZeroGyro`                            | `void ZeroGyro()`                                                                                        | **Deprecated.** Same as `ZeroOdometryHeading()`. Use it instead, or `ResetOdometry(pose)` to set the whole pose. |
| `AddVisionMeasurement`                | `void AddVisionMeasurement(wpi::math::Pose2d robotPose, wpi::units::second_t timestamp)`                 | Fuses a vision pose measurement.                                                    |
| `AddVisionMeasurement` (with stddevs) | `void AddVisionMeasurement(wpi::math::Pose2d, wpi::units::second_t, const wpi::util::array<double, 3>&)` | Vision measurement with custom standard deviations.                                 |
| `SetVisionMeasurementStdDevs`         | `void SetVisionMeasurementStdDevs(const wpi::util::array<double, 3>& stdDevs)`                           | Sets default vision measurement standard deviations.                                |

***

## State queries

* **`GetRobotRelativeSpeed`**: Current robot-relative chassis speeds.
  * Signature: `wpi::math::ChassisVelocities GetRobotRelativeSpeed()`
* **`GetFieldRelativeSpeed`**: Current field-relative chassis speeds.
  * Signature: `wpi::math::ChassisVelocities GetFieldRelativeSpeed()`
* **`GetModulePositions`**: Integrated positions of all modules.
  * Signature: `wpi::util::array<wpi::math::SwerveModulePosition, NumModules> GetModulePositions()`
* **`GetModuleStates`**: Current state of all modules.
  * Signature: `wpi::util::array<wpi::math::SwerveModuleVelocity, NumModules> GetModuleStates()`
* **`GetRotation`**: The robot's rotation from odometry, the heading of `GetPose()`, which vision corrects. Used to turn field-relative speeds into module states.
  * Signature: `wpi::math::Rotation2d GetRotation()`
* **`GetGyroAngle`**: Current gyro heading (the simulated heading in simulation).
  * Signature: `wpi::units::degree_t GetGyroAngle()`
* **`GetDistanceFromPose`**: Translational distance from current pose to `pose`.
  * Signature: `wpi::units::meter_t GetDistanceFromPose(wpi::math::Pose2d pose)`
* **`GetAngleDifferenceFromPose`**: Heading difference to face `pose`.
  * Signature: `wpi::units::degree_t GetAngleDifferenceFromPose(wpi::math::Pose2d pose)`
* **`GetModule`**: Returns a specific module by name, or empty if not found.
  * Signature: `std::optional<SwerveModule*> GetModule(const std::string& name)`
* **`GetDesiredChassisSpeeds`**: Last-commanded robot-relative setpoint (not a measurement).
  * Signature: `wpi::math::ChassisVelocities GetDesiredChassisSpeeds()`
* **`GetDesiredModuleStates`**: Last-commanded module states (not a measurement).
  * Signature: `wpi::util::array<wpi::math::SwerveModuleVelocity, NumModules> GetDesiredModuleStates()`
* **`GetRobotRelativeChassisSpeedsFromState`**: Converts an arbitrary set of module states back into robot-relative chassis speeds.
  * Signature: `wpi::math::ChassisVelocities GetRobotRelativeChassisSpeedsFromState(const wpi::util::array<wpi::math::SwerveModuleVelocity, NumModules>&)`
* **`GetSimPose`**: Returns the simulated ground-truth pose. See below.
  * Signature: `wpi::math::Pose2d GetSimPose()`
* **`GetField2d`**: Returns the `Field2d` the drive already publishes at `Mechanisms/<name>/field`. Use it instead of creating your own `Field2d`.
  * Signature: `wpi::Field2d& GetField2d()`

{% hint style="warning" %}
`GetDesiredChassisSpeeds()` returns a **setpoint**, not the robot's actual measured motion: it is whatever was last passed to `SetRobotRelativeChassisSpeeds(...)` (directly, or via `SetFieldRelativeChassisSpeeds(...)`/`Drive(...)`), cached and republished every `UpdateTelemetry()` call. If nothing has commanded the drive yet, it returns a zeroed `wpi::math::ChassisVelocities`. For the drive's actual measured speed, use `GetRobotRelativeSpeed()` / `GetFieldRelativeSpeed()` instead.
{% endhint %}

{% hint style="info" %}
There's no way to get the underlying `wpi::math::SwerveDrivePoseEstimator` directly. `SwerveDrive` keeps it to itself, so callers can't accidentally call `Update(...)`, `ResetPosition(...)` or `ResetPose(...)` on it. Those would corrupt the pose estimate, by feeding it duplicate or out-of-order samples, or by losing the drive's gyro offset.

Use `GetPose()`, `ResetOdometry(wpi::math::Pose2d)` and `AddVisionMeasurement(...)` instead. They cover everything `SwerveDrive` supports.
{% endhint %}

{% hint style="info" %}
`GetSimPose()` returns a separate, ground-truth `wpi::math::Pose2d`: where the simulated robot really is. It's **not** the same as `GetPose()`, the noisy estimate fused from the gyro and odometry.

* In simulation, `SimIterate()` updates it from a `wpi::math::Twist2d` built from the modules' measured states (their simulated wheel speeds and angles). So a module still turning or speeding up moves the robot as it really would.
* `ResetOdometry(wpi::math::Pose2d)` also snaps it to the given pose, so it stays in sync with the estimate.
* On real hardware, it stays at the configured starting pose.

That makes it a handy "known truth" pose for a simulated vision system (for example, to make fake AprilTag detections), so you can test vision code without a camera.
{% endhint %}

***

## Auto-align (drive to pose) & PID control

* **`DriveToPoseSetpoint`**: Computes one loop's robot-relative `ChassisVelocities` toward `targetPose` using the configured PID controllers. Lower-level building block behind `DriveToPose(...)`; call `ResetTranslationPID()`/`ResetRotationPID()` yourself before looping on this.
  * Signature: `wpi::math::ChassisVelocities DriveToPoseSetpoint(wpi::math::Pose2d targetPose)`
* **`SetTranslationPID`**: Replaces the translation controller used by `DriveToPose(...)`. Only resets the controller (clearing its integrator) if P, I, or D actually changed, so live-tuning doesn't wipe accumulated state every loop.
  * Signature: `void SetTranslationPID(wpi::math::PIDController controller)`
* **`SetRotationPID`**: Replaces the rotation controller used by `DriveToPose(...)`, with the same change-detection guard as `SetTranslationPID`.
  * Signature: `void SetRotationPID(wpi::math::PIDController controller)`
* **`ResetRotationPID`**: Resets the rotation PID controller state.
  * Signature: `void ResetRotationPID()`
* **`ResetTranslationPID`**: Resets the translation PID controller state.
  * Signature: `void ResetTranslationPID()`

{% hint style="info" %}
When both a translation and a rotation controller are set, `SwerveDrive` also publishes a live tuning command through WPILib tunables, at `Mechanisms/<name>/tuning` (see [Telemetry & DataLog](swerve-drive.md#telemetry-and-datalog) below).

* Running it resets both PID controllers.
* Then, every loop, while a tunable `AutoAlignEnabled` boolean is `true`, it calls `DriveToPoseSetpoint(...)` toward a tunable target pose: `autoalign/setpoint/x`, `autoalign/setpoint/y` and `autoalign/setpoint/rot`, under `Tuning/<name>/` in NetworkTables.
* Use it to tune the `WithTranslationController` and `WithRotationController` gains (or drive to any pose) without redeploying.
* The same command also runs the shared module drive and azimuth tuning fields (`modules/drive/*`, `modules/azimuth/*`). See [Telemetry & DataLog](swerve-drive.md#telemetry-and-datalog) below.

`ApplyTuningValues()` applies the tuning values once, as the command does every loop, for running them from your own loop.
{% endhint %}

***

## Lifecycle

| Method            | Signature                                                       | Description                                                 |
| ----------------- | --------------------------------------------------------------- | ----------------------------------------------------------- |
| `UpdateTelemetry` | `void UpdateTelemetry()`                                        | Publishes pose, module states, and speeds to NetworkTables. |
| `SimIterate`      | `void SimIterate()`                                             | Advances swerve simulation by one simulation period of its motor controllers, 20 ms by default. |
| `GetName`         | `std::string GetName() const`                                   | Drivetrain name from config.                                |
| `GetConfig`       | `SwerveDriveConfig& GetConfig()`                                | Returns a reference to the config.                          |
| `GetKinematics`   | `wpi::math::SwerveDriveKinematics<NumModules>& GetKinematics()` | Returns the kinematics object.                              |

The drive is thread safe: every method that reads or changes its state holds the drive's recursive mutex. So `SimIterate()` can run from its own thread, such as a `wpi::Notifier` stepping the simulation every millisecond, while the robot loop drives the robot. The gyro supplier runs while the lock is held, so it must never wait on another thread: see [SwerveDriveConfig](swerve-drive-config.md#builder-methods).

***

## Telemetry & DataLog

`UpdateTelemetry()` publishes the pose, the robot's rotation from odometry (`rotation`, a `Rotation2d`), the gyro's rotation (`gyro`, a `Rotation2d`), chassis speeds and module states to NetworkTables under `Mechanisms/<name>`. Tunable fields go under `Tuning/<name>`. It uses the verbosity set with `SwerveDriveConfig::WithTelemetry(const std::string& name, TelemetryVerbosity)`, and also calls `SwerveModule::UpdateTelemetry()` for each module.

For full control over which fields are published, pass a `telemetry::SwerveDriveTelemetryConfig` to `SwerveDriveConfig::WithTelemetry(name, SwerveDriveTelemetryConfig)`. That covers the fields the live tuning command at `Mechanisms/<name>/tuning` uses:

* the auto-align PID gains `TranslationP/I/D` and `RotationP/I/D`
* the tunable target pose `AutoAlignPoseX`/`AutoAlignPoseY`/`AutoAlignPoseRotation` (`autoalign/setpoint/x`, `/y`, `/rot`), and the `AutoAlignEnabled` boolean
* the shared drive tuning fields `ModulesDriveP/I/D`, `ModulesDriveKs/Kv/Ka`, `ModulesDriveVelocity`, `ModulesDriveTuningEnabled`, `ModulesDriveInPlace`, `ModulesDriveVoltage` and `ModulesDriveVoltageEnabled` (`modules/drive/feedback/p,i,d`, `modules/drive/feedforward/s,v,a`, `modules/drive/velocity`, `modules/drive/enabled`, `modules/drive/inplace`, `modules/drive/voltage/setpoint`, `modules/drive/voltage/enabled`)
* the shared azimuth tuning fields `ModulesAzimuthP/I/D`, `ModulesAzimuthKs/Kv/Ka`, `ModulesAzimuthAngle`, `ModulesAzimuthTuningEnabled`, `ModulesAzimuthVoltage` and `ModulesAzimuthVoltageEnabled` (`modules/azimuth/feedback/p,i,d`, `modules/azimuth/feedforward/s,v,a`, `modules/azimuth/angle`, `modules/azimuth/enabled`, `modules/azimuth/voltage/setpoint`, `modules/azimuth/voltage/enabled`)

The module tuning fields apply to every module on the drive at once, not to one module. Their gains start from the first module's PID controller and `wpi::math::SimpleMotorFeedforward`, not `0`. To also record fields to a WPILib DataLog (to review later in AdvantageScope), call `.WithDataLogName(const std::string&)` on that `SwerveDriveTelemetryConfig`. See [SwerveDriveConfig](swerve-drive-config.md#datalog-telemetry).

{% hint style="warning" %}
`AutoAlignEnabled`, `ModulesDriveTuningEnabled` and `ModulesAzimuthTuningEnabled` can't be on together. `ApplyTuningValues(...)` reads which modes are on, and a mode that's on turns off the ones it outranks (auto-align, then drive tuning, then azimuth tuning), setting their NetworkTables value back to `false`.

* **Auto-align** drives to its target pose every loop.
* **When the modes change**, the new modes' setpoints are sent:
  * **Drive tuning** commands every module through `SwerveDrive::SetSwerveModuleStates(states, true)`. It's forced, so the velocity deadband doesn't hold a slow setpoint such as 0.1 m/s at zero. The modules point at `0°`, or with `ModulesDriveInPlace`, tangent to their position around the robot's center (their location angle plus `90°`), so a positive `ModulesDriveVelocity` spins the robot counterclockwise.
  * **Azimuth tuning** turns every module to exactly the tuned angle, with `0` drive velocity. It's forced too, so optimization never turns a wheel to the opposite angle.
  * **No mode on:** every wheel is held where it is.
* After that, only values that changed are applied.
* **Voltage:** `ModulesDriveVoltageEnabled` and `ModulesAzimuthVoltageEnabled`, while their tuning mode is on, drive the drive or azimuth motors at `ModulesDriveVoltage` or `ModulesAzimuthVoltage` volts instead, without their closed loops, as for characterizing them. The drive wheels point as for drive tuning and aren't optimized. The drive motors are held at the coupling velocity while the azimuth turns. A closed loop that runs on the SystemCore is stopped while its voltage is on, and started again when it turns off.
* **When the tuning command ends**, `SwerveDriveTelemetry::StopTuning(drive)` turns every mode off and applies it once more. So a voltage stops, and the wheels are held.
{% endhint %}

***

## Example

```cpp
yams::mechanisms::swerve::SwerveDriveConfig config;
config.WithSubsystem(this);
// ... configure modules, gyro, speeds ...

yams::mechanisms::swerve::SwerveDrive<4> m_drive{&config};

// In a command factory:
wpi::cmd::CommandPtr DriveCommand(std::function<wpi::math::ChassisVelocities()> speeds) {
    return m_drive.Drive(speeds);
}
```

{% hint style="info" %}
`SwerveDrive<4>` is the most common instantiation. The template parameter must match the number of modules in `SwerveDriveConfig`. Deviating from 4 is rare in FRC.
{% endhint %}

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/cpptest/src/main/cpp/subsystems/SwerveSubsystem.cpp#L139-L159" %}

***

## See also

* [Java SwerveDrive](../../java-reference/swerve/swerve-drive.md)
* [SwerveDriveConfig](swerve-drive-config.md)
* [SwerveModule](swerve-module.md)
* [SwerveInputStream](swerve-input-stream.md)
