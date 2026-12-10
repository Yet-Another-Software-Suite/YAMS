---
icon: chart-line
---

# Input stream telemetry and live tuning

A [`SwerveInputStream`](./) can publish what it is doing, and let you change its deadband, scales and limits from a dashboard while you drive.

Telemetry is off until you call [`withTelemetry(name, verbosity)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning) on a stream. It publishes every time the stream is read with [`get()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods), so there is nothing to call each loop.

| Verbosity | Publishes                                                                                                                                       |
| --------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| `LOW`     | The current drive mode                                                                                                                          |
| `MID`     | Also the stream's configuration, read-only, and the [rotation controller's inputs](swerve-input-stream-telemetry.md#rotation-controller-inputs) |
| `HIGH`    | Also editable copies of the configuration, and a `Live Tuning` command on the dashboard                                                         |

Call [`withTelemetry`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning) last, after the rest of the configuration, so the dashboard starts with the configured values. Calling it again replaces the stream's telemetry. To stop publishing, such as before replacing a stream with one of the same name, call [`getTelemetry().get().close()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning).

## Rotation controller inputs

When the stream turns the robot to a heading, it can show you how well it's getting there. That's in `HEADING`, `AIM` and `TRANSLATION_ONLY` mode. At `MID` and above, it publishes two values under `SwerveInputStream/<name>/rotationController`:

* **`measurement`**: the robot's heading on the field, in radians.
* **`setpoint`**: the heading it's turning to, in radians. In `AIM`, that's the aim heading.

Graph the two together while you hold the aim or heading button. The gap between them is the controller's error:

* Slow to reach the setpoint: raise `kP`.
* Overshoots and wobbles: lower `kP`, or add some `kD`.

Tune the gains in [`SwerveDriveConfig`](../mechanism-configs/swerve-drive-config.md#auto-align-controllers). While you spin the robot with the stick, both values are `NaN`, so the graph shows a gap.

To use them in your own code, such as to show the heading error to the driver, read [`getRotationControllerMeasurement()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods) and [`getRotationControllerSetpoint()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods). They're empty while you spin the robot with the stick.

{% tabs %}
{% tab title="Commands v2" %}
In `SwerveSubsystem.getChassisSpeedsSupplier(...)` from the [tutorial](../../tutorials/swerve-drive/driving.md), [`withTelemetry`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning) goes last:

```java
return SwerveInputStream.of(drive, translationX, translationY)
    .withControllerRotationAxis(rotation)
    .withDeadband(0.05)
    .withScaleTranslation(0.8)
    .withTelemetry("Driver", TelemetryVerbosity.HIGH);
```

The `Live Tuning` command is a Commands v2 `Command`.
{% endtab %}

{% tab title="Commands v3" %}
In `SwerveMechanism.getChassisSpeedsSupplier(...)` from the [tutorial](../../tutorials/swerve-drive/driving.md), [`withTelemetry`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning) goes last:

```java
return SwerveInputStream.of(drive, translationX, translationY)
    .withControllerRotationAxis(rotation)
    .withDeadband(0.05)
    .withScaleTranslation(0.8)
    .withTelemetry("Driver", TelemetryVerbosity.HIGH);
```

The `Live Tuning` command is a Commands v3 `Command`, published through `CommandTunable`. If an op mode builds a new stream with the same name, close the old stream's telemetry first, with [`oldStream.getTelemetry().ifPresent(SwerveInputStreamTelemetry::close)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning).
{% endtab %}

{% tab title="C++" %}
In `SwerveSubsystem::DriveWithSticks(...)` from the [tutorial](../../tutorials/swerve-drive/driving.md), `WithTelemetry` goes last:

```cpp
m_inputStream.emplace(
    utility::SwerveInputStream<4>::Of(m_drive.value(), translationX, translationY)
        .WithControllerRotationAxis(rotation)
        .WithDeadband(0.05)
        .WithScaleTranslation(0.8)
        .WithTelemetry("Driver", Cfg::TelemetryVerbosity::HIGH));
```

C++ works the same way. The verbosities are `LOW`, `MEDIUM` (Java's `MID`) and `HIGH`, and `NONE` turns telemetry off. `GetTelemetry()` gives you the telemetry, and its `GetLiveTuningCommand()` gives you the `Live Tuning` command.

The stream is a value type, so ownership works differently from Java:

* `WithTelemetry` stores the name and verbosity. The telemetry starts the first time the stream is read, so the copies made while building a stream don't publish.
* The stream owns its telemetry and stops publishing when it is destroyed.
* A copy of a stream keeps the telemetry settings and publishes under the same name once it is read. `Clone()` returns a copy without telemetry.
* Moving a stream moves the settings, and the old stream stops publishing.
{% endtab %}
{% endtabs %}

Neither framework's `Live Tuning` command requires a subsystem or mechanism, so running it does not interrupt the command driving with the stream.

## Live tuning

At `HIGH`, values edited on the dashboard are applied to the stream every loop while the `Live Tuning` command runs. Start and stop it from the dashboard, or bind [`getTelemetry().get().getLiveTuningCommand()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning) to a button.

* Tunable values stay in sync both ways while it runs. A change made in code is published to the dashboard and isn't overridden. For example, a slow mode binding calling [`withScaleTranslation`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#axis-configuration), or a `BooleanSupplier` passed to [`withAllianceRelativeControl`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#field-orientation) changing.
* Dashboard values outside the allowed range are replaced with the stream's current value.

## NetworkTables topics

`mode` (the current drive mode: `ANGULAR_VELOCITY`, `HEADING`, `AIM` or `TRANSLATION_ONLY`) is published to `/SwerveInputStream/<name>/` at every verbosity. At `MID` (`MEDIUM` in C++) and `HIGH`, the values below are also published there read-only. At `HIGH` they are published as tunable values under `/Tuning/SwerveInputStream/<name>/`, with the command at `/Tuning/SwerveInputStream/<name>/Live Tuning`.

| Topic                | Type    | Range   | Description                                                                                     |
| -------------------- | ------- | ------- | ----------------------------------------------------------------------------------------------- |
| `deadband`           | double  | \[0, 1) | Controller axis deadband                                                                        |
| `translationScale`   | double  | (0, 1]  | Translation axis scaling factor                                                                 |
| `rotationScale`      | double  | (0, 1]  | Rotation axis scaling factor                                                                    |
| `maxLinearVelocity`  | double  | > 0     | Maximum chassis linear velocity (m/s). Starts at the drive config's maximum and overrides it    |
| `maxAngularVelocity` | double  | > 0     | Maximum chassis angular velocity (rad/s). Starts at the drive config's maximum and overrides it |
| `translationCube`    | boolean | -       | Enable cubic translation response curve                                                         |
| `rotationCube`       | boolean | -       | Enable cubic rotation response curve                                                            |
| `allianceRelative`   | boolean | -       | Enable alliance-relative translation flip                                                       |
| `robotRelative`      | boolean | -       | Enable robot-relative control                                                                   |

The speeds the stream outputs aren't published, since reading them would run the heading controller twice each loop. Log the speeds you send to the drive instead.

{% hint style="success" %}
Values edited live aren't saved. Once they feel right, copy them back into the stream's `with*()` calls in code. For competition, use `TelemetryVerbosity.LOW`.
{% endhint %}

**If it doesn't work:**

* **Telemetry doesn't appear:** check the stream has [`withTelemetry`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning), and is read with [`get()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods) every loop.
* **Changes don't apply:** start the `Live Tuning` command. It only exists at `HIGH`.
* **A dashboard value snaps back:** it's outside the allowed range in the table above.
