---
icon: chart-line
---

# Input stream telemetry and live tuning

A [`SwerveInputStream`](./) can publish what it's doing, and let you change its deadband, scales and limits from a dashboard while you drive. Use it to tune how the robot feels to the driver, and to tune heading and aim control.

**Before you begin:** you need a stream that drives your robot, such as the one from the [Swerve Drive tutorial](../../tutorials/swerve-drive/driving.md).

## Turn on telemetry

Telemetry is off until you call [`withTelemetry(name, verbosity)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning) on the stream. Call it last, after the rest of the configuration, so the dashboard starts with your values. The stream publishes every time it's read with [`get()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods), so there's nothing to call each loop.

The verbosity sets what it publishes:

* **`LOW`:** the current drive mode.
* **`MID`:** also the stream's settings, read only, and the [rotation controller's values](#see-how-well-the-robot-turns-to-a-heading).
* **`HIGH`:** also editable copies of the settings, and a `Live Tuning` command on the dashboard.

For example, with the tutorial's stream:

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

To stop publishing, such as before replacing a stream with one of the same name, call [`getTelemetry().get().close()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning). Calling `withTelemetry` again replaces the stream's telemetry.

## See how well the robot turns to a heading

When the stream turns the robot to a heading, it shows how well it's getting there. That happens in `HEADING`, `AIM` and `TRANSLATION_ONLY` mode. At `MID` and above, it publishes two values under `SwerveInputStream/<name>/rotationController`:

* **`measurement`:** the robot's heading on the field, in radians.
* **`setpoint`:** the heading it's turning to, in radians. In `AIM`, that's the aim heading.

Graph the two together while you hold the aim or heading button. The gap between them is the controller's error:

* **Slow to reach the setpoint:** raise `kP`.
* **Overshoots and wobbles:** lower `kP`, or add some `kD`.

Set the gains in [`SwerveDriveConfig`](../mechanism-configs/swerve-drive-config.md#auto-align-controllers). While you spin the robot with the stick, both values are `NaN`, so the graph shows a gap.

To use them in your own code, such as to show the heading error to the driver, read [`getRotationControllerMeasurement()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods) and [`getRotationControllerSetpoint()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods). They're empty while you spin the robot with the stick.

## Tune the stream live

At `HIGH`, you can change the stream's settings from the dashboard while you drive. YAMS already puts the `Live Tuning` command on the dashboard, so there's no code to add:

1. Start `/Tuning/SwerveInputStream/<name>/Live Tuning` from the dashboard:
   * **AdvantageScope:** turn on [tuning mode](../../how-to-tuning/live-tuning/README.md#change-a-value), then set its `running` to `true`.
   * **Elastic (Commands v2 and C++):** drag it onto your dashboard and press its button.
   * **Elastic (Commands v3):** drag its `running` onto your dashboard and turn it on.
2. Change a value under `/Tuning/SwerveInputStream/<name>/`. The stream uses it on the next loop.
3. When the values feel right, copy them into the stream's `with*()` calls in code. Values changed live aren't saved.

The command doesn't require your subsystem or mechanism, so it doesn't interrupt the command that drives with the stream.

While it runs, values stay in sync both ways. A change made in code shows on the dashboard, and the dashboard doesn't override it. For example, a slow mode button that calls [`withScaleTranslation`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#axis-configuration). A value outside its allowed range is replaced with the stream's current value.

{% hint style="success" %}
For competition, use `TelemetryVerbosity.LOW`.
{% endhint %}

## NetworkTables values

The stream publishes `mode` under `/SwerveInputStream/<name>/` at every verbosity. It's the current drive mode: `ANGULAR_VELOCITY`, `HEADING`, `AIM` or `TRANSLATION_ONLY`.

At `MID` and `HIGH`, it also publishes these settings there, read only. At `HIGH`, they're also editable under `/Tuning/SwerveInputStream/<name>/`, next to the `Live Tuning` command:

* **`deadband`:** the stick deadband, from 0 up to (not including) 1.
* **`translationScale`:** the scale on the translation sticks, above 0, up to 1.
* **`rotationScale`:** the scale on the rotation stick, above 0, up to 1.
* **`maxLinearVelocity`:** the top speed, in m/s. It starts at the drive config's maximum.
* **`maxAngularVelocity`:** the top turning speed, in rad/s. It starts at the drive config's maximum.
* **`translationCube`:** whether the translation sticks use a cubic curve.
* **`rotationCube`:** whether the rotation stick uses a cubic curve.
* **`allianceRelative`:** whether the left stick and the heading stick flip on the red alliance.
* **`robotRelative`:** whether the stream drives robot relative.

The speeds the stream sends to the drive aren't published, since reading them would run the heading controller twice each loop. Log the speeds you send to the drive instead.

## If it doesn't work

* **Telemetry doesn't appear:** check the stream has [`withTelemetry`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning), and is read with [`get()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods) every loop.
* **Changes don't apply:** start the `Live Tuning` command. It only exists at `HIGH`.
* **A dashboard value snaps back:** it's outside its allowed range. See [NetworkTables values](#networktables-values).
