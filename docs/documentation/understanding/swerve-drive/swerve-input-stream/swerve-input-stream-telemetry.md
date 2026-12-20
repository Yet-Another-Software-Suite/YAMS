---
icon: chart-line
---

# Input stream telemetry and live tuning

A [`SwerveInputStream`](./) can publish what it's doing, and let you change its deadband, scales and limits from a dashboard while you drive. Use it to tune how the robot feels to the driver, and to tune heading and aim control.

**Before you begin:** you need a stream that drives your robot, such as the one from the [Swerve Drive tutorial](../../../tutorials/swerve-drive/driving.md).

## Turn on telemetry

Telemetry is off until you call [`withTelemetry(name, verbosity)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning) on the stream. Call it last, after the rest of the configuration, so the dashboard starts with your values. The stream publishes every time it's read with [`get()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods), so there's nothing to call each loop.

The verbosity sets what it publishes:

* **`LOW`:** the current drive mode.
* **`MID`:** also the stream's settings, read only, and the [rotation controller's values](#see-how-well-the-robot-turns-to-a-heading).
* **`HIGH`:** also editable copies of the settings, and a `Live Tuning` command on the dashboard.

For example, with the tutorial's stream:

{% tabs %}
{% tab title="Commands v2" %}
In `SwerveSubsystem.getChassisSpeedsSupplier(...)` from the [tutorial](../../../tutorials/swerve-drive/driving.md), [`withTelemetry`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning) goes last:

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
In `SwerveMechanism.getChassisSpeedsSupplier(...)` from the [tutorial](../../../tutorials/swerve-drive/driving.md), [`withTelemetry`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#telemetry-and-live-tuning) goes last:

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
In `SwerveSubsystem::DriveWithSticks(...)` from the [tutorial](../../../tutorials/swerve-drive/driving.md), `WithTelemetry` goes last:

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

Set the gains in [`SwerveDriveConfig`](../../../reference/mechanism-configs/swerve-drive-config.md#auto-align-controllers). While you spin the robot with the stick, both values are `NaN`, so the graph shows a gap.

To use them in your own code, such as to show the heading error to the driver, read [`getRotationControllerMeasurement()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods) and [`getRotationControllerSetpoint()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods). They're empty while you spin the robot with the stick.

## Tune the stream live

Change how the robot drives while you drive it, such as making it slower or the sticks less sensitive. With `TelemetryVerbosity.HIGH`, YAMS puts a `Live Tuning` command on the dashboard for you. There's no code to add.

<figure><img src="../../../.gitbook/assets/live-tuning-input-stream.gif" alt="AdvantageScope, with the stream&#x27;s tuning keys beside a graph of the robot&#x27;s driving and turning speed. Below it are a swerve widget and an Xbox controller. The user turns on tuning mode and clicks running under Live Tuning, then changes each setting in turn. translationScale 0.5 and maxLinearVelocity 2 halve the driving speed. translationCube slows the robot at half stick but not at full stick. A deadband of 0.25 stops a drifting stick from moving the robot. rotationScale 0.5 and maxAngularVelocity 3.14 halve the turning speed. rotationCube slows turning at half stick but not at full stick. The last two show the robot on the field. The robot is field relative until robotRelative is turned on: pushing the stick forward drives away from the driver station, and then toward the robot&#x27;s front. With allianceRelative off, forward drives one alliance&#x27;s robot toward its own driver station, and with it on, away from it."><figcaption><p>Every setting, one at a time, on a simulated robot. On the graph, the left axis is driving speed and the right axis is turning speed.</p></figcaption></figure>

### What each setting does

Pick a setting to see it on its own, and which `SwerveInputStream` method sets it in your code.

#### Driving speed

{% tabs %}
{% tab title="translationScale" %}
Slows driving down. The left stick is multiplied by this number, so `0.5` is half speed at full stick. With `translationCube` on, `0.5` is much slower: an eighth of full speed.

<figure><img src="../../../.gitbook/assets/live-tuning-translation-scale.gif" alt="translationScale goes from 1 to 0.5 with the left stick held all the way forward. The driving speed drops from 4m/s to 2m/s."><figcaption></figcaption></figure>

* **On the dashboard:** `/Tuning/SwerveInputStream/<name>/translationScale`
* **Java:** [`.withScaleTranslation(0.5)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#axis-configuration)
* **C++:** `.WithScaleTranslation(0.5)`
{% endtab %}

{% tab title="translationCube" %}
Makes small moves easier. Around the middle of the left stick, the robot drives much slower. Full stick is still full speed.

<figure><img src="../../../.gitbook/assets/live-tuning-translation-cube.gif" alt="translationCube is turned on with the left stick halfway forward, and the robot slows down a lot. The stick is then pushed all the way forward, and the robot drives at full speed."><figcaption></figcaption></figure>

* **On the dashboard:** `/Tuning/SwerveInputStream/<name>/translationCube`
* **Java:** [`.withCubeTranslationControllerAxis()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#input-curves)
* **C++:** `.WithCubeTranslationControllerAxis()`
{% endtab %}

{% tab title="maxLinearVelocity" %}
Sets how fast the robot drives at full stick, in m/s. It starts at your drive config's maximum.

<figure><img src="../../../.gitbook/assets/live-tuning-max-linear-velocity.gif" alt="maxLinearVelocity goes from 4 to 2 with the left stick held all the way forward. The driving speed drops from 4m/s to 2m/s."><figcaption></figcaption></figure>

* **On the dashboard:** `/Tuning/SwerveInputStream/<name>/maxLinearVelocity`
* **Java:** [`.withMaximumLinearVelocity(MetersPerSecond.of(2))`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#velocity-limits)
* **C++:** `.WithMaximumLinearVelocity(2_mps)`
{% endtab %}
{% endtabs %}

#### Turning speed

{% tabs %}
{% tab title="rotationScale" %}
Slows turning down. The right stick is multiplied by this number, so `0.5` turns at half speed at full stick. With `rotationCube` on, `0.5` is much slower: an eighth of full speed.

<figure><img src="../../../.gitbook/assets/live-tuning-rotation-scale.gif" alt="rotationScale goes from 1 to 0.5 with the right stick held all the way left. The turning speed halves."><figcaption></figcaption></figure>

* **On the dashboard:** `/Tuning/SwerveInputStream/<name>/rotationScale`
* **Java:** [`.withScaleRotation(0.5)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#axis-configuration)
* **C++:** `.WithScaleRotation(0.5)`
{% endtab %}

{% tab title="rotationCube" %}
Makes aiming easier. Around the middle of the right stick, the robot turns much slower. Full stick is still full turning speed.

<figure><img src="../../../.gitbook/assets/live-tuning-rotation-cube.gif" alt="rotationCube is turned on with the right stick halfway left, and the robot turns much slower. The stick is then pushed all the way left, and the robot turns at full speed."><figcaption></figcaption></figure>

* **On the dashboard:** `/Tuning/SwerveInputStream/<name>/rotationCube`
* **Java:** [`.withCubeRotationControllerAxis()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#input-curves)
* **C++:** `.WithCubeRotationControllerAxis()`
{% endtab %}

{% tab title="maxAngularVelocity" %}
Sets how fast the robot turns at full stick, in rad/s. `3.14` is half a turn per second. It starts at your drive config's maximum.

<figure><img src="../../../.gitbook/assets/live-tuning-max-angular-velocity.gif" alt="maxAngularVelocity goes from 6.283 to 3.14 with the right stick held all the way left. The turning speed halves."><figcaption></figcaption></figure>

* **On the dashboard:** `/Tuning/SwerveInputStream/<name>/maxAngularVelocity`
* **Java:** [`.withMaximumAngularVelocity(RadiansPerSecond.of(3.14))`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#velocity-limits)
* **C++:** `.WithMaximumAngularVelocity(3.14_rad_per_s)`
{% endtab %}
{% endtabs %}

#### Stick drift and direction

{% tabs %}
{% tab title="deadband" %}
Ignores small stick movement. Raise it a little if the robot creeps with the sticks let go, since a worn stick doesn't return all the way to center. It applies to both sticks.

<figure><img src="../../../.gitbook/assets/live-tuning-deadband.gif" alt="The driver lets go of the left stick, but it stays slightly forward and the robot creeps. deadband goes from 0.05 to 0.25, and the robot stops."><figcaption></figcaption></figure>

* **On the dashboard:** `/Tuning/SwerveInputStream/<name>/deadband`
* **Java:** [`.withDeadband(0.25)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#axis-configuration)
* **C++:** `.WithDeadband(0.25)`
{% endtab %}

{% tab title="robotRelative" %}
Switches from field relative to robot relative. The stream is field relative until you turn this on: forward on the stick is always the same direction on the field, whichever way the robot faces. Turn it on, and forward is the robot's front. While it's on, `allianceRelative` does nothing.

<figure><img src="../../../.gitbook/assets/live-tuning-robot-relative.gif" alt="On the field, the robot faces sideways. It starts field relative, so pushing the left stick forward drives it away from the driver station. When robotRelative is turned on, the robot drives toward its own front instead."><figcaption></figcaption></figure>

* **On the dashboard:** `/Tuning/SwerveInputStream/<name>/robotRelative`
* **Java:** [`.withRobotRelative()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#field-orientation)
* **C++:** `.WithRobotRelative()`
{% endtab %}

{% tab title="allianceRelative" %}
Makes forward on the stick drive away from your driver station on both alliances. With it off, forward drives the same way on the field for both, so one alliance's robot drives toward its own drivers.

<figure><img src="../../../.gitbook/assets/live-tuning-alliance-relative.gif" alt="On the field, with allianceRelative off, pushing the left stick forward drives the robot toward its own driver station. With it on, the robot drives away from it."><figcaption></figcaption></figure>

* **On the dashboard:** `/Tuning/SwerveInputStream/<name>/allianceRelative`
* **Java:** [`.withAllianceRelativeControl()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#field-orientation)
* **C++:** `.WithAllianceRelativeControl()`
{% endtab %}
{% endtabs %}

### How to tune it

{% stepper %}
{% step %}
#### Open the stream's settings

Enable the robot in Teleoperated. On the dashboard, open `NT:/Tuning/SwerveInputStream/<name>`. `<name>` is the name you gave `withTelemetry`, such as `Driver`.

In AdvantageScope, also turn on **tuning mode**: click the sliders icon beside the search box.
{% endstep %}

{% step %}
#### Start Live Tuning

* **AdvantageScope:** open `Live Tuning` and click `running`. It turns green.
* **Elastic (Commands v2 and C++):** drag `Live Tuning` onto your dashboard and press its button.
* **Elastic (Commands v3):** drag `Live Tuning/running` onto your dashboard and turn it on.

You can keep driving while it runs.
{% endstep %}

{% step %}
#### Change a value and drive

Type a new value, then click away from the field. The stream uses it right away. Don't press Enter: it disables the robot.

Start with these:

* **Robot too fast or too slow:** `translationScale`. With `translationCube` off, `0.5` is half speed.
* **Turns too fast or too slow:** `rotationScale`.
* **Robot creeps with the sticks let go:** raise `deadband` a little.
* **Hard to make small moves:** turn on `translationCube` or `rotationCube`.

[What each setting does](#what-each-setting-does) shows all nine, and [NetworkTables values](#networktables-values) lists their allowed ranges.
{% endstep %}

{% step %}
#### Copy the values into your code

Values changed live are lost when the robot code restarts. Copy the ones you like into the stream:

```java
.withDeadband(0.05)
.withScaleTranslation(0.5) // was 0.8
```
{% endstep %}
{% endstepper %}

{% hint style="info" %}
**Does your code change the stream too?** For example, a slow mode button that calls [`withScaleTranslation`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#axis-configuration). The dashboard shows your code's new value and doesn't override it.
{% endhint %}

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
* **A dashboard value snaps back:** it's outside its allowed range, so the stream put its own value back. See [NetworkTables values](#networktables-values).
