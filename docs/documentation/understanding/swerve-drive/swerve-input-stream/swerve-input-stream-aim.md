---
icon: crosshairs
---

# Heading and aim modes

A [`SwerveInputStream`](./) normally turns the robot at the rate the rotation stick asks for. This page covers the other ways it can turn the robot: facing a heading, aiming at a target, and holding the heading while it drives. Build the stream first, as [Build a stream](./#build-a-stream) shows.

In the examples, `input` is your stream and `driverController` is the `CommandGamepad` from the [Swerve Drive tutorial](../../../tutorials/swerve-drive/). Its buttons are `Trigger`s, which can be passed wherever a `BooleanSupplier` is expected. The methods are the same in Commands v2 and Commands v3, and C++ has each one in PascalCase.

## Modes are chosen automatically

A stream is always in exactly one of four modes: `ANGULAR_VELOCITY` (the default), `TRANSLATION_ONLY`, `HEADING`, or `AIM`.

* You never pick a mode directly. Every call to [`get()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods) works it out again, from which optional pieces are set up and whether their `BooleanSupplier` triggers are true. If the mode changed since the last call, it switches cleanly, resetting the PID controllers involved.
* Priority, highest first: `TRANSLATION_ONLY` > `AIM` > `HEADING` > `ANGULAR_VELOCITY`.
* [`getCurrentModeName()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods) returns the mode the last `get()` used.

`HEADING`, `AIM` and `TRANSLATION_ONLY` turn the robot with the rotation controller from [`SwerveDriveConfig.withRotationController(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods), so configure one before using them, then [tune it](../telemetry-and-tuning.md#tune-how-the-robot-turns-to-a-heading).

{% hint style="info" %}
[`SwerveInputStream`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream) used to have a `DRIVE_TO_POSE` mode and a matching `atTargetPose(...)` method; both have been removed. Use [`SwerveDrive.driveToPose(...)`](../auto-align-and-paths.md#auto-align) for auto-align instead.
{% endhint %}

## See each mode

The left stick drives the robot around the same circle every time. Only the way the robot turns changes.

{% tabs %}
{% tab title="ANGULAR_VELOCITY" %}
**The right stick sets how fast the robot turns.** Let go, and it stops turning.

<figure><img src="../../../.gitbook/assets/swerve-mode-angular-velocity.gif" alt="The controller, the field and the wheels side by side in AdvantageScope. The robot drives in a circle in front of the blue hub. It turns left while the right stick is pushed left, stops turning when the stick is let go, and turns right while it is pushed right"><figcaption><p><code>ANGULAR_VELOCITY</code>: the default.</p></figcaption></figure>
{% endtab %}

{% tab title="HEADING" %}
**The right stick points where the robot should face.** Here, holding A turns the mode on.

<figure><img src="../../../.gitbook/assets/swerve-mode-heading.gif" alt="The controller, the field and the wheels side by side in AdvantageScope. The robot drives in a circle with A held. The right stick points up, left, down, right and up again, and the robot turns to face the same way each time"><figcaption><p><code>HEADING</code>, from <code>withHeadingControl</code>.</p></figcaption></figure>
{% endtab %}

{% tab title="AIM" %}
**The robot keeps facing a target,** here the blue hub on the 2026 field. The right stick does nothing. Here, holding the right bumper turns the mode on.

<figure><img src="../../../.gitbook/assets/swerve-mode-aim.gif" alt="The controller, the field and the wheels side by side in AdvantageScope. The robot drives in a circle with the right bumper held. A yellow line runs from the robot to the blue hub, and the front of the robot stays on that line, even while the right stick is wiggled"><figcaption><p><code>AIM</code>, from <code>withAim</code>. The yellow line points at the hub.</p></figcaption></figure>
{% endtab %}

{% tab title="TRANSLATION_ONLY" %}
**The robot keeps the heading it had.** The right stick does nothing. Here, pressing the left stick in turns the mode on.

<figure><img src="../../../.gitbook/assets/swerve-mode-translation-only.gif" alt="The controller, the field and the wheels side by side in AdvantageScope. The robot drives in a circle with the left stick pressed in. It stays turned about 30 degrees to the left the whole time, even while the right stick is wiggled"><figcaption><p><code>TRANSLATION_ONLY</code>, from <code>withTranslationOnly</code>.</p></figcaption></figure>
{% endtab %}
{% endtabs %}

## Heading-snap control

### `withHeadingControl`

[`withHeadingControl(trigger)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes) enables `HEADING` while `trigger` reports true, snapping to a heading derived from [`withControllerHeadingAxis(x, y)`](./#withcontrollerheadingaxis) instead of rotating at a velocity. The robot stops turning while the heading stick is inside the deadband.

<figure><img src="../../../.gitbook/assets/sis-heading.gif" alt="Animation of the right stick moving in an arc around its edge, from straight up round to the left, back through the top and round to the right. The robot turns with it, always facing the direction the stick points, a moment behind"><figcaption><p><code>HEADING</code> mode: as the right stick moves around, the robot turns to face where it points.</p></figcaption></figure>

For example:

```java
SwerveInputStream headingStream = input.clone()
    .withControllerHeadingAxis(() -> -driverController.getRightX(), () -> -driverController.getRightY())
    .withHeadingControl(driverController.faceDown());
```

### `withHeading`

[`withHeading(Supplier<Angle>)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#axis-configuration) faces a field-relative heading from code instead of a stick, and replaces any controller heading axes.

<figure><img src="../../../.gitbook/assets/sis-with-heading.gif" alt="Animation of a robot facing away from the driver station with both sticks at rest. While the A button is held the robot turns to face 90 degrees and holds it"><figcaption><p>A heading from code, enabled while A is held.</p></figcaption></figure>

For example:

```java
input.withHeading(() -> Degrees.of(90))
     .withHeadingControl(driverController.faceDown());
```

## Aim at a target

[`withAim(Supplier<Pose2d> targetPose, BooleanSupplier trigger)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes) enables `AIM` while `trigger` reports true, rotating to face `targetPose` while translation keeps working normally. See [Mutations apply immediately](./#mutations-apply-immediately) for an example that retargets it live.

<figure><img src="../../../.gitbook/assets/sis-aim.gif" alt="Animation of a robot driven left and right by the left stick while it stays facing a target on the field"><figcaption><p><code>AIM</code> mode: the left stick drives, the robot keeps facing the target.</p></figcaption></figure>

For example:

<pre class="language-java"><code class="lang-java">// The target on the field. Use your game's real position.
Pose2d speakerPose = new Pose2d(Meters.of(0.2), Meters.of(5.5), Rotation2d.ZERO);
input.withAim(() -&gt; speakerPose, driverController.rightBumper());
</code></pre>

[`withAim`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes) points the front of the robot at the pose it is given. The options below refine that. They are the same in Commands v2 and Commands v3, and C++ has each one in PascalCase.

{% hint style="info" %}
Aiming at a target is not the same as shooting on the move. The stream turns the robot, and it has no information about your shooter or how long a shot is in the air. [Shoot on the move](../../../advanced/shoot-on-the-move/) explains what these options cover and what you still have to work out yourself, and its [example](../../../advanced/shoot-on-the-move/the-example.md) puts them together.
{% endhint %}

### Aim lookahead

[`withAimLookahead(Time)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes) aims from where the robot will be after a delay, instead of where it is now. The pose is moved along the robot's field relative velocity by that time before the direction to the target is worked out.

<figure><img src="../../../.gitbook/assets/sis-aim-lookahead.gif" alt="Animation of a robot driving to the right with a faded copy of itself a short way ahead along its velocity. A grey dashed line runs from the robot to the target, and an orange dashed line runs from the faded copy to the target. The robot turns to the direction of the orange line."><figcaption><p>The robot turns to the direction it will need a moment from now.</p></figcaption></figure>

A game piece leaves the robot a moment after the aim was calculated. The camera, the loop, the motors and the feed all take time, and the robot keeps moving through all of it. Add those delays together for a starting value, then tune it. It is often 100 to 200 milliseconds.

For example:

<pre class="language-java"><code class="lang-java">input.withAimLookahead(Milliseconds.of(150));
</code></pre>

The lookahead assumes the robot keeps its current velocity, so it works best while driving in a straight line.

### Aim feedforward

[`withAimFeedforward(SimpleMotorFeedforward)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes) adds a feedforward to the aim rotation. The rotation controller only reacts to heading error, so while the robot drives past a target it trails a little behind. The feedforward is calculated from the robot's current angular velocity to the angular velocity the controller asks for, and its result is added to that angular velocity.

<figure><img src="../../../.gitbook/assets/sis-aim-feedforward.gif" alt="Animation of two robots driving back and forth past a target. A grey dashed line shows the direction to the target and an orange arrow shows where each robot faces. The robot with only the rotation controller trails the target by about 20 degrees as it passes in front of it. The robot with an aim feedforward trails by about 9 degrees."><figcaption><p>The lag is largest as the robot passes in front of the target. A feedforward shrinks it.</p></figcaption></figure>

For example, click an ⓘ or underlined name for what it is:

<pre class="language-java"><code class="lang-java">input.withAimFeedforward(new SimpleMotorFeedforward(<a data-footnote-ref href="#user-content-fn-1" title="note">0</a>, <a data-footnote-ref href="#user-content-fn-2" title="note">0.1</a>));
</code></pre>

**How to use it:** hold the aim button and drive sideways past the target, while you watch the heading or [`aimLock`](swerve-input-stream-aim.md#aim-lock).

* With telemetry at `MID` or above, graph the [rotation controller's measurement against its setpoint](../telemetry-and-tuning.md#tune-how-the-robot-turns-to-a-heading) to see the lag.
* If the robot trails the target, start with a small `kV` and raise it until it keeps up. Too much makes the heading overshoot and wobble.

The feedforward does not remove the lag completely, and it is no substitute for a rotation controller that is tuned well. [Tune the controller](../telemetry-and-tuning.md#tune-how-the-robot-turns-to-a-heading) first.

### Aim heading offset

[`withAimHeadingOffset(Rotation2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes) rotates the aim heading, for a shooter that does not point out of the front of the robot. The offset is counter-clockwise positive. [`withAimHeadingOffset(Rotation2d, BooleanSupplier)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes) only applies it while the supplier is true.

<figure><img src="../../../.gitbook/assets/sis-aim-heading-offset.gif" alt="Animation of two robots driving left and right in front of a target. Each has a shooter on its back, drawn in orange. With no offset the front of the robot faces the target and the shooter faces away from it. With an offset of 180 degrees the robot is turned around, so the shooter faces the target."><figcaption><p><code>withAim</code> points the front of the robot at the target. The offset turns the side with the shooter to it instead.</p></figcaption></figure>

For example:

<pre class="language-java"><code class="lang-java">// The shooter points out of the back of the robot.
input.withAimHeadingOffset(Rotation2d.fromDegrees(180));
</code></pre>

**How to use it:** the offset is the angle from the front of the robot to the direction the shooter points, counter-clockwise positive. A shooter out of the back is 180 degrees, out of the left side is 90 degrees, and out of the right side is -90 degrees. A small offset, such as 2 degrees, also works as a trim for a shooter that throws slightly to one side.

The version with a `BooleanSupplier` lets one stream serve two mechanisms. Aim the front at a target for an intake, and turn the offset on while a shooter on the back is in use.

### Aim lock

[`aimLock(Angle)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes) returns a `Trigger` that is true while the robot is aiming and its heading is within the tolerance of the aim heading. [`isAimLocked(Angle)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes) gives the same answer as a plain `boolean`. Use them to decide when to feed a game piece.

For example:

<pre class="language-java"><code class="lang-java">Trigger aimed = input.aimLock(Degrees.of(2));
</code></pre>

The lock only updates while the stream is being read, and it is false whenever aiming is not enabled. C++ has `IsAimLocked(tolerance)` and no trigger version.

### Build your own aim

Two methods expose the pieces the aim mode is made of:

* **[`getTargetVector(Pose2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes)**: The field relative vector from the robot to a target, from the looked ahead position if a lookahead is set.
* **[`calculateAngularVelocity(Angle)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes)**: The angular velocity that turns the robot to a heading, from the rotation controller and the aim feedforward.

## Translation only

[`withTranslationOnly(trigger)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes) enables `TRANSLATION_ONLY` while `trigger` reports true, locking the current heading and suppressing rotation entirely:

<figure><img src="../../../.gitbook/assets/sis-translation-only.gif" alt="Animation of a robot driving across the field while the right stick is wiggled. The robot&#x27;s heading stays at 30 degrees the whole time"><figcaption><p><code>TRANSLATION_ONLY</code> mode: the right stick is ignored and the heading is held.</p></figcaption></figure>

For example:

```java
input.withTranslationOnly(driverController.leftStick()); // while the left stick is pressed in
```

## Code reference

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/SwerveSubsystem.java" %}

[^1]: kS. Usually 0.

[^2]: kV. Raise it until the robot keeps up driving past the target.
