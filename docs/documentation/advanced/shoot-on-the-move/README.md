---
description: >-
  Where to learn shooting on the move, which YAMS call does each part, and the
  example robot that puts them together.
icon: person-running
---

# Shoot on the move

**The idea:** score while the robot is still driving, instead of stopping to line up first.

This page shows where to learn the math, and which YAMS call does each job the sources ask for.

* The [`shoot_on_the_move` example](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/shoot_on_the_move) puts it all together, in Java with Commands v2 and [Commands v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/shoot_on_the_move). The robot aims, sets its shooter speed from a lookup table, and feeds only when the shot is ready. [The shoot on the move example](the-example.md) shows which file does what.
* [Shooting on the move](../../understanding/flywheels-intakes/shooting-on-the-move.md) explains the idea, and what the [Swerve Input Stream](../../reference/swerve-input-stream/) does and doesn't do for you.

We covered this in a YASS Weekly Workshop, **How To Program Target Tracking And Shooting On The Fly for FRC**:

{% embed url="https://www.youtube.com/watch?v=pa-HMLTHYvo" %}

## Read these first

* **[Shooting on the Fly](https://blog.eeshwark.com/robotblog/shooting-on-the-fly) and [Shooting on the Fly, Part 2: The LUT Approach](https://blog.eeshwark.com/robotblog/shooting-on-the-fly-pt2), by Eeshwar**: the best place to start.
  * Part 1 explains the idea as plain vector math. Then it covers what goes wrong on a real robot: latency, a flywheel that slows and slips, spin and drag, lobbed shots, and a shooter that's moving itself.
  * Part 2 is the practical side: building the lookup table, getting the shot's speed from the time of flight, shooters with a hood, and tuning the latency.
* **WPILib's [Fire Control](https://frc-docs--3242.org.readthedocs.build/en/3242/docs/software/advanced-controls/fire-control/index.html) pages**: three firing strategies and a drag correction, with interactive simulations that show where each one works and where it doesn't.
  * [Static Shooting via Look-Up Table](https://frc-docs--3242.org.readthedocs.build/en/3242/docs/software/advanced-controls/fire-control/static-shooting.html)
  * [Dynamic Shooting via Time-of-Flight Recursion](https://frc-docs--3242.org.readthedocs.build/en/3242/docs/software/advanced-controls/fire-control/dynamic-shooting.html)
  * [Newton's Method for Dynamic Shooting](https://frc-docs--3242.org.readthedocs.build/en/3242/docs/software/advanced-controls/fire-control/newton-shooting.html)
  * [Linear Drag (First-Order Air Friction)](https://frc-docs--3242.org.readthedocs.build/en/3242/docs/software/advanced-controls/fire-control/linear-drag.html)
* **[Shoot on the move from the code perspective](https://www.chiefdelphi.com/t/shoot-on-the-move-from-the-code-perspective/511815) (Chief Delphi)**: A short explanation of the virtual target, with links to much of the rest.
* **[Time of Flight Determination](https://www.chiefdelphi.com/t/time-of-flight-determination/512542) (Chief Delphi)**: The different ways teams measure or calculate the time of flight.
* **[Shoot While Move Code (1706)](https://www.chiefdelphi.com/t/shoot-while-move-code-1706/410494) (Chief Delphi)**: Team 1706 walking through its 2022 code.
* **[Orbit 1690 Online Software Sessions](https://www.chiefdelphi.com/t/orbit-1690-online-software-sessions/467221) (Chief Delphi)**: Recorded sessions from Team 1690 on their swerve and system control software.
* **[Mechanical Advantage 6328's `LaunchCalculator.java`](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java)**: A complete launch calculator from a 2026 robot.
* **[Hammerheads 5000's `TurretCalculator.java`](https://github.com/hammerheads5000/2026Rebuilt/blob/main/src/main/java/frc/robot/subsystems/turret/TurretCalculator.java), with a [build thread post](https://www.chiefdelphi.com/t/frc-5000-hammerheads-2026-build-thread-open-alliance/507502/129) that walks through it**: A complete shot calculator for a turret from a 2026 robot.

{% hint style="info" %}
The WPILib fire control pages are a work in progress in [wpilib-docs #3242](https://github.com/wpilibsuite/wpilib-docs/pull/3242). They have not been merged, so the links go to the pull request's preview and may move.
{% endhint %}

## How the sources' ideas apply to YAMS

Each item is a concept from the sources, where to read about it, and the YAMS piece that does that job.

* **The robot's position and field velocity**
  * Read about it in: Eeshwar's [part 1](https://blog.eeshwark.com/robotblog/shooting-on-the-fly), "Prerequisites".
  * In YAMS: [`drive.getPose()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose) and [`drive.getFieldRelativeSpeed()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose) on the [Swerve Drive](../../understanding/swerve-drive/)
* **A lookup table of shots that score, measured standing still**
  * Read about it in: [Static Shooting via Look-Up Table](https://frc-docs--3242.org.readthedocs.build/en/3242/docs/software/advanced-controls/fire-control/static-shooting.html), and Eeshwar's [part 2](https://blog.eeshwark.com/robotblog/shooting-on-the-fly-pt2)
  * In YAMS: WPILib's [`InterpolatingDoubleTreeMap`](https://github.wpilib.org/allwpilib/docs/development/java/org/wpilib/math/interpolation/InterpolatingDoubleTreeMap.html), with the result sent to a [FlyWheel](../../understanding/flywheels-intakes/README.md)
* **A flywheel speed that changes every loop**
  * Read about it in: Eeshwar's [part 1](https://blog.eeshwark.com/robotblog/shooting-on-the-fly), "Wait, The Shooter Speed Changed?".
  * In YAMS: [`FlyWheel.run(Supplier)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#run-supplier-less-than-t-greater-than-velocity), which reads the supplier every loop.
* **Turning to face a point while the driver keeps driving**
  * Read about it in: Every source.
  * In YAMS: [`withAim`](../../reference/swerve-input-stream/swerve-input-stream-aim.md#aim-at-a-target), which takes a supplier so the point can move every loop.
* **A time of flight lead, as a virtual target**
  * Read about it in: [Dynamic Shooting via Time-of-Flight Recursion](https://frc-docs--3242.org.readthedocs.build/en/3242/docs/software/advanced-controls/fire-control/dynamic-shooting.html), and [Shoot on the move from the code perspective](https://www.chiefdelphi.com/t/shoot-on-the-move-from-the-code-perspective/511815)
  * In YAMS: You calculate it. Give the result to [`withAim`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes)
* **A time of flight lead, as a shot vector with the robot's velocity subtracted**
  * Read about it in: Eeshwar's [part 1](https://blog.eeshwark.com/robotblog/shooting-on-the-fly), "The Math Implementation", and [part 2](https://blog.eeshwark.com/robotblog/shooting-on-the-fly-pt2), "Getting Horizontal Velocity from ToF".
  * In YAMS: You calculate it. Give its direction to [`withAim`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#drive-modes), [`withHeading`](../../reference/swerve-input-stream/swerve-input-stream-aim.md#heading-snap-control) or a turret, and its speed to the flywheel.
* **Latency compensation: aim from where the robot will be**
  * Read about it in: Eeshwar's [part 1](https://blog.eeshwark.com/robotblog/shooting-on-the-fly), "Latency Compensation", and [part 2](https://blog.eeshwark.com/robotblog/shooting-on-the-fly-pt2), "The Latency Constant".
  * In YAMS: [`withAimLookahead`](../../reference/swerve-input-stream/swerve-input-stream-aim.md#aim-lookahead)
* **A heading that keeps up with a moving aim point**
  * Read about it in: Specific to turning the whole robot. The sources mostly aim a turret.
  * In YAMS: [`withAimFeedforward`](../../reference/swerve-input-stream/swerve-input-stream-aim.md#aim-feedforward), and the rotation controller in [`SwerveDriveConfig`](../../reference/mechanism-configs/swerve-drive-config.md)
* **A shooter that does not point out of the front, or a small aim correction for spin**
  * Read about it in: Eeshwar's [part 1](https://blog.eeshwark.com/robotblog/shooting-on-the-fly), "The Magnus Effect and Air Resistance".
  * In YAMS: [`withAimHeadingOffset`](../../reference/swerve-input-stream/swerve-input-stream-aim.md#aim-heading-offset)
* **Only shooting when the shot is trustworthy**
  * Read about it in: [Dynamic Shooting via Time-of-Flight Recursion](https://frc-docs--3242.org.readthedocs.build/en/3242/docs/software/advanced-controls/fire-control/dynamic-shooting.html), "Shot Quality in Practice", and Eeshwar's [part 1](https://blog.eeshwark.com/robotblog/shooting-on-the-fly), "Shooter Wheel Dynamics".
  * In YAMS: [`aimLock`](../../reference/swerve-input-stream/swerve-input-stream-aim.md#aim-lock) for the heading. For the speed, compare the flywheel with the speed the shot needs right now. The example's `atSpeed(Supplier, tolerance)` does that in [`ShooterSubsystem`](the-example.md#where-each-idea-is-in-the-code): [`FlyWheel.near(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#near-angularvelocity-speed-angularvelocity-within) takes a fixed speed, which goes stale as the target speed changes.
* **A hood, or a turret**
  * Read about it in: Eeshwar's [part 2](https://blog.eeshwark.com/robotblog/shooting-on-the-fly-pt2), the hood variants, and the two team calculators.
  * In YAMS: An [Arm](../../understanding/arms/README.md) or a [Pivot](../../understanding/turrets-wrists/README.md), each in its own subsystem.

## Tuning the YAMS side

The sources cover how to tune the shot itself. These are the YAMS settings that go with their advice:

* **Get the standing shot consistent before anything else (Eeshwar's [part 1](https://blog.eeshwark.com/robotblog/shooting-on-the-fly), "Prerequisites")**: The flywheel's gains: see WPILib's [Tuning a Flywheel Velocity Controller](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/tuning-flywheel.html) and [How do I shoot with a shooter?](../../how-to-mechanisms/how-to-shoot-with-a-shooter.md)
* **Tune the latency constant by driving straight across the front of the target (Eeshwar's [part 2](https://blog.eeshwark.com/robotblog/shooting-on-the-fly-pt2), "The Latency Constant")**: The time you give [`withAimLookahead`](../../reference/swerve-input-stream/swerve-input-stream-aim.md#aim-lookahead). Start at 0.1 seconds.
* **A moving shot is only as good as the pose it starts from**: Vision measurements into the drive's pose estimate: see WPILib's [Pose Estimators](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html)
* **Watch whether the heading keeps up as you drive past**: The rotation controller in [`SwerveDriveConfig`](../../reference/mechanism-configs/swerve-drive-config.md), then [`withAimFeedforward`](../../reference/swerve-input-stream/swerve-input-stream-aim.md#aim-feedforward)
* **The robot stops a few degrees short of the aim heading, so `aimLock` never turns true**: The rotation controller's kP in [`SwerveDriveConfig`](../../reference/mechanism-configs/swerve-drive-config.md). Each module holds still when its wheel would turn slower than its velocity deadband ([`SwerveModuleConfig.withVelocityDeadband`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods), 0.1 m/s by default). So a weak heading controller stops short: see [Why the heading controller's kP is 5](the-example.md#why-the-heading-controllers-kp-is-5)
* **Hold fire when the shot is not trustworthy ([Dynamic Shooting via Time-of-Flight Recursion](https://frc-docs--3242.org.readthedocs.build/en/3242/docs/software/advanced-controls/fire-control/dynamic-shooting.html), "Shot Quality in Practice")**: The tolerance you give [`aimLock`](../../reference/swerve-input-stream/swerve-input-stream-aim.md#aim-lock), and the speed tolerance the example gives `atSpeed(Supplier, tolerance)`

## WPILib building blocks

The released WPILib documentation covers the classes the example uses. These pages are written for WPILib 2026. The ideas are the same in 2027, though some classes were renamed: `ChassisSpeeds`, for example, is `ChassisVelocities`.

| Page                                                                                                                                                            | Why it matters here                                                            |
| --------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------ |
| [Coordinate System](https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html)                                                   | Which way X, Y and a positive rotation point.                                  |
| [Translation, Rotation, and Pose](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/geometry/pose.html)                                         | The classes that the distance and direction to the target are calculated with. |
| [Transformations](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/geometry/transformations.html)                                              | Getting from the center of the robot to where the shooter really is.           |
| [Introduction to Kinematics and The ChassisSpeeds Class](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/intro-and-chassis-speeds.html) | Robot relative and field relative velocity.                                    |
