---
description: >-
  Yet Another Mechanism System: the FRC mechanism library used by over 500
  teams. Describe your mechanism once, watch it move in simulation, and get the
  commands, telemetry, and live tuning built in.
layout:
  width: wide
  title:
    visible: false
  description:
    visible: false
  tableOfContents:
    visible: false
  outline:
    visible: false
  pagination:
    visible: false
  metadata:
    visible: true
  tags:
    visible: true
  actions:
    visible: true
  anchors:
    visible: true
---

# Yet Another Mechanism System

<h2 align="center"><mark style="color:$primary;">Your first mechanism can move today</mark></h2>

<p align="center">New to FRC programming? You're in the right place. Describe your arm, elevator, or shooter in a few lines, watch it move in simulation before the robot is built, and learn real robot control along the way.</p>

<p align="center"><a href="https://yams.yassrobotics.com/documentation/tutorials/project-setup" class="button primary" data-icon="rocket-launch">Get started</a> <a href="https://yamg.yassrobotics.com" class="button secondary" data-icon="wand-magic-sparkles">Generate my code</a></p>

<p align="center"><strong>Used by over 500 FRC teams.</strong> Free and open source, in Java and C++.</p>

{% columns %}
{% column %}
### From zero to a moving robot

1. **Set up.** Make a WPILib 2027 project and add YAMS. It is one vendordep.
2. **Describe your mechanism.** Follow the [Arm tutorial](https://yams.yassrobotics.com/documentation/tutorials/arm), or let [YAMG](https://yamg.yassrobotics.com) write the code from a form.
3. **Watch it move.** Every mechanism simulates itself. Drive it from your keyboard before the robot exists.
4. **Run it on the robot.** The same code runs on the real mechanism. Tune it while it runs.

<a href="https://yams.yassrobotics.com/documentation/tutorials/project-setup" class="button primary" data-icon="rocket-launch">Start the tutorial</a> <a href="https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest" class="button secondary" data-icon="download">Download examples</a>
{% endcolumn %}

{% column %}
<figure><img src=".gitbook/assets/sim-arm.gif" alt="A simulated arm in the WPILib simulator, swinging to new angles as buttons are pressed, with no robot attached"><figcaption><p>An arm running in simulation. No robot needed.</p></figcaption></figure>
{% endcolumn %}
{% endcolumns %}

{% columns %}
{% column %}
### A whole arm, in one place

This is everything an arm needs: how it is controlled, geared, and limited. YAMS turns it into commands, a simulation, telemetry, and live tuning, with no extra code.

Every line reads like what it does, so you learn how real mechanisms are controlled by building one. [How YAMS drives a motor](https://yams.yassrobotics.com/documentation/tutorials/how-yams-drives-a-motor) explains each piece.

For the whole subsystem with its imports, see [the complete arm file](https://yams.yassrobotics.com/documentation/tutorials/arm/mechanism#the-complete-file).
{% endcolumn %}

{% column %}
{% code title="An arm, from motor to command (Java, Commands v2)" %}
```java
// This goes inside your arm subsystem's constructor: `this` is the subsystem.

// 1. Configure the motor controller: control, gains, gearing and limits.
SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
    .withControlMode(ControlMode.CLOSED_LOOP)
    .withClosedLoopController(4, 0, 0) // Example gain, tune it for your arm.
    .withTrapezoidalProfile(DegreesPerSecond.of(180), DegreesPerSecondPerSecond.of(90))
    .withFeedforward(new ArmFeedforward(0, 0, 0, 0)) // Placeholder gains, until you tune them.
    .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
    .withSoftLimits(Degrees.of(-30), Degrees.of(100))
    .withStatorCurrentLimit(Amps.of(40))
    .withZeroPower(MotorMode.BRAKE)
    .withStartingPosition(Degrees.of(0))
    .withTelemetry("ArmMotor", TelemetryVerbosity.HIGH);

// 2. Create the motor controller.
TalonFX armMotor = new TalonFX(1, new CANBus(CANPort.CAN_S0));
SmartMotorController motor = new TalonFXWrapper(armMotor, DCMotor.getKrakenX60(1), motorConfig);

// 3. Configure the arm.
ArmConfig armConfig = new ArmConfig()
    .withLength(Meters.of(0.135))
    .withHardLimits(Degrees.of(-100), Degrees.of(200))
    .withTelemetry("Arm", TelemetryVerbosity.HIGH);

// 4. Create the arm, and use its commands.
Arm arm = new Arm(armConfig, motor);
Command raise = arm.setAngle(Degrees.of(90));
```
{% endcode %}
{% endcolumn %}
{% endcolumns %}

{% columns %}
{% column %}
<figure><img src=".gitbook/assets/exponential-profile-compare.png" alt="A trapezoidal and an exponential profile for the same move: the exponential one plans for the motor having less torque as it speeds up"><figcaption><p>Exponential profiles plan for a motor losing torque as it speeds up.</p></figcaption></figure>
{% endcolumn %}

{% column %}
### What you get, built in

* **Test before the robot exists.** Every mechanism simulates itself, even the [battery draining](https://yams.yassrobotics.com/documentation/how-to-simulation-and-logging/how-do-i-enable-battery-discharge-simulation) under load.
* **Tune while it runs.** Change [gains, profiles, and limits](https://yams.yassrobotics.com/documentation/how-to-tuning/live-tuning) from a dashboard, and watch the mechanism respond.
* **See what it's doing.** [Telemetry](https://yams.yassrobotics.com/documentation/understanding/telemetry) of the motor and the mechanism, as much or as little as you want.
* **Smooth, accurate moves.** Motion profiles plan for what your motor can really do: [trapezoidal, exponential](https://yams.yassrobotics.com/documentation/how-to-motor-controllers-and-sensors/how-do-i-use-exponential-profiles), and [LQR](https://yams.yassrobotics.com/documentation/understanding/lqr-controllers) when you're ready.
* **Know where it is at power on.** [Absolute encoders](https://yams.yassrobotics.com/documentation/how-to-mechanisms/how-do-i-use-absolute-encoders-on-my-arm), plus [EasyCRT](https://yams.yassrobotics.com/documentation/understanding/easycrt) for turrets.
* **Sensors that simulate themselves.** A [limit switch or beam break](https://yams.yassrobotics.com/documentation/how-to-motor-controllers-and-sensors/how-do-i-use-a-sensor) triggers in simulation just like the real one, such as a [homing switch](https://yams.yassrobotics.com/documentation/how-to-mechanisms/how-do-i-home-a-mechanism-with-limit-switches) at the hard stop.
* **Every common mechanism.** Arms, elevators, pivots, turrets, flywheels, double-jointed arms, differential mechanisms, and swerve drives.
* **Your hardware.** TalonFX, TalonFXS, SPARK MAX, SPARK Flex, and Thrifty Nova, in Java and C++, with WPILib Commands v2 or v3.
{% endcolumn %}
{% endcolumns %}

{% columns %}
{% column %}
### Built from years of FRC experience

The best FRC teams have spent years building their own mechanism code:

* motion profiles that plan for what a motor can really do
* simulations that include the battery draining under load
* gains they can tune while the robot runs
* absolute encoders that know where a turret is the moment the robot turns on

That code usually stays on one team's robot, while every other team reinvents the robotic wheel each year.

YAMS brings those ideas together in one open-source library, so any team can use them from its very first mechanism. It is built by Yet Another Software Suite, the team behind YAGSL, whose main developers have been doing FRC for over 10 years.

<a href="https://app.gitbook.com/s/ZM0CFmYiQzcrY4zDcTtZ/why-yams" class="button primary" data-icon="rocket">Why YAMS?</a> <a href="https://github.com/Yet-Another-Software-Suite/YAMS" class="button secondary" data-icon="github">Source on GitHub</a>
{% endcolumn %}

{% column %}
<figure><img src=".gitbook/assets/battery-sim-mechanisms.png" alt="How much current an arm, an elevator, a flywheel, a turret and a swerve drive draw over time, and the battery sag when their peaks line up"><figcaption><p>YAMS simulates the drain across every mechanism at once, so you catch brownouts in sim instead of on the field.</p></figcaption></figure>
{% endcolumn %}
{% endcolumns %}

<h2 align="center"><mark style="color:$primary;">Keep exploring</mark></h2>

<table data-card-size="large" data-view="cards"><thead><tr><th></th><th></th><th></th><th data-hidden data-card-target data-type="content-ref"></th><th data-hidden data-card-cover data-type="image">Cover image</th></tr></thead><tbody><tr><td><i class="fa-wand-magic-sparkles">:wand-magic-sparkles:</i></td><td><strong>Generate a mechanism</strong></td><td>Want to skip straight to working code? Describe your mechanism in a form, and YAMG, our mechanism generator, writes the YAMS subsystem for you, ready to drop into your robot. It handles elevators, arms, pivots, turrets, and flywheels, with support for absolute encoders and homing switches.</td><td><a href="https://yamg.yassrobotics.com">https://yamg.yassrobotics.com</a></td><td><a href=".gitbook/assets/yamg.png">yamg.png</a></td></tr><tr><td><i class="fa-robot">:robot:</i></td><td><strong>Examples</strong></td><td>Download complete robot projects built with YAMS from the latest release, for Commands v2 and v3: BroncBotz, Everybot, Kitbot, the REV and WCP 2026 robots, and more, each ready to simulate.</td><td><a href="https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest">https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest</a></td><td><a href=".gitbook/assets/examples.png">examples.png</a></td></tr></tbody></table>

<table data-card-size="large" data-view="cards"><thead><tr><th></th><th></th><th></th><th data-hidden data-card-target data-type="content-ref"></th></tr></thead><tbody><tr><td><i class="fa-book">:book:</i></td><td><strong>Documentation</strong></td><td>Step-by-step tutorials for arms, elevators, flywheels, and swerve, from simulation and live tuning, to running on the robot.</td><td><a href="https://app.gitbook.com/o/MwECAyhaWCMK5V9K79gd/s/ZM0CFmYiQzcrY4zDcTtZ/">Documentation</a></td></tr><tr><td><i class="fa-code">:code:</i></td><td><strong>API reference</strong></td><td>Every class and every config option, what it does, and how to use it.</td><td><a href="https://app.gitbook.com/o/MwECAyhaWCMK5V9K79gd/s/ezOwaXLQ3h1N7tr3zYnj/">API Reference</a></td></tr></tbody></table>

<h2 align="center"><mark style="color:$primary;">Join a community of over 500 teams</mark></h2>

<p align="center">Stuck on a config, found a bug, or just wanna talk about robots? Here's where to find us.</p>

{% columns %}
{% column %}
### YASS Discord

The Discord is the fastest way to reach us! Ask questions, report bugs, or just say hi with over 1,000 FRC enthusiasts.

<a href="https://discord.gg/yass" class="button primary" data-icon="discord">Join Discord</a>
{% endcolumn %}

{% column %}
### Instagram

Quick updates, announcements, Team YASS shoutouts, and Rivet trivia.

<a href="https://instagram.com/yassrobotics" class="button primary" data-icon="instagram">Follow on Instagram</a>
{% endcolumn %}

{% column %}
### GitHub

File issues, open pull requests, or browse the source for any of our projects.

<a href="https://github.com/Yet-Another-Software-Suite/YAMS/issues" class="button primary" data-icon="github">Report an issue</a> <a href="https://github.com/Yet-Another-Software-Suite/YAMS/pulls" class="button secondary" data-icon="code-pull-request">Pull requests</a>
{% endcolumn %}
{% endcolumns %}

<h2 align="center"><mark style="color:$primary;">Teams who started here</mark></h2>

{% columns %}
{% column %}
> "With no mentors experienced in coding... students with little to no programming background have been able to successfully code entire robots, including swerve drives and multiple advanced subsystems."
>
> **RoboRaiders, Team 3561**
{% endcolumn %}

{% column %}
> "We've had to restart FRC coding from the ground up, but YASS has made that process far more manageable. Its simplicity and reliability have taken much of the stress out of programming, allowing us to focus on developing our skills and building confidence."
>
> **Grease Monkeys, Team 457**
{% endcolumn %}
{% endcolumns %}

{% columns %}
{% column %}
> "With the built-in simulation, we were able to get Drive to Pose commands working and tested without access to a field... Now with YAMS, we're able to take everything to the next level with simulation of any mechanism we might want to use."
>
> **GEARS, Team 2181**
{% endcolumn %}

{% column %}
> "It raises the floor for teams across FRC with how easy and accessible it makes programming, without limiting teams to certain hardware brands."
>
> **Camber Robotics, Team 9658**
{% endcolumn %}
{% endcolumns %}

<p align="center"><a href="https://yassrobotics.com/teams" class="button secondary" data-icon="users">Meet more YASS teams</a></p>
