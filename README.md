<h1 align="center">YAMS</h1>

<p align="center"><b>Yet Another Mechanism System</b><br>
Describe your mechanism once. Get the commands, simulation, telemetry and live tuning.</p>

<p align="center">
  <a href="https://github.com/Yet-Another-Software-Suite/YAMS/actions/workflows/ci.yml"><img src="https://github.com/Yet-Another-Software-Suite/YAMS/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="https://github.com/Yet-Another-Software-Suite/YAMS/actions/workflows/build-examples.yml"><img src="https://github.com/Yet-Another-Software-Suite/YAMS/actions/workflows/build-examples.yml/badge.svg" alt="Examples"></a>
  <a href="https://github.com/Yet-Another-Software-Suite/YAMS/releases"><img src="https://img.shields.io/github/v/release/Yet-Another-Software-Suite/YAMS?label=release&include_prereleases&sort=date" alt="Latest release"></a>
  <a href="LICENSE.txt"><img src="https://img.shields.io/badge/license-LGPL--3.0-blue" alt="License: LGPL-3.0"></a>
</p>

<p align="center">
  <a href="https://yams.yassrobotics.com"><b>Documentation</b></a> ·
  <a href="https://yamg.yassrobotics.com"><b>Mechanism Generator</b></a> ·
  <a href="https://javadocs.yassrobotics.com/yams/">Javadocs</a> ·
  <a href="https://doxygen.yassrobotics.com/yams/">C++ API</a> ·
  <a href="https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest">Example robots</a>
</p>

---

YAMS is an open-source FRC library for the mechanisms on your robot: arms, elevators, pivots, turrets, flywheels, double jointed arms, and swerve and mecanum drives. It runs on WPILib 2027 and the SystemCore, in Java and C++.

<p align="center">
  <img src=".github/assets/advantagescope-arm-elevator.gif" width="900" alt="AdvantageScope showing a simulated YAMS arm and elevator. On the left, the Mechanism2d YAMS publishes for each: the elevator rises and falls while the arm swings between angles. On the right, a graph of the arm's angle and the elevator's height, each following its setpoint.">
  <br>
  <sub>A simulated arm and elevator in AdvantageScope, using only the telemetry YAMS publishes.</sub>
</p>

## Why YAMS?

- **Less code.** One config sets up the motor, gearing, limits and control. YAMS gives you the commands.
- **Test without a robot.** Every mechanism simulates with real physics, so you can test code before the robot is built.
- **Tune while it runs.** Change gains from the dashboard and watch the mechanism respond. No redeploying.
- **Any motor, same code.** CTRE TalonFX and TalonFXS, REV SPARK, Thrifty Nova and the A301 all use the same API.
- **See what's happening.** Built-in telemetry and DataLog logging for every mechanism and motor.

## Get started

1. **Create a WPILib 2027 project.**
2. **Install the YAMS vendordep.** In VS Code, run **WPILib: Manage Vendor Libraries** → **Install new libraries (online)**, and paste the URL for your command framework:
   - Commands v2 (Java and C++): `https://cdn.yassrobotics.com/yams_commands2.json`
   - Commands v3 (Java): `https://cdn.yassrobotics.com/yams_commands3.json`
3. **Describe your mechanism**, or let [YAMG](https://yamg.yassrobotics.com) write it for you from a form.

The [project setup tutorial](https://yams.yassrobotics.com/documentation/tutorials/project-setup) walks through each step.

### Nightly dev builds

To try changes that aren't released yet, install a dev URL instead. A new dev build is made every night that `master` has changed. The [changelog](https://yams.yassrobotics.com/changelog/) lists what's in it under Upcoming changes.

- Commands v2 (Java and C++): `https://cdn.yassrobotics.com/dev/yams/yams_commands2.json`
- Commands v3 (Java): `https://cdn.yassrobotics.com/dev/yams/yams_commands3.json`

Only the newest dev build is kept. Use a release at competitions.

## What it looks like

An arm, ready to simulate, tune and command:

```java
// Inside your arm subsystem's constructor: `this` is the subsystem.
SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
    .withControlMode(ControlMode.CLOSED_LOOP)
    .withClosedLoopController(4, 0, 0)
    .withTrapezoidalProfile(DegreesPerSecond.of(180), DegreesPerSecondPerSecond.of(90))
    .withFeedforward(new ArmFeedforward(0, 0, 0, 0))
    .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
    .withSoftLimits(Degrees.of(-30), Degrees.of(100))
    .withStatorCurrentLimit(Amps.of(40))
    .withZeroPower(MotorMode.BRAKE)
    .withTelemetry("ArmMotor", TelemetryVerbosity.HIGH);

TalonFX armMotor = new TalonFX(1, new CANBus(CANPort.CAN_S0));
SmartMotorController motor = new TalonFXWrapper(armMotor, DCMotor.getKrakenX60(1), motorConfig);

Arm arm = new Arm(new ArmConfig()
    .withLength(Meters.of(0.135))
    .withHardLimits(Degrees.of(-100), Degrees.of(200))
    .withTelemetry("Arm", TelemetryVerbosity.HIGH), motor);

Command raise = arm.setAngle(Degrees.of(90));
```

## Example robots

Complete robot projects for Commands v2 and v3, including BroncBotz, Everybot, Kitbot and the REV and WCP 2026 robots, are in [`examples/`](examples/). Download them ready to simulate from the [latest release](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest).

## Related projects

- [**YAMG**](https://yamg.yassrobotics.com): generates YAMS subsystems from a form.
- [**YAGSL**](https://github.com/Yet-Another-Software-Suite/YAGSL): builds a YAMS swerve drive from a JSON config.

## Contributing

Bug reports, feature requests and pull requests are welcome. [Open an issue](https://github.com/Yet-Another-Software-Suite/YAMS/issues) or fork the repository and open a pull request against `master`.

## License

YAMS is licensed under the [GNU Lesser General Public License v3.0](LICENSE.txt).

## Thanks

To GitBook for hosting our documentation, and to [Manip-Lib](https://github.com/frc5517/Manip-Lib), which inspired YAMS.
