---
icon: folder-open
---

# Example Robots

YAMS's repository has complete robot projects under [`examples/`](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples), each in a Commands v2 version (`examples/commands2/`) and a Commands v3 version (`examples/commands3/`). Each one runs in simulation, so you can watch its mechanisms move without a robot.

## Team robots, ported to YAMS

Real robots' code, moved to WPILib 2027 and YAMS. Most have a README saying where the original came from and what changed.

| Example | Robot | YAMS mechanisms | Frameworks | Download |
| --- | --- | --- | --- | --- |
| [`2025_UQ`](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/2025_UQ) | Unqualified Quokkas' 2025 Ri3D robot, Wooper | Arm, FlyWheel | Commands v2 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-2025_UQ.zip) |
| `2026_Camber` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/2026_Camber), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/2026_Camber)) | Team 9658 Camber Robotics' 2026 swerve shooter, with a distance-based shot table, Limelight pose estimation and PathPlanner autos | SwerveDrive, FlyWheels | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-2026_Camber.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-2026_Camber.zip) |
| `BroncBotz_2025` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/BroncBotz_2025), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/BroncBotz_2025)) | BroncBotz 3481's 2025 Reefscape robot | SwerveDrive, Elevator, Arms, Pivot, FlyWheels | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-BroncBotz_2025.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-BroncBotz_2025.zip) |
| `BroncBotz_2026` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/BroncBotz_2026), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/BroncBotz_2026)) | BroncBotz 3481's 2026 robot, with a shot map, vision and PathPlanner autos, plus a turret the original doesn't have | SwerveDrive, Turret, Pivot, Arm, FlyWheels | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-BroncBotz_2026.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-BroncBotz_2026.zip) |
| `Everybot_2026` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/Everybot_2026), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/Everybot_2026)) | The Robonauts Everybot 2026 | DifferentialDrive, FlyWheels | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-Everybot_2026.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-Everybot_2026.zip) |
| `Kitbot_2026` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/Kitbot_2026), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/Kitbot_2026)) | The FIRST 2026 KitBot | DifferentialDrive, FlyWheels | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-Kitbot_2026.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-Kitbot_2026.zip) |
| `REVCC_2026` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/REVCC_2026), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/REVCC_2026)) | The REV ION 2026 StarterBot | SwerveDrive, FlyWheels | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-REVCC_2026.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-REVCC_2026.zip) |
| `WCPCC_2026` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/WCPCC_2026), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/WCPCC_2026)) | The West Coast Products 2026 Competitive Concept, with Choreo autos | SwerveDrive, Elevator, Arm, FlyWheels | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-WCPCC_2026.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-WCPCC_2026.zip) |

## Feature examples

Small robots built to show one feature each.

| Example | What it shows | YAMS mechanisms | Frameworks | Download |
| --- | --- | --- | --- | --- |
| `a301_arm` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/a301_arm), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/a301_arm)) | An arm on a FIRST A301, which has no closed loop of its own, so YAMS runs the position loop and profile on the SystemCore | Arm | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-a301_arm.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-a301_arm.zip) |
| `nova_arm` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/nova_arm), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/nova_arm)) | An arm on a Thrifty Nova, which runs the position loop and profile itself | Arm | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-nova_arm.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-nova_arm.zip) |
| `double_flywheel` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/double_flywheel), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/double_flywheel)) | Two flywheels in one subsystem, run at different speeds to put spin on the game piece | FlyWheels | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-double_flywheel.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-double_flywheel.zip) |
| `lqr_mechanisms` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/lqr_mechanisms), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/lqr_mechanisms)) | An arm and a flywheel run by LQRs instead of PID | Arm, FlyWheel | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-lqr_mechanisms.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-lqr_mechanisms.zip) |
| `adrc_mechanisms` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/adrc_mechanisms), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/adrc_mechanisms)) | An arm, an elevator and a shooter run by ADRCs instead of PID | Arm, Elevator, FlyWheel | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-adrc_mechanisms.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-adrc_mechanisms.zip) |
| `advantage_kit` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/advantage_kit), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/advantage_kit)) | A robot logged with AdvantageKit | SwerveDrive, Elevator, Arm, FlyWheels | Commands v2 and v3 | [v2](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-advantage_kit.zip), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest/download/example-commands3-advantage_kit.zip) |
| `shoot_on_the_move` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/shoot_on_the_move), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/shoot_on_the_move)) | A swerve robot that aims, spins up and feeds while it keeps driving | SwerveDrive, FlyWheels | Commands v2 and v3 | Next release |
| `collision_jerk_detection` ([v2](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/collision_jerk_detection), [v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/collision_jerk_detection)) | A swerve robot that notices when it is hit, from its gyro | SwerveDrive | Commands v2 and v3 | Next release |

## What each one shows

* **The team robots** show whole robots: every subsystem as a YAMS mechanism, with the team's own autos, controls and constants. Use them to see how a real robot fits together, or start from the one closest to yours.
* **`a301_arm` and `nova_arm`**: the same arm two ways. On a FIRST A301, YAMS runs the position loop and trapezoidal profile on the SystemCore and sends a voltage. On a Thrifty Nova, the motor controller runs them, so the SystemCore only sends the setpoint. Compare them to see what changes when the loop moves into the motor controller.
* **`double_flywheel`**: two YAMS `FlyWheel`s in one subsystem. It is the test program for tuning a double flywheel with the [YAMS Live Tuner](how-to-tuning/live-tuning/live-tuner.md), and the code the [Double FlyWheel](tutorials/double-flywheel/README.md) tutorial builds.
* **`lqr_mechanisms`**: an arm and a flywheel with LQRs in place of their PID gains. See [How do I use LQR instead of PID?](how-to-tuning/how-do-i-use-lqr/README.md)
* **`adrc_mechanisms`**: an arm, an elevator and a shooter with ADRCs in place of their PID gains. The ADRC was written by FRC Team 8331, who contributed it to YAMS. See [How do I use ADRC instead of PID?](how-to-tuning/how-do-i-use-adrc.md)
* **`advantage_kit`**: a swerve drive, an elevator, an arm and a shooter logged with AdvantageKit. The [AdvantageKit](tutorials/advantagekit-integration/README.md) tutorial walks through the same pattern.
* **`shoot_on_the_move`** and **`collision_jerk_detection`**: the example robots for the [Advanced](advanced/README.md) pages [Shoot on the move](advanced/shoot-on-the-move/README.md) and [Collision and jerk detection](advanced/collision-jerk-detection/README.md), which go through them file by file.

Most examples have tests that run the robot in simulation, and CI builds and tests every example whenever YAMS or the examples change, so they keep working with the current YAMS. Every example publishes its mechanisms' telemetry to NetworkTables under `Mechanisms/`. To record it to a file as well, see [How do I view my DataLog in AdvantageScope?](how-to-simulation-and-logging/how-do-i-view-my-datalog-in-advantagescope.md)

## Run one

{% stepper %}
{% step %}
### Get the code

{% tabs %}
{% tab title="Download a release" %}
Every [YAMS release](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest) attaches each example as a ready-to-open project: `example-<name>.zip` for Commands v2 and `example-commands3-<name>.zip` for Commands v3. The Download column in the tables above links each one from the latest release. Download one, extract it, and open the folder in WPILib VS Code. It already uses the release's YAMS vendordep, and its `build.gradle` already has the `YAMS_TESTING` block removed, so it builds as it is.

Examples added since the last release, such as `shoot_on_the_move` and `collision_jerk_detection`, are attached from the next one; until then, build them from the repository.
{% endtab %}

{% tab title="From the repository" %}
The example folders hold only each robot's own code, and `make` turns one into a complete WPILib project. It needs `make` (Git Bash, WSL, macOS or Linux). Clone [YAMS's repository](https://github.com/Yet-Another-Software-Suite/YAMS), then in its `examples` folder run:

```bash
make shoot_on_the_move            # Commands v2
make commands3-shoot_on_the_move  # Commands v3
```

Open `examples/generated/shoot_on_the_move` (or `generated/commands3-shoot_on_the_move`) in WPILib VS Code. It builds YAMS from the repository's source, so it must stay in `examples/generated/`.
{% endtab %}
{% endtabs %}
{% endstep %}

{% step %}
### Simulate it

Run **WPILib: Simulate Robot Code**, or `./gradlew simulateJava` in the project's folder.
{% endstep %}

{% step %}
### Drive it

Connect a gamepad on port 0 and enable teleop (on Commands v3, pick a teleop opmode first). Most examples' READMEs list their controls; otherwise, look in `RobotContainer.java` (Commands v2) or the teleop opmodes (Commands v3). Watch the mechanisms under `Mechanisms/` in AdvantageScope or Elastic.
{% endstep %}
{% endstepper %}

## Start your own robot from one

1. Download the example for your command framework from the Download column in the tables above, or from the [latest release](https://github.com/Yet-Another-Software-Suite/YAMS/releases/latest): `example-<name>.zip` for Commands v2, `example-commands3-<name>.zip` for Commands v3. It is ready to use.
2. Set your team number (**WPILib: Set Team Number**).
3. Change the CAN IDs, gearing and constants to match your robot.

<details>

<summary>Starting from the repository instead</summary>

Copy the generated project's folder out of `examples/generated/` and open its `build.gradle`. Delete the block between `// YAMS_TESTING` and `// END_YAMS_TESTING`, which builds YAMS from the repository's source. Then install the YAMS vendordep for its framework: **WPILib: Manage Vendor Libraries**, then **Install new libraries (online)**, with `https://cdn.yassrobotics.com/yams_commands2.json` or `https://cdn.yassrobotics.com/yams_commands3.json` (see [Create a project and install YAMS](tutorials/project-setup/README.md)), and carry on from step 2.

</details>

The examples' READMEs cover the rest, such as their controls and what a port changed from the original.
