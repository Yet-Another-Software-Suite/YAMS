---
description: >-
  A SmartMotorControllerConfig for the drive motors and one for the azimuth
  motors.
icon: microchip
---

# Step 1: The module motors

{% hint style="info" %}
This page assumes a project with YAMS and REVLib and Phoenix 6 installed. If you do not have one yet, start at [Create a project and install YAMS](../project-setup/).
{% endhint %}

Every swerve module has two motors, and they do different jobs:

<figure><img src="../../.gitbook/assets/mech-module-how.png" alt="A swerve module seen from above, with its speed along the wheel and its angle. The drive motor uses velocity control to set how fast the wheel rolls. The azimuth motor uses position control with wrapping to set which way the wheel points. An absolute encoder tells the azimuth where the wheel is at startup. The module&#x27;s state is a SwerveModuleVelocity, a speed and an angle."><figcaption><p>One module is a drive motor, an azimuth motor and an absolute encoder.</p></figcaption></figure>

* The **drive** motor turns the wheel. It is **velocity** controlled, so it gets a PID controller and a feedforward, and it needs the wheel diameter to turn rotations into distance.
* The **azimuth** motor steers the module. It is **position** controlled.

All four modules are built the same, so you write each config once and reuse it.

{% hint style="success" %}
**In a hurry?** Click the ⓘ marks in each step's code for what to change for your robot, then copy [the complete file](module-motors.md#the-complete-file). The numbered parts explain each piece in a sentence or two. You do not need to understand all of it to get moving: the pages under **Understanding** go deeper when you want them.
{% endhint %}

## Create the file

{% tabs %}
{% tab title="Java, Commands v2" %}
Create `SwerveSubsystem.java` in the `subsystems` folder. Each method builds a fresh config, because every motor needs a config of its own.
{% endtab %}

{% tab title="Java, Commands v3" %}
Create `SwerveMechanism.java` in the `mechanisms` folder. Each method builds a fresh config, because every motor needs a config of its own.

The config comes from `yams.commands3.config`, and it takes the `Mechanism` where Commands v2 passes the subsystem.
{% endtab %}

{% tab title="C++" %}
Create `SwerveSubsystem.hpp` in `src/main/include/subsystems` and `SwerveSubsystem.cpp` in `src/main/cpp/subsystems`.

YAMS keeps a pointer to each config, so in C++ a config cannot be a temporary. These two methods fill in a config that someone else owns; step 2 gives every module its own.

`WithFeedback` is the C++ name of [`withClosedLoopController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control), `WithMotorGearing` of [`withGearing`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement), and `WithMechanismDiameter` of [`withWheelDiameter`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods).
{% endtab %}
{% endtabs %}

{% stepper %}
{% step %}
### The drive motor config

The drive motor turns the wheel and is **velocity** controlled. It needs the wheel diameter to turn rotations into distance, a PID controller, and a feedforward whose `kV` does most of the work of holding a speed.

The gains are placeholders.

* `kV` is the voltage for each wheel rotation per second. A NEO turns a 6.75:1 wheel about 14 times a second at 12 volts, so `12 / 14`, about `0.85`, is close. With it, the robot drives at roughly the speed you ask for.
* If it drives noticeably slower than the stick asks, `kV` is too low. If it lurches past the speed, it's too high.

[Step 5](real-robot.md) tunes it properly.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/SwerveSubsystem.java`:

<pre class="language-java" data-title="subsystems/SwerveSubsystem.java"><code class="lang-java">/** The config of one drive motor. Drive motors are velocity controlled. */
private SmartMotorControllerConfig buildDriveCfg() {
  return new SmartMotorControllerConfig(this)
      // The wheel diameter turns wheel rotations into distance driven.
      .withWheelDiameter(Inches.of(<a data-footnote-ref href="#user-content-fn-1" title="note">4</a>))
      // kP trims the velocity error that is left after the feedforward.
      .withClosedLoopController(<a data-footnote-ref href="#user-content-fn-2" title="note">0.3</a>, 0, 0)
      // Gearing from the motor rotor to the wheel: 6.75:1, an MK4 L2 module.
      .withGearing(new MechanismGearing(<a data-footnote-ref href="#user-content-fn-3" title="note">6.75</a>))
      // kV, in volts per wheel rotation per second, does most of the work of holding a speed.
      // 0.85 is a placeholder, about right for a NEO on 6.75:1. Step 4 tunes it.
      .withFeedforward(new SimpleMotorFeedforward(0, <a data-footnote-ref href="#user-content-fn-4" title="note">0.85</a>))
      // Set this to true if the wheel spins backward when it is told to drive forward.
      .<a data-footnote-ref href="#user-content-fn-6" title="note">withMotorInverted</a>(false)
      .withStatorCurrentLimit(Amps.of(<a data-footnote-ref href="#user-content-fn-5" title="note">40</a>))
      .withTelemetry("driveMotor", TelemetryVerbosity.HIGH);
}
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/SwerveMechanism.java`:

<pre class="language-java" data-title="mechanisms/SwerveMechanism.java"><code class="lang-java">/** The config of one drive motor. Drive motors are velocity controlled. */
private SmartMotorControllerConfig buildDriveCfg() {
  return new SmartMotorControllerConfig(this)
      // The wheel diameter turns wheel rotations into distance driven.
      .withWheelDiameter(Inches.of(<a data-footnote-ref href="#user-content-fn-1" title="note">4</a>))
      // kP trims the velocity error that is left after the feedforward.
      .withClosedLoopController(<a data-footnote-ref href="#user-content-fn-2" title="note">0.3</a>, 0, 0)
      // Gearing from the motor rotor to the wheel: 6.75:1, an MK4 L2 module.
      .withGearing(new MechanismGearing(<a data-footnote-ref href="#user-content-fn-3" title="note">6.75</a>))
      // kV, in volts per wheel rotation per second, does most of the work of holding a speed.
      // 0.85 is a placeholder, about right for a NEO on 6.75:1. Step 4 tunes it.
      .withFeedforward(new SimpleMotorFeedforward(0, <a data-footnote-ref href="#user-content-fn-4" title="note">0.85</a>))
      // Set this to true if the wheel spins backward when it is told to drive forward.
      .<a data-footnote-ref href="#user-content-fn-6" title="note">withMotorInverted</a>(false)
      .withStatorCurrentLimit(Amps.of(<a data-footnote-ref href="#user-content-fn-5" title="note">40</a>))
      .withTelemetry("driveMotor", TelemetryVerbosity.HIGH);
}
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `include/subsystems/SwerveSubsystem.hpp`:

{% code title="include/subsystems/SwerveSubsystem.hpp" %}
```cpp
/** Fill in the config of one drive motor. Drive motors are velocity controlled. */
void ConfigureDrive(yams::motorcontrollers::SmartMotorControllerConfig& config);
```
{% endcode %}

In `cpp/subsystems/SwerveSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/SwerveSubsystem.cpp"><code class="lang-cpp">void SwerveSubsystem::ConfigureDrive(Cfg&amp; config) {
  config
      .WithSubsystem(this)
      // The wheel diameter turns wheel rotations into distance driven.
      .WithMechanismDiameter(<a data-footnote-ref href="#user-content-fn-1" title="note">4_in</a>)
      // kP trims the velocity error that is left after the feedforward.
      .WithFeedback(<a data-footnote-ref href="#user-content-fn-2" title="note">0.3</a>, 0, 0)
      // Gearing from the motor rotor to the wheel: 6.75:1, an MK4 L2 module.
      .WithMotorGearing(<a data-footnote-ref href="#user-content-fn-3" title="note">6.75</a>)
      // kV, in volts per wheel rotation per second, does most of the work of holding a speed.
      // 0.85 is a placeholder, about right for a NEO on 6.75:1. Step 4 tunes it.
      .WithFeedforward(Feedforward{0_V, wpi::units::unit_t&lt;Feedforward::kv_unit&gt;{<a data-footnote-ref href="#user-content-fn-4" title="note">0.85</a>}})
      // Set this to true if the wheel spins backward when it is told to drive forward.
      .<a data-footnote-ref href="#user-content-fn-6" title="note">WithMotorInverted</a>(false)
      .WithStatorCurrentLimit(<a data-footnote-ref href="#user-content-fn-5" title="note">40_A</a>)
      .WithTelemetry("driveMotor", Cfg::TelemetryVerbosity::HIGH);
}
</code></pre>
{% endtab %}
{% endtabs %}

Want the details? [Live tuning](../../how-to-tuning/live-tuning/) has a section on tuning a swerve module's drive motor.
{% endstep %}

{% step %}
### The azimuth motor config

The azimuth motor steers the module and is **position** controlled. Two settings matter here:

* **[`withContinuousWrapping`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement)** tells the controller that the wheel can turn all the way round, so -180 and +180 degrees are the same angle. Without it a wheel at 170 degrees asked for -170 degrees spins nearly a full turn the long way, instead of 20 degrees the short way. It must come after [`withClosedLoopController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control).
* **[`withMotorInverted`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-motor-settings)** sets which way the motor turns. Angles are counter-clockwise positive, seen from above, so a positive command must turn the wheel counter-clockwise. [Step 5](real-robot.md#check-the-directions) checks it.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/SwerveSubsystem.java`:

<pre class="language-java" data-title="subsystems/SwerveSubsystem.java"><code class="lang-java">/** The config of one azimuth (steering) motor. Azimuth motors are position controlled. */
private SmartMotorControllerConfig buildAzimuthCfg() {
  return new SmartMotorControllerConfig(this)
      // kP, in volts per rotation of angle error. A placeholder: Step 4 tunes it.
      .withClosedLoopController(<a data-footnote-ref href="#user-content-fn-7" title="note">4</a>, 0, 0)
      // The wheel turns all the way round, so -180 and +180 degrees are the same angle.
      // Without this, a wheel at 170 degrees asked for -170 turns the long way round.
      .withContinuousWrapping(<a data-footnote-ref href="#user-content-fn-8" title="note">Rotations.of(-0.5), Rotations.of(0.5)</a>)
      // Gearing from the motor rotor to the module's steering axis: 12.8:1, an MK4 module.
      .withGearing(new MechanismGearing(<a data-footnote-ref href="#user-content-fn-9" title="note">12.8</a>))
      // Set this to true if the wheel turns clockwise, seen from above, when told to turn counter-clockwise.
      .<a data-footnote-ref href="#user-content-fn-6" title="note">withMotorInverted</a>(false)
      // The azimuth motor rarely works hard, so it gets a lower limit.
      .withStatorCurrentLimit(Amps.of(<a data-footnote-ref href="#user-content-fn-10" title="note">20</a>))
      .withTelemetry("angleMotor", TelemetryVerbosity.HIGH);
}
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/SwerveMechanism.java`:

<pre class="language-java" data-title="mechanisms/SwerveMechanism.java"><code class="lang-java">/** The config of one azimuth (steering) motor. Azimuth motors are position controlled. */
private SmartMotorControllerConfig buildAzimuthCfg() {
  return new SmartMotorControllerConfig(this)
      // kP, in volts per rotation of angle error. A placeholder: Step 4 tunes it.
      .withClosedLoopController(<a data-footnote-ref href="#user-content-fn-7" title="note">4</a>, 0, 0)
      // The wheel turns all the way round, so -180 and +180 degrees are the same angle.
      // Without this, a wheel at 170 degrees asked for -170 turns the long way round.
      .withContinuousWrapping(<a data-footnote-ref href="#user-content-fn-8" title="note">Rotations.of(-0.5), Rotations.of(0.5)</a>)
      // Gearing from the motor rotor to the module's steering axis: 12.8:1, an MK4 module.
      .withGearing(new MechanismGearing(<a data-footnote-ref href="#user-content-fn-9" title="note">12.8</a>))
      // Set this to true if the wheel turns clockwise, seen from above, when told to turn counter-clockwise.
      .<a data-footnote-ref href="#user-content-fn-6" title="note">withMotorInverted</a>(false)
      // The azimuth motor rarely works hard, so it gets a lower limit.
      .withStatorCurrentLimit(Amps.of(<a data-footnote-ref href="#user-content-fn-10" title="note">20</a>))
      .withTelemetry("angleMotor", TelemetryVerbosity.HIGH);
}
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `include/subsystems/SwerveSubsystem.hpp`:

{% code title="include/subsystems/SwerveSubsystem.hpp" %}
```cpp
/** Fill in the config of one azimuth (steering) motor. Azimuth motors are position controlled. */
void ConfigureAzimuth(yams::motorcontrollers::SmartMotorControllerConfig& config);
```
{% endcode %}

In `cpp/subsystems/SwerveSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/SwerveSubsystem.cpp"><code class="lang-cpp">void SwerveSubsystem::ConfigureAzimuth(Cfg&amp; config) {
  config
      .WithSubsystem(this)
      // kP, in volts per rotation of angle error. A placeholder: Step 4 tunes it.
      .WithFeedback(<a data-footnote-ref href="#user-content-fn-7" title="note">4</a>, 0, 0)
      // The wheel turns all the way round, so -180 and +180 degrees are the same angle.
      // Without this, a wheel at 170 degrees asked for -170 turns the long way round.
      .WithContinuousWrapping(<a data-footnote-ref href="#user-content-fn-8" title="note">-0.5_tr, 0.5_tr</a>)
      // Gearing from the motor rotor to the module's steering axis: 12.8:1, an MK4 module.
      .WithMotorGearing(<a data-footnote-ref href="#user-content-fn-9" title="note">12.8</a>)
      // Set this to true if the wheel turns clockwise, seen from above, when told to turn counter-clockwise.
      .<a data-footnote-ref href="#user-content-fn-6" title="note">WithMotorInverted</a>(false)
      // The azimuth motor rarely works hard, so it gets a lower limit.
      .WithStatorCurrentLimit(<a data-footnote-ref href="#user-content-fn-10" title="note">20_A</a>)
      .WithTelemetry("angleMotor", Cfg::TelemetryVerbosity::HIGH);
}
</code></pre>
{% endtab %}
{% endtabs %}

Want the details? [Swerve Module](../../understanding/swerve-drive/swerve-module.md)
{% endstep %}
{% endstepper %}

## The complete file

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/SwerveSubsystem.java`:

{% code title="subsystems/SwerveSubsystem.java" lineNumbers="true" %}
```java
package first.robot.subsystems;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Rotations;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.gearing.MechanismGearing;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class SwerveSubsystem extends SubsystemBase {

  /** The config of one drive motor. Drive motors are velocity controlled. */
  private SmartMotorControllerConfig buildDriveCfg() {
    return new SmartMotorControllerConfig(this)
        // The wheel diameter turns wheel rotations into distance driven.
        .withWheelDiameter(Inches.of(4))
        // kP trims the velocity error that is left after the feedforward.
        .withClosedLoopController(0.3, 0, 0)
        // Gearing from the motor rotor to the wheel: 6.75:1, an MK4 L2 module.
        .withGearing(new MechanismGearing(6.75))
        // kV, in volts per wheel rotation per second, does most of the work of holding a speed.
        // 0.85 is a placeholder, about right for a NEO on 6.75:1. Step 4 tunes it.
        .withFeedforward(new SimpleMotorFeedforward(0, 0.85))
        // Set this to true if the wheel spins backward when it is told to drive forward.
        .withMotorInverted(false)
        .withStatorCurrentLimit(Amps.of(40))
        .withTelemetry("driveMotor", TelemetryVerbosity.HIGH);
  }

  /** The config of one azimuth (steering) motor. Azimuth motors are position controlled. */
  private SmartMotorControllerConfig buildAzimuthCfg() {
    return new SmartMotorControllerConfig(this)
        // kP, in volts per rotation of angle error. A placeholder: Step 4 tunes it.
        .withClosedLoopController(4, 0, 0)
        // The wheel turns all the way round, so -180 and +180 degrees are the same angle.
        // Without this, a wheel at 170 degrees asked for -170 turns the long way round.
        .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))
        // Gearing from the motor rotor to the module's steering axis: 12.8:1, an MK4 module.
        .withGearing(new MechanismGearing(12.8))
        // Set this to true if the wheel turns clockwise, seen from above, when told to turn counter-clockwise.
        .withMotorInverted(false)
        // The azimuth motor rarely works hard, so it gets a lower limit.
        .withStatorCurrentLimit(Amps.of(20))
        .withTelemetry("angleMotor", TelemetryVerbosity.HIGH);
  }
}
```
{% endcode %}
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/SwerveMechanism.java`:

{% code title="mechanisms/SwerveMechanism.java" lineNumbers="true" %}
```java
package first.robot.mechanisms;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Rotations;

import org.wpilib.command3.Mechanism;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.core.gearing.MechanismGearing;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class SwerveMechanism implements Mechanism {

  /** The config of one drive motor. Drive motors are velocity controlled. */
  private SmartMotorControllerConfig buildDriveCfg() {
    return new SmartMotorControllerConfig(this)
        // The wheel diameter turns wheel rotations into distance driven.
        .withWheelDiameter(Inches.of(4))
        // kP trims the velocity error that is left after the feedforward.
        .withClosedLoopController(0.3, 0, 0)
        // Gearing from the motor rotor to the wheel: 6.75:1, an MK4 L2 module.
        .withGearing(new MechanismGearing(6.75))
        // kV, in volts per wheel rotation per second, does most of the work of holding a speed.
        // 0.85 is a placeholder, about right for a NEO on 6.75:1. Step 4 tunes it.
        .withFeedforward(new SimpleMotorFeedforward(0, 0.85))
        // Set this to true if the wheel spins backward when it is told to drive forward.
        .withMotorInverted(false)
        .withStatorCurrentLimit(Amps.of(40))
        .withTelemetry("driveMotor", TelemetryVerbosity.HIGH);
  }

  /** The config of one azimuth (steering) motor. Azimuth motors are position controlled. */
  private SmartMotorControllerConfig buildAzimuthCfg() {
    return new SmartMotorControllerConfig(this)
        // kP, in volts per rotation of angle error. A placeholder: Step 4 tunes it.
        .withClosedLoopController(4, 0, 0)
        // The wheel turns all the way round, so -180 and +180 degrees are the same angle.
        // Without this, a wheel at 170 degrees asked for -170 turns the long way round.
        .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))
        // Gearing from the motor rotor to the module's steering axis: 12.8:1, an MK4 module.
        .withGearing(new MechanismGearing(12.8))
        // Set this to true if the wheel turns clockwise, seen from above, when told to turn counter-clockwise.
        .withMotorInverted(false)
        // The azimuth motor rarely works hard, so it gets a lower limit.
        .withStatorCurrentLimit(Amps.of(20))
        .withTelemetry("angleMotor", TelemetryVerbosity.HIGH);
  }
}
```
{% endcode %}
{% endtab %}

{% tab title="C++" %}
In `include/subsystems/SwerveSubsystem.hpp`:

{% code title="include/subsystems/SwerveSubsystem.hpp" lineNumbers="true" %}
```cpp
#pragma once

#include <wpi/commands2/SubsystemBase.hpp>

#include "yams/motorcontrollers/SmartMotorControllerConfig.hpp"

class SwerveSubsystem : public wpi::cmd::SubsystemBase {
 public:
  SwerveSubsystem();

 private:
  /** Fill in the config of one drive motor. Drive motors are velocity controlled. */
  void ConfigureDrive(yams::motorcontrollers::SmartMotorControllerConfig& config);

  /** Fill in the config of one azimuth (steering) motor. Azimuth motors are position controlled. */
  void ConfigureAzimuth(yams::motorcontrollers::SmartMotorControllerConfig& config);
};
```
{% endcode %}

In `cpp/subsystems/SwerveSubsystem.cpp`:

{% code title="cpp/subsystems/SwerveSubsystem.cpp" lineNumbers="true" %}
```cpp
#include "subsystems/SwerveSubsystem.hpp"

#include <wpi/math/controller/SimpleMotorFeedforward.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/voltage.hpp>

using Cfg = yams::motorcontrollers::SmartMotorControllerConfig;
using Feedforward = wpi::math::SimpleMotorFeedforward<wpi::units::turns>;

void SwerveSubsystem::ConfigureDrive(Cfg& config) {
  config
      .WithSubsystem(this)
      // The wheel diameter turns wheel rotations into distance driven.
      .WithMechanismDiameter(4_in)
      // kP trims the velocity error that is left after the feedforward.
      .WithFeedback(0.3, 0, 0)
      // Gearing from the motor rotor to the wheel: 6.75:1, an MK4 L2 module.
      .WithMotorGearing(6.75)
      // kV, in volts per wheel rotation per second, does most of the work of holding a speed.
      // 0.85 is a placeholder, about right for a NEO on 6.75:1. Step 4 tunes it.
      .WithFeedforward(Feedforward{0_V, wpi::units::unit_t<Feedforward::kv_unit>{0.85}})
      // Set this to true if the wheel spins backward when it is told to drive forward.
      .WithMotorInverted(false)
      .WithStatorCurrentLimit(40_A)
      .WithTelemetry("driveMotor", Cfg::TelemetryVerbosity::HIGH);
}

void SwerveSubsystem::ConfigureAzimuth(Cfg& config) {
  config
      .WithSubsystem(this)
      // kP, in volts per rotation of angle error. A placeholder: Step 4 tunes it.
      .WithFeedback(4, 0, 0)
      // The wheel turns all the way round, so -180 and +180 degrees are the same angle.
      // Without this, a wheel at 170 degrees asked for -170 turns the long way round.
      .WithContinuousWrapping(-0.5_tr, 0.5_tr)
      // Gearing from the motor rotor to the module's steering axis: 12.8:1, an MK4 module.
      .WithMotorGearing(12.8)
      // Set this to true if the wheel turns clockwise, seen from above, when told to turn counter-clockwise.
      .WithMotorInverted(false)
      // The azimuth motor rarely works hard, so it gets a lower limit.
      .WithStatorCurrentLimit(20_A)
      .WithTelemetry("angleMotor", Cfg::TelemetryVerbosity::HIGH);
}

SwerveSubsystem::SwerveSubsystem() {
}
```
{% endcode %}
{% endtab %}
{% endtabs %}

{% hint style="info" %}
The gains here are a place to start. [Step 4: Tune it](tune.md) practices tuning them in simulation with the swerve tuning command, and [Step 5: On the real robot](real-robot.md) tunes the real modules.
{% endhint %}

## Check it

Build the code: **WPILib: Build Robot Code** from the command palette (<kbd>Ctrl+Shift+P</kbd>). It should end with `BUILD SUCCESSFUL`. Nothing moves yet: the configs are not used until step 2.

If it does not build:

* **A REV or CTRE class cannot be found.** REVLib or Phoenix 6 is not installed. See [Create a project and install YAMS](../project-setup/).
* **`Rotations` or `Inches` cannot be found.** An `import static org.wpilib.units.Units...` line is missing. Copy the imports from the complete file.

More fixes are on [Troubleshooting](../troubleshooting.md).

Next: [Step 2: The modules and the drive](modules-and-drive.md).

[^1]: 4 in: your wheel's diameter. Measure your own wheels for the best odometry.

[^2]: The drive motor's kP: the volts added for each wheel rotation per second it's too slow.

    **Units:** volts per wheel rotation per second of error

    A place to start: [Step 4](tune.md) tunes it.

[^3]: 6.75:1, the drive gear ratio of an SDS MK4 L2.

    Your module's maker publishes yours.

[^4]: The drive motor's kV.

    **Units:** volts per wheel rotation per second

    A NEO turns a 6.75:1 wheel about 14 times a second at 12 V, and 12 / 14 ≈ 0.85. Work yours out the same way. [Step 4](tune.md) tunes it.

[^5]: 40 A for the drive motors. Keep it within what your wiring and breaker allow.

[^6]: Leave it `false` for now.

    [Step 5](real-robot.md#check-the-directions) checks which way each wheel spins and tells you when to change it.

[^7]: The azimuth motor's kP: the volts added for each rotation the wheel points away from its target.

    **Units:** volts per module rotation of error

    A place to start: [Step 4](tune.md) tunes it.

[^8]: The module's angle wraps from -0.5 to 0.5 rotations (-180° to 180°), so the wheel always turns the short way.

[^9]: 12.8:1, the steering ratio of an SDS MK4.

    Other modules use a different ratio, such as an MK4i: check your module maker's page.

[^10]: 20 A for the azimuth motors, which only turn the wheel.
