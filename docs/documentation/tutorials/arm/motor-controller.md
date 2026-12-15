---
description: Configure the SparkMax and wrap it in a SmartMotorController.
icon: microchip
---

# Step 1: The motor controller

{% hint style="info" %}
This page assumes a project with YAMS and REVLib installed. If you do not have one yet, start at [Create a project and install YAMS](../project-setup/).
{% endhint %}

A [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller) is how YAMS talks to a motor controller. It takes three things:

1. **The vendor's motor controller object**, here a `SparkMax`.
2. **The motor** that is plugged into it, here one NEO.
3. **A [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config)** that says what the motor controller should do:
   * its control mode, PID and feedforward gains, and motion profile
   * the gearing between the motor and the arm
   * where the arm starts, and how far the closed loop may take it

YAMS applies the config to the `SparkMax` for you, and uses the same config to build the simulation.

{% hint style="success" %}
**In a hurry?** Click the ⓘ marks and underlined names in each step's code for what to change for your robot, then copy [the complete file](motor-controller.md#the-complete-file). The numbered parts explain each piece in a sentence or two. You do not need to understand all of it to get moving: the pages under **Understanding** go deeper when you want them.
{% endhint %}

## Create the file

{% tabs %}
{% tab title="Java, Commands v2" %}
Create `ArmSubsystem.java` in the `subsystems` folder, next to the template's `ExampleSubsystem.java`.
{% endtab %}

{% tab title="Java, Commands v3" %}
Create `ArmMechanism.java` in the `mechanisms` folder, next to the template's `ExampleMechanism.java`.

The config comes from `yams.commands3.config`, and it takes the `Mechanism` where Commands v2 passes the subsystem.
{% endtab %}

{% tab title="C++" %}
Create `ArmSubsystem.hpp` in `src/main/include/subsystems` and `ArmSubsystem.cpp` in `src/main/cpp/subsystems`.

YAMS keeps a pointer to the config and to the `SparkMax`, so in C++ both are members of the subsystem. The constructor fills in the config and then creates the [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller), which is why that one is a `std::optional`.

`WithFeedback` is the C++ name of [`withClosedLoopController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control), `WithMotorGearing` of [`withGearing`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement), and `WithMechanismLimits` of [`withSoftLimits`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement).
{% endtab %}
{% endtabs %}

{% stepper %}
{% step %}
### Start the config

Everything the motor controller should do goes into one [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config). Start it, and put it in closed loop mode so that it can hold a position.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ArmSubsystem.java`:

{% code title="subsystems/ArmSubsystem.java" %}
```java
// What the motor controller should do: its control mode, gains, gearing and limits.
private final SmartMotorControllerConfig smcConfig = new SmartMotorControllerConfig(this)
    .withControlMode(ControlMode.CLOSED_LOOP)
```
{% endcode %}
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ArmMechanism.java`:

{% code title="mechanisms/ArmMechanism.java" %}
```java
// What the motor controller should do: its control mode, gains, gearing and limits.
private final SmartMotorControllerConfig smcConfig = new SmartMotorControllerConfig(this)
    .withControlMode(ControlMode.CLOSED_LOOP)
```
{% endcode %}
{% endtab %}

{% tab title="C++" %}
In `include/subsystems/ArmSubsystem.hpp`:

{% code title="include/subsystems/ArmSubsystem.hpp" %}
```cpp
// What the motor controller should do. It is filled in by the constructor.
yams::motorcontrollers::SmartMotorControllerConfig m_smcConfig;
```
{% endcode %}

In `cpp/subsystems/ArmSubsystem.cpp`:

{% code title="cpp/subsystems/ArmSubsystem.cpp" %}
```cpp
// What the motor controller should do: its control mode, gains, gearing and limits.
m_smcConfig
    .WithSubsystem(this)
    .WithClosedLoopMode()
```
{% endcode %}
{% endtab %}
{% endtabs %}

Want the details? [Motor basics](../../reference/editor/config/motor-basics.md)
{% endstep %}

{% step %}
### PID and feedforward

The PID gains correct the difference between where the arm is and where you asked it to be. The feedforward supplies the voltage you already know it needs. The `Sim` options are used only in simulation, so the simulation can be tuned without touching the real robot's gains.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ArmSubsystem.java`:

<pre class="language-java" data-title="subsystems/ArmSubsystem.java"><code class="lang-java">// Feedback constants (PID), on the real robot and in simulation.
.withClosedLoopController(<a data-footnote-ref href="#user-content-fn-1" title="note">50</a>, 0, 0)
.withSimClosedLoopController(50, 0, 0)

// Feedforward constants, on the real robot and in simulation.
.withFeedforward(new ArmFeedforward(<a data-footnote-ref href="#user-content-fn-2" title="note">0</a>, <a data-footnote-ref href="#user-content-fn-14" title="note">0</a>, <a data-footnote-ref href="#user-content-fn-15" title="note">0</a>))
.withSimFeedforward(new ArmFeedforward(0, 0, 0))
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ArmMechanism.java`:

<pre class="language-java" data-title="mechanisms/ArmMechanism.java"><code class="lang-java">// Feedback constants (PID), on the real robot and in simulation.
.withClosedLoopController(<a data-footnote-ref href="#user-content-fn-1" title="note">50</a>, 0, 0)
.withSimClosedLoopController(50, 0, 0)

// Feedforward constants, on the real robot and in simulation.
.withFeedforward(new ArmFeedforward(<a data-footnote-ref href="#user-content-fn-2" title="note">0</a>, <a data-footnote-ref href="#user-content-fn-14" title="note">0</a>, <a data-footnote-ref href="#user-content-fn-15" title="note">0</a>))
.withSimFeedforward(new ArmFeedforward(0, 0, 0))
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ArmSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ArmSubsystem.cpp"><code class="lang-cpp">// Feedback constants (PID), on the real robot and in simulation.
.WithFeedback(<a data-footnote-ref href="#user-content-fn-1" title="note">50</a>, 0, 0)
.WithSimClosedLoopController(50, 0, 0)

// Feedforward constants: kS, kG and kV.
.WithFeedforward(wpi::math::ArmFeedforward{
    <a data-footnote-ref href="#user-content-fn-2" title="note">0_V</a>, <a data-footnote-ref href="#user-content-fn-14" title="note">0_V</a>, wpi::units::unit_t&lt;wpi::math::ArmFeedforward::kv_unit&gt;{<a data-footnote-ref href="#user-content-fn-15" title="note">0</a>}})
</code></pre>
{% endtab %}
{% endtabs %}

Want the details? [Closed loop control](../../reference/editor/config/closed-loop-control.md) and [Feedforward](../../reference/editor/config/feedforward.md)
{% endstep %}

{% step %}
### Motion profile

The profile caps how fast the arm may move and accelerate on its way to a setpoint, so that it glides there instead of lunging.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ArmSubsystem.java`:

<pre class="language-java" data-title="subsystems/ArmSubsystem.java"><code class="lang-java">// The fastest the closed loop is allowed to move and accelerate the arm.
.withTrapezoidalProfile(DegreesPerSecond.of(<a data-footnote-ref href="#user-content-fn-3" title="note">90</a>), DegreesPerSecondPerSecond.of(<a data-footnote-ref href="#user-content-fn-16" title="note">45</a>))
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ArmMechanism.java`:

<pre class="language-java" data-title="mechanisms/ArmMechanism.java"><code class="lang-java">// The fastest the closed loop is allowed to move and accelerate the arm.
.withTrapezoidalProfile(DegreesPerSecond.of(<a data-footnote-ref href="#user-content-fn-3" title="note">90</a>), DegreesPerSecondPerSecond.of(<a data-footnote-ref href="#user-content-fn-16" title="note">45</a>))
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ArmSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ArmSubsystem.cpp"><code class="lang-cpp">// The fastest the closed loop is allowed to move and accelerate the arm.
.WithTrapezoidProfile(<a data-footnote-ref href="#user-content-fn-3" title="note">90_deg_per_s</a>, <a data-footnote-ref href="#user-content-fn-16" title="note">45_deg_per_s_sq</a>)
</code></pre>
{% endtab %}
{% endtabs %}

Want the details? [Motion profiles](../../reference/editor/config/motion-profiles.md)
{% endstep %}

{% step %}
### Gearing

The gearing tells YAMS how many turns of the motor make one turn of the arm.

<figure><img src="../../.gitbook/assets/tutorial-gearing.gif" alt="Animation of a motor rotor turning 12 times while the mechanism it drives through a 3 to 1 stage and a 4 to 1 stage, 12 to 1 in total, turns once. Counters show the motor rotations and the mechanism rotations and angle."><figcaption><p>With 12:1 gearing, twelve rotations of the motor are one rotation of the mechanism.</p></figcaption></figure>

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ArmSubsystem.java`:

<pre class="language-java" data-title="subsystems/ArmSubsystem.java"><code class="lang-java">// Gearing from the motor rotor to the arm: a 3:1 stage and a 4:1 stage, 12:1 in total.
.withGearing(new MechanismGearing(GearBox.<a data-footnote-ref href="#user-content-fn-12">fromReductionStages</a>(<a data-footnote-ref href="#user-content-fn-4" title="note">3, 4</a>)))
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ArmMechanism.java`:

<pre class="language-java" data-title="mechanisms/ArmMechanism.java"><code class="lang-java">// Gearing from the motor rotor to the arm: a 3:1 stage and a 4:1 stage, 12:1 in total.
.withGearing(new MechanismGearing(GearBox.<a data-footnote-ref href="#user-content-fn-12">fromReductionStages</a>(<a data-footnote-ref href="#user-content-fn-4" title="note">3, 4</a>)))
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ArmSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ArmSubsystem.cpp"><code class="lang-cpp">// Gearing from the motor rotor to the arm: a 3:1 stage and a 4:1 stage, 12:1 in total.
.WithMotorGearing(MechanismGearing{GearBox::<a data-footnote-ref href="#user-content-fn-12">FromReductionStages</a>({<a data-footnote-ref href="#user-content-fn-4" title="note">3.0, 4.0</a>})})
</code></pre>
{% endtab %}
{% endtabs %}

Want the details? [Gearing and units](../../reference/editor/config/gearing-and-units.md)
{% endstep %}

{% step %}
### Direction, idle mode and current limit

Which way is positive, what the motor does when it is given no power, and the most current it may draw.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ArmSubsystem.java`:

<pre class="language-java" data-title="subsystems/ArmSubsystem.java"><code class="lang-java">.<a data-footnote-ref href="#user-content-fn-5">withMotorInverted</a>(false)
.withZeroPower(MotorMode.BRAKE)
.withStatorCurrentLimit(Amps.of(<a data-footnote-ref href="#user-content-fn-6" title="note">40</a>))
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ArmMechanism.java`:

<pre class="language-java" data-title="mechanisms/ArmMechanism.java"><code class="lang-java">.<a data-footnote-ref href="#user-content-fn-5">withMotorInverted</a>(false)
.withZeroPower(MotorMode.BRAKE)
.withStatorCurrentLimit(Amps.of(<a data-footnote-ref href="#user-content-fn-6" title="note">40</a>))
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ArmSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ArmSubsystem.cpp"><code class="lang-cpp">.<a data-footnote-ref href="#user-content-fn-5">WithMotorInverted</a>(false)
.WithZeroPower(Cfg::MotorMode::BRAKE)
.WithStatorCurrentLimit(<a data-footnote-ref href="#user-content-fn-6" title="note">40_A</a>)
</code></pre>
{% endtab %}
{% endtabs %}

Want the details? [Motor basics](../../reference/editor/config/motor-basics.md) and [Limits and protection](../../reference/editor/config/limits-and-protection.md)
{% endstep %}

{% step %}
### Starting position and soft limits

The starting position is where the arm is when the robot turns on. The soft limits are as far as the closed loop is allowed to take it.

<figure><img src="../../.gitbook/assets/smc-soft-limits.png" alt="A bar showing a mechanism&#x27;s travel between two hard stops, with a lower and an upper soft limit a little inside them. The mechanism may move between the soft limits. A setpoint asked for beyond the upper limit is moved back to the limit."><figcaption><p>Soft limits sit a little inside the hard stops.</p></figcaption></figure>

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ArmSubsystem.java`:

<pre class="language-java" data-title="subsystems/ArmSubsystem.java"><code class="lang-java">// Where the arm is when the robot turns on.
.withStartingPosition(Degrees.of(<a data-footnote-ref href="#user-content-fn-7" title="note">-5</a>))
// The closed loop will not take the arm past these angles.
.withSoftLimits(Degrees.of(<a data-footnote-ref href="#user-content-fn-8" title="note">-20</a>), Degrees.of(<a data-footnote-ref href="#user-content-fn-17" title="note">30</a>))
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ArmMechanism.java`:

<pre class="language-java" data-title="mechanisms/ArmMechanism.java"><code class="lang-java">// Where the arm is when the robot turns on.
.withStartingPosition(Degrees.of(<a data-footnote-ref href="#user-content-fn-7" title="note">-5</a>))
// The closed loop will not take the arm past these angles.
.withSoftLimits(Degrees.of(<a data-footnote-ref href="#user-content-fn-8" title="note">-20</a>), Degrees.of(<a data-footnote-ref href="#user-content-fn-17" title="note">30</a>))
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ArmSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ArmSubsystem.cpp"><code class="lang-cpp">// Where the arm is when the robot turns on.
.WithStartingPosition(<a data-footnote-ref href="#user-content-fn-7" title="note">-5_deg</a>)
// The closed loop will not take the arm past these angles.
.WithMechanismLimits(<a data-footnote-ref href="#user-content-fn-8" title="note">-20_deg</a>, <a data-footnote-ref href="#user-content-fn-17" title="note">30_deg</a>)
</code></pre>
{% endtab %}
{% endtabs %}

Want the details? [Limits and protection](../../reference/editor/config/limits-and-protection.md)
{% endstep %}

{% step %}
### Telemetry

The name the motor gets on your dashboard, and how much it publishes. `HIGH` publishes everything, which is what you want while tuning.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ArmSubsystem.java`:

{% code title="subsystems/ArmSubsystem.java" %}
```java
// Telemetry name and how much to publish.
.withTelemetry("ArmMotor", TelemetryVerbosity.HIGH);
```
{% endcode %}
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ArmMechanism.java`:

{% code title="mechanisms/ArmMechanism.java" %}
```java
// Telemetry name and how much to publish.
.withTelemetry("ArmMotor", TelemetryVerbosity.HIGH);
```
{% endcode %}
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ArmSubsystem.cpp`:

{% code title="cpp/subsystems/ArmSubsystem.cpp" %}
```cpp
// Telemetry name and how much to publish.
.WithTelemetry("ArmMotor", Cfg::TelemetryVerbosity::HIGH);
```
{% endcode %}
{% endtab %}
{% endtabs %}

Want the details? [Telemetry](../../understanding/telemetry.md)
{% endstep %}

{% step %}
### The motor controller object

This is the vendor's own object, exactly as you would create it without YAMS.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ArmSubsystem.java`:

<pre class="language-java" data-title="subsystems/ArmSubsystem.java"><code class="lang-java">// The vendor motor controller object: a SPARK MAX with CAN ID 4.
private final SparkMax spark = new SparkMax(<a data-footnote-ref href="#user-content-fn-13">CANPort.CAN_S0</a>, <a data-footnote-ref href="#user-content-fn-9" title="note">4</a>, MotorType.kBrushless);
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ArmMechanism.java`:

<pre class="language-java" data-title="mechanisms/ArmMechanism.java"><code class="lang-java">// The vendor motor controller object: a SPARK MAX with CAN ID 4.
private final SparkMax spark = new SparkMax(<a data-footnote-ref href="#user-content-fn-13">CANPort.CAN_S0</a>, <a data-footnote-ref href="#user-content-fn-9" title="note">4</a>, MotorType.kBrushless);
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `include/subsystems/ArmSubsystem.hpp`:

<pre class="language-cpp" data-title="include/subsystems/ArmSubsystem.hpp"><code class="lang-cpp">// The vendor motor controller object: a SPARK MAX with CAN ID 4.
rev::spark::SparkMax m_spark{<a data-footnote-ref href="#user-content-fn-13">wpi::CANPort::CAN_S0</a>, <a data-footnote-ref href="#user-content-fn-9" title="note">4</a>, rev::spark::SparkMax::MotorType::kBrushless};
</code></pre>
{% endtab %}
{% endtabs %}
{% endstep %}

{% step %}
### The SmartMotorController

The wrapper brings the three together: the motor controller object, the motor plugged into it, and the config.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ArmSubsystem.java`:

<pre class="language-java" data-title="subsystems/ArmSubsystem.java"><code class="lang-java">// The SmartMotorController applies the config to the SPARK MAX, which drives one NEO.
private final SmartMotorController motor = new <a data-footnote-ref href="#user-content-fn-10">SparkWrapper</a>(spark, DCMotor.<a data-footnote-ref href="#user-content-fn-11" title="note">getNEO(1)</a>, smcConfig);
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ArmMechanism.java`:

<pre class="language-java" data-title="mechanisms/ArmMechanism.java"><code class="lang-java">// The SmartMotorController applies the config to the SPARK MAX, which drives one NEO.
private final SmartMotorController motor = new <a data-footnote-ref href="#user-content-fn-10">SparkWrapper</a>(spark, DCMotor.<a data-footnote-ref href="#user-content-fn-11" title="note">getNEO(1)</a>, smcConfig);
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `include/subsystems/ArmSubsystem.hpp`:

<pre class="language-cpp" data-title="include/subsystems/ArmSubsystem.hpp"><code class="lang-cpp">// The SmartMotorController, created in the constructor once the config is ready.
std::optional&lt;yams::motorcontrollers::local::<a data-footnote-ref href="#user-content-fn-10">SparkWrapper</a>&gt; m_motor;
</code></pre>

In `cpp/subsystems/ArmSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ArmSubsystem.cpp"><code class="lang-cpp">// The SmartMotorController applies the config to the SPARK MAX, which drives one NEO.
m_motor.emplace(&amp;m_spark, wpi::math::DCMotor::<a data-footnote-ref href="#user-content-fn-11" title="note">NEO(1)</a>, &amp;m_smcConfig);
</code></pre>
{% endtab %}
{% endtabs %}

Want the details? [Smart motor controllers](../../reference/editor/)
{% endstep %}
{% endstepper %}

## The complete file

Every part from this step, in one file, with its imports.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ArmSubsystem.java`:

{% code title="subsystems/ArmSubsystem.java" lineNumbers="true" %}
```java
package first.robot.subsystems;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.system.DCMotor;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class ArmSubsystem extends SubsystemBase {

  // What the motor controller should do: its control mode, gains, gearing and limits.
  private final SmartMotorControllerConfig smcConfig = new SmartMotorControllerConfig(this)
      .withControlMode(ControlMode.CLOSED_LOOP)
      // Feedback constants (PID), on the real robot and in simulation.
      .withClosedLoopController(50, 0, 0)
      .withSimClosedLoopController(50, 0, 0)
      // The fastest the closed loop is allowed to move and accelerate the arm.
      .withTrapezoidalProfile(DegreesPerSecond.of(90), DegreesPerSecondPerSecond.of(45))
      // Feedforward constants, on the real robot and in simulation.
      .withFeedforward(new ArmFeedforward(0, 0, 0))
      .withSimFeedforward(new ArmFeedforward(0, 0, 0))
      // Gearing from the motor rotor to the arm: a 3:1 stage and a 4:1 stage, 12:1 in total.
      .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
      .withMotorInverted(false)
      .withZeroPower(MotorMode.BRAKE)
      .withStatorCurrentLimit(Amps.of(40))
      // Where the arm is when the robot turns on.
      .withStartingPosition(Degrees.of(-5))
      // The closed loop will not take the arm past these angles.
      .withSoftLimits(Degrees.of(-20), Degrees.of(30))
      // Telemetry name and how much to publish.
      .withTelemetry("ArmMotor", TelemetryVerbosity.HIGH);

  // The vendor motor controller object: a SPARK MAX with CAN ID 4.
  private final SparkMax spark = new SparkMax(CANPort.CAN_S0, 4, MotorType.kBrushless);

  // The SmartMotorController applies the config to the SPARK MAX, which drives one NEO.
  private final SmartMotorController motor = new SparkWrapper(spark, DCMotor.getNEO(1), smcConfig);
}
```
{% endcode %}
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ArmMechanism.java`:

{% code title="mechanisms/ArmMechanism.java" lineNumbers="true" %}
```java
package first.robot.mechanisms;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.system.DCMotor;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class ArmMechanism implements Mechanism {

  // What the motor controller should do: its control mode, gains, gearing and limits.
  private final SmartMotorControllerConfig smcConfig = new SmartMotorControllerConfig(this)
      .withControlMode(ControlMode.CLOSED_LOOP)
      // Feedback constants (PID), on the real robot and in simulation.
      .withClosedLoopController(50, 0, 0)
      .withSimClosedLoopController(50, 0, 0)
      // The fastest the closed loop is allowed to move and accelerate the arm.
      .withTrapezoidalProfile(DegreesPerSecond.of(90), DegreesPerSecondPerSecond.of(45))
      // Feedforward constants, on the real robot and in simulation.
      .withFeedforward(new ArmFeedforward(0, 0, 0))
      .withSimFeedforward(new ArmFeedforward(0, 0, 0))
      // Gearing from the motor rotor to the arm: a 3:1 stage and a 4:1 stage, 12:1 in total.
      .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
      .withMotorInverted(false)
      .withZeroPower(MotorMode.BRAKE)
      .withStatorCurrentLimit(Amps.of(40))
      // Where the arm is when the robot turns on.
      .withStartingPosition(Degrees.of(-5))
      // The closed loop will not take the arm past these angles.
      .withSoftLimits(Degrees.of(-20), Degrees.of(30))
      // Telemetry name and how much to publish.
      .withTelemetry("ArmMotor", TelemetryVerbosity.HIGH);

  // The vendor motor controller object: a SPARK MAX with CAN ID 4.
  private final SparkMax spark = new SparkMax(CANPort.CAN_S0, 4, MotorType.kBrushless);

  // The SmartMotorController applies the config to the SPARK MAX, which drives one NEO.
  private final SmartMotorController motor = new SparkWrapper(spark, DCMotor.getNEO(1), smcConfig);
}
```
{% endcode %}
{% endtab %}

{% tab title="C++" %}
In `include/subsystems/ArmSubsystem.hpp`:

{% code title="include/subsystems/ArmSubsystem.hpp" lineNumbers="true" %}
```cpp
#pragma once

#include <optional>

#include <rev/SparkMax.h>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/hardware/bus/CANPort.hpp>

#include "yams/motorcontrollers/SmartMotorControllerConfig.hpp"
#include "yams/motorcontrollers/local/SparkWrapper.hpp"

class ArmSubsystem : public wpi::cmd::SubsystemBase {
 public:
  ArmSubsystem();

 private:
  // The vendor motor controller object: a SPARK MAX with CAN ID 4.
  rev::spark::SparkMax m_spark{wpi::CANPort::CAN_S0, 4, rev::spark::SparkMax::MotorType::kBrushless};

  // What the motor controller should do. It is filled in by the constructor.
  yams::motorcontrollers::SmartMotorControllerConfig m_smcConfig;

  // The SmartMotorController, created in the constructor once the config is ready.
  std::optional<yams::motorcontrollers::local::SparkWrapper> m_motor;
};
```
{% endcode %}

In `cpp/subsystems/ArmSubsystem.cpp`:

{% code title="cpp/subsystems/ArmSubsystem.cpp" lineNumbers="true" %}
```cpp
#include "subsystems/ArmSubsystem.hpp"

#include <wpi/math/controller/ArmFeedforward.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/voltage.hpp>

#include "yams/gearing/GearBox.hpp"
#include "yams/gearing/MechanismGearing.hpp"

using namespace yams::gearing;
using Cfg = yams::motorcontrollers::SmartMotorControllerConfig;

ArmSubsystem::ArmSubsystem() {
  // What the motor controller should do: its control mode, gains, gearing and limits.
  m_smcConfig
      .WithSubsystem(this)
      .WithClosedLoopMode()
      // Feedback constants (PID), on the real robot and in simulation.
      .WithFeedback(50, 0, 0)
      .WithSimClosedLoopController(50, 0, 0)
      // The fastest the closed loop is allowed to move and accelerate the arm.
      .WithTrapezoidProfile(90_deg_per_s, 45_deg_per_s_sq)
      // Feedforward constants: kS, kG and kV.
      .WithFeedforward(wpi::math::ArmFeedforward{
          0_V, 0_V, wpi::units::unit_t<wpi::math::ArmFeedforward::kv_unit>{0}})
      // Gearing from the motor rotor to the arm: a 3:1 stage and a 4:1 stage, 12:1 in total.
      .WithMotorGearing(MechanismGearing{GearBox::FromReductionStages({3.0, 4.0})})
      .WithMotorInverted(false)
      .WithZeroPower(Cfg::MotorMode::BRAKE)
      .WithStatorCurrentLimit(40_A)
      // Where the arm is when the robot turns on.
      .WithStartingPosition(-5_deg)
      // The closed loop will not take the arm past these angles.
      .WithMechanismLimits(-20_deg, 30_deg)
      // Telemetry name and how much to publish.
      .WithTelemetry("ArmMotor", Cfg::TelemetryVerbosity::HIGH);

  // The SmartMotorController applies the config to the SPARK MAX, which drives one NEO.
  m_motor.emplace(&m_spark, wpi::math::DCMotor::NEO(1), &m_smcConfig);
}
```
{% endcode %}
{% endtab %}
{% endtabs %}

## Read more

Every option used here has its own section in the [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config) pages:

* [Motor basics](../../reference/editor/config/motor-basics.md): control mode, inversion, what the motor does at zero power
* [Gearing and units](../../reference/editor/config/gearing-and-units.md): gearing, and how rotations become distance
* [Closed loop control](../../reference/editor/config/closed-loop-control.md), [Feedforward](../../reference/editor/config/feedforward.md) and [Motion profiles](../../reference/editor/config/motion-profiles.md)
* [Limits and protection](../../reference/editor/config/limits-and-protection.md): soft limits and current limits
* [Simulation](../../reference/editor/config/simulation.md): the simulation only gains

The PID and feedforward numbers on this page are a place to start, not tuned values. You tune them in [Step 5: Tune it](tune.md).

## Check it

Open the command palette with <kbd>Ctrl+Shift+P</kbd> and run **WPILib: Build Robot Code**. It should build. Nothing moves yet, because nothing tells the motor what to do.

* **`SparkMax` cannot be found:** REVLib is not installed. See [Install your motor controller's library](../project-setup/#install-your-motor-controllers-library).
* **[`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config) cannot be found:** YAMS is not installed, or the import is from the other command framework (`yams.commands2` or `yams.commands3`).

[^1]: kP, in volts per arm rotation of error. Tune it with [Live tuning](../../how-to-tuning/live-tuning/).

[^2]: kS, in volts. Start at 0.

[^3]: 90° per second: the arm's top speed. Start slow.

[^4]: A 3:1 stage, then a 4:1 stage: 12:1 in total.

[^5]: Set it to `true` if a positive output moves the mechanism the wrong way.

[^6]: 40A. Keep it within what your wiring and breaker allow.

[^7]: -5°: where your arm rests at power on. 0° is level.

[^8]: -20°: the lowest the closed loop goes, just inside the hard stop.

[^9]: Your SPARK MAX's CAN ID.

[^10]: The SPARK MAX wrapper. Other controllers are in the [feature matrix](../../reference/editor/feature-matrix.md).

[^11]: One NEO. Change it to your motor, such as `getKrakenX60(1)`.

[^12]: Gearbox stages in order, from the motor out to the mechanism.

[^13]: The SystemCore CAN bus the device is on.

[^14]: kG, in volts: holds the arm level. [Step 5](tune.md) finds it.

[^15]: kV, in volts per arm rotation per second. Start at 0.

[^16]: 45° per second per second: the top acceleration. Start slow.

[^17]: 30°: the highest the closed loop goes, just inside the hard stop.
