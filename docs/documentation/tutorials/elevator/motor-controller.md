---
description: Configure the SparkMax and wrap it in a SmartMotorController.
icon: microchip
---

# Step 1: The motor controller

{% hint style="info" %}
This page assumes a project with YAMS and REVLib installed. If you do not have one yet, start at [Create a project and install YAMS](../project-setup/).
{% endhint %}

{% hint style="info" %}
**Did the arm tutorial?** This step is the same as [the arm's step 1](../arm/motor-controller.md), except:

* **The sprocket or drum** (part 2) is new. It tells YAMS how far the carriage moves for each turn, so that you can work in meters.
* **Linear units.** The motion profile, starting position and soft limits are in meters and meters per second, not degrees.
* **`ElevatorFeedforward`** replaces `ArmFeedforward`. Its `kG` is the same at every height, because gravity pulls the carriage straight down wherever it is.
* **Cascading elevators** divide the gearing by the number of stages (part 5).

Skim the parts you know and read those four.
{% endhint %}

A [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller) is how YAMS talks to a motor controller. It takes three things:

1. **The vendor's motor controller object**, here a `SparkMax`.
2. **The motor** that is plugged into it, here one NEO.
3. **A [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config)** that says what the motor controller should do:
   * its control mode, PID and feedforward gains, and motion profile
   * the gearing between the motor and the sprocket, and how far the carriage moves for each turn of the sprocket
   * where the carriage starts, and how far the closed loop may take it

YAMS applies the config to the `SparkMax` for you, and uses the same config to build the simulation.

{% hint style="success" %}
**In a hurry?** Click the ⓘ marks and underlined names in each step's code for what to change for your robot, then copy [the complete file](motor-controller.md#the-complete-file). The numbered parts explain each piece in a sentence or two. You do not need to understand all of it to get moving: the pages under **Understanding** go deeper when you want them.
{% endhint %}

## Create the file

{% tabs %}
{% tab title="Java, Commands v2" %}
Create `ElevatorSubsystem.java` in the `subsystems` folder, next to the template's `ExampleSubsystem.java`.
{% endtab %}

{% tab title="Java, Commands v3" %}
Create `ElevatorMechanism.java` in the `mechanisms` folder, next to the template's `ExampleMechanism.java`.

The config comes from `yams.commands3.config`, and it takes the `Mechanism` where Commands v2 passes the subsystem.
{% endtab %}

{% tab title="C++" %}
Create `ElevatorSubsystem.hpp` in `src/main/include/subsystems` and `ElevatorSubsystem.cpp` in `src/main/cpp/subsystems`.

YAMS keeps a pointer to the config and to the `SparkMax`, so in C++ both are members of the subsystem. The constructor fills in the config and then creates the [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller), which is why that one is a `std::optional`.

`WithFeedback` is the C++ name of [`withClosedLoopController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control), `WithMotorGearing` of [`withGearing`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement), `WithLinearTrapezoidProfile` of the linear [`withTrapezoidalProfile`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control), and `WithMeasurementLimits` of the linear [`withSoftLimits`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement). The sprocket is described with `WithMechanismCircumference(pitch, teeth)` where Java uses [`withDrumRadius(pitch, teeth)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement).
{% endtab %}
{% endtabs %}

{% stepper %}
{% step %}
### Start the config

Everything the motor controller should do goes into one [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config). Start it, and put it in closed loop mode so that it can hold a position.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ElevatorSubsystem.java`:

{% code title="subsystems/ElevatorSubsystem.java" %}
```java
// What the motor controller should do: its control mode, gains, gearing and limits.
private final SmartMotorControllerConfig smcConfig = new SmartMotorControllerConfig(this)
    .withControlMode(ControlMode.CLOSED_LOOP)
```
{% endcode %}
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ElevatorMechanism.java`:

{% code title="mechanisms/ElevatorMechanism.java" %}
```java
// What the motor controller should do: its control mode, gains, gearing and limits.
private final SmartMotorControllerConfig smcConfig = new SmartMotorControllerConfig(this)
    .withControlMode(ControlMode.CLOSED_LOOP)
```
{% endcode %}
{% endtab %}

{% tab title="C++" %}
In `include/subsystems/ElevatorSubsystem.hpp`:

{% code title="include/subsystems/ElevatorSubsystem.hpp" %}
```cpp
// What the motor controller should do. It is filled in by the constructor.
yams::motorcontrollers::SmartMotorControllerConfig m_smcConfig;
```
{% endcode %}

In `cpp/subsystems/ElevatorSubsystem.cpp`:

{% code title="cpp/subsystems/ElevatorSubsystem.cpp" %}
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
### The sprocket or drum

An elevator has to know how far the carriage moves for each turn of the output shaft. Without it YAMS cannot turn rotations into a height.

<figure><img src="../../.gitbook/assets/howto-mechanism-circumference.gif" alt="Animation of a 4 inch drum and a 22 tooth sprocket on 0.25 inch pitch chain, each turning two rotations. The drum moves its cable 12.57 inches per rotation, 25.13 inches in total. The sprocket moves its chain 5.50 inches per rotation, 11 inches in total."><figcaption><p>Each rotation of the mechanism moves it by one circumference.</p></figcaption></figure>

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ElevatorSubsystem.java`:

<pre class="language-java" data-title="subsystems/ElevatorSubsystem.java"><code class="lang-java">// How far the carriage moves for each turn of the output shaft:
// #25 chain has a 0.25 inch pitch, and the sprocket has 22 teeth,
// so one turn moves the chain pitch x teeth = 5.5 inches.
.<a data-footnote-ref href="#user-content-fn-13">withDrumRadius</a>(<a data-footnote-ref href="#user-content-fn-1" title="note">Inches.of(0.25)</a>, <a data-footnote-ref href="#user-content-fn-16" title="note">22</a>)
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ElevatorMechanism.java`:

<pre class="language-java" data-title="mechanisms/ElevatorMechanism.java"><code class="lang-java">// How far the carriage moves for each turn of the output shaft:
// #25 chain has a 0.25 inch pitch, and the sprocket has 22 teeth,
// so one turn moves the chain pitch x teeth = 5.5 inches.
.<a data-footnote-ref href="#user-content-fn-13">withDrumRadius</a>(<a data-footnote-ref href="#user-content-fn-1" title="note">Inches.of(0.25)</a>, <a data-footnote-ref href="#user-content-fn-16" title="note">22</a>)
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ElevatorSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ElevatorSubsystem.cpp"><code class="lang-cpp">// How far the carriage moves for each turn of the output shaft:
// #25 chain has a 0.25 inch pitch, and the sprocket has 22 teeth,
// so one turn moves the chain pitch x teeth = 5.5 inches.
.<a data-footnote-ref href="#user-content-fn-13">WithMechanismCircumference</a>(<a data-footnote-ref href="#user-content-fn-1" title="note">0.25_in</a>, <a data-footnote-ref href="#user-content-fn-16" title="note">22</a>)
</code></pre>
{% endtab %}
{% endtabs %}

Want the details? [How do I find my mechanism's circumference?](../../how-to-motor-controllers-and-sensors/how-to-find-your-mechanism-circumference.md)
{% endstep %}

{% step %}
### PID and feedforward

The PID gains correct the difference between where the elevator is and where you asked it to be. The feedforward supplies the voltage you already know it needs. The `Sim` options are used only in simulation, so the simulation can be tuned without touching the real robot's gains.

**Gravity on an elevator.** Gravity always pulls the carriage down with the same force, at the bottom, in the middle or at the top. So the motor needs the same voltage just to hold it still at any height. That voltage is `kG`, the middle number of `ElevatorFeedforward(kS, kG, kV)`. (An arm is different: its `kG` shrinks as it points up or down.)

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ElevatorSubsystem.java`:

<pre class="language-java" data-title="subsystems/ElevatorSubsystem.java"><code class="lang-java">// Feedback constants (PID), on the real robot and in simulation.
.withClosedLoopController(<a data-footnote-ref href="#user-content-fn-2" title="note">4</a>, 0, 0)
.withSimClosedLoopController(4, 0, 0)

// Feedforward constants, on the real robot and in simulation.
.withFeedforward(new ElevatorFeedforward(<a data-footnote-ref href="#user-content-fn-3" title="note">0</a>, <a data-footnote-ref href="#user-content-fn-17" title="note">0</a>, <a data-footnote-ref href="#user-content-fn-18" title="note">0</a>))
.withSimFeedforward(new ElevatorFeedforward(0, 0, 0))
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ElevatorMechanism.java`:

<pre class="language-java" data-title="mechanisms/ElevatorMechanism.java"><code class="lang-java">// Feedback constants (PID), on the real robot and in simulation.
.withClosedLoopController(<a data-footnote-ref href="#user-content-fn-2" title="note">4</a>, 0, 0)
.withSimClosedLoopController(4, 0, 0)

// Feedforward constants, on the real robot and in simulation.
.withFeedforward(new ElevatorFeedforward(<a data-footnote-ref href="#user-content-fn-3" title="note">0</a>, <a data-footnote-ref href="#user-content-fn-17" title="note">0</a>, <a data-footnote-ref href="#user-content-fn-18" title="note">0</a>))
.withSimFeedforward(new ElevatorFeedforward(0, 0, 0))
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ElevatorSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ElevatorSubsystem.cpp"><code class="lang-cpp">// Feedback constants (PID), on the real robot and in simulation.
.WithFeedback(<a data-footnote-ref href="#user-content-fn-2" title="note">4</a>, 0, 0)
.WithSimClosedLoopController(4, 0, 0)

// Feedforward constants (kS, kG and kV), on the real robot and in simulation.
.WithFeedforward(wpi::math::ElevatorFeedforward{
    <a data-footnote-ref href="#user-content-fn-3" title="note">0_V</a>, <a data-footnote-ref href="#user-content-fn-17" title="note">0_V</a>, wpi::units::unit_t&lt;wpi::math::ElevatorFeedforward::kv_unit&gt;{<a data-footnote-ref href="#user-content-fn-18" title="note">0</a>}})
.WithSimFeedforward(wpi::math::ElevatorFeedforward{
    0_V, 0_V, wpi::units::unit_t&lt;wpi::math::ElevatorFeedforward::kv_unit&gt;{0}})
</code></pre>
{% endtab %}
{% endtabs %}

These gains are **placeholders**. `kP` of 4 is 4 volts for each meter of error, and every feedforward gain is 0.

**What to expect with them:** the elevator moves, but with `kG` at 0, only `kP` holds the carriage up. `kP` only pushes when the carriage is below its setpoint, so the carriage sags: in simulation it settles roughly 15cm below each setpoint. That's expected. You find `kG` in [Step 5: Tune it](tune.md), and the sag goes away.

Want the details? [Closed loop control](../../reference/editor/config/closed-loop-control.md) and [Feedforward](../../reference/editor/config/feedforward.md)
{% endstep %}

{% step %}
### Motion profile

The profile caps how fast the elevator may move and accelerate on its way to a setpoint, so that it glides there instead of lunging.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ElevatorSubsystem.java`:

<pre class="language-java" data-title="subsystems/ElevatorSubsystem.java"><code class="lang-java">// The fastest the closed loop is allowed to move and accelerate the carriage.
.withTrapezoidalProfile(MetersPerSecond.of(<a data-footnote-ref href="#user-content-fn-4" title="note">0.5</a>), MetersPerSecondPerSecond.of(<a data-footnote-ref href="#user-content-fn-19" title="note">0.5</a>))
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ElevatorMechanism.java`:

<pre class="language-java" data-title="mechanisms/ElevatorMechanism.java"><code class="lang-java">// The fastest the closed loop is allowed to move and accelerate the carriage.
.withTrapezoidalProfile(MetersPerSecond.of(<a data-footnote-ref href="#user-content-fn-4" title="note">0.5</a>), MetersPerSecondPerSecond.of(<a data-footnote-ref href="#user-content-fn-19" title="note">0.5</a>))
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ElevatorSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ElevatorSubsystem.cpp"><code class="lang-cpp">// The fastest the closed loop is allowed to move and accelerate the carriage.
.WithLinearTrapezoidProfile(<a data-footnote-ref href="#user-content-fn-4" title="note">0.5_mps</a>, <a data-footnote-ref href="#user-content-fn-19" title="note">0.5_mps_sq</a>)
</code></pre>
{% endtab %}
{% endtabs %}

Want the details? [Motion profiles](../../reference/editor/config/motion-profiles.md)
{% endstep %}

{% step %}
### Gearing

The gearing tells YAMS how many turns of the motor make one turn of the sprocket.

<figure><img src="../../.gitbook/assets/tutorial-gearing.gif" alt="Animation of a motor rotor turning 12 times while the mechanism it drives through a 3 to 1 stage and a 4 to 1 stage, 12 to 1 in total, turns once. Counters show the motor rotations and the mechanism rotations and angle."><figcaption><p>With 12:1 gearing, twelve rotations of the motor are one rotation of the mechanism.</p></figcaption></figure>

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ElevatorSubsystem.java`:

<pre class="language-java" data-title="subsystems/ElevatorSubsystem.java"><code class="lang-java">// Gearing from the motor rotor to the sprocket: a 3:1 stage and a 4:1 stage, 12:1 in total.
.withGearing(new MechanismGearing(GearBox.<a data-footnote-ref href="#user-content-fn-14">fromReductionStages</a>(<a data-footnote-ref href="#user-content-fn-5" title="note">3, 4</a>)))
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ElevatorMechanism.java`:

<pre class="language-java" data-title="mechanisms/ElevatorMechanism.java"><code class="lang-java">// Gearing from the motor rotor to the sprocket: a 3:1 stage and a 4:1 stage, 12:1 in total.
.withGearing(new MechanismGearing(GearBox.<a data-footnote-ref href="#user-content-fn-14">fromReductionStages</a>(<a data-footnote-ref href="#user-content-fn-5" title="note">3, 4</a>)))
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ElevatorSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ElevatorSubsystem.cpp"><code class="lang-cpp">// Gearing from the motor rotor to the sprocket: a 3:1 stage and a 4:1 stage, 12:1 in total.
.WithMotorGearing(MechanismGearing{GearBox::<a data-footnote-ref href="#user-content-fn-14">FromReductionStages</a>({<a data-footnote-ref href="#user-content-fn-5" title="note">3.0, 4.0</a>})})
</code></pre>
{% endtab %}
{% endtabs %}

**Cascading elevator?** In a cascading elevator each stage rides on the one below, so the top carriage moves faster than the chain. Add the number of stages right **after** [`withGearing`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement). It divides the gearing that is already set, so put before [`withGearing`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) it would be overwritten:

{% tabs %}
{% tab title="Java" %}
<pre class="language-java"><code class="lang-java">.withGearing(new MechanismGearing(GearBox.<a data-footnote-ref href="#user-content-fn-14">fromReductionStages</a>(<a data-footnote-ref href="#user-content-fn-5" title="note">3, 4</a>)))
// A two stage cascading elevator: divides the 12:1 gearing above by 2.
.withCascadingElevatorStages(2)
</code></pre>
{% endtab %}

{% tab title="C++" %}
<pre class="language-cpp"><code class="lang-cpp">.WithMotorGearing(MechanismGearing{GearBox::<a data-footnote-ref href="#user-content-fn-14">FromReductionStages</a>({<a data-footnote-ref href="#user-content-fn-5" title="note">3.0, 4.0</a>})})
// A two stage cascading elevator: divides the 12:1 gearing above by 2.
.WithCascadingElevatorStages(2)
</code></pre>
{% endtab %}
{% endtabs %}

Skip this for a continuous elevator, like the one in this tutorial.

Want the details? [Gearing and units](../../reference/editor/config/gearing-and-units.md)
{% endstep %}

{% step %}
### Direction, idle mode and current limit

Which way is positive, what the motor does when it is given no power, and the most current it may draw.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ElevatorSubsystem.java`:

<pre class="language-java" data-title="subsystems/ElevatorSubsystem.java"><code class="lang-java">.<a data-footnote-ref href="#user-content-fn-6">withMotorInverted</a>(false)
.withZeroPower(MotorMode.BRAKE)
.withStatorCurrentLimit(Amps.of(<a data-footnote-ref href="#user-content-fn-7" title="note">40</a>))
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ElevatorMechanism.java`:

<pre class="language-java" data-title="mechanisms/ElevatorMechanism.java"><code class="lang-java">.<a data-footnote-ref href="#user-content-fn-6">withMotorInverted</a>(false)
.withZeroPower(MotorMode.BRAKE)
.withStatorCurrentLimit(Amps.of(<a data-footnote-ref href="#user-content-fn-7" title="note">40</a>))
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ElevatorSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ElevatorSubsystem.cpp"><code class="lang-cpp">.<a data-footnote-ref href="#user-content-fn-6">WithMotorInverted</a>(false)
.WithZeroPower(Cfg::MotorMode::BRAKE)
.WithStatorCurrentLimit(<a data-footnote-ref href="#user-content-fn-7" title="note">40_A</a>)
</code></pre>
{% endtab %}
{% endtabs %}

Want the details? [Motor basics](../../reference/editor/config/motor-basics.md) and [Limits and protection](../../reference/editor/config/limits-and-protection.md)
{% endstep %}

{% step %}
### Starting position and soft limits

The starting position is where the elevator is when the robot turns on. The soft limits are as far as the closed loop is allowed to take it.

<figure><img src="../../.gitbook/assets/smc-soft-limits.png" alt="A bar showing a mechanism&#x27;s travel between two hard stops, with a lower and an upper soft limit a little inside them. The mechanism may move between the soft limits. A setpoint asked for beyond the upper limit is moved back to the limit."><figcaption><p>Soft limits sit a little inside the hard stops.</p></figcaption></figure>

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ElevatorSubsystem.java`:

<pre class="language-java" data-title="subsystems/ElevatorSubsystem.java"><code class="lang-java">// Where the carriage is when the robot turns on.
.withStartingPosition(Meters.of(<a data-footnote-ref href="#user-content-fn-8" title="note">0</a>))
// The closed loop will not take the carriage past these heights.
.withSoftLimits(Meters.of(<a data-footnote-ref href="#user-content-fn-9" title="note">0</a>), Meters.of(<a data-footnote-ref href="#user-content-fn-20" title="note">2</a>))
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ElevatorMechanism.java`:

<pre class="language-java" data-title="mechanisms/ElevatorMechanism.java"><code class="lang-java">// Where the carriage is when the robot turns on.
.withStartingPosition(Meters.of(<a data-footnote-ref href="#user-content-fn-8" title="note">0</a>))
// The closed loop will not take the carriage past these heights.
.withSoftLimits(Meters.of(<a data-footnote-ref href="#user-content-fn-9" title="note">0</a>), Meters.of(<a data-footnote-ref href="#user-content-fn-20" title="note">2</a>))
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ElevatorSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ElevatorSubsystem.cpp"><code class="lang-cpp">// Where the carriage is when the robot turns on.
.WithStartingPosition(<a data-footnote-ref href="#user-content-fn-8" title="note">0_m</a>)
// The closed loop will not take the carriage past these heights.
.WithMeasurementLimits(<a data-footnote-ref href="#user-content-fn-9" title="note">0_m</a>, <a data-footnote-ref href="#user-content-fn-20" title="note">2_m</a>)
</code></pre>
{% endtab %}
{% endtabs %}

Both take meters, so they need the sprocket from part 2 first: YAMS uses its circumference to turn meters into rotations. That is why [`withDrumRadius`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) comes earlier in the config. In C++, `WithStartingPosition(meters)` and `WithMeasurementLimits` throw an error if `WithMechanismCircumference` has not been called yet, and in Java [`withStartingPosition(meters)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-simulation-model) and [`withSoftLimits(meters)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) do the same without [`withDrumRadius`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement).

The lower soft limit here is 0m, the same as the bottom hard stop and the starting height. That is on purpose: the carriage rests on the bottom stop, and the default command parks it there, so the closed loop never asks for a height below it.

Want the details? [Limits and protection](../../reference/editor/config/limits-and-protection.md)
{% endstep %}

{% step %}
### Telemetry

The name the motor gets on your dashboard, and how much it publishes. `HIGH` publishes everything, which is what you want while tuning.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ElevatorSubsystem.java`:

{% code title="subsystems/ElevatorSubsystem.java" %}
```java
// Telemetry name and how much to publish.
.withTelemetry("ElevatorMotor", TelemetryVerbosity.HIGH);
```
{% endcode %}
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ElevatorMechanism.java`:

{% code title="mechanisms/ElevatorMechanism.java" %}
```java
// Telemetry name and how much to publish.
.withTelemetry("ElevatorMotor", TelemetryVerbosity.HIGH);
```
{% endcode %}
{% endtab %}

{% tab title="C++" %}
In `cpp/subsystems/ElevatorSubsystem.cpp`:

{% code title="cpp/subsystems/ElevatorSubsystem.cpp" %}
```cpp
// Telemetry name and how much to publish.
.WithTelemetry("ElevatorMotor", Cfg::TelemetryVerbosity::HIGH);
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
In `subsystems/ElevatorSubsystem.java`:

<pre class="language-java" data-title="subsystems/ElevatorSubsystem.java"><code class="lang-java">// The vendor motor controller object: a SPARK MAX with CAN ID 4.
private final SparkMax spark = new SparkMax(<a data-footnote-ref href="#user-content-fn-15">CANPort.CAN_S0</a>, <a data-footnote-ref href="#user-content-fn-10" title="note">4</a>, MotorType.kBrushless);
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ElevatorMechanism.java`:

<pre class="language-java" data-title="mechanisms/ElevatorMechanism.java"><code class="lang-java">// The vendor motor controller object: a SPARK MAX with CAN ID 4.
private final SparkMax spark = new SparkMax(<a data-footnote-ref href="#user-content-fn-15">CANPort.CAN_S0</a>, <a data-footnote-ref href="#user-content-fn-10" title="note">4</a>, MotorType.kBrushless);
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `include/subsystems/ElevatorSubsystem.hpp`:

<pre class="language-cpp" data-title="include/subsystems/ElevatorSubsystem.hpp"><code class="lang-cpp">// The vendor motor controller object: a SPARK MAX with CAN ID 4.
rev::spark::SparkMax m_spark{<a data-footnote-ref href="#user-content-fn-15">wpi::CANPort::CAN_S0</a>, <a data-footnote-ref href="#user-content-fn-10" title="note">4</a>, rev::spark::SparkMax::MotorType::kBrushless};
</code></pre>
{% endtab %}
{% endtabs %}
{% endstep %}

{% step %}
### The SmartMotorController

The wrapper brings the three together: the motor controller object, the motor plugged into it, and the config.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `subsystems/ElevatorSubsystem.java`:

<pre class="language-java" data-title="subsystems/ElevatorSubsystem.java"><code class="lang-java">// The SmartMotorController applies the config to the SPARK MAX, which drives one NEO.
private final SmartMotorController motor = new <a data-footnote-ref href="#user-content-fn-11">SparkWrapper</a>(spark, DCMotor.<a data-footnote-ref href="#user-content-fn-12" title="note">getNEO(1)</a>, smcConfig);
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ElevatorMechanism.java`:

<pre class="language-java" data-title="mechanisms/ElevatorMechanism.java"><code class="lang-java">// The SmartMotorController applies the config to the SPARK MAX, which drives one NEO.
private final SmartMotorController motor = new <a data-footnote-ref href="#user-content-fn-11">SparkWrapper</a>(spark, DCMotor.<a data-footnote-ref href="#user-content-fn-12" title="note">getNEO(1)</a>, smcConfig);
</code></pre>
{% endtab %}

{% tab title="C++" %}
In `include/subsystems/ElevatorSubsystem.hpp`:

<pre class="language-cpp" data-title="include/subsystems/ElevatorSubsystem.hpp"><code class="lang-cpp">// The SmartMotorController, created in the constructor once the config is ready.
std::optional&lt;yams::motorcontrollers::local::<a data-footnote-ref href="#user-content-fn-11">SparkWrapper</a>&gt; m_motor;
</code></pre>

In `cpp/subsystems/ElevatorSubsystem.cpp`:

<pre class="language-cpp" data-title="cpp/subsystems/ElevatorSubsystem.cpp"><code class="lang-cpp">// The SmartMotorController applies the config to the SPARK MAX, which drives one NEO.
m_motor.emplace(&amp;m_spark, wpi::math::DCMotor::<a data-footnote-ref href="#user-content-fn-12" title="note">NEO(1)</a>, &amp;m_smcConfig);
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
In `subsystems/ElevatorSubsystem.java`:

{% code title="subsystems/ElevatorSubsystem.java" lineNumbers="true" %}
```java
package first.robot.subsystems;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.ElevatorFeedforward;
import org.wpilib.math.system.DCMotor;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class ElevatorSubsystem extends SubsystemBase {

  // What the motor controller should do: its control mode, gains, gearing and limits.
  private final SmartMotorControllerConfig smcConfig = new SmartMotorControllerConfig(this)
      .withControlMode(ControlMode.CLOSED_LOOP)
      // How far the carriage moves for each turn of the output shaft:
      // #25 chain has a 0.25 inch pitch, and the sprocket has 22 teeth,
      // so one turn moves the chain pitch x teeth = 5.5 inches.
      .withDrumRadius(Inches.of(0.25), 22)
      // Feedback constants (PID), on the real robot and in simulation.
      .withClosedLoopController(4, 0, 0)
      .withSimClosedLoopController(4, 0, 0)
      // The fastest the closed loop is allowed to move and accelerate the carriage.
      .withTrapezoidalProfile(MetersPerSecond.of(0.5), MetersPerSecondPerSecond.of(0.5))
      // Feedforward constants, on the real robot and in simulation.
      .withFeedforward(new ElevatorFeedforward(0, 0, 0))
      .withSimFeedforward(new ElevatorFeedforward(0, 0, 0))
      // Gearing from the motor rotor to the sprocket: a 3:1 stage and a 4:1 stage, 12:1 in total.
      .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
      .withMotorInverted(false)
      .withZeroPower(MotorMode.BRAKE)
      .withStatorCurrentLimit(Amps.of(40))
      // Where the carriage is when the robot turns on.
      .withStartingPosition(Meters.of(0))
      // The closed loop will not take the carriage past these heights.
      .withSoftLimits(Meters.of(0), Meters.of(2))
      // Telemetry name and how much to publish.
      .withTelemetry("ElevatorMotor", TelemetryVerbosity.HIGH);

  // The vendor motor controller object: a SPARK MAX with CAN ID 4.
  private final SparkMax spark = new SparkMax(CANPort.CAN_S0, 4, MotorType.kBrushless);

  // The SmartMotorController applies the config to the SPARK MAX, which drives one NEO.
  private final SmartMotorController motor = new SparkWrapper(spark, DCMotor.getNEO(1), smcConfig);
}
```
{% endcode %}
{% endtab %}

{% tab title="Java, Commands v3" %}
In `mechanisms/ElevatorMechanism.java`:

{% code title="mechanisms/ElevatorMechanism.java" lineNumbers="true" %}
```java
package first.robot.mechanisms;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.ElevatorFeedforward;
import org.wpilib.math.system.DCMotor;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class ElevatorMechanism implements Mechanism {

  // What the motor controller should do: its control mode, gains, gearing and limits.
  private final SmartMotorControllerConfig smcConfig = new SmartMotorControllerConfig(this)
      .withControlMode(ControlMode.CLOSED_LOOP)
      // How far the carriage moves for each turn of the output shaft:
      // #25 chain has a 0.25 inch pitch, and the sprocket has 22 teeth,
      // so one turn moves the chain pitch x teeth = 5.5 inches.
      .withDrumRadius(Inches.of(0.25), 22)
      // Feedback constants (PID), on the real robot and in simulation.
      .withClosedLoopController(4, 0, 0)
      .withSimClosedLoopController(4, 0, 0)
      // The fastest the closed loop is allowed to move and accelerate the carriage.
      .withTrapezoidalProfile(MetersPerSecond.of(0.5), MetersPerSecondPerSecond.of(0.5))
      // Feedforward constants, on the real robot and in simulation.
      .withFeedforward(new ElevatorFeedforward(0, 0, 0))
      .withSimFeedforward(new ElevatorFeedforward(0, 0, 0))
      // Gearing from the motor rotor to the sprocket: a 3:1 stage and a 4:1 stage, 12:1 in total.
      .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
      .withMotorInverted(false)
      .withZeroPower(MotorMode.BRAKE)
      .withStatorCurrentLimit(Amps.of(40))
      // Where the carriage is when the robot turns on.
      .withStartingPosition(Meters.of(0))
      // The closed loop will not take the carriage past these heights.
      .withSoftLimits(Meters.of(0), Meters.of(2))
      // Telemetry name and how much to publish.
      .withTelemetry("ElevatorMotor", TelemetryVerbosity.HIGH);

  // The vendor motor controller object: a SPARK MAX with CAN ID 4.
  private final SparkMax spark = new SparkMax(CANPort.CAN_S0, 4, MotorType.kBrushless);

  // The SmartMotorController applies the config to the SPARK MAX, which drives one NEO.
  private final SmartMotorController motor = new SparkWrapper(spark, DCMotor.getNEO(1), smcConfig);
}
```
{% endcode %}
{% endtab %}

{% tab title="C++" %}
In `include/subsystems/ElevatorSubsystem.hpp`:

{% code title="include/subsystems/ElevatorSubsystem.hpp" lineNumbers="true" %}
```cpp
#pragma once

#include <optional>

#include <rev/SparkMax.h>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/hardware/bus/CANPort.hpp>

#include "yams/motorcontrollers/SmartMotorControllerConfig.hpp"
#include "yams/motorcontrollers/local/SparkWrapper.hpp"

class ElevatorSubsystem : public wpi::cmd::SubsystemBase {
 public:
  ElevatorSubsystem();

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

In `cpp/subsystems/ElevatorSubsystem.cpp`:

{% code title="cpp/subsystems/ElevatorSubsystem.cpp" lineNumbers="true" %}
```cpp
#include "subsystems/ElevatorSubsystem.hpp"

#include <wpi/math/controller/ElevatorFeedforward.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/units/acceleration.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/voltage.hpp>

#include "yams/gearing/GearBox.hpp"
#include "yams/gearing/MechanismGearing.hpp"

using namespace yams::gearing;
using Cfg = yams::motorcontrollers::SmartMotorControllerConfig;

ElevatorSubsystem::ElevatorSubsystem() {
  // What the motor controller should do: its control mode, gains, gearing and limits.
  m_smcConfig
      .WithSubsystem(this)
      .WithClosedLoopMode()
      // How far the carriage moves for each turn of the output shaft:
      // #25 chain has a 0.25 inch pitch, and the sprocket has 22 teeth,
      // so one turn moves the chain pitch x teeth = 5.5 inches.
      .WithMechanismCircumference(0.25_in, 22)
      // Feedback constants (PID), on the real robot and in simulation.
      .WithFeedback(4, 0, 0)
      .WithSimClosedLoopController(4, 0, 0)
      // The fastest the closed loop is allowed to move and accelerate the carriage.
      .WithLinearTrapezoidProfile(0.5_mps, 0.5_mps_sq)
      // Feedforward constants (kS, kG and kV), on the real robot and in simulation.
      .WithFeedforward(wpi::math::ElevatorFeedforward{
          0_V, 0_V, wpi::units::unit_t<wpi::math::ElevatorFeedforward::kv_unit>{0}})
      .WithSimFeedforward(wpi::math::ElevatorFeedforward{
          0_V, 0_V, wpi::units::unit_t<wpi::math::ElevatorFeedforward::kv_unit>{0}})
      // Gearing from the motor rotor to the sprocket: a 3:1 stage and a 4:1 stage, 12:1 in total.
      .WithMotorGearing(MechanismGearing{GearBox::FromReductionStages({3.0, 4.0})})
      .WithMotorInverted(false)
      .WithZeroPower(Cfg::MotorMode::BRAKE)
      .WithStatorCurrentLimit(40_A)
      // Where the carriage is when the robot turns on.
      .WithStartingPosition(0_m)
      // The closed loop will not take the carriage past these heights.
      .WithMeasurementLimits(0_m, 2_m)
      // Telemetry name and how much to publish.
      .WithTelemetry("ElevatorMotor", Cfg::TelemetryVerbosity::HIGH);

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

* **`SparkMax` or [`SparkWrapper`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/spark-wrapper) cannot be found:** REVLib is not installed. See [Install your motor controller's library](../project-setup/#install-your-motor-controllers-library).
* **[`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config) cannot be found:** YAMS is not installed, or the import is from the other command framework (`yams.commands2` or `yams.commands3`).

[^1]: The chain's pitch. #25 chain is 0.25in, #35 chain is 0.375in.

[^2]: kP, in volts per meter of error. [Step 5](tune.md) tunes it.

[^3]: kS, in volts. Start at 0.

[^4]: 0.5m per second: the carriage's top speed. Start slow.

[^5]: A 3:1 stage, then a 4:1 stage: 12:1 in total.

[^6]: Set it to `true` if a positive output moves the mechanism the wrong way.

[^7]: 40A. Keep it within what your wiring and breaker allow.

[^8]: 0m: where your carriage rests at power on.

[^9]: 0m: the lowest the closed loop goes.

[^10]: Your SPARK MAX's CAN ID.

[^11]: The SPARK MAX wrapper. Other controllers are in the [feature matrix](../../reference/editor/feature-matrix.md).

[^12]: One NEO. Change it to your motor, such as `getKrakenX60(1)`.

[^13]: From chain pitch and sprocket teeth. For a drum, give only its radius.

[^14]: Gearbox stages in order, from the motor out to the mechanism.

[^15]: The SystemCore CAN bus the device is on.

[^16]: The sprocket's tooth count.

[^17]: kG, in volts: holds the carriage still. [Step 5](tune.md) finds it.

[^18]: kV, in volts per meter per second. Start at 0.

[^19]: 0.5m per second per second: the top acceleration. Start slow.

[^20]: 2m: the highest the closed loop goes, just below the top hard stop.
