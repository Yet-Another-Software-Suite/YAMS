---
description: >-
  Wrap a beam break, limit switch or other sensor so your code can read it in
  simulation as well as on the robot.
icon: lightbulb-exclamation-on
---

# How do I use a sensor?

YAMS simulates your mechanisms well, but most sensors have no simulation of their own: in simulation a beam break never breaks and a limit switch is never pressed. A YAMS `Sensor` fixes that.

A `Sensor` wraps a real sensor on your robot, such as a beam break, a limit switch, a `CANrange`, a `LaserCAN` or a `CanandColor`.

* It has one or more named **fields**. Each field reads a value from the real sensor.
* In simulation, you can also say what each field should read, and when:
  * while the match time (time left in the period, counting down) is in a window
  * while a condition is true, such as the arm being at the angle where it breaks the beam

Fields hold `boolean`, `int`, `long` or `double` values.

<figure><img src="../.gitbook/assets/sensor-value-source.png" alt="Two panels. On the real robot, getAsBoolean returns the real sensor reading from the supplier you gave, and simulated values are ignored. In simulation, the first simulated value whose condition is true is returned. Otherwise the value shown in the Sim GUI is returned, which starts as the default and can be changed by hand or with getField and set."><figcaption><p>Your code makes the same call on the real robot and in simulation.</p></figcaption></figure>

**Before you begin:** you need a robot project with YAMS installed, and a sensor such as a beam break or limit switch plugged into a Smart IO port.

{% stepper %}
{% step %}
### Create the sensor

Build it with a [`SensorConfig`](https://yams.yassrobotics.com/api-reference/java-reference/config/sensor-config), which takes the sensor's name, then a field for each value it reports.

{% hint style="warning" %}
Declare the `Sensor` field after every field its lambdas use, such as the `DigitalInput`, the motor and the mechanism. Java does not let a field's initializer use a field declared after it, even inside a lambda.
{% endhint %}

For example, a beam break on Smart IO port 0, simulated as broken 4 to 3 seconds before the end of the period, and while the arm is near 40 degrees:

```java
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.hardware.discrete.DigitalInput;
import yams.core.mechanisms.config.SensorConfig;
import yams.core.motorcontrollers.simulation.Sensor;

// Fields of your subsystem, after the arm field
private final DigitalInput dio = new DigitalInput(0);
private final Sensor coralSensor = new SensorConfig("CoralDetectorBeamBreak") // the sensor's name
    .withField("Beam", dio::get, false)                              // field "Beam" reads dio.get(), default false
    .withSimulatedValue("Beam", Seconds.of(3), Seconds.of(4), true)  // in simulation, true from 4 s left until 3 s left in the period
    .withSimulatedValue("Beam", () -> arm.isNear(Degrees.of(40), Degrees.of(2)), true) // and while the arm is near 40 degrees
    .getSensor();
```

Reading through a `Sensor` is a little slower than reading the input directly. For a beam break or a limit switch that does not matter.

**Check it:** in simulation, the sensor's fields appear under **Other Devices** in the simulation GUI:

<figure><img src="../.gitbook/assets/image (2).png" alt="The simulation GUI with the Other Devices panel open. Below the SPARK MAX entries is a Sensor[CoralDetectorBeamBreak] entry, circled in red, with its Beam field reading false in a drop-down that can be changed by hand."><figcaption><p>The sensor's fields appear under Other Devices in the simulation GUI.</p></figcaption></figure>

The circled value turns true while the arm is within 2° of 40°. You can also change it by hand in the simulation GUI.
{% endstep %}

{% step %}
### Add simulated values

You can add a simulated value to a `Sensor` you already have with [`addSimTrigger(field, value, condition)`](https://yams.yassrobotics.com/api-reference/java-reference/sensor#simulation-methods). The value is a `HALValue` (`org.wpilib.hardware.hal.HALValue`), for example `HALValue.makeBoolean(true)`. For example, to add the arm condition to a sensor that doesn't have it yet:

```java
// Fragment: coralSensor is the Sensor from the previous step, without its second withSimulatedValue
coralSensor.addSimTrigger("Beam", HALValue.makeBoolean(true),
                          () -> arm.isNear(Degrees.of(40), Degrees.of(2))); // true while the arm is near 40 degrees
```

<figure><img src="../.gitbook/assets/sensor-sim-values.gif" alt="Animation of the Beam field of a beam break sensor in simulation, false by default. It turns true while the arm is within 2 degrees of 40 degrees, turns false when the arm moves on, turns true again while the match time is between 3 and 4 seconds, and then goes back to false."><figcaption><p>The field reads true while either simulated value is true, and goes back to what it was when neither is.</p></figcaption></figure>
{% endstep %}

{% step %}
### Read the value

{% hint style="warning" %}
A simulated value only updates when your code reads the sensor. Read it every loop, for example from a `Trigger` or `periodic()`, or its simulated values never take effect.
{% endhint %}

Read the field from the `Sensor`, not from the input it wraps:

```java
public boolean getBeamBreak()
{
  // return dio.get(); // does not see the simulated values
  return coralSensor.getAsBoolean("Beam");
}
```

[`getAsInt`](https://yams.yassrobotics.com/api-reference/java-reference/sensor#field-access-methods), [`getAsLong`](https://yams.yassrobotics.com/api-reference/java-reference/sensor#field-access-methods) and [`getAsDouble`](https://yams.yassrobotics.com/api-reference/java-reference/sensor#field-access-methods) read the other kinds of field.
{% endstep %}

{% step %}
### Optional: set the value by hand in simulation

You can set a field by hand: get it with [`getField`](https://yams.yassrobotics.com/api-reference/java-reference/sensor#field-access-methods) and call [`set`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#command-factories). The new value stays until it is changed again, from the simulation GUI or with [`set`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#command-factories).

{% hint style="info" %}
This only changes the value in simulation. It does not affect the real sensor on the robot.
{% endhint %}

For example, to break the beam once the arm comes down below 10 degrees:

{% tabs %}
{% tab title="Commands v2" %}
```java
public void setBeamBreakWhenArmIsLow()
{
  arm.lte(Degrees.of(10)).onTrue(Commands.runOnce(() -> coralSensor.getField("Beam").set(true)));
}
```
{% endtab %}

{% tab title="Commands v3" %}
```java
public void setBeamBreakWhenArmIsLow()
{
  arm.lte(Degrees.of(10)).onTrue(Command.noRequirements(coroutine -> coralSensor.getField("Beam").set(true))
                                        .named("Set Beam Break"));
}
```
{% endtab %}
{% endtabs %}
{% endstep %}

{% step %}
### Optional: simulate a sensor the mechanism triggers

Some sensors are triggered by the mechanism itself, like a limit switch at a hard stop, or a beam break the arm passes through. Simulate those from where the simulated mechanism really is, rather than from what its encoder says. The motor's sim supplier ([`SmartMotorController.getSimSupplier()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller#simulation)) has the simulated mechanism's position. It is empty on a real robot, so the condition is `false` there. For example, a lower limit switch at the arm's -30° hard stop:

```java
// Fields of ArmSubsystem, after motor
private final DigitalInput lowerSwitchInput = new DigitalInput(4);
private final Sensor lowerSwitch = new SensorConfig("ArmLowerSwitch")
    .withField("Pressed", lowerSwitchInput::get, false)
    // Pressed while the simulated arm is within 0.05° of its lower hard stop at -30°.
    .withSimulatedValue("Pressed", () -> motor.getSimSupplier()
        .map(sim -> sim.getMechanismPosition().lte(Degrees.of(-29.95)))
        .orElse(false), true)
    .getSensor();
```

For an elevator, convert the simulated position to a height with the motor controller's config: `smcConfig.convertFromMechanism(sim.getMechanismPosition())`.

A real limit switch is pressed by the mechanism, not by its encoder. If the encoder is off, say after a belt skips, a switch simulated from the encoder ([`arm.isNear(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#state-queries)) is pressed in the wrong place. One simulated from the sim supplier is pressed at the hard stop, as the real one is.

A SystemCore Smart IO port reads `true` while a normally open switch, wired between the signal and power pins, is pressed. So the field is `input::get`, not `!input.get()`.
{% endstep %}
{% endstepper %}

## Do the same in C++

In C++, build the sensor with a [`SimSensorConfig`](https://yams.yassrobotics.com/api-reference/c++-reference/config/sim-sensor-config), and read it through [`GetSensor()`](https://yams.yassrobotics.com/api-reference/c++-reference/config/sim-sensor-config#accessors). Keep the `SimSensorConfig` and the `DigitalInput` as members of the subsystem: the sensor reads them for as long as it's used. `GetSensor()` builds the `Sensor` the first time you call it, and returns the same one after that.

The same beam break, with the same simulated values, in `IntakeSubsystem.hpp`:

```cpp
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/commands2/button/Trigger.hpp>
#include <wpi/hardware/discrete/DigitalInput.hpp>
#include <yams/mechanisms/config/SimSensorConfig.hpp>
#include <yams/mechanisms/positional/Arm.hpp>
#include <yams/motorcontrollers/simulation/Sensor.hpp>

class IntakeSubsystem : public wpi::cmd::SubsystemBase {
 public:
  explicit IntakeSubsystem(yams::mechanisms::positional::Arm& arm) : arm_{arm} {
    coralSensor_
        .WithField("Beam", [this] { return dio_.Get(); }, false)
        // in simulation, true from 4 s left until 3 s left in the period
        .WithSimulatedValue("Beam", 3_s, 4_s, true)
        // and while the arm is within 2 degrees of 40 degrees
        .WithSimulatedValue("Beam", [this] {
          auto angle = arm_.GetAngle();
          return angle > 38_deg && angle < 42_deg;
        }, true);
  }

  bool GetBeamBreak() {
    // return dio_.Get(); // does not see the simulated values
    return coralSensor_.GetSensor().GetAsBoolean("Beam");
  }

  wpi::cmd::Trigger BeamBroken() {
    return wpi::cmd::Trigger{[this] { return GetBeamBreak(); }};
  }

 private:
  yams::mechanisms::positional::Arm& arm_;
  wpi::DigitalInput dio_{0};
  yams::mechanisms::config::SimSensorConfig coralSensor_{"CoralDetectorBeamBreak"};
};
```

To add a simulated value to a sensor you already have, call [`AddSimTrigger`](https://yams.yassrobotics.com/api-reference/c++-reference/sensor#simulation-methods) on it. For example, to make `Beam` read `true` during autonomous:

```cpp
#include <wpi/driverstation/RobotState.hpp>
#include <yams/motorcontrollers/simulation/SensorData.hpp>

coralSensor_.GetSensor().AddSimTrigger(
    "Beam",
    yams::motorcontrollers::simulation::SensorData::Convert(true),
    [] { return wpi::RobotState::IsAutonomous(); });
```

## Put several readings on one sensor

One sensor can hold several related readings, each in its own field. In this fragment, `encoder` is the arm's encoder, and `upperLimit` and `lowerLimit` are `DigitalInput` limit switches:

{% tabs %}
{% tab title="Java" %}
```java
Sensor armSensor = new SensorConfig("Arm")
    .withField("PositionDegrees", encoder::getPosition, 0.0)
    .withField("AtUpperLimit",    upperLimit::get,      false)
    .withField("AtLowerLimit",    lowerLimit::get,      false)
    .getSensor();

double  position = armSensor.getAsDouble("PositionDegrees");
boolean atTop    = armSensor.getAsBoolean("AtUpperLimit");
```
{% endtab %}

{% tab title="C++" %}
```cpp
armSensor_
    .WithField("PositionDegrees", [this] { return encoder_.GetPosition(); }, 0.0)
    .WithField("AtUpperLimit",    [this] { return upperLimit_.Get(); },     false)
    .WithField("AtLowerLimit",    [this] { return lowerLimit_.Get(); },     false);

double position = armSensor_.GetSensor().GetAsDouble("PositionDegrees");
bool   atTop    = armSensor_.GetSensor().GetAsBoolean("AtUpperLimit");
```
{% endtab %}
{% endtabs %}

To reset the encoder each time a limit switch is pressed, see [How do I home a mechanism with limit switches?](../how-to-mechanisms/how-do-i-home-a-mechanism-with-limit-switches.md) [YAMG](https://yamg.yassrobotics.com) generates the sensor and the homing code when you turn on **Homing**.
