---
icon: arrows-spin
---

# Closed loop control

Closed loop control is what takes a mechanism to a setpoint and holds it there. These options need [`withControlMode(ControlMode.CLOSED_LOOP)`](motor-basics.md#withcontrolmode), which is the default.

{% hint style="warning" %}
Not every option on this page is supported on every motor controller. Each option has a table showing where it works, and an option a controller cannot do throws a `SmartMotorControllerConfigurationException` or an `IllegalArgumentException` at startup. Each option says which. The [config overview](./#not-every-option-works-on-every-motor-controller) lists them all together.
{% endhint %}

For how to find good values, see [live tuning](../../../how-to-tuning/live-tuning/).

## `withClosedLoopController`

Sets the PID gains.

<figure><img src="../../../.gitbook/assets/smc-pid.png" alt="A graph of position against time moving to a setpoint with three sets of gains: a low kP that is slow, a high kP that overshoots, and kP with kD that is quick and settled. kP pushes harder the further away, kI pushes harder the longer it is off, kD eases off as it gets close. The input is rotations, or meters for a distance mechanism, and the output is volts."><figcaption><p>What the gains do to a move.</p></figcaption></figure>

```java
.withClosedLoopController(4, 0, 0.2)                 // kP, kI, kD
.withClosedLoopController(new PIDController(4, 0, 0.2))
```

Write gains in volts per mechanism rotation, or volts per meter for a [distance based controller](closed-loop-control.md#withlinearclosedloopcontroller). YAMS converts them for each motor controller, so the same numbers behave the same on every vendor: see [Under the hood](../../../understanding/where-the-closed-loop-runs.md#under-the-hood) if you want the details.

Passing an [`LQRController`](https://yams.yassrobotics.com/api-reference/java-reference/math/lqr-controller) instead replaces the PID with an LQR: see [LQR controllers](../../../understanding/lqr-controllers.md). To use an ADRC, see [`withADRCController`](closed-loop-control.md#withadrccontroller).

**Supported on every motor controller.** Every controller accepts PID gains. An [LQR controller](../../../understanding/lqr-controllers.md) or an [ADRC](../../../understanding/adrc-controllers/) always runs on the SystemCore, on every controller. So does every loop of an A301, which has no closed loop gains of its own.

| TalonFX | TalonFXS | SPARK MAX / Flex | Thrifty Nova           | A301                         |
| ------- | -------- | ---------------- | ---------------------- | ---------------------------- |
| ✅       | ✅        | ✅                | ✅ PID runs on the Nova | ✅ PID runs on the SystemCore |

## `withADRCController`

Replaces the slot's PID, LQR and feedforward with an ADRC, written by FRC Team 8331. You give it the kind of mechanism and a settling time; it works out the rest from the motor, the gearing and the moment of inertia. See [ADRC controllers](../../../understanding/adrc-controllers/) for how it works, [ADRCConfig](../adrc-config.md) for every setting, and [How do I use ADRC instead of PID?](../../../how-to-tuning/how-do-i-use-adrc.md) to set one up.

```java
.withADRCController(new ADRCConfig()
    .withSystemOrder(SystemOrder.ARM)
    .withSettlingTime(Seconds.of(0.3)))
```

**Supported on every motor controller.** It always runs on the SystemCore, so [`withClosedLoopControllerMaximumVoltage`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control) and [`withClosedLoopRampRate`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-motor-settings) apply to it on every controller.

| TalonFX | TalonFXS | SPARK MAX / Flex | Thrifty Nova | A301 |
| ------- | -------- | ---------------- | ------------ | ---- |
| ✅       | ✅        | ✅                | ✅            | ✅    |

### Starting values

These are only places to start, so the first move is gentle and you can see which way to go. Every mechanism ends up somewhere else. Tune the [feedforward](feedforward.md#withfeedforward) first, with these PID gains at 0.

| Mechanism          | Start `kP` at | Which means                                                | Start `kI`, `kD` at |
| ------------------ | ------------- | ---------------------------------------------------------- | ------------------- |
| Arm, pivot, turret | `10`          | 10 V per rotation of error, about 0.3 V at 10° off         | `0`, `0`            |
| Elevator           | `10`          | 10 V per meter of error, 1 V at 10 cm off                  | `0`, `0`            |
| Flywheel, roller   | `0.1`         | 0.1 V per rotation per second of error, 1 V at 600 RPM off | `0`, `0`            |

Graph the position (or velocity) against the setpoint and make small moves:

* **It stops short, or creeps up slowly:** `kP` is too low. Double it and try again.
* **It overshoots and rings:** `kP` is too high. Go back about a third, then add `kD`, starting around a tenth of `kP`, until the overshoot goes.
* **It stops a little short every time, even with a good `kP`:** check `kG` and `kS` in the [feedforward](feedforward.md) before reaching for `kI`.

The Arm tutorial starts its light, simulated arm at a `kP` of 50; either is a fine place to start because you double or cut it from there. [Step 5 of the Arm tutorial](../../../tutorials/arm/tune.md) walks through this, and [Tuning order](../../../how-to-tuning/live-tuning/#tuning-order) has the order for each mechanism.

### Slots

Each call can name a slot, so one motor can hold several sets of gains and switch between them.

<figure><img src="../../../.gitbook/assets/smc-slots.png" alt="Four slots, SLOT_0 to SLOT_3, each holding its own PID gains and feedforward, for example one for holding nothing, one for holding a game piece and one for climbing. SLOT_0 is in use. SLOT_3 is not available on TalonFX or TalonFXS. motor.setClosedLoopSlot switches slot at once."><figcaption><p>Four slots, each with its own gains and feedforward.</p></figcaption></figure>

```java
.withClosedLoopController(4, 0, 0, ClosedLoopControllerSlot.SLOT_0)
.withClosedLoopController(6, 0, 0, ClosedLoopControllerSlot.SLOT_1)
// later, while running
motor.setClosedLoopSlot(ClosedLoopControllerSlot.SLOT_1);
```

**Not supported everywhere.** Selecting `SLOT_3` on a TalonFX or TalonFXS throws an `IllegalArgumentException`, and a feedforward configured for `SLOT_3` on a TalonFX throws a `SmartMotorControllerConfigurationException`. A Thrifty Nova running the closed loop itself has two slots: gains or a feedforward in `SLOT_2` or `SLOT_3` throw a `SmartMotorControllerConfigurationException`.

| TalonFX                 | TalonFXS                | SPARK MAX / Flex | Thrifty Nova                                                                                                   | A301 |
| ----------------------- | ----------------------- | ---------------- | -------------------------------------------------------------------------------------------------------------- | ---- |
| ⚠️ `SLOT_0` to `SLOT_2` | ⚠️ `SLOT_0` to `SLOT_2` | ✅                | ⚠️ `SLOT_0` and `SLOT_1`, unless the loop [runs on the SystemCore](closed-loop-control.md#where-the-loop-runs) | ✅    |

## `withClosedLoopTolerance`

How close to the setpoint counts as being there.

<figure><img src="../../../.gitbook/assets/smc-tolerance.png" alt="A graph of position moving to a setpoint with a shaded band of plus and minus the tolerance around it. Once the position stays inside the band the mechanism counts as at the setpoint."><figcaption><p>The tolerance is a band around the setpoint.</p></figcaption></figure>

```java
.withClosedLoopController(4, 0, 0)
.withClosedLoopTolerance(Degrees.of(1))
```

Call it after [`withClosedLoopController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control): it is set on the PID controllers that exist at that moment, and throws a `SmartMotorControllerConfigurationException` if there are none.

**Not supported everywhere.** It throws a `SmartMotorControllerConfigurationException` on a TalonFX or TalonFXS.

| TalonFX | TalonFXS | SPARK MAX / Flex                                                           | Thrifty Nova                                                               | A301                                                                       |
| ------- | -------- | -------------------------------------------------------------------------- | -------------------------------------------------------------------------- | -------------------------------------------------------------------------- |
| ❌       | ❌        | ⚠️ not with an [LQR controller](../../../understanding/lqr-controllers.md) | ⚠️ not with an [LQR controller](../../../understanding/lqr-controllers.md) | ⚠️ not with an [LQR controller](../../../understanding/lqr-controllers.md) |

## `withContinuousWrapping`

Tells the controller that the two ends of the range are the same place, so it takes the short way round.

<figure><img src="../../../.gitbook/assets/smc-continuous-wrapping.png" alt="Two dials going from 170 degrees to minus 170 degrees. Without continuous wrapping the mechanism goes 340 degrees the long way round. With continuous wrapping from minus 180 to 180 degrees it goes 20 degrees across the seam, the short way."><figcaption><p>From 170° to -170°, without and with continuous wrapping.</p></figcaption></figure>

```java
.withClosedLoopController(50, 0, 0.5)
.withContinuousWrapping(Degrees.of(-180), Degrees.of(180))
```

It needs a closed loop controller first, and cannot be combined with [soft limits](limits-and-protection.md#withsoftlimits) or a distance based controller, because a mechanism with ends cannot wrap. Setting both throws a `SmartMotorControllerConfigurationException`, in either order.

It also sets the range an absolute external encoder reads, as [`withWrapping`](encoders.md#withwrapping) does.

A mechanism with ends, whose absolute encoder must read across zero (such as an arm), uses [`withWrapping`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) instead. The encoder reads the same range, but the closed loop never takes the mechanism the other way round, and soft limits still work.

**Not the same everywhere.**

* A Thrifty Nova wraps continuously by itself over any one rotation range, such as -180° to 180°. The absolute encoder must close its loop and be mounted 1:1 on the mechanism.
* It also wraps its motor's own encoder or a quadrature encoder: YAMS sends each target as the equivalent nearest the mechanism, so the Nova takes the short way.
* A Nova swerve azimuth seeded from a `CANcoder` runs entirely on the Nova, like a SPARK MAX with one.
* Only an absolute encoder geared to the mechanism runs the closed loop [on the SystemCore](closed-loop-control.md#where-the-loop-runs). It wraps once per encoder rotation, inside the mechanism's range.

An encoder's own range has its own limits: see [`withWrapping`](encoders.md#withwrapping).

| TalonFX | TalonFXS | SPARK MAX / Flex | Thrifty Nova                                                                                                               | A301 |
| ------- | -------- | ---------------- | -------------------------------------------------------------------------------------------------------------------------- | ---- |
| ✅       | ✅        | ✅                | ✅ on the Nova; an absolute encoder geared to the mechanism [on the SystemCore](closed-loop-control.md#where-the-loop-runs) | ✅    |

## `withClosedLoopControllerMaximumVoltage`

Caps the voltage the closed loop controller may ask for.

<figure><img src="../../../.gitbook/assets/smc-max-voltage.png" alt="A graph of closed loop output against time. The controller asks for nearly 12 volts at the start of a move, but the motor only gets the 6 volt maximum until the request drops below it."><figcaption><p>A 6 V maximum on a move that asked for more.</p></figcaption></figure>

```java
.withClosedLoopControllerMaximumVoltage(Volts.of(6))
```

**Not supported everywhere.** On a TalonFX or TalonFXS it is applied as the peak forward and reverse voltage. On a SPARK or Thrifty Nova it throws a `SmartMotorControllerConfigurationException` unless the loop runs on the SystemCore. An A301's loop always runs on the SystemCore, so it always works there.

| TalonFX | TalonFXS | SPARK MAX / Flex                                                                                                                                           | Thrifty Nova                                                                                                                                                                                                                             | A301 |
| ------- | -------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---- |
| ✅       | ✅        | ⚠️ only with an exponential profile, an [LQR controller](../../../understanding/lqr-controllers.md) or an [ADRC](../../../understanding/adrc-controllers/) | ⚠️ only when the loop runs on the SystemCore, such as with an exponential profile, a velocity trapezoidal profile, an [LQR controller](../../../understanding/lqr-controllers.md) or an [ADRC](../../../understanding/adrc-controllers/) | ✅    |

## Where the loop runs

Some loops run on the motor controller at 1 kHz, and some on the SystemCore, every 20 ms by default. Gains found for one don't carry over to the other. See [Where the closed loop runs](../../../understanding/where-the-closed-loop-runs.md).

## `withClosedLoopControlPeriod`

Changes how often the SystemCore loop runs. The default is 20 ms. It does not change a loop that runs on the motor controller: that period is fixed at 1 ms (1 kHz).

```java
.withClosedLoopControlPeriod(Milliseconds.of(10))
```

**Not supported everywhere.** Where it is not supported it throws an `IllegalArgumentException` on a TalonFX or TalonFXS, and a `SmartMotorControllerConfigurationException` on a SPARK or Thrifty Nova. Outside closed loop mode it throws an `IllegalArgumentException` on a Nova or an A301.

| TalonFX | TalonFXS | SPARK MAX / Flex                                                                                      | Thrifty Nova                                                                                                                                                                        | A301                        |
| ------- | -------- | ----------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------- |
| ❌       | ❌        | ⚠️ only with an exponential profile or an [LQR controller](../../../understanding/lqr-controllers.md) | ⚠️ only when the loop runs on the SystemCore, such as with an exponential profile, a velocity trapezoidal profile or an [LQR controller](../../../understanding/lqr-controllers.md) | ⚠️ only in closed loop mode |

## `withLinearClosedLoopController`

Chooses whether the controller works in rotations or in meters.

<figure><img src="../../../.gitbook/assets/smc-linear-units.png" alt="Two panels. Angle based, the default: error is measured in rotations, kP is in volts per rotation and profile limits are in rotations per second, for arms, pivots, turrets and flywheels. Distance based: error in meters, kP in volts per meter and profile limits in meters per second, for elevators and other linear mechanisms."><figcaption><p>The units the gains and limits are in.</p></figcaption></figure>

```java
.withLinearClosedLoopController(true)  // gains and limits in meters
.withLinearClosedLoopController(false) // gains and limits in rotations
```

It turns on by itself when you give a distance profile, a distance exponential profile or an `ElevatorFeedforward`, and it only takes effect when a [circumference](gearing-and-units.md#withmechanismcircumference) is set. [How do I turn off linear closed loop control?](../../../how-to-motor-controllers-and-sensors/how-to-disable-linear-closed-loop-control.md) explains when to turn it off.

**Supported on:** every supported motor controller.

## Code reference

* [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config)
