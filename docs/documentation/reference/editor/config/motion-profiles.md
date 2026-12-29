---
icon: chart-line
---

# Motion profiles

A motion profile turns a jump in the goal into a smooth path of setpoints for the closed loop controller to follow. Setting one profile replaces any other.

## `withTrapezoidalProfile`

A maximum velocity and a maximum acceleration.

<figure><img src="../../../.gitbook/assets/smc-trapezoidal-profile.png" alt="Two graphs. Position: the goal is a flat line and the setpoint the PID follows rises to it in a smooth S shape. Velocity: the setpoint&#x27;s velocity ramps up at the maximum acceleration, holds at the maximum velocity, and ramps back down, making a trapezoid."><figcaption><p>The setpoint glides to the goal, and its velocity makes a trapezoid.</p></figcaption></figure>

For example:

```java
.withTrapezoidalProfile(DegreesPerSecond.of(180), DegreesPerSecondPerSecond.of(360)) // arms, pivots
.withTrapezoidalProfile(MetersPerSecond.of(1.5), MetersPerSecondPerSecond.of(3))     // elevators
```

The distance version needs a [circumference](gearing-and-units.md#withmechanismcircumference) and makes the controller [distance based](closed-loop-control.md#withlinearclosedloopcontroller).

Choose limits the mechanism can really reach. If the profile asks for more than the motor can give, the mechanism falls behind and the PID fights to catch up: see [when tuning does not help](../../../tutorials/troubleshooting.md#when-tuning-does-not-help).

### Starting values

A place to start, not an answer. Add the profile after the feedforward and PID hold the mechanism and reach small moves cleanly.

* **Maximum velocity:** about half the mechanism's free speed, which is the motor's free speed divided by your gearing. A NEO (about 95 rotations per second) through 12:1 is about 7.9 rotations per second, so start near 4 rotations per second (about 1400°/s). A heavy arm may need much less.
* **Maximum acceleration:** about twice the maximum velocity, per second, so the mechanism reaches full speed in half a second.

Graph the mechanism's velocity against the setpoint velocity during a long move. If the measured line falls behind the flat top, lower the maximum velocity. If it lags on the ramps or the stator current spikes, lower the acceleration. If it follows easily with voltage to spare, raise them a step at a time. [Step 5 of the Arm tutorial](../../../tutorials/arm/tune.md) and [Tune in this order](../../../how-to-tuning/live-tuning/#tune-in-this-order) walk through it.

### Other ways to set it

* [`withProfile(TrapezoidProfile.Constraints)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control) takes WPILib's constraints directly, in rotations (or meters) per second and per second squared, and replaces any exponential profile. It prints a reminder of those units at startup. Prefer [`withTrapezoidalProfile`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control), which takes units.
* [`withTrapezoidalProfileConstraints(TrapezoidProfile.Constraints)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control) replaces only the numbers of an existing trapezoidal profile, keeping whether it is a position or velocity profile and whether it is in rotations or meters. Live tuning uses it. You rarely need it in a config.

## Velocity profiles for flywheels

For mechanisms that hold a speed, such as a flywheel, the same method takes a maximum acceleration and a maximum jerk instead. Jerk is how quickly the acceleration changes, so limiting it rounds off the start and end of the spin up instead of slamming straight to full acceleration.

<figure><img src="../../../.gitbook/assets/smc-velocity-profile.png" alt="A graph of velocity against time. The requested speed jumps up in a step. The setpoint rises to it in a smooth curve limited by a maximum acceleration and a maximum jerk, which is how quickly acceleration changes."><figcaption><p>A velocity setpoint limited by acceleration and jerk.</p></figcaption></figure>

For example:

```java
.withTrapezoidalProfile(RotationsPerSecondPerSecond.of(200),
                        RotationsPerSecondPerSecond.per(Second).of(2000))
```

{% hint style="warning" %}
A SPARK throws an exception for this form, as MAXMotion has no jerk limit. Use the maximum velocity and acceleration form instead, or an LQR or ADRC, which run on the SystemCore.
{% endhint %}

Use this form to limit how fast a flywheel speeds up. The maximum velocity and acceleration form is for positions: with a velocity setpoint, a Talon and a SPARK still apply the acceleration, but a Nova, an A301, an LQR and an ADRC go straight to the speed.

[`withVelocityTrapezoidalProfile(true)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control) marks an existing trapezoidal profile as a velocity profile. The overload above does that for you.

## `withExponentialProfile`

An exponential profile follows what a DC motor can actually do: hard acceleration at first, easing off as it speeds up.

<figure><img src="../../../.gitbook/assets/exponential-profile-compare.png" alt="A comparison of a trapezoidal profile, which accelerates at a constant rate, and an exponential profile, which accelerates hard at first and eases off as the motor speeds up"><figcaption><p>Trapezoidal and exponential profiles.</p></figcaption></figure>

For example, click an ⓘ or underlined name for what it is:

<pre class="language-java"><code class="lang-java">.withExponentialProfile(<a data-footnote-ref href="#user-content-fn-1" title="note">Volts.of(10)</a>, <a data-footnote-ref href="#user-content-fn-2" title="note">DCMotor.getKrakenX60(1)</a>, <a data-footnote-ref href="#user-content-fn-3" title="note">KilogramSquareMeters.of(0.5)</a>) // arm or flywheel
.withExponentialProfile(Volts.of(10), DCMotor.getKrakenX60(2), <a data-footnote-ref href="#user-content-fn-4" title="note">Kilograms.of(8)</a>, <a data-footnote-ref href="#user-content-fn-5" title="note">Inches.of(1)</a>) // elevator
.withExponentialProfile(Volts.of(10), <a data-footnote-ref href="#user-content-fn-6" title="note">RotationsPerSecond.of(2)</a>, <a data-footnote-ref href="#user-content-fn-7" title="note">RotationsPerSecondPerSecond.of(8)</a>)
</code></pre>

Call it after [`withGearing`](gearing-and-units.md#withgearing): the versions that take a motor work the profile out from the gearing that is already set.

[`withProfile(ExponentialProfile.Constraints)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control) also sets an exponential profile from WPILib's constraints directly.

YAMS works out starting values of the profile's kV and kA from what you give it. Tune kV and kA directly from there, as CTRE's Motion Magic Expo documentation describes, and pass your tuned values with `ExponentialProfile.Constraints.fromCharacteristics(maxVoltage, kV, kA)`.

[Exponential profiles](../../../understanding/exponential-profiles/README.md) explains when to use one and how to tune it.

## Where each profile runs

**Supported on every motor controller.** Every controller accepts both profiles, but they do not run in the same place.

* **TalonFX:** ✅ on the controller (Motion Magic, Motion Magic Expo)
* **TalonFXS:** ✅ on the controller (Motion Magic, Motion Magic Expo)
* **SPARK MAX / Flex:** ✅ trapezoidal on the controller (MAXMotion, without a jerk limit), exponential on the SystemCore
* **Thrifty Nova:** ✅ trapezoidal position on the controller, exponential and velocity trapezoidal on the SystemCore
* **A301:** ✅ both on the SystemCore

Where the profile runs decides which other options are available: see [where the loop runs](closed-loop-control.md#where-the-loop-runs).

## Code reference

* [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config)

[^1]: The most voltage the profile plans with. Below 12V leaves headroom.

[^2]: The motor and how many drive the mechanism.

[^3]: The moment of inertia, in kg·m². This also sets the config's.

[^4]: The carriage's mass.

[^5]: The drum or sprocket radius.

[^6]: The top speed, for a profile without a motor model.

[^7]: The top acceleration.
