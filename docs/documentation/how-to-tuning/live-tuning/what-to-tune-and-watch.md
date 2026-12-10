---
icon: eye
---

# What to tune and what to watch

Every tunable field has a read-only field that tells you whether your change worked.

<figure><img src="../../.gitbook/assets/live-tuning-response.png" alt="Three step responses: kP too low rises slowly and stops short, about right settles quickly on the setpoint, kP too high overshoots and rings"><figcaption><p>What the position graph looks like after a setpoint change.</p></figcaption></figure>

{% tabs %}
{% tab title="PID" %}
* **`closedloop/feedback/kP`**
  * Watch (`NT:/Mechanisms`): `mechanism/position` vs `closedloop/setpoint/position`
  * Why: Error should shrink faster as kP rises. Oscillation means kP is too high.
* **`closedloop/feedback/kI`**
  * Watch (`NT:/Mechanisms`): `mechanism/position` vs `closedloop/setpoint/position` over time.
  * Why: Removes a steady error that never closes. Watch for windup: the error adds up while the mechanism cannot move, then pushes it past the setpoint once it can.
* **`closedloop/feedback/kD`**
  * Watch (`NT:/Mechanisms`): `mechanism/velocity`, `motor/outputVoltage`
  * Why: Dampens oscillation. If voltage spikes on direction changes, kD is too high.

For a velocity mechanism such as a flywheel, compare `mechanism/velocity` with `closedloop/setpoint/velocity` instead.

Gains are in volts per rotation of error (per meter for linear mechanisms). See [Gain units](../../reference/keys-and-units.md#gain-units) below.
{% endtab %}

{% tab title="LQR" %}
An [LQR](../../understanding/lqr-controllers.md) (linear quadratic regulator) is a controller that works out its own feedback gains from a model of the mechanism and the errors you will accept. A motor controller configured with one has no kP, kI or kD fields. It publishes the LQR's own values in their place, under `closedloop/lqr/`. They only appear when the config has an LQR, and only the ones its type uses.

* **`closedloop/lqr/qelms/position`**
  * Arm: Degrees.
  * Elevator: Meters.
  * Watch (`NT:/Mechanisms`): `mechanism/position` vs `closedloop/setpoint/position`
  * Why: The position error you tolerate. Lower it to close position error harder.
* **`closedloop/lqr/qelms/velocity`**
  * Flywheel: RPM.
  * Arm: RPM.
  * Elevator: m/s.
  * Watch (`NT:/Mechanisms`): `mechanism/velocity` vs `closedloop/setpoint/velocity`
  * Why: The velocity error you tolerate. Lower it to damp overshoot, or on a flywheel to reach speed faster.
* **`closedloop/lqr/relms`**
  * Flywheel: Volts.
  * Arm: Volts.
  * Elevator: Volts.
  * Watch (`NT:/Mechanisms`): `motor/outputVoltage`
  * Why: The voltage the LQR treats as acceptable. Lower it for a gentler response.
* **`closedloop/lqr/model/position`**
  * Arm: Degrees.
  * Elevator: Meters.
  * Watch (`NT:/Mechanisms`): `mechanism/position`
  * Why: How far you trust the model's position.
* **`closedloop/lqr/model/velocity`**
  * Flywheel: RPM.
  * Arm: RPM.
  * Elevator: m/s.
  * Watch (`NT:/Mechanisms`): `mechanism/velocity`
  * Why: How far you trust the model's velocity.
* **`closedloop/lqr/encoder/position`**
  * Arm: Degrees.
  * Elevator: Meters.
  * Watch (`NT:/Mechanisms`): `mechanism/position`
  * Why: How noisy the encoder's position is.
* **`closedloop/lqr/encoder/velocity`**
  * Flywheel: RPM.
  * Watch (`NT:/Mechanisms`): `mechanism/velocity`
  * Why: How noisy the encoder's velocity is.
* **`closedloop/lqr/maxVoltage`**
  * Flywheel: Volts.
  * Arm: Volts.
  * Elevator: Volts.
  * Watch (`NT:/Mechanisms`): `motor/outputVoltage`
  * Why: The most voltage the LQR outputs.

* **Units:** the same as the tunable setpoints, so an arm's tolerance of `5` is 5 degrees. The fields start at the values in your [`LQRConfig`](https://yams.yassrobotics.com/api-reference/java-reference/math/lqr-config).
* **Retuning:** a change rebuilds the LQR from every field. The new LQR starts from the old one's state estimate, so the output doesn't jump, and it keeps holding the setpoint.
* **Bad values:** every value must be above 0. One the LQR can't use leaves it as it was, with a warning on the Driver Station naming the motor.
* **The feedforward is still tuned as usual.** The LQR only replaces kP, kI and kD. kS, kV, kG and kA are added on top of its output.

See [Tune it live](../how-do-i-use-lqr#tune-it-live) for the order to change them in.
{% endtab %}

{% tab title="Feedforward" %}
* **`closedloop/feedforward/kS`**
  * Watch (`NT:/Mechanisms`): `motor/outputVoltage` at rest.
  * Why: Voltage to overcome static friction. Raise until the mechanism just starts to move.
* **`closedloop/feedforward/kV`**
  * Watch (`NT:/Mechanisms`): `mechanism/velocity` vs `closedloop/setpoint/velocity`, `motor/outputVoltage`
  * Why: With kP = 0, adjust until measured velocity matches the setpoint at steady state.
* **`closedloop/feedforward/kA`**
  * Watch (`NT:/Mechanisms`): `mechanism/velocity` during the acceleration ramp.
  * Why: Improves tracking while a motion profile accelerates.
* **`closedloop/feedforward/kG` (arms, elevators)**
  * Watch (`NT:/Mechanisms`): `mechanism/position`, `motor/outputVoltage`
  * Why: The voltage that holds the mechanism against gravity. Hold an arm level (an elevator mid travel) with kP and read the steady `motor/outputVoltage`: that is kG. See [Tuning order](.#tuning-order).

{% hint style="info" %}
For arms, `kG * cos(angle)` is applied: full kG when level (0°), none when vertical (±90°). YAMS handles the cosine for you.
{% endhint %}
{% endtab %}

{% tab title="Motion profile" %}
All of these keys start with `closedloop/motionprofile/`.

* **`maxVelocity`**
  * Units: RPM (or m/s)
  * Watch (`NT:/Mechanisms`): `mechanism/velocity` while cruising.
  * Why: The plateau speed. Raise to move faster; lower if the motor stalls while cruising.
* **`maxAcceleration`**
  * Units: RPM/s (or m/s²)
  * Watch (`NT:/Mechanisms`): `current/stator`, `mechanism/velocity` ramp.
  * Why: How quickly speed builds. High acceleration means a current spike at the start.
* **`maxJerk`**
  * Units: RPM/s².
  * Watch (`NT:/Mechanisms`): Shape of `mechanism/velocity`
  * Why: Smooths the ramp when sudden acceleration causes mechanical shock.
* **`kV`, `kA`**
  * Units: Same units as the feedforward kV, kA.
  * Watch (`NT:/Mechanisms`): `mechanism/velocity`
  * Why: The system constants an [exponential profile](../../understanding/exponential-profiles/README.md) plans with. An exponential profile plans each move from what the motor can actually do, instead of fixed speed and acceleration limits.
* **`maxInput`**
  * Units: Volts.
  * Watch (`NT:/Mechanisms`): `motor/outputVoltage`
  * Why: The most voltage the exponential profile will ask for.
{% endtab %}

{% tab title="Setpoints" %}
* **`closedloop/setpoint/position`**
  * Units: Degrees (or m)
  * Watch (`NT:/Mechanisms`): `mechanism/position` vs `closedloop/setpoint/position`
  * Why: Send the mechanism to a position without a button binding.
* **`closedloop/setpoint/velocity`**
  * Units: RPM (or m/s)
  * Watch (`NT:/Mechanisms`): `mechanism/velocity`, `motor/outputVoltage`
  * Why: Command a speed, for example to find kV without a full profile.
* **`closedloop/slot`**
  * Units: Slot number.
  * Watch (`NT:/Mechanisms`): `closedloop/slot`
  * Why: Switch which gain slot the controller uses. A [slot](../../reference/editor/config/closed-loop-control.md#slots) is one of several sets of gains a motor controller can store.

A value is applied when it changes. Typing the number that is already there does nothing, so to send the same setpoint again, type a different one first.
{% endtab %}

{% tab title="Limits" %}
* **`mechanism/limit/lower`**
  * Units: Degrees.
  * Watch (`NT:/Mechanisms`): `mechanism/position`, `limits/mechanism/lower` (boolean)
  * Why: The boolean turns true at the lower soft limit. Move the limit to change where it stops.
* **`mechanism/limit/upper`**
  * Units: Degrees.
  * Watch (`NT:/Mechanisms`): `mechanism/position`, `limits/mechanism/upper` (boolean)
  * Why: The same for the upper soft limit.
* **`measurement/limit/lower`, `measurement/limit/upper`**
  * Units: Meters.
  * Watch (`NT:/Mechanisms`): `measurement/position`
  * Why: Soft limits for linear mechanisms.
* **`current/limit/stator`**
  * Units: Amps.
  * Watch (`NT:/Mechanisms`): `current/stator`, `mechanism/velocity`
  * Why: Caps torque. Stator current is the current through the motor's windings, which sets its torque. Watch for speed sagging when the limit is too low.
* **`current/limit/supply`**
  * Units: Amps.
  * Watch (`NT:/Mechanisms`): `current/supply`, `motor/outputVoltage`
  * Why: Supply current is what the motor draws from the battery. Lower it if supply current spikes dip the voltage.

See [Limits and protection](../../reference/editor/config/limits-and-protection.md) for what each limit does.
{% endtab %}

{% tab title="Ramp rates and inversion" %}
| You type (`NT:/Tuning`)         | Units              | Watch (`NT:/Mechanisms`)                        | Why                                                                          |
| ------------------------------- | ------------------ | ----------------------------------------------- | ---------------------------------------------------------------------------- |
| `ramprate/dutycycle/openloop`   | Seconds, 0 to 100% | `motor/outputVoltage` during open loop commands | Slows voltage changes in open loop. Reduces shock on [`set(dutyCycle)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#command-factories).       |
| `ramprate/dutycycle/closedloop` | Seconds, 0 to 100% | `motor/outputVoltage` during closed loop moves  | The same for closed loop, when a setpoint step causes a big voltage jump.    |
| `motor/inverted`                | Boolean            | `mechanism/velocity`                            | Flips the motor direction. Positive voltage should give a positive velocity. |
| `encoder/inverted`              | Boolean            | `mechanism/position`                            | Flips the encoder direction.                                                 |
{% endtab %}

{% tab title="Voltage" %}
* **`voltage/enabled`**
  * Units: Boolean.
  * Watch (`NT:/Mechanisms`): `motor/outputVoltage`
  * Why: Drive the motor at `voltage/setpoint` instead of the closed loop. See [Drive a motor at a voltage](.#drive-a-motor-at-a-voltage).
* **`voltage/setpoint`**
  * Units: Volts.
  * Watch (`NT:/Mechanisms`): `mechanism/velocity`, `current/stator`
  * Why: The voltage for the motor and its [loosely coupled followers](../../reference/editor/config/followers.md#withlooselycoupledfollowers).
{% endtab %}
{% endtabs %}

{% hint style="info" %}
**Worth watching the whole time**

* `motor/temperature`: a hot motor backing off can look like a gain problem.
* `motor/outputVoltage`: the raw command the motor is getting. Confirms your feedforward math.
* `rotor/position`, `rotor/velocity`: values before gearing. Useful for checking the gearing is right.
{% endhint %}

Some settings are **not** tunable live and have to be changed in the config: the closed loop tolerance, voltage compensation, the closed loop maximum voltage and the temperature cutoff.
