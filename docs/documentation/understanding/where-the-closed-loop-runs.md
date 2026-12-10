---
icon: microchip
---

# Where the closed loop runs

Some combinations run on the motor controller, at 1 kHz, and some on the SystemCore, every 20 ms by default. It matters for a few options, and YAMS raises an alert when the loop is on the SystemCore.

* [`getClosedLoopControllerPeriod()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller#closed-loop-controller) also tells you: 1 ms on the motor controller, or the closed loop control period on the SystemCore.
* The figure doesn't show the A301. It has no closed loop of its own, so PID, both profiles and LQR all run on the SystemCore.
* An ADRC runs on the SystemCore on every controller.

A Thrifty Nova also runs the loop on the SystemCore when the Nova can't run it:

* a feedforward without a trapezoidal profile (the Nova only applies a feedforward in a motion profile)
* an absolute encoder closing the loop over a range other than 0° to 360°, without continuous wrapping
* continuous wrapping of an absolute encoder geared to the mechanism (see [`withContinuousWrapping`](../reference/editor/config/closed-loop-control.md#withcontinuouswrapping))

<figure><img src="../.gitbook/assets/smc-where-it-runs.png" alt="A table of where the closed loop runs. TalonFX and TalonFXS run PID and profiles on the controller and LQR on the SystemCore. SPARK MAX and SPARK Flex run PID and trapezoidal profiles on the controller, and exponential profiles and LQR on the SystemCore. The Thrifty Nova runs PID and trapezoidal position profiles on the controller, and exponential profiles, velocity profiles, LQR and a feedforward without a profile on the SystemCore. Below it, three timelines over 240 milliseconds show how often each loop runs: on the controller every 1 millisecond, which is 1 kilohertz and 240 runs; on the SystemCore every 20 milliseconds by default, which is 12 runs; and on the SystemCore at 10 milliseconds, which is 24 runs. withClosedLoopControlPeriod only changes the SystemCore loop. The period of the loop on the controller cannot be changed."><figcaption><p>Where the closed loop runs, and how often.</p></figcaption></figure>

## PID gains do not carry over between the two

PID gains tuned with the loop on the motor controller will never be the same as gains tuned with the loop on the SystemCore, even on the same mechanism. The reason is the closed loop control period:

* **On the motor controller** the loop runs at 1 kHz, once every millisecond, right next to the motor and its encoder. That is 20 runs for every one run of the SystemCore loop at its default period. This period is fixed by the motor controller and cannot be changed.
* **On the SystemCore** the loop runs once every control period, 20 ms by default, and each measurement and each output also has to cross the CAN bus.

A slower loop reacts later to every error, so it can't use gains as high as a fast one before it starts to oscillate. `kD` and `kI` are affected the most, because they depend directly on the time between two runs of the loop.

What this means in practice:

* **Tune again whenever the loop moves.** On a SPARK or Thrifty Nova, a trapezoidal profile runs on the controller. An exponential profile or an [LQR controller](lqr-controllers.md) runs on the SystemCore. So the loop moves when you switch between them. Moving a mechanism to a different brand of motor controller can move the loop too.
* **Tune again after changing** [**`withClosedLoopControlPeriod`**](../reference/editor/config/closed-loop-control.md#withclosedloopcontrolperiod)**.** A different period is a different loop.
* **Do not copy gains from another team or another robot** without checking where their loop ran and how fast.

## Under the hood

You do not need this section to use YAMS. It explains what YAMS does with your gains, for when you compare them with a vendor's documentation or another team's numbers.

### How your gains reach the motor controller

You write every gain once, in mechanism units: volts per mechanism rotation, or per meter for a [distance based controller](../reference/editor/config/closed-loop-control.md#withlinearclosedloopcontroller). Every [feedforward](../reference/editor/config/feedforward.md) uses the same units, including an `ArmFeedforward`. Each motor controller wants its gains in its own units, so YAMS converts them when it applies the config, and again every time you change a gain while [live tuning](../how-to-tuning/live-tuning).

<figure><img src="../.gitbook/assets/smc-gain-overview.png" alt="Your gains, in YAMS units of volts per mechanism rotation or meter, go to three motor controllers. TalonFX and TalonFXS: the sensor to mechanism ratio is the gear ratio, so the Talon already works in mechanism rotations; a linear mechanism&#x27;s gains are divided by the rotations per meter; kS and kG are volts and do not change; Motion Magic limits go from meters to rotations; gravity is Arm_Cosine or Elevator_Static. SPARK MAX and Flex: gains are per rotation of its encoder and output a duty cycle, so they are divided by 12 V and the gear ratio, velocity gains by 60 more for RPM, kI is multiplied by 1 ms and kD divided by 1 ms, kV and kA are volts per RPM of its encoder, and an arm&#x27;s kG becomes kCos with a kCosRatio of 1 over the ratio. Thrifty Nova: the sensor to mechanism ratio is the gear ratio, so it already works in mechanism rotations; a linear mechanism&#x27;s gains are divided by the rotations per meter; the feedforward goes in its motion profile, with cosine gravity for an arm; exponential profiles and LQR run on the SystemCore."><figcaption><p>Where your gains go.</p></figcaption></figure>

#### Dimensional analysis

The conversion is dimensional analysis:

1. A gain is a number with units, like 4 V per mechanism rotation.
2. To change its units, multiply it by fractions that are each worth exactly 1, such as 1 mechanism rotation over 12 motor rotations on a 12:1 gearbox.
3. A unit on both the top and the bottom cancels.
4. Once only the units the motor controller wants are left, the number in front is its gain.

{% tabs %}
{% tab title="SPARK MAX / Flex" %}
A SPARK's closed loop works on its own encoder, not on the mechanism. Its PID output is a duty cycle from -1 to 1, not volts. So every PID gain loses the gear ratio and the 12 V, and a velocity gain also changes from rotations per second to RPM.

<figure><img src="../.gitbook/assets/smc-gain-units-spark.gif" alt="An animation of five unit conversions for a 12 to 1 SPARK. Position kP: 4 volts per mechanism rotation, times 1 mechanism rotation over 12 motor rotations, times 1 duty over 12 volts. Mechanism rotations cancel, then volts cancel, leaving 0.0278 duty cycle per motor rotation. Elevator kP: 40 volts per meter, times 0.2 meters per mechanism rotation, then the same gear ratio and voltage, leaving 0.0556 duty cycle per motor rotation. Velocity kP: 0.5 volts per mechanism rotation per second, times 1 mechanism rotation per second over 12 motor rotations per second, times 1 motor rotation per second over 60 RPM, times 1 duty over 12 volts, leaving 5.79e-05 duty cycle per RPM. kD: 0.2 volt seconds per mechanism rotation, through the same gear ratio and voltage, times 1 loop over 0.001 seconds, so seconds cancel and it leaves 1.39 duty cycle loops per motor rotation. kV: 1.0 volt per mechanism rotation per second, through the gear ratio and 60 RPM, leaving 0.00139 volts per RPM, because feedforwards stay in volts."><figcaption><p>Converting a 12:1 mechanism's gains for a SPARK, one unit at a time.</p></figcaption></figure>

| Gain                 | YAMS units                                      | SPARK units                     | YAMS does               |
| -------------------- | ----------------------------------------------- | ------------------------------- | ----------------------- |
| `kP`, position       | V per mechanism rotation (or meter)             | duty cycle per encoder rotation | ÷ (12 V × ratio)        |
| `kP`, velocity       | V per mechanism rotation (or meter) per second  | duty cycle per encoder RPM      | ÷ (12 V × ratio × 60)   |
| `kI`                 | `kP`'s units per second                         | `kP`'s units per 1 ms loop      | × 0.001 s, then as `kP` |
| `kD`                 | `kP`'s units × seconds                          | `kP`'s units × 1 ms loops       | ÷ 0.001 s, then as `kP` |
| `kS`, `kG`           | V                                               | V                               | nothing                 |
| `kV`                 | V per mechanism rotation (or meter) per second  | V per encoder RPM               | ÷ (ratio × 60)          |
| `kA`                 | V per mechanism rotation (or meter) per second² | V per encoder RPM per second    | ÷ (ratio × 60)          |
| Profile velocity     | mechanism rotations (or meters) per second      | encoder RPM                     | × ratio × 60            |
| Profile acceleration | mechanism rotations (or meters) per second²     | encoder RPM per second          | × ratio × 60            |

* **The ratio** is the gearing between the mechanism and the encoder the SPARK uses. That's your [gearing](../reference/editor/config/gearing-and-units.md), or the [external encoder's gearing](../reference/editor/config/encoders.md#withexternalencodergearing) when the SPARK uses an external encoder for feedback.
* **The 12 V** is your [voltage compensation](../reference/editor/config/limits-and-protection.md#withvoltagecompensation) if you set one, and 12 V if you don't. The SPARK's PID output is a fraction of full output, from -1 to 1, in every closed loop control type YAMS sends: position, velocity and both MAXMotion types.
  * With voltage compensation, full output is the compensation voltage, so the gains are exact.
  * Without it, full output is the battery's voltage. So at 11 V, the PID pushes about 8% less than you tuned for.
* **The feedforward is in volts**, not a fraction of full output. The SPARK's `kS`, `kV`, `kA`, `kG` and `kCos` are in volts. YAMS sends its own feedforward with each setpoint in volts too (`ArbFFUnits.kVoltage`). So the feedforward does not change with the battery's voltage.
* **An elevator, or any distance based controller,** has every gain per meter, as on a Talon: `kP`, `kI`, `kD`, `kV` and `kA`, and the profile's limits. `kS` and `kG` are volts either way. YAMS first divides a gain per meter by the mechanism rotations per meter (multiplies, for a profile limit), then converts the result as in the table. An `ElevatorFeedforward` or [`withLinearClosedLoopController`](../reference/editor/config/closed-loop-control.md#withlinearclosedloopcontroller) makes the controller distance based.
* **Position and velocity need different gains.** A SPARK measures position error in rotations and velocity error in RPM. So YAMS writes the position or velocity version of your gains whenever the type of setpoint changes. You still tune only one set.
* **An arm's `kG`** goes to the SPARK's `kCos`, with a `kCosRatio` of 1 over the ratio so the SPARK can turn its encoder's rotations into the arm's angle.
* **In simulation**, REVLib's SPARK applies `kI` and `kD` per second instead of per loop, so YAMS skips the 0.001 s step there.
{% endtab %}

{% tab title="TalonFX / TalonFXS" %}
YAMS sets the Talon's `SensorToMechanismRatio` to your gear ratio, so the Talon already measures in mechanism rotations and works in volts. An angle based gain goes to the Talon unchanged. Only a [distance based controller](../reference/editor/config/closed-loop-control.md#withlinearclosedloopcontroller) is converted, from meters to mechanism rotations.

<figure><img src="../.gitbook/assets/smc-gain-units-talon.gif" alt="An animation of three unit conversions for an elevator on a Talon whose drum moves 0.2 meters per mechanism rotation. kP: 40 volts per meter times 0.2 meters per mechanism rotation; meters cancel, leaving 8 volts per mechanism rotation. kV: 8 volts per meter per second times 0.2 meters per mechanism rotation, leaving 1.6 volts per mechanism rotation per second. Motion Magic cruise velocity: 1.5 meters per second times 1 mechanism rotation over 0.2 meters, leaving 7.5 mechanism rotations per second."><figcaption><p>Converting an elevator's gains for a Talon, one unit at a time.</p></figcaption></figure>

| Gain                                | YAMS units                                                                     | Talon units                             | YAMS does                                                                                       |
| ----------------------------------- | ------------------------------------------------------------------------------ | --------------------------------------- | ----------------------------------------------------------------------------------------------- |
| `kP`, `kI`, `kD`                    | V per mechanism rotation (or meter)                                            | V per mechanism rotation                | ÷ mechanism rotations per meter when distance based                                             |
| `kS`, `kG`                          | V                                                                              | V                                       | nothing, and sets `GravityType` to `Arm_Cosine` for an arm or `Elevator_Static` for an elevator |
| `kV`, `kA`                          | V per mechanism rotation (or meter) per second (²)                             | V per mechanism rotation per second (²) | ÷ mechanism rotations per meter when distance based                                             |
| Motion Magic velocity, acceleration | mechanism rotations (or meters) per second (²)                                 | mechanism rotations per second (²)      | × mechanism rotations per meter when distance based                                             |
| Motion Magic Expo `kV`, `kA`        | from the [exponential profile](exponential-profiles/README.md) | V per mechanism rotation per second (²) | ÷ mechanism rotations per meter when distance based                                             |

With an [external encoder](../reference/editor/config/encoders.md#withexternalencoder), the `SensorToMechanismRatio` is the encoder's gearing and the `RotorToSensorRatio` is the rest of the gearing, so the gains are still per mechanism rotation.
{% endtab %}

{% tab title="Thrifty Nova" %}
The Nova's `sensorToMechanismRatio` is set to the gear ratio, or to the external encoder's gearing when that encoder closes the loop. So it already works in mechanism rotations, like a Talon. Each closed loop slot goes to one of the Nova's two slots:

* **`kP`, `kI`, `kD`**
  * On the Nova: the slot's PID (`Pid0` or `Pid1`), outputting volts.
  * Conversion: ÷ mechanism rotations per meter when distance based.
* **[`withClosedLoopTolerance`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement)**
  * On the Nova: the slot's allowable error.
  * Conversion: in mechanism rotations.
* **Trapezoidal profile**
  * On the Nova: the slot's motion profile (`Mp0` or `Mp1`) maximum velocity and acceleration.
  * Conversion: ÷ mechanism rotations per meter when distance based.
* **Feedforward `kS`, `kV`, `kA`, `kG`**
  * On the Nova: the slot's motion profile, with cosine gravity for an arm; the Nova only applies them in a motion profile.
  * Conversion: elevator `kV`, `kA` ÷ mechanism rotations per meter.

The Nova only applies a feedforward in a motion profile. So a feedforward without a trapezoidal profile runs on the SystemCore, together with the PID, and YAMS raises an alert saying why. Add [`withTrapezoidalProfile`](../reference/editor/config/motion-profiles.md) to run both on the Nova.

* A feedforward whose gains are all 0 still counts, since live tuning can change them. So does one in `SLOT_1`, which can be switched to later.
* So a Nova swerve drive motor or flywheel with `kS` and `kV`, or an arm with `kG` but no profile, runs on the SystemCore. Tune their PID gains there.
* A velocity trapezoidal profile, an exponential profile or an [LQR controller](lqr-controllers.md) runs on the SystemCore, in YAMS units. The Nova then only receives the voltage the loop asks for.
{% endtab %}

{% tab title="A301" %}
The A301 has no closed loop gains, so nothing is converted. YAMS runs the PID, profiles and feedforward on the SystemCore in YAMS units, per mechanism rotation (or meter), and sends the A301 the voltage the loop asks for.
{% endtab %}
{% endtabs %}

The units are the same on every controller, but [where the loop runs](../reference/editor/config/closed-loop-control.md#where-the-loop-runs) still matters. A loop on the motor controller runs every millisecond, so gains tuned there are not the best gains for a loop on the SystemCore.
