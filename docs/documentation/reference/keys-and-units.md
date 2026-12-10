---
icon: table-list
---

# Live tuning keys and units

This page lists where every live tuning value is published, which units it uses, and which value to watch when you change it. To learn how to start live tuning and the order to tune in, see [Live tuning](../how-to-tuning/live-tuning/).

## NetworkTables keys

Everything on this page is named by its NetworkTables key, which is what you see in AdvantageScope and Elastic.

| What                      | Where it is published                                                                                         |
| ------------------------- | ------------------------------------------------------------------------------------------------------------- |
| Values you type           | `NT:/Tuning/<Mechanism>/<Motor>/<key>`                                                                        |
| Values you watch          | `NT:/Mechanisms/<Mechanism>/<Motor>/<key>`                                                                    |
| The `Live Tuning` command | `NT:/Tuning/<Subsystem>/Live Tuning` (Commands v2) or `NT:/Tuning/<Mechanism name>/Live Tuning` (Commands v3) |

`<Mechanism>` and `<Motor>` are the names given to [`withTelemetry(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-subsystem-mechanism-and-telemetry) on the mechanism config and on the [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config). A motor controller used without a mechanism class has no `<Mechanism>` level.

The `Live Tuning` command is named differently. In Commands v2 it uses the subsystem's [`getName()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller#telemetry), which is the class name unless you change it. In Commands v3 it uses the Commands v3 `Mechanism`'s [`getName()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller#telemetry).

For example, the `ArmSubsystem` from the [Arm tutorial](../tutorials/arm/), whose mechanism is named [`Arm`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm) and whose motor is named `ArmMotor`:

* You start the command at `NT:/Tuning/ArmSubsystem/Live Tuning`.
* You type kP into `NT:/Tuning/Arm/ArmMotor/closedloop/feedback/kP`.
* You watch the arm at `NT:/Mechanisms/Arm/ArmMotor/mechanism/position`.

{% hint style="info" %}
Some keys exist in both tables. `closedloop/setpoint/position` under `NT:/Tuning` is the setpoint you type. Under `NT:/Mechanisms` it is the setpoint the controller is using right now.
{% endhint %}

### The position and velocity to watch

Which keys hold the position and velocity depends on the mechanism.

| Mechanism                                                      | Position               | Velocity               | Units            |
| -------------------------------------------------------------- | ---------------------- | ---------------------- | ---------------- |
| Rotational: arms, pivots, turrets, flywheels                   | `mechanism/position`   | `mechanism/velocity`   | Rotations, rot/s |
| Linear: elevators, and anything with a mechanism circumference | `measurement/position` | `measurement/velocity` | Meters, m/s      |

The keys below are written as `mechanism/position` and `mechanism/velocity`. On a linear mechanism, read them as `measurement/position` and `measurement/velocity`.

## Units: what you type and what you read

Tunable fields and read-only fields do not use the same units.

<figure><img src="../.gitbook/assets/live-tuning-units.png" alt="For a flywheel you type 3000 RPM into closedloop/setpoint/velocity and read 50 rotations per second at mechanism/velocity. For an arm you type 30 degrees into mechanism/limit/upper and read 0.0833 rotations at mechanism/position."><figcaption><p>The value you type is in the tunable unit, not the unit of the read-only field next to it.</p></figcaption></figure>

| Quantity                                                             | You type (tunable fields)     | You read (read-only fields)   |
| -------------------------------------------------------------------- | ----------------------------- | ----------------------------- |
| Angular position                                                     | **Degrees**                   | **Rotations**                 |
| Angular velocity                                                     | **RPM**                       | **Rotations per second**      |
| Angular acceleration                                                 | **RPM per second**            | **Rotations per second²**     |
| Linear position, velocity, acceleration (linear closed loop control) | **Meters**, **m/s**, **m/s²** | **Meters**, **m/s**, **m/s²** |
| Voltage, current                                                     | **Volts**, **Amps**           | **Volts**, **Amps**           |
| Temperature                                                          | Not tunable                   | **Fahrenheit**                |

### See both in the same units with AdvantageScope

AdvantageScope can convert any read-only field for display, without changing the data or your robot code.

1. Drag the telemetry field, for example `NT:/Mechanisms/Arm/ArmMotor/mechanism/position`, into a Line Graph.
2. Right-click the field in the graph legend and choose **Convert Units…**
3. Pick the target unit: Rotations to Degrees, rot/s to RPM, Meters to Inches, and so on.

Now the graph shows degrees and RPM, the same units the tunable fields expect. When the graph shows 180°, you type `180`.

{% hint style="success" %}
**Recommended setup for a tuning session**

* Convert `mechanism/position` and `closedloop/setpoint/position` to degrees. On a linear mechanism, convert `measurement/position` to inches if you prefer.
* Convert `mechanism/velocity` to RPM (or deg/s).
* Graph `closedloop/setpoint/position` and `mechanism/position` together. YAMS has no closed loop error field: the error is the gap between the two lines.
* Keep the graphs visible next to the tunable fields.
{% endhint %}

## What to tune and what to watch

Each tunable value has a read-only value that shows whether your change worked. See [What to tune and what to watch](../how-to-tuning/live-tuning/what-to-tune-and-watch.md).

## Gain units

<details>

<summary>PID gains</summary>

| Gain | Unit      | Meaning                                                          |
| ---- | --------- | ---------------------------------------------------------------- |
| `kP` | V/rot     | Volts per rotation of position error. Linear mechanisms: V/m.    |
| `kI` | V/(rot·s) | Volts per accumulated position error over time. Linear: V/(m·s). |
| `kD` | V/(rot/s) | Volts per unit of velocity error. Linear: V/(m/s).               |

For position control the error is in rotations of the mechanism (or meters with linear closed loop control). For velocity control it is in rotations per second (or meters per second).

**What a kP means in practice.** A rotation is 360 degrees. So a kP of `50` on an arm is 50 V per rotation, or about 0.14 V for every degree of error. With the arm 10 degrees from its setpoint, kP asks for about 1.4 V. Divide by 360 to turn any kP into volts per degree.

</details>

<details>

<summary>Feedforward gains</summary>

| Gain | SimpleMotorFeedforward (flywheels) | ArmFeedforward (arms, pivots)                        | ElevatorFeedforward (elevators) |
| ---- | ---------------------------------- | ---------------------------------------------------- | ------------------------------- |
| `kS` | V, static friction                 | V, static friction                                   | V, static friction              |
| `kG` | Not used                           | V, holds the arm level; applied as `kG * cos(angle)` | V, constant against gravity     |
| `kV` | V/(rot/s)                          | V/(rot/s)                                            | V/(m/s)                         |
| `kA` | V/(rot/s²)                         | V/(rot/s²)                                           | V/(m/s²)                        |

In YAMS, `ArmFeedforward` uses rotations for kV and kA, like the other feedforward types.

</details>

<details>

<summary>LQR values</summary>

| Field, under `closedloop/lqr/`                         | Flywheel | Arm      | Elevator |
| ------------------------------------------------------ | -------- | -------- | -------- |
| `qelms/position`, `model/position`, `encoder/position` | Not used | Degrees  | Meters   |
| `qelms/velocity`, `model/velocity`                     | RPM      | RPM      | m/s      |
| `encoder/velocity`                                     | RPM      | Not used | Not used |
| `relms`, `maxVoltage`                                  | Volts    | Volts    | Volts    |

In code, [`LQRConfig`](https://yams.yassrobotics.com/api-reference/java-reference/math/lqr-config) keeps these in radians, rad/s, meters and m/s. YAMS converts them for the dashboard.

</details>

<details>

<summary>Motion profile settings in code</summary>

| Profile     | Setting          | Unit in code                                                  |
| ----------- | ---------------- | ------------------------------------------------------------- |
| Trapezoidal | Max velocity     | Any WPILib angular velocity (or linear velocity) unit         |
| Trapezoidal | Max acceleration | Any WPILib angular acceleration (or linear acceleration) unit |
| Exponential | Max input        | Volts                                                         |
| Exponential | kV, kA           | V/(rot/s), V/(rot/s²)                                         |

On the dashboard, the trapezoidal values are typed in RPM and RPM per second, as in the Motion profile tab above.

</details>

Next: go back to [Live tuning](../how-to-tuning/live-tuning/) and follow the [Tuning order](../how-to-tuning/live-tuning/#tuning-order) for your mechanism.

## Units of each key

### Read-only and tunable keys

Read-only keys are under `NT:/Mechanisms`. Keys marked **tunable** also have an editable copy under `NT:/Tuning`, typed in different units, shown under "Tunable copy".

* **`mechanism/position`**
  * Unit (read): Rotations (rot)
  * Description: Position of the mechanism output shaft.
  * Tunable copy under `NT:/Tuning`: No.
* **`mechanism/velocity`**
  * Unit (read): Rotations per second (rot/s)
  * Description: Velocity of the mechanism output shaft.
  * Tunable copy under `NT:/Tuning`: No.
* **`rotor/position`**
  * Unit (read): Rotations (rot)
  * Description: Position of the motor rotor, before gearing.
  * Tunable copy under `NT:/Tuning`: No.
* **`rotor/velocity`**
  * Unit (read): Rotations per second (rot/s)
  * Description: Velocity of the motor rotor.
  * Tunable copy under `NT:/Tuning`: No.
* **`rotor/gearRatio`**
  * Unit (read): None.
  * Description: Rotor rotations per mechanism rotation, the gear ratio YAMS converts with: 60 for a 60:1 arm. Divide a `rotor/` value by it to get the mechanism's.
  * Tunable copy under `NT:/Tuning`: No.
* **`closedloop/setpoint/position`**
  * Unit (read): Rotations, or meters for linear mechanisms.
  * Description: Closed loop position target.
  * Tunable copy under `NT:/Tuning`: **Tunable**, typed in degrees (or meters)
* **`closedloop/setpoint/velocity`**
  * Unit (read): rot/s, or m/s.
  * Description: Closed loop velocity target.
  * Tunable copy under `NT:/Tuning`: **Tunable**, typed in RPM (or m/s)
* **`mechanism/limit/lower`, `mechanism/limit/upper`**
  * Unit (read): Not published.
  * Description: Soft limits.
  * Tunable copy under `NT:/Tuning`: **Tunable only**, typed in degrees.
* **`closedloop/feedback/*`, `closedloop/feedforward/*`**
  * Unit (read): See [Gain units](keys-and-units.md#gain-units)
  * Description: Gains.
  * Tunable copy under `NT:/Tuning`: **Tunable only**
* **`motor/outputVoltage`**
  * Unit (read): Volts (V)
  * Description: Voltage being applied to the motor.
  * Tunable copy under `NT:/Tuning`: No.
* **`closedloop/period`**
  * Unit (read): Seconds (s)
  * Description: How often the closed loop runs: 1 ms on the motor controller, or the closed loop control period on the SystemCore.
  * Tunable copy under `NT:/Tuning`: No.
* **`current/supply`**
  * Unit (read): Amps (A)
  * Description: Current drawn from the battery.
  * Tunable copy under `NT:/Tuning`: No (`current/limit/supply` is tunable)
* **`current/stator`**
  * Unit (read): Amps (A)
  * Description: Current through the motor windings, which sets its torque.
  * Tunable copy under `NT:/Tuning`: No (`current/limit/stator` is tunable)
* **`motor/temperature`**
  * Unit (read): Fahrenheit (°F)
  * Description: Motor temperature.
  * Tunable copy under `NT:/Tuning`: No.

### LQR keys

A motor controller configured with an [LQR](../understanding/lqr-controllers.md) publishes its values at `HIGH`, in place of kP, kI and kD, and only the ones its type uses. They are **tunable only**, under `NT:/Tuning`, and use the same units as the tunable setpoints.

| NetworkTables key                                                | Unit                                               | Description                                                |
| ---------------------------------------------------------------- | -------------------------------------------------- | ---------------------------------------------------------- |
| `closedloop/lqr/qelms/position`                                  | Degrees, or meters for an elevator                 | Position error tolerance. Arm and elevator only            |
| `closedloop/lqr/qelms/velocity`                                  | RPM, or m/s for an elevator                        | Velocity error tolerance                                   |
| `closedloop/lqr/relms`                                           | Volts (V)                                          | Control effort tolerance                                   |
| `closedloop/lqr/model/position`, `closedloop/lqr/model/velocity` | Degrees and RPM, or meters and m/s for an elevator | Model standard deviations. Position: arm and elevator only |
| `closedloop/lqr/encoder/position`                                | Degrees, or meters for an elevator                 | Encoder standard deviation. Arm and elevator only          |
| `closedloop/lqr/encoder/velocity`                                | RPM                                                | Encoder standard deviation. Flywheel only                  |
| `closedloop/lqr/maxVoltage`                                      | Volts (V)                                          | Most voltage the LQR outputs                               |

### ADRC keys

A motor controller configured with an [ADRC](../understanding/adrc-controllers/) publishes its values at `HIGH`, in place of kP, kI and kD. The first three are also **tunable** under `NT:/Tuning`; the rest are read-only, under `NT:/Mechanisms`. The applied voltage is `motor/outputVoltage`.

| NetworkTables key                   | Unit                                                                 | Description                                                      | Tunable copy under `NT:/Tuning` |
| ----------------------------------- | -------------------------------------------------------------------- | ---------------------------------------------------------------- | ------------------------------- |
| `closedloop/adrc/b0`                | Mechanism rotations, or meters for an elevator, per s or s² per volt | How strongly a volt moves the mechanism                          | **Tunable**                     |
| `closedloop/adrc/settlingTime`      | Seconds (s)                                                          | How quickly it reaches a setpoint                                | **Tunable**                     |
| `closedloop/adrc/bandwidthScale`    | None                                                                 | Scales both bandwidths                                           | **Tunable**                     |
| `closedloop/adrc/disturbance`       | The loop's units per s or s², like `b0`                              | The total disturbance the observer estimates                     | No                              |
| `closedloop/adrc/bandwidth`         | Radians per second (rad/s)                                           | The feedback's bandwidth                                         | No                              |
| `closedloop/adrc/observerBandwidth` | Radians per second (rad/s)                                           | The observer's bandwidth, 4 × the bandwidth                      | No                              |
| `closedloop/adrc/systemOrder`       | None                                                                 | The order it runs: 1 or 2 for a position loop, chosen at startup | No                              |

### Linear mechanism keys

When a mechanism has a circumference (from `.withMechanismCircumference()`, or one of the `.withWheelDiameter()`, `.withWheelRadius()` or `.withDrumRadius()` helpers), the linear keys are published too:

| NetworkTables key                                    | Unit                    | Description                                                       |
| ---------------------------------------------------- | ----------------------- | ----------------------------------------------------------------- |
| `measurement/position`                               | Meters (m)              | Linear position of the mechanism                                  |
| `measurement/circumference`                          | Meters (m)              | Meters the mechanism moves per mechanism rotation                 |
| `measurement/velocity`                               | Meters per second (m/s) | Linear velocity of the mechanism                                  |
| `measurement/limit/lower`, `measurement/limit/upper` | Meters (m)              | Soft limits in linear units. **Tunable only**, under `NT:/Tuning` |

Linear units are calculated from rotational units using your configured circumference: `linear = rotational × circumference`.
