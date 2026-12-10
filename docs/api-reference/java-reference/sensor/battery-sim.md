# BatterySim

**Package:** `yams.core.motorcontrollers.simulation`\
**Javadoc:** [`BatterySim`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html)

[`BatterySim`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html) simulates one shared robot battery.

1. Every simulated [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) registers its own current draw here every loop. That's through its [`ArmSimSupplier`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/ArmSimSupplier.html), [`ElevatorSimSupplier`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/ElevatorSimSupplier.html) or [`DCMotorSimSupplier`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/DCMotorSimSupplier.html), or straight from [`SparkWrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/local/SparkWrapper.html), [`NovaWrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/local/NovaWrapper.html), [`A301Wrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/local/A301Wrapper.html), [`TalonFXWrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/remote/TalonFXWrapper.html) or [`TalonFXSWrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/remote/TalonFXSWrapper.html).
2. `BatterySim` combines every mechanism's draw into one loaded voltage.
3. The sim suppliers write it to the simulated SystemCore input voltage (WPILib's `RoboRioSim.setVInVoltage(...)`).

So the voltage sag reflects the whole robot's load, not just one mechanism alone.

{% hint style="info" %}
This class is entirely static and requires no setup for basic voltage sag under combined load; every built-in sim supplier and hardware wrapper registers with it automatically.
{% endhint %}

{% hint style="info" %}
The current draw registered here comes directly out of each mechanism's physics simulation, which derives current from the torque needed to produce a given acceleration. An unrealistic moment of inertia understates that current, and therefore the voltage sag [`BatterySim`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html) computes. Set a real MOI through [`SmartMotorControllerConfig.withMomentOfInertia(...)`](../motor-controllers/smart-motor-controller-config.md) for more realistic results.
{% endhint %}

By default, before [`enableDischarge(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#enableDischarge%28double,org.wpilib.units.measure.Voltage,org.wpilib.units.measure.Resistance%29) is called, [`BatterySim`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html) holds a constant resting voltage of `12V` and internal resistance of `20 mΩ`. That models voltage sag under combined load, but not a battery weakening over a match.

## Voltage calculation

* **[`calculateVoltage(UUID id, double current)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#calculateVoltage%28java.util.UUID,double%29)** (returns `double`): Registers `current` (amps) under `id` and returns the resulting loaded battery voltage across every registered id.
* **[`calculateVoltage(UUID id, Current current)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#calculateVoltage%28java.util.UUID,org.wpilib.units.measure.Current%29)** (returns `double`): `Current`-typed overload of the previous method.

`id` should be a stable identity for the calling mechanism; YAMS uses each [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html)'s `m_batterySimUUID` field internally, generated once per controller instance.

## Manage registered draws

* **[`removeCurrent(UUID id)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#removeCurrent%28java.util.UUID%29)**: Stops counting `id`'s draw toward the shared load. [`SmartMotorController.close()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#close%28%29) calls this automatically.
* **[`reset()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#reset%28%29)**: Clears every registered draw and resets discharge simulation to a fresh, fully-charged, disabled state. Useful between unit tests.

## Discharge simulation

Turn on discharge modeling to add state-of-charge tracking on top of the constant voltage and resistance:

* Current draw is added up into amp-hours used over time, derated by discharge rate. See [Capacity Derating](battery-sim.md#capacity-derating).
* The resting voltage droops along a lookup table: flat through most of the charge, sagging quickly near empty. See [Custom Discharge Curves](battery-sim.md#custom-discharge-curves).
* The internal resistance rises as the battery empties.

| Method                                                                                          | Returns  | Description                                                                                        |
| ----------------------------------------------------------------------------------------------- | -------- | -------------------------------------------------------------------------------------------------- |
| [`enableDischarge(double batteryCapacityAmpHours, Voltage nomVoltage, Resistance nomResistance)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#enableDischarge%28double,org.wpilib.units.measure.Voltage,org.wpilib.units.measure.Resistance%29) | `void`   | Enables discharge modeling with the given capacity and nominal (fully-charged) voltage/resistance. |
| [`disableDischarge()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#disableDischarge%28%29)                                                                            | `void`   | Disables discharge modeling; reverts to a constant nominal voltage/resistance.                     |
| [`resetDischarge()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#resetDischarge%28%29)                                                                              | `void`   | Resets the simulated battery back to a full charge and clears the discharge-integration timestamp. |
| [`getStateOfCharge()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#getStateOfCharge%28%29)                                                                            | `double` | Current state of charge, from `0` (empty) to `1` (full).                                           |

{% hint style="warning" %}
Discharge simulation only affects [`calculateVoltage(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#calculateVoltage%28java.util.UUID,org.wpilib.units.measure.Current%29). It has no effect on a real robot, where `RobotController.getBatteryVoltage()` reflects actual hardware.
{% endhint %}

## Custom discharge curves

[`enableDischarge(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#enableDischarge%28double,org.wpilib.units.measure.Voltage,org.wpilib.units.measure.Resistance%29) sags voltage along a built-in curve that models a typical FRC sealed lead-acid battery: roughly flat through most of the charge, then dropping off quickly near depletion. Not every battery behaves that way. Call [`replaceSOCInterpolation(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#replaceSOCInterpolation%28org.wpilib.math.interpolation.InterpolatingDoubleTreeMap%29) **before** [`enableDischarge(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#enableDischarge%28double,org.wpilib.units.measure.Voltage,org.wpilib.units.measure.Resistance%29) to swap in a curve that matches the battery you're actually trying to model.

| Method                                                             | Returns | Description                                                                                      |
| ------------------------------------------------------------------ | ------- | ------------------------------------------------------------------------------------------------ |
| [`replaceSOCInterpolation(InterpolatingDoubleTreeMap socToVoltage)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#replaceSOCInterpolation%28org.wpilib.math.interpolation.InterpolatingDoubleTreeMap%29) | `void`  | Replaces the state-of-charge `[0, 1]` → open-circuit-voltage table used by discharge simulation. |

Reach for this when:

* **You're modeling a well-used competition battery.** An old battery sags earlier and harder than a fresh one; a flatter, lower curve reproduces that instead of assuming every match starts with a fresh battery.
* **You're using a different chemistry.** Lithium chemistries like LiFePO4 hold a much flatter voltage curve than lead-acid until they're nearly empty, then fall off a cliff: a shape the default curve doesn't capture.
* **You measured a real curve.** If you've put a battery on a load tester and have actual voltage-vs-state-of-charge data, feeding that in directly gives the most accurate brownout predictions for _your_ battery.

For example:

```java
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import yams.core.motorcontrollers.simulation.BatterySim;
import static org.wpilib.units.Units.Volts;
import static org.wpilib.units.Units.MilliOhms;

// Model a well-used competition battery that sags earlier and more severely than a new one.
InterpolatingDoubleTreeMap wornBatteryCurve = new InterpolatingDoubleTreeMap();
wornBatteryCurve.put(0.00, 8.0);
wornBatteryCurve.put(0.05, 9.5);
wornBatteryCurve.put(0.10, 10.5);
wornBatteryCurve.put(0.20, 11.2);
wornBatteryCurve.put(0.40, 11.6);
wornBatteryCurve.put(0.60, 11.9);
wornBatteryCurve.put(0.80, 12.2);
wornBatteryCurve.put(0.90, 12.4);
wornBatteryCurve.put(1.00, 12.6);

BatterySim.replaceSOCInterpolation(wornBatteryCurve);
// Pair with a reduced usable capacity and higher resistance to match a worn battery.
BatterySim.enableDischarge(15.0, Volts.of(12.6), MilliOhms.of(28));
```

{% hint style="info" %}
Keys and values should span the full `[0, 1]` state-of-charge range; `InterpolatingDoubleTreeMap` clamps to the nearest defined endpoint outside that range, so a table missing the low or high end doesn't sag realistically there.
{% endhint %}

## Capacity derating

Sealed lead-acid batteries deliver fewer amp-hours the faster they're drained (the Peukert effect). Lithium batteries stay close to their rated capacity across a wide range of currents.

* A battery rated for 18 Ah at a light 0.9 A might only deliver \~11 Ah at a sustained 54 A, well within normal FRC match currents.
* [`enableDischarge(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#enableDischarge%28double,org.wpilib.units.measure.Voltage,org.wpilib.units.measure.Resistance%29) derates the amp-hours used with a table from discharge current to capacity fraction. So the modeled charge drops faster under heavy, sustained load, instead of assuming the full rated capacity at any current.

| Method                                                                          | Returns | Description                                                                                                 |
| ------------------------------------------------------------------------------- | ------- | ----------------------------------------------------------------------------------------------------------- |
| [`replaceCapacityDerating(InterpolatingDoubleTreeMap currentToCapacityFraction)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#replaceCapacityDerating%28org.wpilib.math.interpolation.InterpolatingDoubleTreeMap%29) | `void`  | Replaces the discharge-current (Amps) → capacity-fraction `[0, 1]` table used to derate amp-hours consumed. |

The default table is averaged from discharge testing across five FRC battery manufacturers, see [Detailed FRC Battery Comparison for 2026](https://www.chiefdelphi.com/t/detailed-frc-battery-comparison-for-2026/508077):

| Discharge Current | Capacity Fraction |
| ----------------- | ----------------- |
| 0.9 A             | 1.000             |
| 18 A              | 0.758             |
| 27 A              | 0.718             |
| 36 A              | 0.679             |
| 45 A              | 0.639             |
| 54 A              | 0.599             |

Reach for [`replaceCapacityDerating(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#replaceCapacityDerating%28org.wpilib.math.interpolation.InterpolatingDoubleTreeMap%29) if you have measured discharge-rate-vs-capacity data for your specific battery rather than the averaged multi-manufacturer defaults. Call it before [`enableDischarge(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#enableDischarge%28double,org.wpilib.units.measure.Voltage,org.wpilib.units.measure.Resistance%29) so discharge simulation uses the new curve from the start.

For example:

```java
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import yams.core.motorcontrollers.simulation.BatterySim;
import static org.wpilib.units.Units.Volts;
import static org.wpilib.units.Units.MilliOhms;

InterpolatingDoubleTreeMap measuredDerating = new InterpolatingDoubleTreeMap();
measuredDerating.put(0.9, 1.000);
measuredDerating.put(20.0, 0.80);
measuredDerating.put(40.0, 0.65);
measuredDerating.put(60.0, 0.55);

BatterySim.replaceCapacityDerating(measuredDerating);
BatterySim.enableDischarge(18.0, Volts.of(12.9), MilliOhms.of(20));
```

{% hint style="info" %}
Discharge currents outside the range you define clamp to the nearest endpoint's fraction instead of extrapolating, the same as [`replaceSOCInterpolation(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html#replaceSOCInterpolation%28org.wpilib.math.interpolation.InterpolatingDoubleTreeMap%29).
{% endhint %}

## Example

A typical use:

```java
import yams.core.motorcontrollers.simulation.BatterySim;
import static org.wpilib.units.Units.Volts;
import static org.wpilib.units.Units.MilliOhms;

public Robot() {
  // Model an 18Ah battery starting at a full 12.9V, 20 mOhm nominal.
  BatterySim.enableDischarge(18.0, Volts.of(12.9), MilliOhms.of(20));
}

@Override
public void utilityInit() {
  // Start every utility (formerly test) mode run from a full charge.
  BatterySim.resetDischarge();
}
```

## Related pages

* [SmartMotorController](../motor-controllers/smart-motor-controller.md)
* [BatterySim (C++)](../../c++-reference/sensor/battery-sim.md)
* [Simulation](../../guides/simulation.md)
