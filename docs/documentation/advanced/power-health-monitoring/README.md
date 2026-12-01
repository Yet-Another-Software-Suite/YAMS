---
description: >-
  Watch the battery voltage, tell a real sag from a one-loop blip, and slow the
  drive smoothly before the robot browns out.
icon: battery-half
---

# Power health monitoring

**The idea:** watch the battery while the robot runs, and ease off the drive as the voltage sags, before it falls far enough to brown out.

Current limits on each motor controller are your first defense against brownouts (see [How do I limit power consumption?](../../how-to-motor-controllers-and-sensors/limiting-power-consumption.md)). Even with good limits, an old battery, or the drive, intake and shooter all pulling hard at once, can still drag the battery voltage low enough for the SystemCore to brown out: it turns the motor outputs off until the voltage recovers, and the robot stops in the middle of a match.

This page explains the idea, and which WPILib call does each part. The [`power_health_monitoring` example](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/power_health_monitoring) in the YAMS repository puts it together, in Java with Commands v2 and [Commands v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/power_health_monitoring): a swerve robot with a `PowerHealthMonitor` class that watches the battery and scales the drive down as it sags. [The power health monitoring example](the-example.md) shows which file does what. YAMS itself does not include a power monitor, because every robot draws power differently.

## Words this page uses

* **Brownout:** the battery voltage falling so low that the SystemCore turns the motor outputs off to keep itself running. The robot stops until the voltage recovers.
* **Hysteresis:** using one voltage to turn a warning on and a slightly higher one to turn it off, so a voltage that bounces around one number cannot flicker the warning. [Why a simple voltage check is not enough](#why-a-simple-voltage-check-is-not-enough) shows why it matters.
* **Debounce:** waiting until a condition has lasted a set time, such as 0.25 seconds, before acting on it, so a dip that lasts one loop changes nothing.
* **State of charge (SoC):** how full the battery is, from 1 (full) to 0 (empty).
* **Supply current and stator current:** supply current is what a motor controller draws from the battery. Stator current is what flows through the motor's windings, which is higher than the supply current at low speed. The battery voltage sags with the supply current.
* **Throttle scale:** a number from 1.0 down to a minimum, such as 0.35, that the drive multiplies its speeds by. At 1.0 the drive is at full speed.

## Read these first

| Source | Read it for |
| --- | --- |
| WPILib's [Brownouts and Understanding Current Draw](https://docs.wpilib.org/en/stable/docs/software/roborio-info/roborio-brownouts.html) | What a brownout is, and where the current goes. It was written for the older robot controller, so its voltages may differ from the SystemCore's. |
| CTRE's [Improving performance with current limits](https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html) | Why supply and stator current limits keep the battery voltage up. |
| [How do I enable battery discharge simulation?](../../how-to-simulation-and-logging/how-do-i-enable-battery-discharge-simulation.md) | Making the simulated battery run down, so you can watch the monitor react without a robot. |

## Why a simple voltage check is not enough

The obvious version is one line: `if (voltage < 10.5) { slowDown(); }`. On a real robot it goes wrong in three ways:

* **A bad reading looks like a brownout.** If a read briefly returns `NaN` (not a number) and the code treats it as 0 V, the robot slams its drive to the slowest speed for no reason. A bad reading should be skipped, and the last good one kept.
* **The voltage bounces.** Under load, the battery voltage jumps up and down by a few tenths of a volt every loop. A check that turns on below 10.5 V and off above it flickers on and off, and a voltage hovering near the brownout point counts dozens of brownouts in one second.
* **Not every robot or battery is the same.** You can change the voltage the SystemCore browns out at with `RobotController.setBrownoutVoltages(...)`, and a practice battery may start the match half empty. Both belong in your configuration, not in the code.

The example fixes the bouncing with **hysteresis**: the voltage that turns a warning on is lower than the voltage that turns it off again. Electronics calls this a Schmitt trigger. Between the two voltages, nothing changes, so a voltage that bounces around one threshold cannot flicker.

<figure><img src="../../.gitbook/assets/power-health-hysteresis-throttle.png" alt="Two graphs over ten seconds. Left: the battery voltage steps down from 12.4 V to about 6.5 V and recovers. A short spike to 10.65 V stays inside the shaded warning band, and the dips around 6.75 V count as one brownout. Right: the drive throttle steps down from 1.0 to 0.35 as the voltage falls, while the power state climbs from NOMINAL through WARNING and EMERGENCY to BROWNOUT and back."><figcaption><p>Left: a short spike to 10.65 V stays inside the warning band (10.5 to 10.8 V), so the warning stays on, and the voltage bouncing around 6.75 V counts as one brownout, not several. Right: the throttle goes from 1.00 down to 0.35 as the voltage sags.</p></figcaption></figure>

## How the monitor works

Each row is one part of the idea, and how `PowerHealthMonitor` in the example does it.

| Part | In the example |
| --- | --- |
| Skipping bad readings | A timestamp or voltage that is not a finite number (`!Double.isFinite(...)`) is ignored, and the monitor keeps its last good state. |
| Warning and emergency, only after the voltage stays low | A timer counts while the voltage is below the threshold, pauses inside the hysteresis band, and resets only once the voltage climbs above the threshold plus the hysteresis. The state changes once the timer passes its debounce time (0.25 s for the warning, 0.15 s for the emergency). |
| Counting each brownout once | At or below the brownout voltage, the monitor marks a brownout and adds one to the count. It ends the brownout only above the brownout voltage plus the hysteresis. |
| Your own brownout voltage | `brownoutRailVoltage` in `PowerHealthMonitor.Config`, set to match the brownout voltage (the first argument) you pass to `RobotController.setBrownoutVoltages(...)`. |
| How full the battery is | The state of charge. The monitor adds up the current drawn over time (`current * dt / 3600` amp-hours each loop, called coulomb counting) and subtracts it from `initialStateOfCharge`, against `batteryCapacityAmpHours`. |
| Slowing the drive smoothly | A throttle scale from 1.0 at `throttleStartVoltage` (11.0 V) down to `minThrottleScale` (0.35) at `throttleFloorVoltage` (9.0 V), in a straight line. The drive multiplies its speeds by it. |

{% hint style="info" %}
**Testing in simulation:** turn on battery discharge in YAMS with [`BatterySim.enableDischarge(...)`](https://yams.yassrobotics.com/api-reference/java-reference/sensor/battery-sim#discharge-simulation) (see [How do I enable battery discharge simulation?](../../how-to-simulation-and-logging/how-do-i-enable-battery-discharge-simulation.md)) so long runs drain the simulated battery. The example does this in its `Robot` constructor.
{% endhint %}

## WPILib building blocks

| Call | Why it matters here |
| --- | --- |
| `RobotController.getMeasureBatteryVoltage()` | The battery voltage, as a `Voltage`. |
| `RobotController.setBrownoutVoltages(...)` | Sets the voltage the SystemCore browns out at, and the voltage it recovers at. The monitor's brownout voltage should match the first one. |
| `Timer.getTimestamp()` | The time in seconds, used to measure how long the voltage has been low. It replaces `Timer.getFPGATimestamp()`, which WPILib 2027 removed. |
| `Voltage`, `Current` and `Time` from `org.wpilib.units.measure` | The units `PowerHealthMonitor.update(...)` takes, so a value in the wrong unit does not compile. |
