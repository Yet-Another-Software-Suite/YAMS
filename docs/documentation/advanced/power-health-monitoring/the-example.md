---
description: >-
  The power_health_monitoring example robot in the YAMS repository: how to run
  it, which file does each part of the idea, and how to make it yours.
icon: code
---

# The power health monitoring example

The [`power_health_monitoring` example](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/power_health_monitoring) is a swerve robot that watches its battery. Every loop:

1. It gives the battery voltage, and the total current of the swerve drive's eight motors, to a `PowerHealthMonitor`.
2. It multiplies the driver's stick speeds by the monitor's throttle scale.

So the robot slows down smoothly as the battery sags.

[Power health monitoring](./) explains the idea and the words this page uses. This page connects it to the code: how to run it, what each file does, and where each part of the idea lives.

**It builds on:** the [Swerve Drive](../../tutorials/swerve-drive/) tutorial, whose drive it reuses, and [How do I enable battery discharge simulation?](../../how-to-simulation-and-logging/how-do-i-enable-battery-discharge-simulation.md)

{% hint style="info" %}
The voltages, the debounce times and the battery numbers are placeholders, and the robot has only run in simulation. Set them for your robot as in [Tune it for your robot](#tune-it-for-your-robot). The example is in Java only, but `PowerHealthMonitor` uses only WPILib units, so the same approach works in C++.
{% endhint %}

## Run it first

{% stepper %}
{% step %}
### Generate and open the project

In the YAMS repository, generate the project from `examples`: `make power_health_monitoring` for Commands v2, or `make commands3-power_health_monitoring` for Commands v3. The [examples README](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples#readme) explains what that does. Open the generated folder, `examples/generated/power_health_monitoring` (or `commands3-power_health_monitoring`), in VS Code, and run **WPILib: Simulate Robot Code**.

**Check it:** the simulation window opens, with no errors in the terminal.
{% endstep %}

{% step %}
### Enable teleop and watch the battery

Connect a controller and enable teleop (for Commands v3, pick the **Power Health Monitoring** op mode). Open AdvantageScope and graph these:

* `NT:/PowerHealth/VoltageVolts`: the battery voltage the monitor last accepted.
* `NT:/PowerHealth/TotalCurrentAmps`: the current the swerve drive's eight motors draw, drive and steering.
* `NT:/PowerHealth/ThrottleScale`: what the drive multiplies its speeds by, from 1.0 down to 0.35.
* `NT:/PowerHealth/State`: `NOMINAL`, `LOW_VOLTAGE_WARNING`, `LOW_VOLTAGE_EMERGENCY` or `BROWNOUT`.
* `NT:/PowerHealth/RemainingSoC` and `NT:/PowerHealth/BrownoutCount`.

**Check it:** before you drive, the state is `NOMINAL` and the throttle scale is 1.0.
{% endstep %}

{% step %}
### Drive hard

Drive back and forth at full speed. The current jumps each time the wheels speed up, and the voltage dips with it. `RemainingSoC` creeps down from 1.0.

**Check it:** the voltage dips while the robot speeds up. A full simulated battery driving only a drivetrain may stay above 11 V, where the throttle stays at 1.0. To see the throttle react, set `THROTTLE_START_VOLTAGE` in `Constants` to `Volts.of(12.5)` for a moment: the throttle scale now drops below 1.0 every time the voltage dips.
{% endstep %}
{% endstepper %}

The simulation shows the monitor following the simulated battery. `PowerHealthMonitorTest` feeds the monitor voltages directly, and checks every state: bad readings, the hysteresis, counting a brownout once, the state of charge and the throttle scale.

## Where each idea is in the code

The file names are the Commands v2 ones. In Commands v3, `SwerveSubsystem` is `SwerveMechanism`, and what `RobotContainer` does is split between `Robot` and `opmodes/teleop/PowerHealthTeleop`.

* **Skipping bad readings, hysteresis, debounce and the throttle scale**
  * Read about it in: [How the monitor works](./#how-the-monitor-works)
  * In the example: `update(Time, Voltage, Current)` in `PowerHealthMonitor`
* **Every voltage, time and battery number**
  * Read about it in: [Tune it for your robot](#tune-it-for-your-robot).
  * In the example: `PowerHealthConstants` in `Constants`, gathered into `MONITOR_CONFIG`
* **A simulated battery that runs down**
  * Read about it in: [How do I enable battery discharge simulation?](../../how-to-simulation-and-logging/how-do-i-enable-battery-discharge-simulation.md)
  * In the example: [`BatterySim.enableDischarge(...)`](../../../api-reference/java-reference/sensor/battery-sim.md#discharge-simulation) in the `Robot` constructor.
* **Adding up the motors' current**
  * Read about it in: [How the monitor works](./#how-the-monitor-works)
  * In the example: `getTotalMotorCurrent()` in `SwerveSubsystem`
* **Updating the monitor every loop, and publishing what it measures**
  * Read about it in: This page, [Run it first](#run-it-first)
  * In the example: `periodic()` in `SwerveSubsystem`
* **Slowing the drive**
  * Read about it in: [How the monitor works](./#how-the-monitor-works)
  * In the example: `driveFieldRelative(...)` in `SwerveSubsystem`
* **Tests for each problem a simple check has**
  * Read about it in: [Why a simple voltage check is not enough](./#why-a-simple-voltage-check-is-not-enough)
  * In the example: `PowerHealthMonitorTest`, with a fuzz test that feeds random voltages and currents from a fixed seed. `PowerHealthMonitoringTest` runs the whole robot in simulation.

## The monitor's update

`PowerHealthMonitor` is the same file in both examples. This is the heart of its `update` method: skip bad readings, add up the charge used, then the brownout, emergency and warning checks, each with its hysteresis.

Part of `update` in `PowerHealthMonitor.java`. Click an ⓘ for what a line does:

<pre class="language-java" data-title="PowerHealthMonitor.java (fragment of update)"><code class="lang-java">double nowSeconds = timestamp.in(Seconds);
double volts = batteryVoltage.in(Volts);
double amps = totalCurrent.in(Amps);

// A timestamp or voltage that is not a number is skipped, so it never looks like a brownout.
if (!Double.isFinite(nowSeconds) || !Double.isFinite(volts)) {
  return currentState;
}

double dtSeconds = hasLastTimestamp ? Math.max(0.0, nowSeconds - lastTimestampSeconds) : 0.0;
lastTimestampSeconds = nowSeconds;
hasLastTimestamp = true;
lastValidVoltageVolts = volts;

if (Double.isFinite(amps)) {
  lastValidCurrentAmps = Math.max(0.0, amps);
  if (dtSeconds &gt; 0.0 &amp;&amp; lastValidCurrentAmps &gt; 0.0) {
    <a data-footnote-ref href="#user-content-fn-1" title="note">consumedAmpHours</a> += lastValidCurrentAmps * (dtSeconds / SECONDS_PER_HOUR);
  }
}

if (volts &lt;= brownoutRailVolts) {
  if (!inBrownout) {
    inBrownout = true;
    brownoutCount++;
  }
} else if (volts &gt;= brownoutRailVolts + hysteresisVolts) {
  inBrownout = false;
}

if (volts &lt; emergencyVolts) {
  emergencyTimerSeconds += dtSeconds;
  if (emergencyTimerSeconds <a data-footnote-ref href="#user-content-fn-2" title="note">&gt;= emergencyDebounceSeconds</a>) {
    emergencyActive = true;
  }
} else if (<a data-footnote-ref href="#user-content-fn-3" title="note">volts &gt;= emergencyVolts + hysteresisVolts</a>) {
  emergencyTimerSeconds = 0.0;
  emergencyActive = false;
}

// The warning works the same way as the emergency, with its own voltage and debounce.

throttleScale = computeThrottleScale(volts);
currentState = resolveState();
return currentState;
</code></pre>

## Update the monitor and slow the drive

The drive updates the monitor every loop in `periodic()`, and multiplies the driver's speeds by the throttle scale in its drive command.

{% tabs %}
{% tab title="Java, Commands v2" %}
Part of `SwerveSubsystem.java`:

{% code title="SwerveSubsystem.java (fragment)" %}
```java
public Command driveFieldRelative(
    DoubleSupplier vxNorm, DoubleSupplier vyNorm, DoubleSupplier omegaNorm) {
  return run(
      () -> {
        double scale = powerMonitor.getThrottleScale();
        drive.setFieldRelativeChassisSpeeds(
            new ChassisVelocities(
                vxNorm.getAsDouble() * MAX_LINEAR_MPS * scale,
                vyNorm.getAsDouble() * MAX_LINEAR_MPS * scale,
                omegaNorm.getAsDouble() * MAX_OMEGA_RAD_PER_SEC * scale));
      });
}

@Override
public void periodic() {
  drive.updateTelemetry();
  Current totalCurrent = getTotalMotorCurrent();
  powerMonitor.update(
      Seconds.of(Timer.getTimestamp()),
      RobotController.getMeasureBatteryVoltage(),
      totalCurrent);

  voltagePub.set(powerMonitor.getLastValidVoltage().in(Volts));
  currentPub.set(totalCurrent.in(Amps));
  throttleScalePub.set(powerMonitor.getThrottleScale());
  socPub.set(powerMonitor.getRemainingStateOfCharge());
  brownoutCountPub.set(powerMonitor.getBrownoutCount());
  statePub.set(powerMonitor.getState().name());
}
```
{% endcode %}
{% endtab %}

{% tab title="Java, Commands v3" %}
Part of `SwerveMechanism.java`:

{% code title="SwerveMechanism.java (fragment)" %}
```java
public Command driveFieldRelative(
    DoubleSupplier vxNorm, DoubleSupplier vyNorm, DoubleSupplier omegaNorm) {
  return run(
          coroutine -> {
            while (true) {
              double scale = powerMonitor.getThrottleScale();
              drive.setFieldRelativeChassisSpeeds(
                  new ChassisVelocities(
                      vxNorm.getAsDouble() * MAX_LINEAR_MPS * scale,
                      vyNorm.getAsDouble() * MAX_LINEAR_MPS * scale,
                      omegaNorm.getAsDouble() * MAX_OMEGA_RAD_PER_SEC * scale));
              coroutine.yield();
            }
          })
      .named("Drive with Power Health Throttle");
}
```
{% endcode %}

`periodic()` is the same as in Commands v2. `Robot.robotPeriodic()` calls it, because a Commands v3 mechanism has no `periodic()` of its own that the scheduler runs.
{% endtab %}
{% endtabs %}

## Tune it for your robot

Every number in `PowerHealthConstants` stands in for your robot. Do this on the real robot, with room to drive, and graph the `PowerHealth` values from [Enable teleop and watch the battery](#enable-teleop-and-watch-the-battery) in AdvantageScope.

The example adds up the current of only the swerve drive's eight motors. To count the whole robot, add your other mechanisms' motors to the total, or use the power distribution board's total, as in [If it did not work](#if-it-did-not-work).

{% stepper %}
{% step %}
### Match the brownout voltage

Set `BROWNOUT_RAIL_VOLTAGE` to the brownout voltage, the first argument, that you pass to `RobotController.setBrownoutVoltages(...)`. If you never call it, leave the example's 6.75 V.

**Check it:** the robot starts without an error, and `PowerHealth/State` reads `NOMINAL` with the robot disabled on a charged battery.
{% endstep %}

{% step %}
### Record a hard run on a fresh battery

With a freshly charged battery, drive as hard as you would in a match for a minute or two, running your other mechanisms too. Note the lowest `PowerHealth/VoltageVolts` you saw. Set `THROTTLE_START_VOLTAGE` a little below it, so normal driving never slows the robot, and keep it above `THROTTLE_FLOOR_VOLTAGE`, or creating the `Config` throws an error.

**Check it:** drive the same way again on a fresh battery, and `PowerHealth/ThrottleScale` stays at 1.0.
{% endstep %}

{% step %}
### Set the warning and the emergency

`WARNING_VOLTAGE` (10.5 V in the example) and `EMERGENCY_VOLTAGE` (9.5 V) only change `PowerHealth/State`. Your code can use it to warn the driver, or to turn off a mechanism that is not needed. Keep the warning between the lowest voltage from the hard run and the emergency voltage. If the state flickers between two values, raise `HYSTERESIS_VOLTAGE` (0.30 V) a little.

**Check it:** on a well used practice battery, hard driving moves `PowerHealth/State` to `LOW_VOLTAGE_WARNING`, and it does not flicker back and forth.
{% endstep %}

{% step %}
### Choose the slowest the drive goes

`MIN_THROTTLE_SCALE` of `0.35` keeps the robot drivable in a deep sag. Lower it only if other mechanisms matter more than drive speed when the battery is low, such as a climb at the end of the match.

**Check it:** on the practice battery, the robot slows as the voltage sags, and the driver can still steer it.
{% endstep %}

{% step %}
### Set the battery numbers

`BATTERY_CAPACITY_AH` (18 amp-hours, a typical FRC battery) is your battery's rated capacity. Keep `INITIAL_STATE_OF_CHARGE` at `1.0` for a freshly charged match battery, or lower it (for example `0.80`) when you test on a practice battery that is partly used.

**Check it:** after a match length of driving, `PowerHealth/RemainingSoC` has fallen a little below where it started, not all the way to 0.
{% endstep %}
{% endstepper %}

## If it did not work

* **The voltage never drops in simulation.** Check that [`BatterySim.enableDischarge(...)`](../../../api-reference/java-reference/sensor/battery-sim.md#discharge-simulation) runs in the `Robot` constructor. Check that the drive's simulation runs too: [`drive.simIterate()`](../../../api-reference/java-reference/swerve/swerve-drive.md#lifecycle) in `simulationPeriodic()`, or in Commands v3, the `Notifier` that `simulationInit()` starts.
* **The state of charge falls faster than the battery really drains, on SPARK MAX or SPARK Flex.** SPARKs don't report supply current ([`getSupplyCurrent()`](../../../api-reference/java-reference/motor-controllers/smart-motor-controller.md#electrical) is empty). So the example uses the stator current, which is higher than the battery's current at low speed. For a true count on a real robot, give the monitor the power distribution board's total instead: `Amps.of(powerDistribution.getTotalCurrent())`.
* **The robot feels slow on a fresh battery.** The throttle starts dropping below `THROTTLE_START_VOLTAGE` (11.0 V). If your battery sags below that during normal hard driving, lower it as in [Record a hard run on a fresh battery](#record-a-hard-run-on-a-fresh-battery).
* **Something else.** See [Troubleshooting](../../tutorials/troubleshooting.md).

[^1]: The charge used so far: current times time.

    **Units:** amp-hours

    Measured against `BATTERY_CAPACITY_AH`, it sets the remaining state of charge.

[^2]: The voltage has to stay low for the whole debounce before the emergency starts.

    A short dip while the motors start up doesn't count.

[^3]: Between `emergencyVolts` and `emergencyVolts + hysteresisVolts`, neither branch runs: the timer pauses and the state stays as it was.

    That's the hysteresis band from [Why a simple voltage check is not enough](./#why-a-simple-voltage-check-is-not-enough).
