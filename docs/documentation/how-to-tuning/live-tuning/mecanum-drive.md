---
icon: car-side
---

# Tune a mecanum drive

**Goal:** tune the wheel motors on the real robot, lifted on blocks, and then its drive to pose, with the [`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive) tuning command.

[Live tuning](./) explains how live tuning works for any mechanism, and [Mecanum Drive](../../understanding/mecanum-drive.md) explains the drive.

[`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive) has its own tuning command and its own keys. It can tune two things, one at a time:

| Mode          | Turn it on with        | What it does                                                                       |
| ------------- | ---------------------- | ---------------------------------------------------------------------------------- |
| Wheel motors  | `wheels/drive/enabled` | Runs every wheel motor at a velocity you type.                                     |
| Drive to pose | `autoalign/enabled`    | Drives the robot to a pose you type, using the translation and rotation PID gains. |

| What                    | Where it is published           |
| ----------------------- | ------------------------------- |
| Values you type         | `NT:/Tuning/<name>/<key>`       |
| The tuning command      | `NT:/Tuning/<name>/Live Tuning` |
| The robot pose to watch | `NT:/Mechanisms/<name>/pose`    |

`<name>` is the name given to [`MecanumDriveConfig.withTelemetry(name, ...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#telemetry). The keys are published at `TelemetryVerbosity.HIGH`.

Only one mode drives the robot at a time. Drive to pose outranks wheel tuning: turning it on turns wheel tuning back off, in NetworkTables too, so the dashboard shows what is actually running.

{% hint style="warning" %}
The tuning command is only published when both a translation and a rotation controller are set with [`withTranslationController(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#drive-to-pose) and [`withRotationController(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#drive-to-pose). Nothing you type is applied unless the command is running.
{% endhint %}

## Start the tuning command

{% tabs %}
{% tab title="Commands v2" %}
In Elastic, drag `NT:/Tuning/<name>/Live Tuning` onto your dashboard and click its button. In AdvantageScope, turn on tuning mode and set `running` under `NT:/Tuning/<name>/Live Tuning` to `true`. You can also bind it to a controller button.
{% endtab %}

{% tab title="Commands v3" %}
The command is published through `CommandTunable`. Set `NT:/Tuning/<name>/Live Tuning/running` to `true` to start it and `false` to stop it.
{% endtab %}
{% endtabs %}

Starting the command resets the translation and rotation PID controllers. It requires the drive, so it pauses the default drive command while it runs. Stopping it turns every mode off, holds the wheels still with their closed loops, and brings the default drive command back.

## Tune the wheel motors

Tune the wheel motors before drive to pose: drive to pose can only be as good as the wheels under it.

The wheel keys are shared. One value is applied to all four motors, which is what you want when the wheels are built the same.

| You type (`NT:/Tuning/<name>/`)        | Units             | What it is                                                                                                                         |
| -------------------------------------- | ----------------- | ---------------------------------------------------------------------------------------------------------------------------------- |
| `wheels/drive/enabled`                 | Boolean           | Run the wheel motors while `true`.                                                                                                 |
| `wheels/drive/velocity`                | Meters per second | Wheel speed for every wheel.                                                                                                       |
| `wheels/drive/inplace`                 | Boolean           | `false`: every wheel drives forward and the robot drives straight. `true`: each wheel turns the way it does to spin the robot, and the robot spins in place. |
| `wheels/drive/feedback/p`, `i`, `d`    | PID gains         | Wheel motor feedback gains.                                                                                                        |
| `wheels/drive/feedforward/s`, `v`, `a` | Feedforward gains | Wheel motor kS, kV, kA.                                                                                                            |
| `wheels/drive/voltage/enabled`         | Boolean           | Drive the wheel motors at `voltage/setpoint` instead of the velocity. See [Characterize the wheels](mecanum-drive.md#characterize-the-wheels). |
| `wheels/drive/voltage/setpoint`        | Volts             | Voltage for every wheel motor.                                                                                                     |

The gains start at the front left motor's configured values. [Gains from simulation](../../understanding/mecanum-drive.md#gains-from-simulation) has starting values for an FTC robot with A301 or NEO 550 wheel motors.

| What to watch            | Where it is published                                                                         |
| ------------------------ | --------------------------------------------------------------------------------------------- |
| One motor                | `measurement/velocity` and `closedloop/setpoint/velocity` under `NT:/Mechanisms/<name>/motors/<motor>/` |
| All four wheels at once  | `NT:/Mechanisms/<name>/wheels/desired` and `wheels/current`                                   |

`<motor>` is the name given to the motor's [`withTelemetry(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#telemetry).

{% hint style="warning" %}
Always start on the real robot with it lifted on blocks, and every wheel clear of the blocks and of the ground.
{% endhint %}

{% stepper %}
{% step %}
### Start the tuning command and turn the mode on

Start `NT:/Tuning/<name>/Live Tuning`, type `0` into `wheels/drive/velocity`, then set `wheels/drive/enabled` to `true`.

**Check it:** the wheels do not spin.
{% endstep %}

{% step %}
### Check every wheel spins forward

Type a slow velocity, such as `0.5`, into `wheels/drive/velocity`. Every wheel's top should roll toward the front of the robot.

**Check it:** all four wheels spin forward. Invert any that spin backward in that motor's own config, and restart the code.
{% endstep %}

{% step %}
### Zero the feedback

Set `wheels/drive/feedback/p`, `i` and `d` to 0 so you can see what the feedforward does on its own.

**Check it:** the three feedback keys read 0.
{% endstep %}

{% step %}
### Find `feedforward/s`

Type a very small velocity, such as `0.1`, into `wheels/drive/velocity`. Raise `wheels/drive/feedforward/s` until the wheels just start to turn, then back it off slightly. On blocks this is only the gearboxes' friction: on the ground the rollers add more, and `feedback/p` makes up the difference.

**Check it:** at 0.1 m/s the wheels barely turn, or just stop.
{% endstep %}

{% step %}
### Find `feedforward/v`

Type a normal driving speed, such as `1.5`, into `wheels/drive/velocity`. Raise `wheels/drive/feedforward/v` until a motor's `measurement/velocity` settles on its `closedloop/setpoint/velocity`. Check a second speed, such as `1` or `2`: it should match there too.

**Check it:** at two speeds, `measurement/velocity` settles within a few percent of the setpoint.
{% endstep %}

{% step %}
### Add `feedback/p`

Raise `wheels/drive/feedback/p` until the speed reaches the setpoint quickly and holds when the wheels are loaded. If the speed starts to buzz or oscillate, it is too high. `feedback/d` is rarely needed on a wheel motor.

**Check it:** the speed reaches the setpoint quickly and does not buzz.

<figure><img src="../../.gitbook/assets/live-tuning-mecanum-drive.png" alt="A graph of wheel speed against time for an A301 drive asked for 1.5 meters per second. With kP 0 the wheels reach the setpoint in about 0.8 seconds, with kP 1 in about 0.5 seconds, and with kP 4 in under 0.3 seconds without overshooting."><figcaption><p>What raising kP looks like, on an A301 drive in simulation.</p></figcaption></figure>
{% endstep %}

{% step %}
### Check it on the ground with `inplace`

Take the robot off the blocks and set `wheels/drive/inplace` to `true`. Each wheel turns the way it does to spin the robot, so the robot spins in place instead of crossing the field. A positive `wheels/drive/velocity` spins it counterclockwise.

**Check it:** the robot spins in place without wandering. If it drifts sideways, check each wheel is on its right corner: seen from above, the rollers on the top of the four wheels form an X.
{% endstep %}

{% step %}
### Save the gains and turn the mode off

Copy the gains into each wheel motor's [`withClosedLoopController(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control) and [`withFeedforward(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control), then set `wheels/drive/enabled` to `false`. Values typed on the dashboard are lost when the robot code restarts. The wheels are commanded to 0 m/s once it is off.

**Check it:** after restarting the code, the gains under `NT:/Tuning/<name>/wheels/drive/` show your values.
{% endstep %}
{% endstepper %}

## Characterize the wheels

Instead of finding `feedforward/s` and `feedforward/v` by hand, drive the wheels at two voltages and work them out from the speeds, the way WPILib's SysId does. Every wheel motor runs at the voltage without its closed loop: forward or, with `wheels/drive/inplace`, the way that spins the robot.

An A301 always runs its closed loop on the SystemCore, and a Thrifty Nova can. That closed loop would replace the voltage on its next loop, so YAMS stops it while the voltage is on and starts it again when the voltage turns off. The velocity you typed is sent again then.

{% stepper %}
{% step %}
### Run the wheels at a low voltage

With wheel tuning on and the robot on blocks, set `wheels/drive/voltage/enabled` to `true` and type a low voltage, such as `3`, into `wheels/drive/voltage/setpoint`. Write down the voltage and the wheel speed in meters per second from `NT:/Mechanisms/<name>/wheels/current` once it settles.

**Check it:** all four wheels spin forward at about the same speed.
{% endstep %}

{% step %}
### Run them at a higher voltage

Type a second voltage, such as `6`, and write down the new steady speed.

**Check it:** the speed is a little more than twice the first, because friction takes the same voltage off both.
{% endstep %}

{% step %}
### Work out the gains

With voltages V1 and V2, speeds v1 and v2 in meters per second, and the wheel's circumference C in meters (π times the diameter):

* `feedforward/v` = (V2 - V1) × C / (v2 - v1), in volts per wheel rotation per second.
* `feedforward/s` = V1 - `feedforward/v` × v1 / C.

For example, an A301 drive with 104 mm wheels (C = 0.327 m) that reads 0.62 m/s at 3 V and 1.30 m/s at 6 V gives `feedforward/v` = 3 × 0.327 / 0.68 = 1.44 and `feedforward/s` = 3 - 1.44 × 1.90 = 0.26.

**Check it:** set `wheels/drive/voltage/enabled` back to `false`, type the gains into `wheels/drive/feedforward/s` and `v`, and type `1.5` into `wheels/drive/velocity`. With `feedback/p` at 0, `measurement/velocity` settles close to 1.5.
{% endstep %}
{% endstepper %}

{% hint style="warning" %}
A voltage has no speed limit. On a real robot, do this on blocks with every wheel clear, and keep the voltage low.
{% endhint %}

## Tune drive to pose

| You type (`NT:/Tuning/<name>/`)                | Units          | What it is                      |
| ---------------------------------------------- | -------------- | ------------------------------- |
| `autoalign/enabled`                            | Boolean        | Drive to the pose while `true`. |
| `autoalign/setpoint/x`, `autoalign/setpoint/y` | Meters         | Field relative target position. |
| `autoalign/setpoint/rot`                       | Degrees        | Field relative target heading.  |
| `autoalign/translation/p`, `i`, `d`            | PID on meters  | Translation gains.              |
| `autoalign/rotation/p`, `i`, `d`               | PID on radians | Rotation gains.                 |

The gains start at the values given to [`withTranslationController(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#drive-to-pose) and [`withRotationController(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#drive-to-pose), not `0`.

{% stepper %}
{% step %}
### Start the tuning command

Start `NT:/Tuning/<name>/Live Tuning`, as in [Start the tuning command](mecanum-drive.md#start-the-tuning-command), with the robot on the ground and room around it.

**Check it:** the command shows as running.
{% endstep %}

{% step %}
### Type the target pose

Read where the robot is from `NT:/Mechanisms/<name>/pose`, then type a target a short way from it, such as half a meter ahead, into `autoalign/setpoint/x`, `autoalign/setpoint/y` and `autoalign/setpoint/rot`.

**Check it:** the three values read back what you typed.
{% endstep %}

{% step %}
### Turn drive to pose on

Set `autoalign/enabled` to `true`. The robot drives to the pose with the current gains.

**Check it:** on a 2D field, `NT:/Mechanisms/<name>/pose` moves to the target and stops.
{% endstep %}

{% step %}
### Change the gains

Change a gain and watch `NT:/Mechanisms/<name>/pose` on a 2D field. Raise `p` until the robot arrives quickly; if it overshoots or wobbles at the end, lower it or add a little `d`.

**Check it:** the robot settles on the target.

<figure><img src="../../.gitbook/assets/mecanum-drive-to-pose-tuning.png" alt="A graph of distance driven against time for drive to pose 1 meter ahead. With translation P 1.5 the robot takes over 2 seconds; with 4 it settles in 0.8 seconds; with 8 it overshoots to 1.08 meters and comes back."><figcaption><p>Too little, about right and too much translation P, on an A301 drive in simulation.</p></figcaption></figure>
{% endstep %}

{% step %}
### Copy the gains and turn it off

Copy the gains you like into [`withTranslationController(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#drive-to-pose) and [`withRotationController(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#drive-to-pose). Set `autoalign/enabled` back to `false` before handing control back to the driver.

**Check it:** after restarting the code, the `autoalign/translation/` and `autoalign/rotation/` gains show your values.
{% endstep %}
{% endstepper %}

## Good to know

* **One mode at a time.** If both `enabled` keys are `true`, drive to pose wins and `wheels/drive/enabled` is set back to `false`.
* **Every wheel shares the values.** The `wheels/drive/*` keys apply to all four motors at once. There are no per-wheel keys.
* **Practice in simulation.** The simulated drive tracks its own heading, so you can go through these steps before writing any gyro code. Gains found in simulation can't be relied on for the real wheels: tune again on the lifted robot. On a real robot, [`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive) throws an `IllegalStateException` if [`withGyro(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro) was never called, unless three odometry pods measure the heading.
