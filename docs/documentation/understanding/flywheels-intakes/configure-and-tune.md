---
icon: sliders
---

# Configure and tune a flywheel

The steps to set up a [flywheel](.), in the order to do them, and what is different about tuning one.

Do the configuration steps first, in simulation, then tune the real flywheel with [live tuning](../../how-to-tuning/live-tuning/). Tuning something that is configured wrong wastes the time.

{% hint style="danger" %}
Like all tuning, this can be dangerous. Keep clear of the mechanism, start with low current limits and small moves, and practice in simulation first.
{% endhint %}

## Configure it

{% stepper %}
{% step %}
### Set the gearing

Give the reduction from the motor to the wheel with [`withGearing`](../../reference/editor/config/gearing-and-units.md#withgearing). An overdrive, where the wheel spins faster than the motor, is a number below 1.
{% endstep %}

{% step %}
### Choose the positive direction

Positive should be the direction that shoots or intakes. Flip [`withMotorInverted`](../../reference/editor/config/motor-basics.md#withmotorinverted) if it is not.
{% endstep %}

{% step %}
### Let it coast

Use [`MotorMode.COAST`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/enums/MotorMode.html#COAST) so the wheel is not braked to a stop every time the command ends, and set a [stator current limit](../../reference/editor/config/limits-and-protection.md#withstatorcurrentlimit-and-withsupplycurrentlimit).
{% endstep %}

{% step %}
### Set the diameter

Set [`withDiameter`](../../reference/mechanism-configs/flywheel-config.md#withdiameter) if you want to ask for surface speeds.
{% endstep %}

{% step %}
### Describe it to the simulator

Set [`withMomentOfInertia`](../../reference/editor/config/simulation.md#withmomentofinertia) on the motor config.
{% endstep %}
{% endstepper %}

## What is different when tuning a flywheel

The [Shooter/FlyWheels tutorial](../../tutorials/shooter-flywheels/tune.md) walks through tuning a flywheel, and [Tuning order](../../how-to-tuning/live-tuning/#tuning-order) lists the order with the keys to watch. What sets a flywheel apart:

* **kV does most of the work.** It is the voltage the speed needs. Find kS, then raise kV until `mechanism/velocity` settles on the setpoint with no help from kP, and check it at a low and a high speed.
* **kP only needs to be small.** Its job is to bring the wheel back after a game piece slows it. Too much makes the speed ripple.
* **There is no kG and no position.** Nothing to hold up, and no soft limits.
* **Choose the tolerance by shooting.** Shoot at the edges of your `atSpeed` tolerance, and use the widest one where the shots still land, so the shooter is ready sooner.
* **A brownout is not a tuning problem.** If spinning up browns out the robot, add a [velocity profile](../../reference/editor/config/motion-profiles.md#velocity-profiles-for-flywheels) or a [current limit](../../reference/editor/config/limits-and-protection.md#withstatorcurrentlimit-and-withsupplycurrentlimit), and test it against the [battery simulation](../battery-simulation.md).
