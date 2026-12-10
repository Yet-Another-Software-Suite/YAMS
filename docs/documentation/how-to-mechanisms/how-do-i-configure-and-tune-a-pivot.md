---
icon: sliders
---

# How do I configure and tune a pivot?

The steps to set up a [pivot](../understanding/turrets-wrists/README.md), in the order to do them, and what is different about tuning one. [Turrets and wrists compared](../understanding/turrets-wrists/turret-or-wrist.md) covers what changes for each.

Do the configuration steps first, in simulation, then tune the real pivot with [live tuning](../how-to-tuning/live-tuning/README.md). Tuning something that is configured wrong wastes the time.

{% hint style="danger" %}
Like all tuning, this can be dangerous. Keep clear of the mechanism, start with low current limits and small moves, and practice in simulation first.
{% endhint %}

**Before you begin:** you need a turret or wrist driven by one motor controller. [Turrets/Wrists](../understanding/turrets-wrists/README.md) shows how to create a pivot.

## Configure it

{% stepper %}
{% step %}
### Set the gearing

Give the reduction from the motor to the pivot with [`withGearing`](../reference/editor/config/gearing-and-units.md#withgearing).
{% endstep %}

{% step %}
### Choose the positive direction

For a turret, counter-clockwise seen from above is positive, to match the robot's heading. Apply a small positive voltage and flip [`withMotorInverted`](../reference/editor/config/motor-basics.md#withmotorinverted) if it turns the other way.
{% endstep %}

{% step %}
### Choose where zero is

A turret's zero is usually pointing at the robot's front. A wrist's zero is usually in line with its arm. Set an absolute encoder's [zero offset](../reference/editor/config/encoders.md#withexternalencoderzerooffset), or a [starting position](../reference/editor/config/encoders.md#withstartingposition).
{% endstep %}

{% step %}
### Wrap it or limit it

A turret that can spin forever gets [`withContinuousWrapping`](../reference/editor/config/closed-loop-control.md#withcontinuouswrapping) and no soft limits. Everything else gets [`withSoftLimits`](../reference/editor/config/limits-and-protection.md#withsoftlimits), inside [`withHardLimits`](../reference/mechanism-configs/shared-options.md#withhardlimits). If its absolute encoder must read across zero, add [`withWrapping`](../reference/editor/config/encoders.md#withwrapping): it sets the encoder's range without the closed loop wrapping, so it works with soft limits.
{% endstep %}

{% step %}
### Describe it to the simulator

Set [`withMomentOfInertia`](../reference/editor/config/simulation.md#withmomentofinertia) on the motor config.
{% endstep %}
{% endstepper %}

## What is different when tuning a pivot

A pivot is tuned like an arm without the kG step: follow [Step 5 of the Arm tutorial](../tutorials/arm/tune.md), and see [Tune in this order](../how-to-tuning/live-tuning/README.md#tune-in-this-order) for the keys to watch. What sets a pivot apart:

* **There is no kG.** Start with kS: raise it until the pivot is just about to move, in each direction, and use the smaller value.
* **Friction varies with direction and position.** Cables and hoses drag more one way, and more near the ends of the travel. Tune where the drag is worst.
* **kV matters more than on an arm** for a turret that tracks, because its setpoint never stops moving.

## What changes for each kind

{% tabs %}
{% tab title="Turret" %}
* **Check both directions.** Cables and hoses drag more one way than the other, and more near the end of the travel. Tune kS and kP where the drag is worst.
* **Tune it while tracking.** A turret that aims at a target has a setpoint that never stops moving. Drive and spin the robot while it tracks, and raise kV and kP until it stays on target.
* **Check the seam.** With continuous wrapping, command a move across the wrapping point and check it takes the short way.
* **Check the unwind.** With soft limits, command an angle just past a limit. Check the turret goes the long way round to reach it, or stops at the limit.
{% endtab %}

{% tab title="Wrist" %}
* **Tune it at several arm angles.** Because a [`Pivot`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot) does not account for gravity, an unbalanced wrist is pushed around by it as the arm moves. Tune with the arm level, where that is worst, then check with the arm up and down.
* **Raise kP to hold against gravity** if you cannot balance the wrist. Expect a small steady error that changes with the arm's angle.
* **Tune it holding a game piece**, which changes both its weight and its balance.
* **Check the limits with the arm in every position.** A wrist that clears the robot with the arm up may hit it with the arm down.
{% endtab %}
{% endtabs %}
