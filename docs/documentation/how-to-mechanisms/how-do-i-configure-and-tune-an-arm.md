---
icon: sliders
---

# How do I configure and tune an arm?

The steps to set up an [arm](../understanding/arms/README.md), in the order to do them, and what is different about tuning one. An arm with a brake has more to check after these: see [How do I use an arm with a brake?](how-do-i-use-an-arm-with-a-brake.md#check-the-arm-with-its-brake).

Do the configuration steps first, in simulation, then tune the real arm with [live tuning](../how-to-tuning/live-tuning/README.md). Tuning something that is configured wrong wastes the time.

{% hint style="danger" %}
Like all tuning, this can be dangerous. Keep clear of the mechanism, start with low current limits and small moves, and practice in simulation first.
{% endhint %}

**Before you begin:** you need an arm subsystem, such as the one from the [Arm tutorial](../tutorials/arm/README.md).

## Configure it

{% stepper %}
{% step %}
### Set the gearing

Give the reduction from the motor to the arm's pivot with [`withGearing`](../reference/editor/config/gearing-and-units.md#withgearing). Check it by moving the arm a known angle by hand and reading `mechanism/position`.
{% endstep %}

{% step %}
### Make up positive

Apply a small positive voltage with [`setVoltage`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#command-factories). If the arm goes down, flip [`withMotorInverted`](../reference/editor/config/motor-basics.md#withmotorinverted). If the angle counts down while it goes up, an [encoder is backwards](../reference/editor/config/encoders.md#withencoderinverted).
{% endstep %}

{% step %}
### Make level read zero

Hold the arm level. With an absolute encoder, set its [zero offset](../reference/editor/config/encoders.md#withexternalencoderzerooffset) so it reads 0 there. Without one, set a [starting position](../reference/editor/config/encoders.md#withstartingposition) for where the arm rests when the robot turns on.
{% endstep %}

{% step %}
### Set the limits

Put [`withHardLimits`](../reference/mechanism-configs/shared-options.md#withhardlimits) where the stops are and [`withSoftLimits`](../reference/editor/config/limits-and-protection.md#withsoftlimits) a few degrees inside them.
{% endstep %}

{% step %}
### Protect the motor

Set a low [stator current limit](../reference/editor/config/limits-and-protection.md#withstatorcurrentlimit-and-withsupplycurrentlimit) to start with, and `MotorMode.BRAKE`.
{% endstep %}

{% step %}
### Describe it to the simulator

Set [`withLength`](../reference/mechanism-configs/arm-config.md#withlength) and [`withMomentOfInertia`](../reference/editor/config/simulation.md#withmomentofinertia), run it in simulation, and check the arm moves the way you expect before enabling the real one.
{% endstep %}
{% endstepper %}

## What is different when tuning an arm

[Step 5 of the Arm tutorial](../tutorials/arm/tune.md) walks through tuning an arm, and [Tune in this order](../how-to-tuning/live-tuning/README.md#tune-in-this-order) lists the order with the keys to watch. What sets an arm apart:

* **kG comes first, found with the arm level.** Gravity pulls hardest on a level arm. `ArmFeedforward` scales kG by the cosine of the angle, so a kG that holds the arm level holds it everywhere.
* **Zero must really be level.** If the encoder is a few degrees off, kG is applied at the wrong strength. The arm sags at some angles and drifts up at others.
* **Straight up needs no kG.** Check the arm near vertical too, where kP alone holds it.
* **A game piece changes the gains.** Test it loaded. If it needs different gains, put them in a second [slot](../reference/editor/config/closed-loop-control.md#slots): [How do I control a mechanism that carries a game piece?](how-do-i-control-a-mechanism-that-carries-a-game-piece.md) shows how.
