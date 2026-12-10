---
icon: sliders
---

# How do I configure and tune an elevator?

The steps to set up an [elevator](../understanding/elevators/README.md), in the order to do them, and what is different about tuning one. [Kinds of elevator](../understanding/elevators/kinds.md) explains the options the first steps ask for.

Do the configuration steps first, in simulation, then tune the real elevator with [live tuning](../how-to-tuning/live-tuning/README.md). Tuning something that is configured wrong wastes the time.

{% hint style="danger" %}
Like all tuning, this can be dangerous. Keep clear of the mechanism, start with low current limits and small moves, and practice in simulation first.
{% endhint %}

**Before you begin:** you need an elevator subsystem, such as the one from the [Elevator tutorial](../tutorials/elevator/README.md).

## Configure it

{% stepper %}
{% step %}
### Set the gearing

Give the reduction from the motor to the drum, sprocket or pinion with [`withGearing`](../reference/editor/config/gearing-and-units.md#withgearing).
{% endstep %}

{% step %}
### Set how the motor moves it

Give the drum radius, the chain pitch and teeth, or the pinion's pitch circumference: see [How the motor moves it](../understanding/elevators/kinds.md#how-the-motor-moves-it).
{% endstep %}

{% step %}
### Set how the stages are rigged

Add [`withCascadingElevatorStages`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) for a cascading elevator and nothing for a single stage or continuous one: see [how the stages are rigged](../understanding/elevators/kinds.md#how-the-stages-are-rigged).
{% endstep %}

{% step %}
### Make up positive

Apply a small positive voltage. If the carriage goes down, flip [`withMotorInverted`](../reference/editor/config/motor-basics.md#withmotorinverted).
{% endstep %}

{% step %}
### Check the distance

Command a move of a known distance, such as 0.5 m, and measure the carriage with a tape. If it is off by a constant factor, fix the circumference or the stage count before going any further.
{% endstep %}

{% step %}
### Set where it starts

Decide what height 0 means, usually the carriage fully down, and set [`withStartingPosition`](../reference/editor/config/encoders.md#withstartingposition) to where the carriage is when the robot turns on.
{% endstep %}

{% step %}
### Set the limits

Put [`withHardLimits`](../reference/mechanism-configs/shared-options.md#withhardlimits) at the stops and [`withSoftLimits`](../reference/editor/config/limits-and-protection.md#withsoftlimits) a centimeter or two inside them.
{% endstep %}

{% step %}
### Describe it to the simulator

Set [`withCarriageWeight`](../reference/mechanism-configs/elevator-config.md#withcarriageweight), and [`withHorizontalElevator()`](https://yams.yassrobotics.com/api-reference/java-reference/config/elevator-config#builder-methods) for a level slide.
{% endstep %}
{% endstepper %}

## What is different when tuning an elevator

The [Elevator tutorial](../tutorials/elevator/tune.md) walks through tuning an elevator, and [Tune in this order](../how-to-tuning/live-tuning/README.md#tune-in-this-order) lists the order with the keys to watch. What sets an elevator apart:

* **kG is the same at every height.** Gravity pulls the carriage with the same force wherever it is, unlike an arm.
* **Find kG and kS together from two voltages.** Set kP, kI, kD and kS to 0. Raise kG until the carriage just creeps up, then lower it until it just creeps down. kG is the average of the two, and kS is half the difference.
* **Check the hold at the bottom, the middle and the top,** then again with a game piece on the carriage.
* **Tune with small moves first,** a few centimeters at a time, until the motion profile is in.

## What changes for each kind

{% tabs %}
{% tab title="Rack and pinion" %}
A level rack and pinion slide has no weight to hold, so it tunes differently:

* **kG is 0.** Skip the two voltage test for kG. Find kS on its own: the voltage at which the slide just starts to move, in either direction.
* **kS matters more.** A slide's resistance is nearly all friction, so a good kS does most of the work at low speed.
* **Expect backlash.** The gap between the pinion and the rack means the carriage can move a little with the motor still. Do not raise kP to chase it, or the slide buzzes back and forth across the gap. Use a [`runTo`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator#command-factories) tolerance wider than the backlash.
* **Simulate it level.** Use [`withHorizontalElevator()`](https://yams.yassrobotics.com/api-reference/java-reference/config/elevator-config#builder-methods), and give it [its own simulation gains](../understanding/simulation-only-pid-+-feedforward.md), because the simulation has no friction or backlash.

A rack and pinion that lifts vertically is tuned like any other elevator, with kG.
{% endtab %}

{% tab title="Cascading" %}
Everything is measured at the carriage, which moves several times further than the stage the motor pulls:

* **Check the stage count first.** The distance check in the configuration steps is what catches a wrong [`withCascadingElevatorStages`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement).
* **Expect a larger kG.** The motor lifts the carriage through a mechanical disadvantage, and lifts the moving stages too. So it needs more voltage to hold than a single stage with the same carriage.
* **Profile limits are the carriage's.** A maximum velocity of 1.5 m/s is the carriage moving at 1.5 m/s. The first stage moves at a fraction of that.
* **Watch the current.** Because of the disadvantage, a cascading elevator draws more current for the same load. If it cannot reach the top, see [when tuning does not help](../tutorials/troubleshooting.md#when-tuning-does-not-help).
{% endtab %}

{% tab title="Continuous" %}
A continuous elevator is configured like a single stage, but its stages rise in whatever order friction decides:

* **Check kG at several heights.** The weight being lifted changes as each stage starts to move. If the carriage holds at the bottom but drifts higher up, use the kG that holds best in the range you use most and let kP hold the rest.
* **Expect a bump** as each stage picks up or sets down. A little kD smooths it.
{% endtab %}

{% tab title="With a constant force spring" %}
A constant force spring does part of the motor's job, so kG is whatever is left over. It can be small, zero, or negative when the spring is stronger than the carriage.

* **Measure kG, do not calculate it.** Use the two voltage test in the tuning steps. With a spring, the voltage that just moves the carriage down is often negative.
* **Check the hold at the bottom, middle and top.** The springs are not perfectly constant.
* **Give it simulation gains.** The simulation doesn't model the spring, so the real gains don't hold the simulated carriage. Set [simulation only gains](../understanding/simulation-only-pid-+-feedforward.md) for it.
* **The spring does not change kV, kP or kD.**

[Elevators with a constant force spring](../how-to-tuning/live-tuning/README.md#elevators-with-a-constant-force-spring) walks through the measurement with graphics.
{% endtab %}
{% endtabs %}
