---
icon: sliders
---

# Tune an exponential profile

How to tune an [exponential profile](./) on a real mechanism: set its limits, give it a feedforward and starting values, then refine the profile live and tune the PID. Work through the steps in order, since each depends on the one before. [How do I use exponential profiles?](../../how-to-motor-controllers-and-sensors/how-do-i-use-exponential-profiles.md) is the short version.

## Set up the profile

{% stepper %}
{% step %}
### Set the maximum voltage

The maximum voltage is the most the profile plans to use. Whatever is left over, up to the battery's 12 V, is what the PID has to correct with.

* **8 V:** gentle, a good first test on a real mechanism.
* **10 V:** leaves headroom for the PID. A good setting for most mechanisms.
* **12 V:** everything the battery has, with nothing left for corrections.

Start at 8 V or 10 V.

**Check it:** the profile's `maxInput`, under `NT:/Tuning/<Mechanism>/<Motor>/closedloop/motionprofile/`, reads the voltage you chose.
{% endstep %}

{% step %}
### Add the feedforward

The profile only plans the move. It does not drive the motor: the voltage that follows the plan comes from the feedforward and the PID. So an exponential profile still needs a full feedforward:

* **kS** for friction.
* **kG** for gravity, on arms and elevators. The profile does not know about gravity.
* **kV and kA** for the speed and acceleration the profile asks for.

```java
// For an arm
.withFeedforward(new ArmFeedforward(
    0.1,  // kS - voltage to overcome friction
    0.3,  // kG - voltage to hold horizontal
    1.2,  // kV - voltage per unit of speed
    0.05  // kA - voltage per unit of acceleration
))

// For an elevator
.withFeedforward(new ElevatorFeedforward(
    0.1,  // kS - voltage to overcome friction
    0.2,  // kG - voltage to counteract gravity
    3.0,  // kV - voltage per unit of speed
    0.1   // kA - voltage per unit of acceleration
))
```

{% hint style="info" %}
**The profile's kV and kA are not the feedforward's kV and kA.** The profile's pair only shape the plan. The feedforward's pair turn that plan into voltage. CTRE's Motion Magic Expo example sets both, the gain slot's `kV` and `kA` and the profile's `MotionMagicExpo_kV` and `MotionMagicExpo_kA`, and YAMS keeps them separate in the same way. [Feedforward](../../reference/editor/config/feedforward.md) covers finding the feedforward's values.
{% endhint %}

**Check it:** with the profile's gains at their starting values and `kP` at 0, the mechanism moves toward the target and, on an arm or elevator, holds itself up.
{% endstep %}

{% step %}
### Get a starting kV and kA

Start with the maximum voltage and a description of the mechanism, and let YAMS work out a kV and a kA to begin with. Then tune them directly in [Refine the profile live](#refine-the-profile-live):

| Option                              | How                                                                                                        | Good for                                                               |
| ----------------------------------- | ---------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------- |
| The mechanism                       | The motor, with the moment of inertia or the mass and drum radius                                          | A first version, and simulation                                        |
| A maximum velocity and acceleration | The fastest you want the profile to go, and the hardest you want it to accelerate                          | Real mechanisms: both numbers are easy to see on a graph and to adjust |
| kV and kA, measured                 | One constant voltage test, see [Measure kV and kA](#measure-kv-and-ka) | Starting closer to the real mechanism, so there is less to tune        |

{% hint style="info" %}
**Start slower than you think the mechanism can go.** CTRE's advice for Motion Magic Expo is that it is safer to start from a higher kV and kA than ideal, which is a profile with a lower maximum velocity and acceleration. So if the starting values are in doubt, raise kV and kA, or start from a lower maximum velocity and acceleration, and bring them down once the mechanism follows the profile well.
{% endhint %}

{% hint style="warning" %}
A description from the motor and the mass is theoretical. Real mechanisms have friction, cable drag and other losses, so expect to slow the profile down a little from what the numbers say.
{% endhint %}

**Check it:** a move in simulation follows the profile, and on the robot the mechanism stays close to it at the start of the move.
{% endstep %}
{% endstepper %}

## Measure kV and kA

This is another way to get starting values, from the real mechanism instead of from a calculation. It needs only a button binding and a graph, and it gives you both from one run.

<figure><img src="../../.gitbook/assets/exponential-profile-step-test.png" alt="A graph of velocity after a constant 6 volts is applied. It levels off at 2.9 rotations per second, so kV is 6.0 minus kS, divided by 2.9, which is 2.0. It reaches 63 percent of that speed after 0.15 seconds, so kA is kV times 0.15, which is 0.30"><figcaption><p>One voltage step gives both constants. Example values.</p></figcaption></figure>

{% stepper %}
{% step %}
### Find kS

Raise the voltage from zero in steps of about 0.05 V until the mechanism just starts to move. That voltage is kS. [Drive a motor at a voltage](../../how-to-tuning/live-tuning/#drive-a-motor-at-a-voltage) shows how to do it without writing code.

**Check it:** at kS the mechanism just creeps, and 0.05 V less does not move it.
{% endstep %}

{% step %}
### Apply a constant voltage

Bind a button to a fixed voltage, well below 12 V so the mechanism does not hit a hard stop before it reaches a steady speed:

```java
driver.a().whileTrue(flywheel.setVoltage(Volts.of(6)));
```

Graph `NT:/Mechanisms/<Mechanism>/<Motor>/mechanism/velocity` in AdvantageScope while you hold the button. Leave it in rotations per second: the profile's kV and kA are per rotation of the mechanism.

**Check it:** while you hold the button, the velocity rises and then levels off.
{% endstep %}

{% step %}
### Read the steady speed: that gives kV

Once the line goes flat, read the speed.

`kV = (voltage - kS) / steady speed`

**Check it:** kV is positive, and close to the starting value from the helper if you used one.
{% endstep %}

{% step %}
### Read the time to 63%: that gives kA

Find the moment the velocity reached 63% of the steady speed, and how long after the voltage was applied that was.

`kA = kV x that time`

**Check it:** the time is a fraction of a second for most mechanisms, so kA is much smaller than kV.
{% endstep %}

{% step %}
### Put them in the config

```java
.withExponentialProfile(ExponentialProfile.Constraints.fromCharacteristics(
    10.0, // maximum voltage the profile may ask for
    2.0,  // kV, volts per rotation per second
    0.30  // kA, volts per rotation per second squared
))
```

**Check it:** after deploying, `closedloop/motionprofile/kV` and `kA` under `NT:/Tuning/<Mechanism>/<Motor>/` read your values.
{% endstep %}
{% endstepper %}

{% hint style="info" %}
**Gravity gets in the way of this test.** On an elevator, subtract kG as well: `kV = (voltage - kS - kG) / steady speed`. On an arm the pull of gravity changes with the angle, so the speed never settles: start from [`createArmConstraints(...)`](https://yams.yassrobotics.com/api-reference/java-reference/math/exponential-profile-pid-controller#constraints-factory-methods) and refine it live instead.
{% endhint %}

## Refine the profile live

This is where the profile is actually tuned, by changing kV and kA directly. However you got the starting values, YAMS stores the profile as a maximum voltage, a kV and a kA, and all three can be changed while the robot is running.

{% stepper %}
{% step %}
### Turn on live tuning

Give the motor `TelemetryVerbosity.HIGH` and start the `Live Tuning` command. [Live tuning](../../how-to-tuning/live-tuning/) covers both.

**Check it:** `closedloop/motionprofile/kV`, `kA` and `maxInput` appear under `NT:/Tuning/<Mechanism>/<Motor>/`.
{% endstep %}

{% step %}
### Graph the profile against the mechanism

In AdvantageScope, put these two on one graph:

* `NT:/Mechanisms/<Mechanism>/<Motor>/closedloop/setpoint/velocity`: what the profile asks for.
* `NT:/Mechanisms/<Mechanism>/<Motor>/mechanism/velocity`: what the mechanism does.

**Check it:** both lines are on one graph, at zero while the mechanism is still.
{% endstep %}

{% step %}
### Run a move

Command a move long enough for the mechanism to reach its top speed, and watch how closely the second line follows the first.

**Check it:** the setpoint line rises to a top speed and comes back down, and the mechanism's line follows it.
{% endstep %}

{% step %}
### Tune `kA` on the way up

Look at the start of the move, while the mechanism is speeding up. If it falls behind the profile, raise `NT:/Tuning/<Mechanism>/<Motor>/closedloop/motionprofile/kA`. A higher `kA` lowers the profile's acceleration. Run the move again and repeat until it keeps up.

**Check it:** at the start of the move, the mechanism's line stays on the setpoint line.
{% endstep %}

{% step %}
### Tune `kV` at top speed

Look at the fastest part of the move. If the mechanism falls behind there, or never reaches the profile's top speed, raise `NT:/Tuning/<Mechanism>/<Motor>/closedloop/motionprofile/kV`. A higher `kV` lowers the profile's top speed.

**Check it:** at top speed, the mechanism's line stays on the setpoint line.
{% endstep %}

{% step %}
### Speed it up if there is room

If the mechanism follows the whole move easily with voltage to spare on `NT:/Mechanisms/<Mechanism>/<Motor>/motor/outputVoltage`, lower `kV` and `kA` a little at a time, or raise `NT:/Tuning/<Mechanism>/<Motor>/closedloop/motionprofile/maxInput`. Stop as soon as it starts to fall behind again, and go back one step.

**Check it:** the move is faster, and the mechanism still follows the profile all the way.
{% endstep %}

{% step %}
### Put the tuned values in the config

Live values are lost when the robot code restarts, so copy them into the config:

```java
.withExponentialProfile(ExponentialProfile.Constraints.fromCharacteristics(
    10.0, // maxInput: maximum voltage the profile may ask for
    2.2,  // kV, tuned
    0.35  // kA, tuned
))
```

**Check it:** after restarting the code, the profile's keys read your values.
{% endstep %}
{% endstepper %}

## Tune the PID gains

With a good feedforward and a profile the mechanism can follow, the PID only fixes what is left over.

* **kP:** corrects position error. Start from the [starting values](../../reference/editor/config/closed-loop-control.md#withclosedloopcontroller), such as 10 V per meter on an elevator, and double it until the mechanism settles quickly on the setpoint without ringing.
* **kD:** damps oscillation. Add a little if the mechanism rings around the target.
* **kI:** usually not needed with a good feedforward. Check `kG` and `kS` first if it stops short.

**Check it:** the mechanism reaches each setpoint and settles without ringing, loaded and unloaded.

## If it did not work

| What you see | What to try |
| --- | --- |
| Profile is too slow | Increase maximum voltage. Check that your mechanism parameters (mass, length, gearing) are accurate. Verify motor type matches actual hardware. |
| Profile overshoots target | Decrease kP. Add kD for damping. Slow the profile down: a profile that asks for more than the mechanism can do overshoots. |
| Mechanism can't keep up with profile | Your motor may be undersized for the mechanism. Reduce maximum voltage. Check for mechanical binding or excessive friction. |
| Profile works in sim but not on real robot | Slow the profile down: lower the maximum velocity and acceleration, or see [Refine the profile live](#refine-the-profile-live). Account for friction with kS in feedforward. Check current limits aren't restricting torque. |
