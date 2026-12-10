---
icon: hand
---

# How do I use an arm with a brake?

**Goal:** let a brake module hold your arm, so the motor rests between moves.

**Before you begin:** you need an arm that's configured and tuned, as in [How do I configure and tune an arm?](how-do-i-configure-and-tune-an-arm.md), with a brake module on it.

Some arms have a brake module that holds the arm so the motor can stop working. That saves battery and keeps the motor cool on an arm that holds a heavy load for a long time.

<figure><img src="../.gitbook/assets/mech-arm-brake.png" alt="Four stages: when the motor drives, the brake lets go, by itself or on command; the arm moves with runTo; when the motor stops driving, the brake bites and holds the arm; then the motor output is zero, so it draws no current and makes no heat. A graph of motor current shows a spike while moving, a steady holding current until the brake bites, and then almost none, where an arm without a brake would draw holding current forever."><figcaption><p>The brake holds the arm once the motor stops driving it.</p></figcaption></figure>

{% hint style="info" %}
This is not `MotorMode.BRAKE`. [Brake mode](../reference/editor/config/motor-basics.md#withzeropower) is electrical: it resists movement but cannot hold an arm up. A brake module is mechanical, and can.
{% endhint %}

Most brake modules are **automatic**: they bite on their own when the motor stops driving and let go when it drives again, with nothing for your code to command. Some are **manual**, released by a solenoid or a servo that your code controls. Check which yours is, because it changes what you can do. YAMS has no brake class of its own for either kind.

## What to aim for

These are suggestions, not rules. With an automatic brake you do not control when it bites, so you cannot always follow them. Get as close as your brake allows.

* **Let the brake do the holding.** Once the arm has arrived, stop driving the motor so the brake takes the load. An arm that keeps holding its setpoint against the brake gains nothing from having one.
* **Avoid driving against the brake.** A motor pushing on an engaged brake heats up and wears the brake. With an automatic brake some of this is unavoidable at the start of each move, while the brake lets go.
* **Avoid a default command that holds an angle.** It keeps the motor driving, which is the opposite of resting. A default command that rests the motor is ideal.
* **Allow for the brake's timing.** A brake takes a moment to bite and to let go. Expect a small lurch or sag at each end of a move, and allow for it where you can.

{% stepper %}
{% step %}
### Rest the motor when nothing moves the arm

Resting means an output of zero with the closed loop controller stopped. If the closed loop kept running it would go on driving the arm to its setpoint, against the brake.

The [`set(0)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#command-factories) helper command does all of it. It stops the closed loop controller, holds the output at zero, and starts the closed loop again when another command takes over. So you can ignore the closed loop entirely: make [`set(0)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#command-factories) the arm's default command, and the arm rests whenever nothing else is moving it. The code is in the next step, with the move.
{% endstep %}

{% step %}
### Move the arm

Choose the code for your kind of brake.

#### With an automatic brake

There is nothing to command on the brake. Move with [`runTo`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#command-factories), which ends when the arm arrives, and the default command rests the motor so the brake bites:

{% tabs %}
{% tab title="Commands v2" %}
```java
// In the subsystem
public Command rest()
{
  return arm.set(0); // output 0, closed loop stopped; it restarts when another command takes over
}

public Command moveTo(Angle angle)
{
  return arm.runTo(angle, Degrees.of(2)); // driving releases the brake
}

// In RobotContainer
arm.setDefaultCommand(arm.rest());
```
{% endtab %}

{% tab title="Commands v3" %}
```java
// In the mechanism
public Command rest()
{
  return run(coroutine -> coroutine.await(arm.set(0))) // output 0, closed loop stopped
      .withPriority(Command.LOWEST_PRIORITY)           // so any other command can take over
      .named("Arm Rest");
}

public Command moveTo(Angle angle)
{
  return arm.runTo(angle, Degrees.of(2)); // driving releases the brake
}

// In Robot
arm.setDefaultCommand(arm.rest());
```
{% endtab %}
{% endtabs %}

#### With a manual brake

If your code controls the brake, release it before the move and engage it after. The default command still rests the motor:

{% tabs %}
{% tab title="Commands v2" %}
```java
// brake is your own actuator: a Solenoid, a Servo, or anything with an on and off
public Command moveTo(Angle angle)
{
  return runOnce(() -> brake.set(false))         // release
      .andThen(arm.runTo(angle, Degrees.of(2)))  // move
      .finallyDo(() -> brake.set(true));         // engage, even if interrupted
}

// In RobotContainer
arm.setDefaultCommand(arm.rest());               // then the motor rests
```
{% endtab %}

{% tab title="Commands v3" %}
```java
// brake is your own actuator: a Solenoid, a Servo, or anything with an on and off
public Command moveTo(Angle angle)
{
  return run(coroutine -> {
    brake.set(false);                                  // release
    coroutine.await(arm.runTo(angle, Degrees.of(2)));  // move
    brake.set(true);                                   // engage
  }).whenCanceled(() -> brake.set(true)).named("Arm Move And Brake");
}

// In Robot
arm.setDefaultCommand(arm.rest());                     // then the motor rests
```
{% endtab %}
{% endtabs %}

{% hint style="info" %}
Resting the motor with [`set(0)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#command-factories) or `arm.setDutyCycleSetpoint(0)` stops a closed loop that runs on the SystemCore. The next move, with a command such as [`runTo(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#command-factories) or a function such as `arm.setMechanismPositionSetpoint(...)`, starts it again for you. Only when you call [`arm.getMotorController()`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#state-queries) directly do you start and stop it yourself: see [Drive the motor controller yourself](how-do-i-write-my-own-mechanism-command.md#drive-the-motor-controller-yourself).
{% endhint %}

Soft limits still apply while the arm moves, with either kind of brake. The brake does not replace them.
{% endstep %}

{% step %}
### Check the arm with its brake

Tune the arm itself first, with [How do I configure and tune an arm?](how-do-i-configure-and-tune-an-arm.md). If your brake can be held off, hold it off while you do. If it is automatic and cannot be, tune with it in place and expect the gains to carry a little of its drag.

Then check how the arm and the brake work together. Not every brake allows every one of these:

* **Watch the start of a move.** A lurch or a spike in `current/stator` at the start is the motor pushing on a brake that has not let go yet. A slower start to the [profile](../reference/editor/config/motion-profiles.md#withtrapezoidalprofile) gives an automatic brake time to release. With a manual brake, release it a moment earlier.
* **Watch the end of a move.** If `mechanism/position` sags as the brake bites, the motor let go before the brake held. With a manual brake, engage it before resting the motor. With an automatic one, a sag of a known size can be allowed for in the setpoint.
* **Check the rest.** With the arm braked, `current/stator` should be close to zero. If it is not, something is still commanding the motor: look for a default command that holds a setpoint.
* **Widen the tolerance if it hunts.** A brake holds wherever it bites. If [`runTo`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#command-factories) takes a long time to finish, the last fraction of a degree is not worth the wait.
* **Keep an eye on `motor/temperature`** over a few minutes of use. If the motor still runs hot, it is working against the brake somewhere.
{% endstep %}
{% endstepper %}
