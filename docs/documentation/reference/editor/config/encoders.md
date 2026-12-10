---
icon: compass-drafting
---

# Encoders

Every motor has a built in encoder. Many mechanisms add an external one that knows where the mechanism is when the robot turns on.

{% hint style="warning" %}
Not every option on this page is supported on every motor controller. Each option has a table showing where it works, and an option a controller cannot do throws a `SmartMotorControllerConfigurationException` or an `IllegalArgumentException` at startup. Each option says which. The [config overview](./#not-every-option-works-on-every-motor-controller) lists them all together.
{% endhint %}

<figure><img src="../../../.gitbook/assets/smc-encoder-chain.png" alt="A chain from left to right: the rotor with its built in relative encoder, which starts at zero each boot; the gearing set by withGearing; the mechanism; the encoder gearing set by withExternalEncoderGearing; and the external encoder, set by withExternalEncoder, which is often absolute and remembers its position."><figcaption><p>The built in encoder, the external encoder, and the gearing between them.</p></figcaption></figure>

## `withStartingPosition`

What the built in encoder is set to when the robot turns on.

<figure><img src="../../../.gitbook/assets/smc-starting-position.png" alt="Two panels with an arm that really is at 90 degrees when the robot turns on. With no starting position the encoder says 0 degrees and every angle is 90 degrees wrong. With withStartingPosition(Degrees.of(90)) the encoder says 90 degrees and angles match the real arm."><figcaption><p>An arm that starts at 90°, with and without a starting position.</p></figcaption></figure>

```java
.withStartingPosition(Degrees.of(90))
.withStartingPosition(Meters.of(0))    // needs a circumference
```

Without it, wherever the mechanism happens to be at startup is called zero. [`withSimStartingPosition`](simulation.md#withsimstartingposition) sets a different value for simulation only.

### Why it matters for an arm with `kG`

A wrong angle is more than a wrong number on the dashboard. An [`ArmFeedforward`](feedforward.md) multiplies `kG` by the cosine of the arm's angle: the most voltage when the arm is level, none when it's straight up. It uses the angle YAMS *thinks* the arm is at. If the arm doesn't start at 0° and you don't say so, that angle is wrong, and a `kG` you tuned carefully is applied in the wrong places.

<figure><img src="../../../.gitbook/assets/smc-starting-position-kg.gif" alt="Animation of the same arm with the same tuned kG of 0.60 volts, moving from straight up at 90 degrees down past level and back. The arm is straight up when the robot turns on. With no starting position YAMS thinks the arm is 90 degrees below where it really is, so kG gives its full voltage when the arm is straight up and needs none, gives almost none when the arm is level and needs the most, and pushes the arm down once it is below level. With withStartingPosition of 90 degrees, the voltage kG gives matches the voltage needed to hold the arm at every angle."><figcaption><p>The same tuned <code>kG</code>. Without the starting position it is applied at the wrong angles.</p></figcaption></figure>

| The arm is really | Needed to hold it | `kG` gives, with no starting position | What happens                                                  |
| ----------------- | ----------------- | ------------------------------------- | ------------------------------------------------------------- |
| Straight up, 90°  | Nothing           | All of `kG`                           | The arm is pushed away from where it should rest              |
| Level, 0°         | All of `kG`       | Nothing                               | The arm sags, and the PID has to make up the whole difference |
| Below level, -20° | Most of `kG`      | A negative voltage                    | The arm is pushed down, the wrong way                         |

So set the starting position before you tune `kG`. A `kG` tuned on an arm with the wrong zero only looks right at the one angle it was tuned at.

**Supported on:** every supported motor controller.

## `withEncoderInverted`

Inverts the motor's built in encoder.

<figure><img src="../../../.gitbook/assets/smc-encoder-inverted.png" alt="Two panels. When the encoder reading goes up as the motor output is positive, the PID pushes toward the setpoint. When the encoder reading goes down instead, the PID pushes away from the setpoint and the mechanism runs off."><figcaption><p>What a backwards encoder does to closed loop control.</p></figcaption></figure>

```java
.withEncoderInverted(true)
```

Most built in encoders are fixed to the rotor and follow [`withMotorInverted`](motor-basics.md#withmotorinverted), so they rarely need this. Flip the motor first.

**Not supported everywhere.** It only works on a TalonFXS, and throws on every other controller: a `SmartMotorControllerConfigurationException` on a TalonFX, and an `IllegalArgumentException` on a SPARK, Thrifty Nova or A301.

| TalonFX | TalonFXS | SPARK MAX / Flex | Thrifty Nova | A301 |
| ------- | -------- | ---------------- | ------------ | ---- |
| ❌       | ✅        | ❌                | ❌            | ❌    |

## `withExternalEncoderInverted`

Inverts the [external encoder](encoders.md#withexternalencoder). Use it when the external encoder counts down while the mechanism moves in the positive direction.

```java
.withExternalEncoder(cancoder)
.withExternalEncoderInverted(true)
```

It throws a `SmartMotorControllerConfigurationException` if no external encoder is configured.

**Supported on:** every supported motor controller, with an external encoder.

## `withExternalEncoder`

Attaches an external encoder. It must be one the motor controller can read directly.

```java
.withExternalEncoder(spark.getAbsoluteEncoder())
.withExternalEncoder(new CANcoder(5, new CANBus(CANPort.CAN_S0)))
```

The encoders each wrapper accepts are listed in the [feature matrix](../feature-matrix.md#external-encoders). [How do I use absolute encoders on my arm?](../../../how-to-mechanisms/how-do-i-use-absolute-encoders-on-my-arm.md) has a complete example for each vendor.

{% hint style="warning" %}
**The rule for every absolute encoder:** it must never reach its wrap point, where its reading wraps, anywhere in the mechanism's travel. Use real hard stops, keep the travel under one turn of the encoder, and on a 1:1 encoder set the [zero offset](encoders.md#withexternalencoderzerooffset) at the mechanism's zero with [`withWrapping(Rotations.of(-0.5), Rotations.of(0.5))`](encoders.md#withwrapping). [Why: absolute encoders and where they wrap](../../../understanding/absolute-encoders.md) explains it.
{% endhint %}

**Supported on every motor controller.** Every controller accepts an external encoder, but only ones it can read itself. An encoder from another vendor cannot be used. An A301 only accepts its own absolute encoder, which is on its output shaft, after its gearbox: pass the `A301` itself, as in `.withExternalEncoder(a301)`. The A301 does not report that encoder's velocity, so YAMS takes it from the built in encoder.

| TalonFX               | TalonFXS              | SPARK MAX / Flex                                                                                              | Thrifty Nova                                                    | A301                             |
| --------------------- | --------------------- | ------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------- | -------------------------------- |
| ✅ `CANcoder`, `CANdi` | ✅ `CANcoder`, `CANdi` | ✅ its absolute encoder, its alternate (MAX) or external (Flex) quadrature encoder, or a REV `DetachedEncoder` | ✅ data port absolute or quadrature encoder, Thrifty CAN encoder | ⚠️ its own absolute encoder only |

## `withExternalEncoderGearing`

The reduction between the mechanism and the external encoder, for an encoder that is not mounted 1:1 on the mechanism's output. The default is 1:1.

The number is how many times the encoder turns for one turn of the mechanism. It appears on the right of the diagram at the top of this page.

```java
// The encoder is on an earlier stage and turns 2 times for each mechanism turn.
// Finer resolution, but YAMS warns at startup: the encoder wraps sooner.
.withExternalEncoderGearing(2)

// The encoder is geared down and turns half a turn for each mechanism turn.
// It cannot wrap within one mechanism turn, so there is no warning.
.withExternalEncoderGearing(0.5)

// The same half turn, written as a 1:2 stage.
.withExternalEncoderGearing(new MechanismGearing(GearBox.fromStages("1:2")))
```

Leave it out when the encoder is mounted 1:1 on the mechanism's output, which is the safest place for an absolute encoder. It throws a `SmartMotorControllerConfigurationException` if no external encoder is configured.

On an A301 it is the gearing from the A301's output shaft, where its absolute encoder is, to the mechanism. For example, 3 for a 3:1 chain after the A301's gearbox.

{% hint style="warning" %}
A number above 1 makes the encoder turn further than the mechanism, so it reaches its wrap point sooner. YAMS prints a warning for it. It's safe to ignore **only** if the travel between the hard stops, times the gearing, is less than one turn: see [Only gear an absolute encoder if it cannot wrap](../../../understanding/absolute-encoders.md#only-gear-an-absolute-encoder-if-it-cannot-wrap).
{% endhint %}

**Supported on:** every supported motor controller.

## `withExternalEncoderZeroOffset`

Moves an absolute encoder's zero to the mechanism's zero.

<figure><img src="../../../.gitbook/assets/smc-zero-offset.png" alt="Two dials. The encoder reads 37 degrees when the mechanism is at its zero. Subtracting a zero offset of 37 degrees makes YAMS report 0 degrees. To find it, move the mechanism to where you want zero, read the external encoder, and use that reading as the offset."><figcaption><p>The offset is what the encoder reads when the mechanism is at zero.</p></figcaption></figure>

```java
.withExternalEncoderZeroOffset(Degrees.of(37))
```

To find it, move the mechanism to where you want zero and read the external encoder. A negative offset is wrapped into the positive range for you. The wrap point moves with the zero offset: see [Zero offsets and wrapping](../../../understanding/absolute-encoders.md#zero-offsets-and-wrapping). The distance version needs a [circumference](gearing-and-units.md#withmechanismcircumference).

**Not supported everywhere.** On a quadrature encoder it throws a `SmartMotorControllerConfigurationException`.

| TalonFX | TalonFXS | SPARK MAX / Flex                                                        | Thrifty Nova                      | A301 |
| ------- | -------- | ----------------------------------------------------------------------- | --------------------------------- | ---- |
| ✅       | ✅        | ⚠️ absolute encoders only (its absolute encoder or a `DetachedEncoder`) | ⚠️ absolute and CAN encoders only | ✅    |

## `withWrapping`

Chooses the range an absolute encoder reads, and so where its reading wraps. The closed loop does not wrap: it never takes the mechanism the other way round to a setpoint, so it can be used together with [soft limits](limits-and-protection.md#withsoftlimits).

<figure><img src="../../../.gitbook/assets/smc-wrapping.png" alt="Two number lines. Wrapping over 0 to 1 rotation, the encoder reads 0 to 360 degrees, for mechanisms that only use positive angles. Wrapping over minus 0.5 to 0.5 rotations, it reads minus 180 to 180 degrees, for mechanisms that move either side of zero. The reading jumps from one end to the other at the ends of the range."><figcaption><p>The two ranges an absolute encoder usually reads.</p></figcaption></figure>

```java
.withWrapping(Rotations.of(-0.5), Rotations.of(0.5)) // reads -180° to 180°
.withWrapping(Rotations.of(0), Rotations.of(1))      // reads 0° to 360°
```

The range is one rotation.

* A mechanism that can turn all the way round, such as a turret or a swerve module, uses [`withContinuousWrapping`](closed-loop-control.md#withcontinuouswrapping) instead. It sets the same range, and the closed loop also takes the shortest way to a setpoint.
* Without either, a SPARK, Thrifty Nova or A301 absolute encoder reads 0° to 360°, and a `CANcoder` or `CANdi` keeps the range it has.

**Not the same everywhere.** Each motor controller accepts only the ranges its encoder can read, and throws a `SmartMotorControllerConfigurationException` for any other. Without an absolute encoder, the range has no effect.

| TalonFX                                                   | TalonFXS                                                  | SPARK MAX / Flex                                                                                          | Thrifty Nova                                                                                                                       | A301                                 |
| --------------------------------------------------------- | --------------------------------------------------------- | --------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------ |
| ✅ `CANcoder`, `CANdi`: any range from \[-1, 0) to \[0, 1) | ✅ `CANcoder`, `CANdi`: any range from \[-1, 0) to \[0, 1) | ⚠️ its absolute encoder: any range from \[-1, 0) to \[0, 1). A `DetachedEncoder`: \[-0.5, 0.5) or \[0, 1) | ✅ any range. With the encoder closing the loop, \[0, 1) or continuous wrapping runs on the Nova, any other range on the SystemCore | ✅ any range from \[-1, 0) to \[0, 1) |

## `withUseExternalFeedbackEncoder`

Chooses which encoder the closed loop controller follows. The default is `true`: the external encoder, when there is one.

<figure><img src="../../../.gitbook/assets/smc-external-feedback.png" alt="Two panels. With the option on, the default, the PID follows the external encoder. With it off, the PID follows the built in encoder and the external encoder only sets the built in encoder&#x27;s starting position."><figcaption><p>The external encoder as the feedback sensor, or only as the starting point.</p></figcaption></figure>

```java
.withUseExternalFeedbackEncoder(false)
```

**Not the same everywhere.** On a SPARK, Thrifty Nova or A301, `false` still uses an absolute external encoder for the starting position, as in the picture. On a TalonFX or TalonFXS, `false` stops YAMS using the external encoder at all. The built in encoder starts from [`withStartingPosition`](encoders.md#withstartingposition). Setting the external encoder's inversion or gearing then throws a `SmartMotorControllerConfigurationException`.

| TalonFX                                 | TalonFXS                                | SPARK MAX / Flex | Thrifty Nova | A301 |
| --------------------------------------- | --------------------------------------- | ---------------- | ------------ | ---- |
| ⚠️ `false` ignores the external encoder | ⚠️ `false` ignores the external encoder | ✅                | ✅            | ✅    |

## `withFeedbackSynchronizationThreshold`

When the loop follows the built in encoder, re-seeds it from the external encoder whenever the two disagree by more than this.

<figure><img src="../../../.gitbook/assets/smc-feedback-sync.png" alt="A graph of position against time. The built in encoder slowly drifts away from the external absolute encoder. When the difference passes the threshold the built in encoder is re-seeded and the two lines meet again."><figcaption><p>The built in encoder is re-seeded when it drifts past the threshold.</p></figcaption></figure>

```java
.withUseExternalFeedbackEncoder(false)
.withFeedbackSynchronizationThreshold(Degrees.of(2))
```

It is not available for distance mechanisms: it throws a `SmartMotorControllerConfigurationException` if a circumference is set.

**Not supported everywhere.** Where it is not supported it throws an `IllegalArgumentException` on a TalonFX or TalonFXS, and a `SmartMotorControllerConfigurationException` on a SPARK.

| TalonFX | TalonFXS | SPARK MAX / Flex                                                                                      | Thrifty Nova                | A301                        |
| ------- | -------- | ----------------------------------------------------------------------------------------------------- | --------------------------- | --------------------------- |
| ❌       | ❌        | ⚠️ only with an exponential profile or an [LQR controller](../../../understanding/lqr-controllers.md) | ⚠️ only in closed loop mode | ⚠️ only in closed loop mode |

## Where an absolute encoder wraps

An absolute encoder's reading wraps once per turn of its own shaft. To keep the wrap out of the mechanism's travel with the zero offset, wrapping range and gearing, see [Absolute encoders and where they wrap](../../../understanding/absolute-encoders.md).

## Code reference

* [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config)
