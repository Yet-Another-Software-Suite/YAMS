---
icon: compass
---

# Absolute encoders and where they wrap

An absolute encoder reads its angle as soon as the robot turns on, but only within one turn of its own shaft. This page explains where its reading wraps, and how to keep the wrap out of your mechanism's travel. The rule under [`withExternalEncoder`](../reference/editor/config/encoders.md#withexternalencoder) is all you need to set an encoder up.

## Keep the wrap point outside the travel

This applies to **every absolute encoder, whether it is geared or mounted 1:1**.

An absolute encoder only reads its position within one turn of its own shaft. The place where its reading wraps is its **wrap point**.

* It's clearly marked on the encoder, usually a white line on the casing and another on the bearing. When the two lines line up, the encoder reads zero.
* With [`withWrapping`](../reference/editor/config/encoders.md#withwrapping) over \[0, 1) and no zero offset, that's also where it wraps.
* Wrapping over \[-0.5, 0.5) moves the wrap point to 180° from the line on the casing. The line itself doesn't move.
* A zero offset moves the wrap point too: see [Zero offsets and wrapping](#zero-offsets-and-wrapping).

If the encoder passes its wrap point anywhere inside the mechanism's travel, two different positions give the same reading, and YAMS can't tell them apart.

<figure><img src="../.gitbook/assets/smc-encoder-hard-stops.gif" alt="Animation of a disabled arm being pushed by hand. Its 1:1 absolute encoder is drawn with a white line on its casing and one on its bearing. It reads minus 180 to 180 degrees, so its wrap point is 180 degrees from the line on the casing. With a hard stop at 150 degrees the arm stops there and YAMS keeps reporting the right angle. With only a soft limit at 150 degrees the arm is pushed past it and past the wrap point, where the reading jumps by 360 degrees to minus 155."><figcaption><p>A hard stop keeps the encoder away from its wrap point. A soft limit does not, because it does nothing while the robot is disabled.</p></figcaption></figure>

An absolute encoder should only be used when careful installation guarantees that it never reaches its wrap point anywhere in the range of motion:

* **Adequate hard stops.** The mechanism must be physically unable to leave the range. [Soft limits](../reference/editor/config/limits-and-protection.md#withsoftlimits) are not enough: they do nothing when the robot is disabled and pushed by hand, and the encoder is read when the robot boots.
* **Less than one encoder turn of travel.** The travel between the hard stops must be less than one rotation of the encoder. A 1:1 encoder on a mechanism that turns all the way round, or more, cannot meet this.
* **The wrap point outside the travel.** On a 1:1 encoder, [`withWrapping(Rotations.of(-0.5), Rotations.of(0.5))`](../reference/editor/config/encoders.md#withwrapping) should be sufficient. On a geared encoder, also install it so that the encoder never reaches its wrap point anywhere between the hard stops, with some margin at both ends. Move the mechanism from one hard stop to the other by hand and watch the white lines to check.

{% hint style="success" %}
**Without gearing, wrapping over \[-0.5, 0.5) should be enough.**

* With [`withWrapping(Rotations.of(0), Rotations.of(1))`](../reference/editor/config/encoders.md#withwrapping), the reading goes from 0 to 360°, and wraps at the line on the casing.
* With [`withWrapping(Rotations.of(-0.5), Rotations.of(0.5))`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement), it goes from -180° to 180°, and wraps 180° from the line. The line doesn't move, only the wrap point does.

With a [zero offset](#zero-offsets-and-wrapping) set at the mechanism's zero, the wrap point is 180° from the mechanism's zero. So a 1:1 mechanism that stays within 180° of its zero never reaches it.
{% endhint %}

<figure><img src="../.gitbook/assets/smc-encoder-wrapping-range.gif" alt="Animation of a 1:1 arm moving between hard stops at minus 40 and 110 degrees, with the two wrapping ranges. The absolute encoder is drawn with a white line on its casing and one on its bearing, which line up at the arm&#x27;s zero in both panels. Wrapping over 0 to 1 rotation, the wrap point is at the line on the casing, inside the travel, so the reading jumps by 360 degrees when the arm goes below zero. Wrapping over minus 0.5 to 0.5 rotations, the wrap point is 180 degrees from the line, where the arm never goes, and the reading follows the arm the whole way."><figcaption><p>Wrapping over [0, 1), the wrap point is at the line on the casing. Over [-0.5, 0.5) it is 180° from it, and the line has not moved.</p></figcaption></figure>

[Gearing the encoder](../reference/editor/config/encoders.md#withexternalencodergearing) is where this needs real care, because the encoder then turns further than the mechanism and choosing the range alone is no longer enough. [That section](#only-gear-an-absolute-encoder-if-it-cannot-wrap) has its own animation.

## Only gear an absolute encoder if it cannot wrap

Gearing an absolute encoder up gives finer resolution, but it also uses up the encoder's one turn faster, so it reaches its [wrap point](#keep-the-wrap-point-outside-the-travel) sooner.

<figure><img src="../.gitbook/assets/smc-encoder-gearing-wrap.gif" alt="Animation of the same arm moving between hard stops 120 degrees apart, read through two encoder gearings. Each absolute encoder is drawn with a white line on its casing and a white line on its bearing, which line up at the wrap point. With a gearing of 2 the encoder turns 240 degrees, the lines never meet, and YAMS always reports the right angle. With a gearing of 4 the encoder needs 480 degrees, the lines meet partway through the travel, and YAMS then reports an angle 90 degrees too low."><figcaption><p>The same arm and hard stops. Both read [0, 1), so they wrap at the line on the casing. With a gearing of 2 the white lines never meet. With a gearing of 4 they do, and the reported angle is wrong.</p></figcaption></figure>

Use encoder gearing on an absolute encoder **only** when careful installation guarantees it never wraps anywhere in the range of motion. The [three conditions for every absolute encoder](#keep-the-wrap-point-outside-the-travel) still apply, and the second one gets stricter: the travel between the hard stops, **times the gearing**, must be less than one rotation. In the animation, 120° x 2 = 240° fits, and 120° x 4 = 480° doesn't.

If you cannot guarantee that, mount the encoder 1:1 on the mechanism's output, where wrapping over \[-0.5, 0.5) should be sufficient.

## Zero offsets and wrapping

The zero offset and the wrapping range work together, and the order matters: **the offset is applied first, and the range is applied to the result**. So the wrap point is measured from the encoder's zero, not from the line on the casing.

<figure><img src="../.gitbook/assets/smc-encoder-zero-offset-wrapping.gif" alt="Animation of the same arm and 1:1 absolute encoder, reading minus 180 to 180 degrees, with the encoder installed a quarter turn round. With no zero offset the encoder reads zero where the white lines line up and its wrap point is opposite that, inside the arm&#x27;s travel, so YAMS reports an angle 90 degrees off and then jumps by 360 degrees. With a zero offset of 90 degrees, the place where the encoder reads zero and the wrap point have both moved a quarter turn, the wrap point is outside the travel, and YAMS reports the right angle. The white line on the casing has not moved."><figcaption><p>The zero offset moves the zero, and the wrap point moves with it. The line on the casing stays where it is.</p></figcaption></figure>

| Zero offset                 | Wrapping over \[0, 1)               | Wrapping over \[-0.5, 0.5)                    |
| --------------------------- | ----------------------------------- | --------------------------------------------- |
| None                        | Wraps where the white lines line up | Wraps 180° from where the white lines line up |
| Set at the mechanism's zero | Wraps at the mechanism's zero       | Wraps 180° from the mechanism's zero          |

What this means in practice:

* **The white lines tell you where the wrap is only when there is no zero offset.** Once an offset is set, work from the mechanism's zero instead.
* **Set the zero offset first, then choose the range.** Put the offset at the mechanism's zero, and wrap over \[-0.5, 0.5). Then a 1:1 encoder wraps as far from zero as it can, however it was installed.
* **A geared encoder is still limited to one turn.** The same rule applies to the encoder's own shaft: 180° of the encoder is `180° / gearing` of the mechanism. See [Only gear an absolute encoder if it cannot wrap](#only-gear-an-absolute-encoder-if-it-cannot-wrap).

### Where each motor controller applies them

The wrap point only moves with the zero offset because the offset is applied first. That is the case on every encoder YAMS supports:

| Encoder                                              | Zero offset applied         | Range applied                                         |
| ---------------------------------------------------- | --------------------------- | ----------------------------------------------------- |
| `CANcoder`, `CANdi` (TalonFX, TalonFXS)              | On the encoder              | On the encoder, after the offset                      |
| SPARK absolute encoder, REV CAN encoder              | On the SPARK or the encoder | On the SPARK or the encoder, after the offset         |
| Nova data port absolute encoder, Thrifty CAN encoder | On the Nova or the encoder  | By YAMS, on the reading the device has already offset |
| A301 absolute encoder                                | By YAMS                     | By YAMS, after the offset                             |

{% hint style="warning" %}
**Gearing does not move the wrap point.** The zero offset is given in mechanism angle and converted for you. But the wrapping range is always one rotation of the **encoder's own shaft**. On a geared encoder, wrapping over \[-0.5, 0.5) wraps `180° / gearing` of the mechanism from zero, not 180°. See [Only gear an absolute encoder if it cannot wrap](#only-gear-an-absolute-encoder-if-it-cannot-wrap).
{% endhint %}

{% hint style="info" %}
An offset you apply yourself is different. Say you leave the encoder's zero offset unset, and subtract an angle from the reading in your own code. The encoder's range was already applied, so the wrap point stays where it was, and only the numbers shift.
{% endhint %}
