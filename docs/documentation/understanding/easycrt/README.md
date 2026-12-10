---
description: Chinese Remainder Theorem! Made easy by 6911
icon: simplybuilt
---

# EasyCRT

[`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt) finds the absolute angle of a mechanism that turns more than once, usually a turret, from two absolute encoders. Each encoder sits on a pinion with a different tooth count, and both pinions mesh with the same gear. Neither encoder knows the angle on its own, but the pair of readings is unique over a much longer travel than either one.

This page explains how it works and what to know before you choose it. To set it up, see [How do I set up EasyCRT?](../../how-to-motor-controllers-and-sensors/how-do-i-set-up-easycrt.md). To fix it when it misbehaves, see [How do I troubleshoot EasyCRT?](../../how-to-motor-controllers-and-sensors/how-do-i-troubleshoot-easycrt.md).

{% hint style="info" %}
[`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt) was made entirely by Team 6911!
{% endhint %}

## How it works

<figure><img src="../../.gitbook/assets/easycrt-how-it-works.gif" alt="Animation: as the turret turns, encoder A and encoder B readings wrap at different rates, and EasyCRT reports the one turret angle that fits both"><figcaption><p>Each encoder wraps many times, at different rates. Only one turret angle fits both readings.</p></figcaption></figure>

1. Encoder A's reading fits several angles of the gear both pinions mesh with (the **shared gear**), one for each number of whole turns the pinion could have made. [`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt) lists every one inside the travel.
2. For each candidate it predicts what encoder B should read.
3. The candidate whose prediction is closest to encoder B's real reading wins.

This is not a textbook Chinese Remainder Theorem solve. It is the same idea done as a search, which keeps working with backlash and sensor noise.

The readings only repeat after the shared gear has turned a long way. That distance is the **unique range**. Past it, two positions give the same pair of readings, so the travel of your mechanism has to fit inside it.

Team 4967 wrote a white paper describing how the Chinese Remainder Theorem works for gears:

{% file src="../../.gitbook/assets/Chinese Remainder Theorem (for Gears)-1.pdf" %}

### What to know before you choose it

* Solve for the absolute angle **once** at startup, then seed the motor controller with the result. Do not use [`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt) as closed loop feedback.
* CRT is sensitive to any delay between the two encoder reads, so it is unreliable while the mechanism moves. Read both encoders while the mechanism is still.
* Backlash between the two encoders, and loose pinions or magnets, cause failures. When the two readings don't agree, `solve` returns an empty result instead of a guess, so your code has to handle an empty result.
* [`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt) has no offset or inversion settings. Both encoders must read zero with the mechanism at zero, and both must count up when the mechanism moves in its positive direction.

### Alternatives

CRT is not the only way to find the absolute angle of your turret. Choose whatever is easiest for you:

* A zero sensor (limit switch, magnetic limit switch) and rotating to hit it
* A 10-turn pot on a reduction
* An absolute encoder with a 1:1 reduction
  * Optionally add a slightly less than 1:1 pinion on a second absolute encoder and find how many turns there are algebraically.

## The API

| Java                        | C++                     | What it does                                                 |
| --------------------------- | ----------------------- | ------------------------------------------------------------ |
| `new EasyCRT(shared, a, b)` | `EasyCRT{shared, a, b}` | Tooth counts of the shared gear and the two encoder pinions. |
| [`solve(a, b)`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods)               | `Solve(a, b)`           | Angle of the shared gear, for travel centered on zero.       |
| [`solve(a, b, min, max)`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods)     | `Solve(a, b, min, max)` | The same, for travel that is not centered on zero.           |
| [`getUniqueRange()`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods)          | `GetUniqueRange()`      | How far the shared gear can turn before the readings repeat. |

`solve` returns an empty `Optional` (`std::nullopt` in C++) when the two readings do not agree on one angle. Everything else (choosing gears, zeroing, inversion, gear trains, checking your margin) is something you do yourself, with [How do I set up EasyCRT?](../../how-to-motor-controllers-and-sensors/how-do-i-set-up-easycrt.md).

## More on EasyCRT

* **[How do I set up EasyCRT?](../../how-to-motor-controllers-and-sensors/how-do-i-set-up-easycrt.md)**: Choosing tooth counts, zeroing the encoders, solving once at startup and seeding the motor, and checking the margin.
* **[Gear layouts](layouts.md)**: The four places to put the pinions, layout 4's conversion, and travel that is not centered on zero.
* **[How do I troubleshoot EasyCRT?](../../how-to-motor-controllers-and-sensors/how-do-i-troubleshoot-easycrt.md)**: Why `solve` comes back empty or wrong, and a checklist.
