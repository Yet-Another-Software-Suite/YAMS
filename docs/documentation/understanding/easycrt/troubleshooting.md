---
icon: screwdriver-wrench
---

# Troubleshooting EasyCRT

What to do when [EasyCRT](./)'s `solve` comes back empty or wrong, and a checklist to go through before trusting it on the robot.

{% hint style="danger" %}
**Empty near the ends of travel? Your range affects your reading** (found by Team 2181).

If `solve` comes back empty near the ends of travel, your turret is probably sitting just outside the range you gave. Use a range with room on both sides.

For example, instead of [`solve(a, b, Rotations.of(0), Rotations.of(2))`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods) use [`solve(a, b, Rotations.of(-0.1), Rotations.of(2.1))`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods), as long as the range is still shorter than [`getUniqueRange()`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods). [`solve(a, b)`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods) already does this for travel centered on zero: it allows half of the unique range either side of zero.

If your turret is outside the unique range, your CRT reading will be very **VERY** off.
{% endhint %}

Two failures are worth seeing in motion.

<figure><img src="../../.gitbook/assets/easycrt-out-of-range.gif" alt="Animation: as the real turret angle moves past the end of the unique range, the solved angle jumps to the other end of the range"><figcaption><p>Past the unique range the answer comes from the other end.</p></figcaption></figure>

<figure><img src="../../.gitbook/assets/easycrt-backlash.gif" alt="Animation: as encoder B drifts from its predicted reading, solve goes from the correct angle, to empty, to a wrong angle a different turn away"><figcaption><p>A match must be within a quarter of the gap between candidates. Half way gives no answer, and further gives a wrong one.</p></figcaption></figure>

| Symptom                                                      | Likely cause                                                                                                             |
| ------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------ |
| Always empty                                                 | An encoder is not zeroed at the mechanism's zero, or one encoder counts the wrong way.                                   |
| Empty in some positions only                                 | Backlash or a loose pinion is using up the margin. See [Check your margin](setup.md#check-your-margin). |
| Empty at the ends of travel                                  | The mechanism is past the travel you gave, or the travel is the whole unique range. See the warning above.               |
| Angle is off by a fixed amount                               | Encoder A's zero is off. The result follows encoder A.                                                                   |
| Angle is off by a whole number of pinion turns               | The readings were taken while moving, or encoder B's zero is off.                                                        |
| Angle is mirrored                                            | Both encoders count the wrong way.                                                                                       |
| [`solve(a, b, min, max)`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods) throws an `IllegalArgumentException` | The travel is longer than the unique range. Choose different pinions.                                                    |

## Checklist

* [ ] Pinion tooth counts share no factor, and the unique range covers the full travel with room to spare.
* [ ] Both encoders read zero with the mechanism at zero.
* [ ] Both encoders count up when the mechanism moves in its positive direction.
* [ ] The solved angle matches the real angle at several positions across the travel.
* [ ] The error on encoder B stays well under a quarter of the gap between candidates.
* [ ] The robot gives the right angle after a power cycle in several positions.
* [ ] The code handles an empty result.
