---
icon: list-check
---

# How do I set up EasyCRT?

How to set up [EasyCRT](../understanding/easycrt/README.md) on a turret: choose the pinions, zero the encoders, solve once at startup, and check the margin. [Gear layouts](../understanding/easycrt/layouts.md) covers where the pinions can go, and [How do I troubleshoot EasyCRT?](how-do-i-troubleshoot-easycrt.md) what to do when `solve` comes back empty.

{% hint style="info" %}
Coming from the 2026 `EasyCRTConfig` API? See [Upgrading from 2026 to 2027](../upgrading/upgrading-from-2026-to-2027.md#easycrt) for the before and after.
{% endhint %}

The API is on [EasyCRT](../understanding/easycrt/README.md#the-api). `solve` returns an empty `Optional` (`std::nullopt` in C++) when the two readings do not agree on one angle, so your code has to handle that.

**Before you begin:** you need a turret with two absolute encoders on pinions that mesh with one gear. [Gear layouts](../understanding/easycrt/layouts.md) shows where the pinions can go.

{% stepper %}
{% step %}
### Choose tooth counts

The readings repeat together every `lcm(a, b)` teeth of the shared gear, so:

```
unique range (rotations of the shared gear) = lcm(a, b) / shared
```

Pick pinions with no common factor (coprime), so the lcm is their product. Sharing a factor throws range away: 20 and 30 teeth only cover 60 teeth of the shared gear, not 600.

| Pinion A | Pinion B | Teeth covered | Range on a 100 tooth gear | Range on a 200 tooth gear |
| -------- | -------- | ------------- | ------------------------- | ------------------------- |
| 13       | 15       | 195           | 1.95 turns                | 0.975 turns               |
| 17       | 19       | 323           | 3.23 turns                | 1.615 turns               |
| 19       | 21       | 399           | 3.99 turns                | 1.995 turns               |
| 20       | 21       | 420           | 4.20 turns                | 2.10 turns                |
| 25       | 27       | 675           | 6.75 turns                | 3.375 turns               |
| 30       | 31       | 930           | 9.30 turns                | 4.65 turns                |

The range has to be at least your full travel, including how far the mechanism can coast past its soft limits. [`getUniqueRange()`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods) returns it. [`solve(a, b, min, max)`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods) throws an `IllegalArgumentException` if the travel you pass is longer.

To check a pair before you build it:

{% tabs %}
{% tab title="Java" %}
```java
Angle range = new EasyCRT(200, 19, 21).getUniqueRange(); // 1.995 rotations
```
{% endtab %}

{% tab title="C++" %}
```cpp
wpi::units::turn_t range = yams::units::EasyCRT{200, 19, 21}.GetUniqueRange(); // 1.995 rotations
```
{% endtab %}
{% endtabs %}

**Check it:** the range is longer than your travel, with room on both sides.
{% endstep %}

{% step %}
### Zero the encoders and check their direction

<figure><img src="../.gitbook/assets/easycrt-zeroing.gif" alt="Animation: the turret is moved to the middle of its travel, both absolute encoders are zeroed there, and solve then reports angles either side of zero"><figcaption><p>Center the turret, zero both encoders there, then check both directions.</p></figcaption></figure>

<figure><img src="../.gitbook/assets/easycrt-encoder-direction.gif" alt="Animation: with encoder B counting down, solve returns empty; after inverting encoder B so both count up, solve returns the turret angle"><figcaption><p>Both encoders have to count up when the turret turns in its positive direction.</p></figcaption></figure>

[`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt) takes the two readings as they are, so the encoders have to be set up first:

* **Zero both encoders with the mechanism at zero.** Use the vendor tool to set each encoder's offset. If an encoder cannot store an offset, subtract it yourself: [`crt.solve(encoderA.get().minus(offsetA), encoderB.get().minus(offsetB))`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods).
* **Both encoders must count up when the mechanism moves in its positive direction.** A pinion turns the opposite way to the gear it meshes with. So the direction depends on the layout (see [Gear layouts](../understanding/easycrt/layouts.md)). Set the direction on the encoder, or negate the reading before passing it in.
* **Read while the mechanism is still.** The two readings are taken one after the other, so any motion between them looks like disagreement.

{% hint style="warning" %}
Set each offset and inversion in one place only: on the encoder, or in your code before calling `solve`. Doing it in both places gives shifted or mirrored angles.
{% endhint %}

**Check it:** turn the mechanism by hand in its positive direction. Both readings go up.
{% endstep %}

{% step %}
### Solve once at startup and seed the motor

Where the pinions mesh decides which tooth count to give EasyCRT. This is the code for layouts 1, 2 and 3, where the pinions mesh with the turret gear, or with a gear that only meshes with it. Give EasyCRT the turret gear's tooth count, and `solve` returns the turret angle. For layout 4, or travel that isn't centered on zero, see [Gear layouts](../understanding/easycrt/layouts.md).

Two gearings are involved, and they are not the same thing:

* **The motor's gearing** (`motorToTurret`) goes in the [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config) with [`withGearing(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement). It is the whole reduction from the motor to the turret.
* **The shared gear's gearing** is only needed in layout 4, to turn the solved angle into the turret angle.

[`setEncoderPosition(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller#encoder) always takes the turret angle, and applies the motor's gearing itself. The tooth counts in this example are placeholders.

{% tabs %}
{% tab title="Java" %}
For example:

```java
// Motor: 10:1 gearbox, then the 40 tooth drive gear on the 200 tooth turret gear (5:1).
MechanismGearing motorToTurret = new MechanismGearing(GearBox.fromReductionStages(10, 200.0 / 40));

SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
    .withGearing(motorToTurret)
    .withControlMode(ControlMode.CLOSED_LOOP)
    .withClosedLoopController(20, 0, 0);
SmartMotorController motor = new SparkWrapper(sparkMax, DCMotor.getNEO(1), motorConfig);

// Layouts 1, 2 and 3: the 200 tooth turret gear, pinion A, pinion B.
EasyCRT crt = new EasyCRT(200, 19, 21);

// Once, at startup, with the turret still. The result is the turret angle,
// and setEncoderPosition applies motorToTurret itself.
crt.solve(encoderA.get(), encoderB.get()).ifPresent(motor::setEncoderPosition);
```
{% endtab %}

{% tab title="C++" %}
```cpp
// Motor: 10:1 gearbox, then the 40 tooth drive gear on the 200 tooth turret gear (5:1).
yams::gearing::MechanismGearing motorToTurret{
    yams::gearing::GearBox::FromReductionStages({10.0, 200.0 / 40.0})};
motorConfig.WithMotorGearing(motorToTurret);
// ... finish motorConfig and build the SmartMotorController `motor` with it.

// Layouts 1, 2 and 3: the 200 tooth turret gear, pinion A, pinion B.
yams::units::EasyCRT crt{200, 19, 21};

// Once, at startup, with the turret still. The result is the turret angle,
// and SetEncoderPosition applies motorToTurret itself.
if (auto turretAngle = crt.Solve(encoderA, encoderB)) {
  motor.SetEncoderPosition(*turretAngle);
}
```
{% endtab %}
{% endtabs %}

{% hint style="info" %}
Pass [`setEncoderPosition(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller#encoder) the mechanism angle, not the rotor angle: it applies the [`MechanismGearing`](https://yams.yassrobotics.com/api-reference/java-reference/gearing/mechanism-gearing) from the config, so multiplying first would apply the gearing twice. The rotor angle it ends up setting is `turretAngle.times(motorToTurret.getMechanismToRotorRatio())`.
{% endhint %}

{% hint style="warning" %}
Decide what happens when the result is empty. Raising an alert and refusing to move the mechanism is safer than assuming it is at zero.
{% endhint %}

The `BroncBotz_2026` examples have a complete `Turret` class: [Commands v2](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/BroncBotz_2026/java/first/robot/subsystems/Turret.java) and [Commands v3](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands3/BroncBotz_2026/java/first/robot/mechanisms/Turret.java).

**Check it:** after a power cycle, the turret's `mechanism/position` matches its real angle at several positions across the travel.
{% endstep %}

{% step %}
### Check your margin

[`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt) has no tolerance setting. It works the tolerance out from the gears:

* Neighboring candidates predict encoder B readings `gcd(a, b) / b` of a rotation apart. For 19 and 21 teeth that is 1/21 of a rotation, about 17 degrees of encoder B.
* A match is accepted when encoder B is within a quarter of that gap of its prediction, about 4.3 degrees here. Anything further off returns empty instead of a guess.

So the backlash and noise between the two encoders, measured at encoder B, has to stay under a quarter of the gap. To measure what you actually have, log the error yourself while moving the mechanism slowly by hand through its travel:

```java
// The tooth counts given to EasyCRT.
static final int SHARED_GEAR_TEETH = 200;
static final int PINION_B_TEETH = 21;

// Encoder B turns SHARED_GEAR_TEETH / PINION_B_TEETH times per turn of the shared gear.
Angle predictedB = solvedAngle.times((double) SHARED_GEAR_TEETH / PINION_B_TEETH);
// The gap between predicted and real encoder B, wrapped to -0.5 to 0.5 rotations.
double errorRotations = MathUtil.inputModulus(
    predictedB.minus(encoderB.get()).in(Rotations), -0.5, 0.5);
// Must stay well under a quarter of 1 / PINION_B_TEETH (here 1/84 of a rotation).
```

If the error gets near the limit:

* Preload the mechanism to one side of its backlash before reading.
* Use a larger pinion B, or pinions with a bigger tooth difference, which widens the gap.
* Check that both encoder magnets and pinions are secure.

The accuracy of the result comes from encoder A alone: an error on encoder A shows up divided by `shared / a`.

**Check it:** while you move the mechanism slowly by hand through its travel, the error stays well under a quarter of the gap.
{% endstep %}
{% endstepper %}
