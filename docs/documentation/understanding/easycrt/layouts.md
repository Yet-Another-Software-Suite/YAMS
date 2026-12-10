---
icon: gears
---

# Gear layouts

There are four common places to put [EasyCRT](./)'s two encoder pinions on a turret. In every one, the gear both pinions mesh with is the shared gear, and its tooth count is what you give [`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt). [How do I set up EasyCRT?](../../how-to-motor-controllers-and-sensors/how-do-i-set-up-easycrt.md) has the code for layouts 1, 2 and 3.

<figure><img src="../../.gitbook/assets/easycrt-layouts.png" alt="Four EasyCRT gear layouts: pinions on the turret gear, on the drive gear, on a common gear, or on a second gear on the drive shaft"><figcaption><p>The four places to put the CRT pinions. Not to scale.</p></figcaption></figure>

## Layouts 1, 2 and 3: use the turret's tooth count

<figure><img src="../../.gitbook/assets/easycrt-shortcut.png" alt="Turret gear, drive gear and encoder pinion in a row: 200 over 40 times 40 over 19 is 200 over 19, so the drive gear cancels"><figcaption><p>A gear that only meshes passes teeth through one for one.</p></figcaption></figure>

When every gear between the pinions and the turret simply meshes with the next one, the gears in between cancel out. Each pinion turns `200 / 19` or `200 / 21` times per turret turn, whichever gear it touches. So in these three layouts you give [`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt) the **turret** gear's tooth count, and `solve` returns the turret angle with no conversion:

| Layout | Where the pinions mesh                                  | Encoder direction                                                            |
| ------ | ------------------------------------------------------- | ---------------------------------------------------------------------------- |
| 1      | On the turret gear                                      | Pinions turn opposite to the turret, so both encoders usually need inverting |
| 2      | On the motor's drive gear, which drives the turret gear | Two meshes away, so the pinions turn the same way as the turret              |
| 3      | On a common gear that meshes with the turret gear       | Two meshes away, the same way as the turret                                  |

<figure><img src="../../.gitbook/assets/easycrt-layout-1-motion.gif" alt="Animation of layout 1: the turret gear turns the drive gear and both encoder pinions, and solve returns the turret angle"><figcaption><p>Layout 1: the pinions mesh with the turret gear.</p></figcaption></figure>

<details>

<summary>Layouts 2 and 3 in motion</summary>

<figure><img src="../../.gitbook/assets/easycrt-layout-2-motion.gif" alt="Animation of layout 2: both encoder pinions mesh with the motor drive gear, which drives the turret gear"><figcaption><p>Layout 2: the pinions mesh with the drive gear.</p></figcaption></figure>

<figure><img src="../../.gitbook/assets/easycrt-layout-3-motion.gif" alt="Animation of layout 3: the turret gear turns the common gear, which turns both encoder pinions"><figcaption><p>Layout 3: the pinions mesh with a common gear.</p></figcaption></figure>

You can also give [`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt) the drive gear's or common gear's own tooth count and scale the result by that stage's [`MechanismGearing`](https://yams.yassrobotics.com/api-reference/java-reference/gearing/mechanism-gearing), as in layout 4. The answer and the unique range in turret turns are the same.

</details>

The code is in [Solve once at startup and seed the motor](../../how-to-motor-controllers-and-sensors/how-do-i-set-up-easycrt.md#solve-once-at-startup-and-seed-the-motor).

## Layout 4: CRT gears on the drive shaft

<figure><img src="../../.gitbook/assets/easycrt-layout-4-motion.gif" alt="Animation of layout 4: a 60 tooth gear shares a shaft with the 40 tooth drive gear, both encoder pinions mesh with the 60 tooth gear, and the shaft angle is scaled to the turret angle"><figcaption><p>Layout 4: the 60 tooth gear on the drive shaft is the shared gear.</p></figcaption></figure>

<figure><img src="../../.gitbook/assets/easycrt-compound.png" alt="A 60 tooth shared gear and a 40 tooth drive gear on the same shaft, with the drive gear meshing with the turret gear, so the tooth counts do not cancel"><figcaption><p>Two different gears on one shaft change the ratio.</p></figcaption></figure>

Both pinions mesh with a second gear, fixed to the same shaft as the motor's drive gear. Two different gears on one shaft don't cancel, so the shortcut doesn't work.

* Give [`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt) the 60 tooth gear. Then `solve` returns the shaft angle.
* Multiply by the shaft-to-turret [`MechanismGearing`](https://yams.yassrobotics.com/api-reference/java-reference/gearing/mechanism-gearing).

The same applies whenever the shared gear sits behind a gearbox stage. The pinions turn the same way as the turret.

{% tabs %}
{% tab title="Java" %}
```java
// Motor: 10:1 gearbox, then the 40 tooth drive gear on the 200 tooth turret gear (5:1).
MechanismGearing motorToTurret = new MechanismGearing(GearBox.fromReductionStages(10, 200.0 / 40));

SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
    .withGearing(motorToTurret)
    .withControlMode(ControlMode.CLOSED_LOOP)
    .withClosedLoopController(20, 0, 0);
SmartMotorController motor = new SparkWrapper(sparkMax, DCMotor.getNEO(1), motorConfig);

// The pinions mesh with a 60 tooth gear on the drive gear's shaft.
// That shaft turns 5 times per turret turn (40 tooth drive gear on the 200 tooth turret gear).
MechanismGearing shaftToTurret = new MechanismGearing(GearBox.fromTeeth(40, 200));
EasyCRT crt = new EasyCRT(60, 19, 21); // gear on the shaft, pinion A, pinion B

crt.solve(encoderA.get(), encoderB.get()).ifPresent(shaftAngle -> {
  // Scale the shaft angle down to the turret, then seed the motor with the turret angle.
  Angle turretAngle = shaftAngle.times(shaftToTurret.getRotorToMechanismRatio());
  motor.setEncoderPosition(turretAngle);
});
```
{% endtab %}

{% tab title="C++" %}
```cpp
// Motor: 10:1 gearbox, then the 40 tooth drive gear on the 200 tooth turret gear (5:1).
yams::gearing::MechanismGearing motorToTurret{
    yams::gearing::GearBox::FromReductionStages({10.0, 200.0 / 40.0})};
motorConfig.WithMotorGearing(motorToTurret);
// ... finish motorConfig and build the SmartMotorController `motor` with it.

// The pinions mesh with a 60 tooth gear on the drive gear's shaft.
// That shaft turns 5 times per turret turn (40 tooth drive gear on the 200 tooth turret gear).
yams::gearing::MechanismGearing shaftToTurret{yams::gearing::GearBox::FromTeeth({40, 200})};
yams::units::EasyCRT crt{60, 19, 21};  // gear on the shaft, pinion A, pinion B

if (auto shaftAngle = crt.Solve(encoderA, encoderB)) {
  // Scale the shaft angle down to the turret, then seed the motor with the turret angle.
  wpi::units::turn_t turretAngle = *shaftAngle * shaftToTurret.GetRotorToMechanismRatio();
  motor.SetEncoderPosition(turretAngle);
}
```
{% endtab %}
{% endtabs %}

Layout 4 also has a shorter unique range. 399 teeth of the 60 tooth gear is `399 / 60 = 6.65` turns of the shaft. That's `6.65 / 5 = 1.33` turns of the turret, against 1.995 in layouts 1 to 3. A bigger gear on the shaft uses the range up faster. The unique range in turret turns is [`getUniqueRange()`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods) multiplied by [`shaftToTurret.getRotorToMechanismRatio()`](https://yams.yassrobotics.com/api-reference/java-reference/gearing/mechanism-gearing#methods).

## Travel that is not centered on zero

[`solve(a, b)`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods) assumes the mechanism's zero is in the middle of its travel, and returns an angle within half the unique range either side of zero. For a turret that goes from 0 to 540 degrees, give the travel:

{% tabs %}
{% tab title="Java" %}
```java
Optional<Angle> angle = crt.solve(encoderA.get(), encoderB.get(), Degrees.of(0), Degrees.of(540));
```
{% endtab %}

{% tab title="C++" %}
```cpp
std::optional<wpi::units::turn_t> angle =
    crt.Solve(encoderA, encoderB, wpi::units::turn_t{0.0}, wpi::units::turn_t{1.5});
```
{% endtab %}
{% endtabs %}

Give the real travel, not the whole unique range. A tighter range leaves fewer candidates, and it keeps a reading taken slightly past an end stop from wrapping to the other end.

<figure><img src="../../.gitbook/assets/easycrt-travel.png" alt="Turret travel of minus 200 to plus 200 degrees is the same motion as minus 1000 to plus 1000 degrees of a drive gear that turns 5 times per turret turn"><figcaption><p>The same motion, as turret angles and as shared gear angles.</p></figcaption></figure>

The travel is in shared gear angles. In layouts 1 to 3 with the turret's tooth count, that is the turret angle. In layout 4, convert the turret's travel to shaft angles first:

```java
// Layout 4: turret travel of -200 to 200 degrees, expressed as shaft angles.
double shaftTurnsPerTurretTurn = shaftToTurret.getMechanismToRotorRatio(); // 5
crt.solve(encoderA.get(), encoderB.get(),
    Degrees.of(-200).times(shaftTurnsPerTurretTurn), Degrees.of(200).times(shaftTurnsPerTurretTurn));
```

<figure><img src="../../.gitbook/assets/easycrt-range.png" alt="Number line of the turret angle showing the 1.995 turn unique range with the turret travel and hard stops inside it"><figcaption><p>The travel has to fit inside the unique range.</p></figcaption></figure>
