---
icon: chart-line
---

# Exponential profiles

This page explains what an exponential profile is, when to use one, and how YAMS sets one up. [Tune an exponential profile](tune.md) tunes one on a real mechanism, and [How do I use exponential profiles?](../../how-to-motor-controllers-and-sensors/how-do-i-use-exponential-profiles.md) is the short version.

## What is a motion profile?

A motion profile is a trajectory that defines how a mechanism should move from one position to another over time. Instead of commanding a mechanism to instantly jump to a target position (which would require infinite acceleration), motion profiles generate a smooth path that respects the physical limitations of your system.

Motion profiles output a series of intermediate setpoints (position and velocity) that your closed-loop controller tracks. This results in:

* **Predictable motion:** you know how long a move will take.
* **Smooth transitions:** no jerky moves that stress the mechanism.
* **Controlled acceleration:** no excessive current draw or brownouts.

## Trapezoidal vs exponential profiles

<figure><img src="../../.gitbook/assets/exponential-profile-compare.png" alt="Two graphs. Setpoint velocity over time: a trapezoidal profile ramps in a straight line to a flat top, an exponential profile rises quickly and curves over near top speed. Acceleration against speed: the motor&#x27;s available acceleration falls to zero at top speed, the exponential profile follows it, and the trapezoidal profile asks for a constant acceleration the motor cannot give at high speed"><figcaption><p>The two profiles, and why the motor can follow one more easily than the other.</p></figcaption></figure>

### Trapezoidal profiles

Trapezoidal profiles are the most common type. The name comes from the trapezoidal shape of the velocity-time graph.

**Key characteristics:**

* Constant acceleration until max velocity is reached
* Cruise at max velocity (if distance is long enough)
* Constant deceleration to stop at target
* Assumes unlimited torque during acceleration phases

**When trapezoidal profiles struggle:**

* When a disturbance knocks the mechanism off the profile
* When the motor cannot actually provide the commanded acceleration
* When current limiting reduces available torque

### Exponential profiles

Exponential profiles model how DC motors actually behave. Instead of assuming constant acceleration, they account for the motor's torque-speed curve and the system's physical dynamics.

**Key characteristics:**

* Acceleration naturally decreases as velocity increases (following motor physics)
* Models the mechanism with a kV (velocity constant) and a kA (acceleration constant)
* More accurately represents what the motor can actually achieve
* Better disturbance rejection

{% hint style="info" %}
Exponential profiles are named for the exponential approach to maximum velocity, which mirrors the natural response of a first-order system like a DC motor.
{% endhint %}

<figure><img src="../../.gitbook/assets/exponential-profile-tracking.gif" alt="Animation of a 12 volt motor following each profile. With the trapezoidal profile the measured velocity falls behind the setpoint as the speed rises and the motor saturates at 12 volts. With the exponential profile the measured velocity stays on the setpoint"><figcaption><p>A simulated 12 V motor following each profile. The trapezoidal profile asks for more than the motor has left at speed.</p></figcaption></figure>

## The physics behind exponential profiles

DC motors produce torque proportional to current. However, as the motor spins faster, back-EMF reduces the effective voltage across the windings, which reduces current and therefore torque.

The relationship is:

$$V = kS + kV \cdot \omega + kA \cdot \alpha$$

Where:

* **V** = Applied voltage
* **kS** = Static friction voltage (voltage to overcome stiction)
* **kV** = Velocity constant (volts per unit velocity)
* **kA** = Acceleration constant (volts per unit acceleration)
* **ω** = Angular velocity
* **α** = Angular acceleration

Rearranging for acceleration:

$$\alpha = \frac{V - kS - kV \cdot \omega}{kA}$$

This shows that as velocity (ω) increases, the available acceleration (α) decreases. This is the fundamental insight that exponential profiles capture.

## When to use each profile type

| Situation                               | Recommended Profile      | Why                                                                                                                                                           |
| --------------------------------------- | ------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Motor is always current-limited         | Trapezoidal              | Current limiting makes torque roughly constant regardless of speed                                                                                            |
| Motor is never current-limited          | Exponential              | Motor follows natural torque-speed curve                                                                                                                      |
| Sometimes current-limited               | Hybrid (not yet in YAMS) | See the [trapezoidal/exponential profiling whitepaper](https://www.chiefdelphi.com/t/whitepaper-trapezoidal-exponential-motion-profiling/443468/12?u=nstrike) |
| Heavy mechanism with adequate motor     | Exponential              | Gravity/friction dominate, exponential handles disturbances better                                                                                            |
| Lightweight mechanism                   | Either                   | Both work well when inertia is low                                                                                                                            |
| Mechanism with significant disturbances | Exponential              | Better recovery when knocked off profile                                                                                                                      |
| Precise timing required                 | Trapezoidal              | Deterministic duration calculation                                                                                                                            |

{% hint style="success" %}
**Rule of thumb:** start with a trapezoidal profile. If it works, keep it. Switch to an exponential profile when the mechanism falls behind a trapezoidal profile as it speeds up, or gets knocked off it. If the motor sits at its current limit for most of the move, stay with the trapezoidal profile.
{% endhint %}

## Exponential profiles in YAMS

YAMS provides [`ExponentialProfilePIDController`](https://yams.yassrobotics.com/api-reference/java-reference/math/exponential-profile-pid-controller) (`yams.core.math.ExponentialProfilePIDController`), which combines an exponential motion profile with a PID controller and has factory methods for the profile's constraints. In a [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config) you set the PID gains with [`withClosedLoopController(kP, kI, kD)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control) and the profile with [`withExponentialProfile(constraints)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control), instead of a trapezoidal profile ([`withTrapezoidalProfile`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-closed-loop-control)) or no profile at all.

Exponential profiles in YAMS follow the same idea as CTRE's Motion Magic Expo, on every supported motor controller. CTRE's documentation is a good companion to this page:

{% embed url="https://v6.docs.ctr-electronics.com/en/latest/docs/api-reference/device-specific/talonfx/motion-magic.html#motion-magic-expo" %}

### What you set

An exponential profile is defined by a kV and a kA, and those are what you tune, exactly as CTRE's documentation describes. What YAMS adds is a way to get **starting values** for them without measuring anything: you give the **maximum voltage** and one of two descriptions of the mechanism, and YAMS works out a kV and a kA to start from:

| You give                                                                                        | YAMS works out the starting kV and kA from                                                  |
| ----------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------- |
| Maximum voltage, the motor, and the mechanism's moment of inertia (or its mass and drum radius) | The motor and the load it has to move                                                       |
| Maximum voltage, a maximum velocity and a maximum acceleration                                  | `kV = maximum voltage / maximum velocity` and `kA = maximum voltage / maximum acceleration` |

The second row is the same relationship [CTRE's Motion Magic Expo documentation](https://v6.docs.ctr-electronics.com/en/latest/docs/api-reference/device-specific/talonfx/motion-magic.html#motion-magic-expo) gives: dividing the voltage by kV gives the maximum velocity of the profile, and dividing it by kA gives its maximum acceleration from a standstill. CTRE's page is the best description of exponential profiles there is, and this page is meant to agree with it. If the two ever differ, CTRE's is right.

From there you adjust kV and kA directly, either [live](tune.md#refine-the-profile-live) or by passing your own with `ExponentialProfile.Constraints.fromCharacteristics(maxVoltage, kV, kA)`.

[`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config) takes all of these directly:

```java
.withExponentialProfile(Volts.of(10), DCMotor.getKrakenX60(1), KilogramSquareMeters.of(0.5))  // arm or flywheel; also sets the moment of inertia
.withExponentialProfile(Volts.of(10), DCMotor.getKrakenX60(2), Kilograms.of(8), Inches.of(1)) // elevator
.withExponentialProfile(Volts.of(10), RotationsPerSecond.of(2), RotationsPerSecondPerSecond.of(8))
```

### Creating constraints

YAMS provides factory methods to create exponential profile constraints for common mechanism types. These are fragments: `gearing` is your [`MechanismGearing`](https://yams.yassrobotics.com/api-reference/java-reference/gearing/mechanism-gearing), the same one you give [`withGearing`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement).

{% tabs %}
{% tab title="Elevator" %}
```java
ExponentialProfile.Constraints constraints = ExponentialProfilePIDController.createElevatorConstraints(
    Volts.of(12),        // Maximum voltage during profile
    DCMotor.getNEO(2),   // Motor type and quantity
    Pounds.of(15),       // Carriage mass
    Inches.of(1),        // Drum radius (or sprocket pitch radius)
    gearing              // MechanismGearing object
);
```
{% endtab %}

{% tab title="Arm" %}
```java
ExponentialProfile.Constraints constraints = ExponentialProfilePIDController.createArmConstraints(
    Volts.of(12),        // Maximum voltage during profile
    DCMotor.getKrakenX60(1), // Motor type and quantity
    Pounds.of(8),        // Arm mass (at center of mass)
    Inches.of(18),       // Arm length (to center of mass)
    gearing              // MechanismGearing object
);
```
{% endtab %}

{% tab title="Flywheel" %}
```java
ExponentialProfile.Constraints constraints = ExponentialProfilePIDController.createFlywheelConstraints(
    Volts.of(12),        // Maximum voltage during profile
    DCMotor.getFalcon500(1), // Motor type and quantity
    Pounds.of(2),        // Flywheel mass
    Inches.of(2),        // Flywheel radius
    gearing              // MechanismGearing object
);
```
{% endtab %}

{% tab title="Custom" %}
If the factory methods don't fit your use case, you can create constraints directly:

```java
ExponentialProfile.Constraints constraints = ExponentialProfilePIDController.createConstraints(
    Volts.of(12),                    // Maximum voltage
    RotationsPerSecond.of(100),      // Maximum velocity (kV derived)
    RotationsPerSecondPerSecond.of(200) // Maximum acceleration (kA derived)
);
```
{% endtab %}

{% endtabs %}

### Using with SmartMotorControllerConfig

```java
SmartMotorControllerConfig config = new SmartMotorControllerConfig(this)
    .withControlMode(ControlMode.CLOSED_LOOP)
    .withClosedLoopController(30, 0, 0) // kP, kI, kD
    .withExponentialProfile(ExponentialProfilePIDController.createElevatorConstraints(
        Volts.of(12),
        DCMotor.getNEO(2),
        Pounds.of(15),
        Inches.of(1),
        gearing
    ))
    .withGearing(gearing)
    .withFeedforward(new ElevatorFeedforward(0, 0.5, 0, 0))
    .withTelemetry("Elevator", TelemetryVerbosity.HIGH);
```

## Motor controller support

| Motor Controller         | Trapezoidal Profile                         | Exponential Profile           | Notes                              |
| ------------------------ | ------------------------------------------- | ----------------------------- | ---------------------------------- |
| TalonFX (Kraken, Falcon) | On-device (Motion Magic)                    | On-device (Motion Magic Expo) | Best performance                   |
| TalonFXS                 | On-device (Motion Magic)                    | On-device (Motion Magic Expo) | Best performance                   |
| SparkMax/SparkFlex       | On-device (MAXMotion)                       | SystemCore                    | Exponential runs on the SystemCore |
| Thrifty Nova             | On-device (position), SystemCore (velocity) | SystemCore                    | Exponential runs on the SystemCore |
| FIRST A301               | SystemCore                                  | SystemCore                    | Every loop runs on the SystemCore  |

{% hint style="info" %}
When exponential profiles run on the SystemCore, there's slightly more latency compared to on-device execution. However, the profile calculation is still very fast and suitable for most mechanisms.
{% endhint %}

## More on exponential profiles

| Page | What it covers |
| --- | --- |
| [Tune an exponential profile](tune.md) | Setting the maximum voltage, the feedforward and starting values, measuring kV and kA, refining the profile live, and tuning the PID, with what to try if it does not work. |
| [Example: an elevator](example.md) | A complete Commands v2 elevator subsystem with an exponential profile. |

## Further reading

* [CTRE Motion Magic Expo Documentation](https://v6.docs.ctr-electronics.com/en/latest/docs/api-reference/device-specific/talonfx/motion-magic.html#motion-magic-expo): CTRE's explanation of exponential profiles
* [How do I use exponential profiles?](../../how-to-motor-controllers-and-sensors/how-do-i-use-exponential-profiles.md): the short version
* [Trapezoidal/Exponential Motion Profiling Whitepaper](https://www.chiefdelphi.com/t/whitepaper-trapezoidal-exponential-motion-profiling/443468/12?u=nstrike): hybrid profiling
* [WPILib Tuning Guide](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/tuning-turret.html): PID and feedforward tuning in general
