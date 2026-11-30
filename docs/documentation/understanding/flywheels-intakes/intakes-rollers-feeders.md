---
icon: arrows-spin
---

# Intakes, rollers and feeders

A roller that only needs to push a game piece in or out does not need a speed. Make it a [`FlyWheel`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel) in its own subsystem, with its motor in open loop, and give it a voltage:

```java
// Fragment of FeederSubsystem (Commands v2). spark is the SparkMax for the roller.
private final SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
    .withControlMode(ControlMode.OPEN_LOOP)            // no PID or feedforward
    .withGearing(new MechanismGearing(3))
    .withMomentOfInertia(Inches.of(1), Pounds.of(0.5)) // for the simulation
    .withStatorCurrentLimit(Amps.of(40))
    .withZeroPower(MotorMode.COAST)
    .withTelemetry("FeederMotor", TelemetryVerbosity.HIGH);
private final SmartMotorController motor = new SparkWrapper(spark, DCMotor.getNEO(1), motorConfig);
private final FlyWheel roller = new FlyWheel(
    new FlyWheelConfig().withTelemetry("Feeder", TelemetryVerbosity.HIGH), motor);

public Command feed()
{
  return roller.setVoltage(Volts.of(8));  // push the game piece toward the shooter, until interrupted
}

public Command eject()
{
  return roller.set(-0.8);                // 80% backwards, until interrupted
}

public Command stop()
{
  return roller.set(0);                   // the default command
}
```

[`set`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#set-double-dutycycle) takes a duty cycle from -1 to 1, and [`setVoltage`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#setvoltage-voltage-volts) a voltage. A voltage gives the same push as the battery drains, so prefer it. An intake is the same class with an `intake()` command. In Commands v3, write [`stop()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#commands) as a lowest priority default command, as for the shooter in [Controlling a flywheel](.#controlling-a-flywheel). [How do I set up an intake roller?](../../how-to-mechanisms/how-do-i-set-up-an-intake-roller.md) has complete files for both.
