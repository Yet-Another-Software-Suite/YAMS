# Exceptions

Package: `yams.core.exceptions`\
Javadoc: [`yams.core.exceptions`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/package-summary.html)

YAMS throws typed `RuntimeException` subclasses for configuration and runtime errors. All exceptions extend `RuntimeException` so they are unchecked; you do not need to declare or catch them unless you want to handle configuration problems gracefully.

Most exceptions are thrown during motor controller or mechanism construction if required configuration fields are missing.

***

## Exception classes

| Class                                         | Thrown When                                                                            |
| --------------------------------------------- | -------------------------------------------------------------------------------------- |
| [`ArmConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/ArmConfigurationException.html)                   | Required [`ArmConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html) fields are missing or invalid                                     |
| [`DifferentialMechanismConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/DifferentialMechanismConfigurationException.html) | Required [`DifferentialMechanismConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html) fields are missing                              |
| [`DoubleJointedArmConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/DoubleJointedArmConfigurationException.html)      | A joint [`ArmConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html) is missing required fields                                         |
| [`ElevatorConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/ElevatorConfigurationException.html)              | Required [`ElevatorConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html) fields are missing                                           |
| [`FlyWheelConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/FlyWheelConfigurationException.html)              | Required [`FlyWheelConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html) fields are missing                                           |
| [`PivotConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/PivotConfigurationException.html)                 | Required [`PivotConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html) fields are missing                                              |
| [`SmartMotorControllerConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SmartMotorControllerConfigurationException.html)  | The [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html) is invalid or missing required options                |
| [`SwerveDriveConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SwerveDriveConfigurationException.html)           | Required [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html) fields are missing                                        |
| [`MotorNotPresentException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/MotorNotPresentException.html)                    | A mechanism has no motor controller (defined, but not currently thrown by YAMS itself) |
| [`InvalidStageGivenException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/InvalidStageGivenException.html)                  | A gear stage string is not in `"IN:OUT"` format                                        |
| [`NoStagesGivenException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/NoStagesGivenException.html)                      | A [`GearBox`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/GearBox.html) or [`Sprocket`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html) was constructed with an empty stage list                     |

***

## Configuration exception constructors

Most configuration exceptions follow this constructor pattern:

```java
SomeConfigurationException(String message, String result, String remedyFunction)
```

| Parameter        | Description                                             |
| ---------------- | ------------------------------------------------------- |
| `message`        | Description of what is missing or invalid               |
| `result`         | What behavior will be broken without this configuration |
| `remedyFunction` | The builder method to call to fix the problem           |

The remaining exceptions take simpler arguments:

```java
MotorNotPresentException(String mechanismType)
InvalidStageGivenException(String stage)
NoStagesGivenException()
```

***

## Example error handling

```java
try {
    SmartMotorController motor = new SparkWrapper(
        new SparkMax(CANPort.CAN_S0, 1, MotorType.kBrushless),
        DCMotor.getNEO(1),
        config
    );
} catch (SmartMotorControllerConfigurationException e) {
    DriverStation.reportError("Motor config error: " + e.getMessage(), false);
}
```

{% hint style="info" %}
Leave these exceptions uncaught: the stack trace names the config method you need to call. Catching one doesn't keep the robot working. It means the motor controller or mechanism was never built, so the code fails the first time it uses it instead. Fix the config before an event, and catch the exception only to log its message.
{% endhint %}
