# Overview

YAMS (Yet Another Mechanism Suite) is a WPILib vendordep library for FRC robots. It provides a unified motor controller abstraction over REV, CTRE, Thrifty, and FIRST hardware, pre-built mechanism classes for common robot subsystems, and advanced control algorithms, all with simulation support and automatic NetworkTables telemetry. Both Java and C++ are supported with parallel APIs.

This documentation tracks YAMS for WPILib 2027 (`2027_alpha7`), where robot code runs on the SystemCore. Java command bindings ship for both WPILib Commands v2 (`yams.commands2`) and Commands v3 (`yams.commands3`); C++ supports Commands v2. To install it, see [Create a project and install YAMS](https://yams.yassrobotics.com/documentation/tutorials/project-setup).

## Features

* **Motor controller abstraction:** a single [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) interface over SPARK MAX, SPARK FLEX, TalonFX, TalonFXS, Thrifty Nova, and FIRST A301
* **Mechanism classes:** [`Arm`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html), [`Elevator`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html), [`Pivot`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Pivot.html), [`FlyWheel`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/velocity/FlyWheel.html), [`DoubleJointedArm`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DoubleJointedArm.html), [`DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html), and [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html) ([`DoubleJointedArm`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DoubleJointedArm.html) and [`DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html) are Java only)
* **Advanced control:** LQR, exponential motion profiles, trapezoidal profiles, and a derivative-time filter
* **Extended units:** [`YUnits`](https://javadocs.yassrobotics.com/yams/yams/core/units/YUnits.html) constants and [`EasyCRT`](https://javadocs.yassrobotics.com/yams/yams/core/units/EasyCRT.html) multi-encoder absolute position solver
* **Simulation:** built-in sim support for all mechanism classes through WPILib's simulation framework, with one shared [`BatterySim`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html) across every motor controller
* **Commands v2 and v3:** the same mechanisms with `Command` and `Trigger` factories for either WPILib command framework (Java)

## Quick navigation

This space lists what each class and method does. To learn YAMS by building a mechanism step by step, start with the [tutorials](https://yams.yassrobotics.com/documentation/tutorials/project-setup).

* [Java API](java-reference/java.md)
* [C++ API](c++-reference/cpp.md)

## Supported hardware

| Device     | Vendor          | Interface |
| ---------- | --------------- | --------- |
| SPARK MAX  | REV Robotics    | CAN       |
| SPARK FLEX | REV Robotics    | CAN       |
| TalonFX    | CTR Electronics | CAN       |
| TalonFXS   | CTR Electronics | CAN       |
| Nova       | Thrifty Bot     | CAN       |
| A301       | FIRST           | CAN       |
