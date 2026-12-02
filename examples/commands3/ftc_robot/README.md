# FTC Robot

An FTC robot, every motor a FIRST A301: a mecanum drive on four A301s, an intake roller and a
flywheel. The A301 has no closed loop of its own, so YAMS runs every velocity loop on the
SystemCore and sends the A301s voltages.

* **Drive**: a YAMS `MecanumDrive` with the A301s on their 27:1 gearboxes, 104 mm wheels 14 inches
  apart, and the SystemCore's IMU as the gyro. It drives closed loop and field relative from the
  sticks through a `SwerveInputStream`, or open loop like WPILib's `MecanumDrive` while the left
  bumper is held, and drives to poses in autonomous.
* **Intake**: an A301 on its 3:1 gearbox driving a 2 inch roller, open loop at a voltage.
* **Flywheel**: an A301 on its 3:1 gearbox driving a 3 inch wheel, closed loop at 3,000 RPM.

Every A301 is on the MotionCore's first CAN port, `CANPort.CAN_D0`, set as `CAN_PORT` in
`Constants.java`.

The gains in `Constants.java` were found in simulation for a 30 lb robot. Tune them again on the
real robot: the drive's live tuning is under `/Tuning/Drive`.

This is the Commands v3 version: the drive, intake and flywheel are `Mechanism`s, and the
bindings and autonomous are opmodes.

## Controls

| Controller | Input | Action |
| --- | --- | --- |
| Driver (port 0) | Left stick | Drive, field relative, closed loop |
| Driver | Right stick X | Turn |
| Driver | Left bumper (hold) | Drive open loop, robot relative |
| Driver | Start | Make the way the robot faces the field's forward |
| Operator (port 1) | Right trigger (hold) | Intake |
| Operator | Left trigger (hold) | Eject |
| Operator | Right bumper (hold) | Spin up the flywheel |
| Operator | A (hold, flywheel at speed) | Feed into the flywheel |
| Autonomous ("Shoot And Park") | | Drive 1 m forward while spinning up, shoot, then strafe 0.5 m left |

## Simulation

Run `./gradlew run`, select the "Shoot And Park" autonomous or the "FTC Teleop" teleop in the Sim GUI
and enable it, and watch the robot on the `/Mechanisms/Drive/field` Field2d and the "Drive",
"Intake" and "Shooter" telemetry in AdvantageScope or Elastic. `./gradlew test` runs the intake,
the flywheel and the autonomous in simulation.
