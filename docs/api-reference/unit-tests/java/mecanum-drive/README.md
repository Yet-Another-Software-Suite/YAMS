# mecanum-drive

Four wheel mecanum drives on SPARK MAX, TalonFX and Nova drive motors, driven closed loop and open loop.

## Test classes

| Test class                                | Tests | What it checks                                                                                                                                         |
| ----------------------------------------- | ----- | ------------------------------------------------------------------------------------------------------------------------------------------------------ |
| [MecanumDriveTest](mecanum-drive-test.md) | 32    | Drives a simulated mecanum drive on 3 motor controllers and checks driving closed and open loop, odometry, odometry pods, vision, drive to pose, telemetry, live tuning and its commands. |

## Run the group

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.mechs.MecanumDriveTest"
```
