// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Millimeters;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.Voltage;

/**
 * Constants for an FTC robot: a mecanum drive, an intake and a flywheel, every motor a FIRST A301.
 * The gains were found in simulation; tune them again on the real robot.
 */
public final class Constants {
  private Constants() {}

  /** The driver's and operator's controllers. */
  public static final class OperatorConstants {
    private OperatorConstants() {}

    public static final int DRIVER_CONTROLLER_PORT = 0;
    public static final int OPERATOR_CONTROLLER_PORT = 1;

    /** Stick deadband. */
    public static final double DEADBAND = 0.05;
  }

  /** The CAN port the A301s are on: the MotionCore's first. */
  public static final CANPort CAN_PORT = CANPort.CAN_D0;

  /** The mecanum drive: four A301s on their 27:1 gearboxes, 104 mm wheels. */
  public static final class DriveConstants {
    private DriveConstants() {}

    public static final int FRONT_LEFT_ID = 1;
    public static final int FRONT_RIGHT_ID = 2;
    public static final int BACK_LEFT_ID = 3;
    public static final int BACK_RIGHT_ID = 4;

    /** The A301's 27:1 gearbox, straight to the wheel. */
    public static final double GEARBOX_REDUCTION = 27;
    public static final Distance WHEEL_DIAMETER = Millimeters.of(104);

    /** Each wheel's location from the robot's center, X forward and Y left: 14 in apart each way. */
    public static final Translation2d FRONT_LEFT = new Translation2d(Inches.of(7), Inches.of(7));
    public static final Translation2d FRONT_RIGHT = new Translation2d(Inches.of(7), Inches.of(-7));
    public static final Translation2d BACK_LEFT = new Translation2d(Inches.of(-7), Inches.of(7));
    public static final Translation2d BACK_RIGHT = new Translation2d(Inches.of(-7), Inches.of(-7));

    /** Simulation only: the robot's mass, a quarter of which each wheel moves. */
    public static final Mass ROBOT_MASS = Pounds.of(30);

    /**
     * Wheel gains, per wheel rotation per second: kV is 12 V over the wheel's free speed. Found in simulation for a 30
     * lb robot: the wheels settle in under 0.3 s.
     */
    public static final double WHEEL_KP = 4;
    public static final double WHEEL_KV = 1.44;

    /** Drive to pose gains, on meters and radians of error: a 1 m move settles in 0.8 s in simulation. */
    public static final double TRANSLATION_KP = 4;
    public static final double ROTATION_KP = 4;

    /** An A301 on 27:1 turns a 104 mm wheel at about 2.7 m/s. */
    public static final LinearVelocity MAX_WHEEL_SPEED = MetersPerSecond.of(2.5);
    public static final LinearVelocity MAX_SPEED = MetersPerSecond.of(2.5);
    public static final AngularVelocity MAX_ANGULAR_SPEED = DegreesPerSecond.of(360);

    /** How close counts as at a pose. */
    public static final Distance POSE_TOLERANCE = Inches.of(1);
    public static final Angle HEADING_TOLERANCE = Degrees.of(3);

    /** Autonomous: drive to the shooting spot, then strafe clear. */
    public static final Pose2d SHOOTING_POSE = new Pose2d(1, 0, Rotation2d.ZERO);
    public static final Pose2d PARK_POSE = new Pose2d(1, 0.5, Rotation2d.ZERO);
  }

  /** The intake: an A301 on its 3:1 gearbox driving a 2 in roller, open loop. */
  public static final class IntakeConstants {
    private IntakeConstants() {}

    public static final int MOTOR_ID = 5;
    public static final double GEARBOX_REDUCTION = 3;
    public static final Distance ROLLER_DIAMETER = Inches.of(2);
    /** Simulation only. */
    public static final Mass ROLLER_MASS = Pounds.of(0.25);

    public static final Voltage INTAKE_VOLTAGE = Volts.of(10);
    public static final Voltage EJECT_VOLTAGE = Volts.of(-8);
    /** Feeding a game piece into the flywheel. */
    public static final Voltage FEED_VOLTAGE = Volts.of(12);
  }

  /** The flywheel: an A301 on its 3:1 gearbox driving a 3 in wheel. */
  public static final class ShooterConstants {
    private ShooterConstants() {}

    public static final int MOTOR_ID = 6;
    public static final double GEARBOX_REDUCTION = 3;
    public static final Distance WHEEL_DIAMETER = Inches.of(3);
    /** Simulation only. */
    public static final Mass WHEEL_MASS = Pounds.of(0.5);

    /**
     * Gains per wheel rotation per second: kV is 12 V over the wheel's 4,500 RPM free speed. With kP 0.4 the
     * simulated flywheel is within 100 RPM of 3,000 RPM in under half a second, without overshooting.
     */
    public static final double KP = 0.4;
    public static final double KV = 0.16;

    public static final AngularVelocity SHOOT_SPEED = RPM.of(3000);
    public static final AngularVelocity SPEED_TOLERANCE = RPM.of(100);
  }
}
