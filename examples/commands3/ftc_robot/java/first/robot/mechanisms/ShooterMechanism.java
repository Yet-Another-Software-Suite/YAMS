// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot.mechanisms;

import static first.robot.Constants.CAN_BUS;
import static first.robot.Constants.ShooterConstants.*;

import com.revrobotics.spark.A301;
import com.revrobotics.util.CANPorts;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.units.measure.AngularVelocity;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mechanisms.FlyWheel;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.FlyWheelConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.A301Wrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * A flywheel on a FIRST A301. YAMS runs its velocity loop on the SystemCore and sends the A301 a voltage.
 */
public class ShooterMechanism implements Mechanism {
  private final SmartMotorController motor = new A301Wrapper(
      new A301(CANPorts.fromBusId(CAN_BUS), MOTOR_ID),
      new SmartMotorControllerConfig(this)
          .withControlMode(ControlMode.CLOSED_LOOP)
          // A flywheel's velocity loop runs without a motion profile.
          .withClosedLoopController(KP, 0, 0)
          .withFeedforward(new SimpleMotorFeedforward(0, KV))
          .withGearing(new MechanismGearing(GEARBOX_REDUCTION))
          .withZeroPower(MotorMode.COAST)
          // Simulation only: the wheel's size and mass.
          .withWheelMomentOfInertia(WHEEL_DIAMETER, WHEEL_MASS)
          .withTelemetry("ShooterMotor", TelemetryVerbosity.HIGH));

  private final FlyWheel flywheel = new FlyWheel(new FlyWheelConfig()
      .withDiameter(WHEEL_DIAMETER)
      .withTelemetry("Shooter", TelemetryVerbosity.HIGH),
      motor);

  /** Coasts the flywheel whenever nothing else is using it. */
  public ShooterMechanism() {
    setDefaultCommand(coast());
  }

  /**
   * Spin up to the shooting speed and hold it until canceled.
   *
   * @return {@link Command}
   */
  public Command spinUp() {
    return flywheel.run(SHOOT_SPEED);
  }

  /**
   * Let the flywheel coast down. Runs until canceled.
   *
   * @return {@link Command}
   */
  public Command coast() {
    return flywheel.set(0);
  }

  /**
   * True while the flywheel is within {@link first.robot.Constants.ShooterConstants#SPEED_TOLERANCE} of the shooting
   * speed.
   *
   * @return {@link Trigger}
   */
  public Trigger atSpeed() {
    return flywheel.near(SHOOT_SPEED, SPEED_TOLERANCE);
  }

  /**
   * Whether the flywheel is within {@link first.robot.Constants.ShooterConstants#SPEED_TOLERANCE} of the shooting
   * speed.
   *
   * @return True at speed.
   */
  public boolean isAtSpeed() {
    return flywheel.isNear(SHOOT_SPEED, SPEED_TOLERANCE);
  }

  /**
   * The flywheel's speed.
   *
   * @return Flywheel speed.
   */
  public AngularVelocity getSpeed() {
    return flywheel.getSpeed();
  }

  /** Publishes YAMS telemetry. Called from {@link first.robot.Robot#robotPeriodic()}. */
  public void periodic() {
    flywheel.updateTelemetry();
  }

  /** Steps the YAMS simulation. Run in its own Notifier, started in {@link first.robot.Robot#simulationInit()}. */
  public void simulationPeriodic() {
    flywheel.simIterate();
  }
}
