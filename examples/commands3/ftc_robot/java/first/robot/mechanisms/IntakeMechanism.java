// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot.mechanisms;

import static first.robot.Constants.CAN_BUS;
import static first.robot.Constants.IntakeConstants.*;

import com.revrobotics.spark.A301;
import com.revrobotics.util.CANPorts;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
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
 * An intake roller on a FIRST A301, run open loop at a voltage. In YAMS a roller is a {@link FlyWheel}, which gives it
 * telemetry and simulation.
 */
public class IntakeMechanism implements Mechanism {
  private final SmartMotorController motor = new A301Wrapper(
      new A301(CANPorts.fromBusId(CAN_BUS), MOTOR_ID),
      new SmartMotorControllerConfig(this)
          // Open loop: the roller just gets a voltage.
          .withControlMode(ControlMode.OPEN_LOOP)
          .withGearing(new MechanismGearing(GEARBOX_REDUCTION))
          .withZeroPower(MotorMode.COAST)
          // Simulation only: the roller's size and mass.
          .withWheelMomentOfInertia(ROLLER_DIAMETER, ROLLER_MASS)
          .withTelemetry("IntakeMotor", TelemetryVerbosity.HIGH));

  private final FlyWheel roller = new FlyWheel(new FlyWheelConfig()
      .withDiameter(ROLLER_DIAMETER)
      .withTelemetry("Intake", TelemetryVerbosity.HIGH),
      motor);

  /** Stops the roller whenever nothing else is using it. */
  public IntakeMechanism() {
    setDefaultCommand(stop());
  }

  /**
   * Pull a game piece in. Runs until canceled.
   *
   * @return {@link Command}
   */
  public Command intake() {
    return roller.setVoltage(INTAKE_VOLTAGE);
  }

  /**
   * Push a game piece back out. Runs until canceled.
   *
   * @return {@link Command}
   */
  public Command eject() {
    return roller.setVoltage(EJECT_VOLTAGE);
  }

  /**
   * Feed a game piece into the flywheel. Runs until canceled.
   *
   * @return {@link Command}
   */
  public Command feed() {
    return roller.setVoltage(FEED_VOLTAGE);
  }

  /**
   * Stop the roller. Runs until canceled.
   *
   * @return {@link Command}
   */
  public Command stop() {
    return roller.set(0);
  }

  /**
   * The roller's speed.
   *
   * @return Roller speed.
   */
  public AngularVelocity getSpeed() {
    return roller.getSpeed();
  }

  /** Publishes YAMS telemetry. Called from {@link first.robot.Robot#robotPeriodic()}. */
  public void periodic() {
    roller.updateTelemetry();
  }

  /** Steps the YAMS simulation. Run in its own Notifier, started in {@link first.robot.Robot#simulationInit()}. */
  public void simulationPeriodic() {
    roller.simIterate();
  }
}
