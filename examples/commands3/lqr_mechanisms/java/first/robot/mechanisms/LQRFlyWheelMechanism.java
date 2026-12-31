// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot.mechanisms;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SignalsConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.Constants;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.AngularVelocity;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mechanisms.FlyWheel;
import yams.core.gearing.MechanismGearing;
import yams.core.math.LQRConfig;
import yams.core.math.LQRController;
import yams.core.mechanisms.config.FlyWheelConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * A flywheel run by an LQR instead of a PID controller: a NEO turning a 4 in, 1 lb wheel directly.
 *
 * <p>With HIGH telemetry, the LQR's values are tunable live in place of kP, kI and kD, under
 * {@code /Tuning/LQRFlyWheel/FlyWheelMotor/closedloop/lqr}: the velocity tolerance (qelms), the voltage effort
 * (relms), how much the model and the encoder are trusted, and the maximum voltage. Each change rebuilds the LQR
 * while it runs.
 */
public class LQRFlyWheelMechanism implements Mechanism {
  private static final MechanismGearing GEARING = new MechanismGearing(1);
  private static final DCMotor MOTOR = DCMotor.getNeo(1);

  /** The flywheel's LQR: a 1 lb solid wheel of 2 in radius, ½·m·r². */
  private final LQRController lqr = new LQRController(new LQRConfig(MOTOR, GEARING, KilogramSquareMeters.of(0.000585))
      .withFlyWheel(RPM.of(100), RPM.of(30), RPM.of(1))
      .withControlEffort(Volts.of(12))
      .withMaxVoltage(Volts.of(12)));

  private final SmartMotorController motor = new SparkWrapper(
      new SparkMax(CANPort.CAN_S0, Constants.FLYWHEEL_MOTOR_ID, MotorType.kBrushless),
      MOTOR,
      new SmartMotorControllerConfig(this)
          .withControlMode(ControlMode.CLOSED_LOOP)
          // The LQR runs on the SystemCore, on what the SPARK last sent. A SPARK sends its encoder every 20 ms
          // unless told otherwise, so the LQR could act on a reading a whole loop old.
          .withVendorConfig(new SparkMaxConfig().apply(new SignalsConfig()
              .primaryEncoderPositionPeriodMs(5)
              .primaryEncoderVelocityPeriodMs(5)))
          .withClosedLoopController(lqr)
          .withGearing(GEARING)
          .withZeroPower(MotorMode.COAST)
          .withStatorCurrentLimit(Amps.of(40))
          .withMomentOfInertia(Inches.of(4), Pounds.of(1))
          .withTelemetry("FlyWheelMotor", TelemetryVerbosity.HIGH));

  private final FlyWheel flyWheel = new FlyWheel(new FlyWheelConfig()
      .withDiameter(Inches.of(4))
      .withTelemetry("LQRFlyWheel", TelemetryVerbosity.HIGH),
      motor);

  /** Coasts whenever nothing else is using the flywheel. */
  @Override
  public Command idle() {
    return run(coroutine -> {
      flyWheel.setDutyCycleSetpoint(0);
      coroutine.park();
    }).withPriority(Command.LOWEST_PRIORITY).named("LQRFlyWheel.Coast");
  }

  /**
   * Spin the flywheel at a speed until interrupted.
   *
   * @param speed Speed to hold.
   * @return {@link Command}
   */
  public Command spinUp(AngularVelocity speed) {
    // Starts the closed loop controller, which runs the LQR on the SystemCore, if coasting stopped it.
    return flyWheel.run(speed);
  }

  /**
   * The flywheel's speed.
   *
   * @return Speed of the flywheel.
   */
  public AngularVelocity getSpeed() {
    return flyWheel.getSpeed();
  }

  /**
   * The flywheel's LQR, whose values live tuning changes.
   *
   * @return {@link LQRController}
   */
  public LQRController getLQR() {
    return lqr;
  }

  /** Publishes YAMS telemetry. Called from {@link first.robot.Robot#robotPeriodic()}. */
  public void periodic() {
    flyWheel.updateTelemetry();
  }

  /** Steps the YAMS simulation. Run in its own Notifier, started in {@link first.robot.Robot#simulationStart()}. */
  public void simulationPeriodic() {
    flyWheel.simIterate();
  }
}
