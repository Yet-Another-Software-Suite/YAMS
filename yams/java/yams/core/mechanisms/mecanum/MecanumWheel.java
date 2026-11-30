// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.mechanisms.mecanum;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;

import java.util.NoSuchElementException;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Force;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Voltage;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.mechanisms.config.MecanumWheelConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.telemetry.MechanismTelemetry;
import yams.core.telemetry.MecanumWheelTelemetry;
import yams.core.telemetry.MecanumWheelTelemetryConfig;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * Mecanum Wheel
 *
 * <p>One wheel of a {@link MecanumDrive}: a drive motor run with closed loop velocity control, or open
 * loop at a duty cycle or voltage. Pass
 * one per corner to {@link yams.core.mechanisms.config.MecanumDriveConfig}, in FL, FR, RL, RR order.
 *
 * <pre>{@code
 * MecanumWheel frontLeft = new MecanumWheel(new MecanumWheelConfig(frontLeftMotor)
 *     .withWheelDiameter(Inches.of(6))
 *     .withLocation(Inches.of(10), Inches.of(11))
 *     .withTelemetry("FrontLeft", TelemetryVerbosity.HIGH));
 * }</pre>
 */
public class MecanumWheel {
  /** Drive motor controller. */
  protected final SmartMotorController m_driveMotorController;
  /** Mecanum wheel configuration. */
  private final MecanumWheelConfig m_config;
  /** Mechanism Telemetry, used for the loop time. */
  private final MechanismTelemetry m_telemetry = new MechanismTelemetry();
  /** Wheel velocity and distance, and drive motor controller telemetry. */
  private MecanumWheelTelemetry m_wheelTelemetry;
  /** Whether the wheel was last driven open loop, with its closed loop controller stopped. */
  private boolean m_openLoop = false;

  /**
   * Create a MecanumWheel.
   *
   * @param config {@link MecanumWheelConfig} for the wheel.
   * @throws NoSuchElementException   if the drive motor controller is not set in the config.
   * @throws IllegalArgumentException if the config has no telemetry name.
   * @throws IllegalArgumentException if the config has no location.
   */
  public MecanumWheel(MecanumWheelConfig config) {
    m_config = config;
    m_driveMotorController = config.getDriveMotor();
    if (m_config.getTelemetryName().isEmpty()) {
      throw new IllegalArgumentException("MecanumWheelConfig must have a telemetry name!");
    }
    if (m_config.getLocation().isEmpty()) {
      throw new IllegalArgumentException("MecanumWheelConfig must have a location!");
    }
  }

  /**
   * Setup telemetry for the wheel; the {@link MecanumWheelTelemetry} config used is either the one
   * supplied via {@link MecanumWheelConfig#withTelemetry(String, MecanumWheelTelemetryConfig)} or a
   * default built from {@link MecanumWheelConfig#getTelemetryVerbosity()} (defaulting to
   * {@link TelemetryVerbosity#HIGH}).
   *
   * @param mechName Telemetry name of the parent {@link MecanumDrive}.
   */
  public void setupTelemetry(String mechName) {
    m_telemetry.setupTelemetry(mechName + "/wheels/" + getName());
    var cfg = m_config.getMecanumWheelTelemetryConfig().orElseGet(() -> new MecanumWheelTelemetryConfig().withTelemetryVerbosity(m_config.getTelemetryVerbosity().orElse(TelemetryVerbosity.HIGH)));
    m_wheelTelemetry = new MecanumWheelTelemetry(cfg);
    m_wheelTelemetry.setupTelemetry(mechName, this);
  }

  /**
   * Get the name of the wheel.
   *
   * @return Name of the wheel.
   */
  public String getName() {
    return m_config.getTelemetryName().orElseThrow();
  }

  /**
   * Get the {@link MecanumWheelConfig} for the wheel.
   *
   * @return {@link MecanumWheelConfig} for the wheel.
   */
  public MecanumWheelConfig getConfig() {
    return m_config;
  }

  /**
   * Drive the wheel at a velocity.
   *
   * @param velocity Velocity of the wheel's surface.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured (e.g. via
   *                                                    {@link MecanumWheelConfig#withWheelRadius(Distance)}).
   */
  public void setVelocity(LinearVelocity velocity) {
    useClosedLoop();
    m_driveMotorController.setVelocity(velocity);
  }

  /**
   * Drive the wheel at a velocity, with an additional feedforward {@link Force} at the wheel, e.g.
   * from a PathPlanner set-point generator.
   *
   * @param velocity         Velocity of the wheel's surface.
   * @param feedforwardForce Feedforward {@link Force} applied at the wheel, along its velocity.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured.
   */
  public void setVelocity(LinearVelocity velocity, Force feedforwardForce) {
    useClosedLoop();
    m_driveMotorController.setVelocity(velocity, feedforwardForce);
  }

  /**
   * Drive the wheel open loop at a duty cycle, without its closed loop controller.
   *
   * @param dutyCycle Duty cycle in [-1, 1]; positive drives the wheel forward.
   */
  public void setDutyCycle(double dutyCycle) {
    useOpenLoop();
    m_driveMotorController.setDutyCycle(Math.max(-1, Math.min(1, dutyCycle)));
  }

  /**
   * Drive the wheel open loop at a voltage, without its closed loop controller.
   *
   * @param voltage Voltage to apply; positive drives the wheel forward.
   */
  public void setVoltage(Voltage voltage) {
    useOpenLoop();
    m_driveMotorController.setVoltage(voltage);
  }

  /**
   * Stop the closed loop controller before driving open loop: one run on the SystemCore would replace
   * the duty cycle or voltage on its next loop.
   */
  private void useOpenLoop() {
    if (!m_openLoop) {
      m_driveMotorController.stopClosedLoopController();
      m_openLoop = true;
    }
  }

  /** Start the closed loop controller again if driving open loop stopped it. */
  private void useClosedLoop() {
    if (m_openLoop) {
      m_driveMotorController.startClosedLoopController();
      m_openLoop = false;
    }
  }

  /**
   * Whether the wheel was last driven open loop, at a duty cycle or voltage.
   *
   * @return True if the wheel is driven open loop.
   */
  public boolean isOpenLoop() {
    return m_openLoop;
  }

  /**
   * Get the measured velocity of the wheel.
   *
   * @return Velocity of the wheel's surface.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured.
   */
  public LinearVelocity getVelocity() {
    return m_driveMotorController.getMeasurementVelocity();
  }

  /**
   * Get the distance the wheel has driven.
   *
   * @return Distance driven by the wheel's surface.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured.
   */
  public Distance getDistance() {
    return m_driveMotorController.getMeasurementPosition();
  }

  /**
   * Get the measured velocity of the wheel in meters per second.
   *
   * @return Velocity of the wheel in meters per second.
   */
  double getVelocityMetersPerSecond() {
    return getVelocity().in(MetersPerSecond);
  }

  /**
   * Get the distance driven by the wheel in meters.
   *
   * @return Distance driven by the wheel in meters.
   */
  double getDistanceMeters() {
    return getDistance().in(Meters);
  }

  /** Update the telemetry of the wheel. */
  public void updateTelemetry() {
    m_driveMotorController.updateTelemetry();
    m_wheelTelemetry.publish(this);
    m_telemetry.updateLoopTime();
  }

  /** Update the simulation of the wheel. */
  public void simIterate() {
    m_driveMotorController.simIterate();
  }

  /**
   * Get the drive {@link SmartMotorController}.
   *
   * @return Drive {@link SmartMotorController}.
   */
  public SmartMotorController getDriveMotorController() {
    return m_driveMotorController;
  }
}
