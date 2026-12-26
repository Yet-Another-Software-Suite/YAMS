// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers.simulation;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Microsecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.UUID;
import java.util.function.Supplier;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.gearing.MechanismGearing;
import yams.core.math.DerivativeTimeFilter;
import yams.core.motorcontrollers.SimSupplier;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.SmartMotorControllerConfig;

/**
 * ElevatorSim Supplier simulates an elevator mechanism using WPILib's
 * {@link org.wpilib.simulation.ElevatorSim}.
 *
 * <p>This supplier steps WPILib's {@code ElevatorSim} physics model each control loop and exposes
 * the resulting height, linear velocity, current draw, and voltage through the
 * {@link yams.core.motorcontrollers.SimSupplier} interface. Because {@code ElevatorSim} operates in linear
 * units (meters), positions and velocities are converted to and from mechanism (angular) units
 * using the associated {@link yams.core.motorcontrollers.SmartMotorController}'s config.
 *
 * <h2>Example</h2>
 *
 * <pre>{@code
 * // 1. Build the WPILib elevator physics model
 * ElevatorSim elevatorPhysics = new ElevatorSim(
 *     DCMotor.getNeo(1),
 *     10.0,                 // gear ratio (rotor/mechanism)
 *     5.0,                  // carriage mass (kg)
 *     Units.inchesToMeters(1.0), // drum radius (meters)
 *     0.0,                  // minimum height (meters)
 *     1.5,                  // maximum height (meters)
 *     true,                 // simulate gravity
 *     0.0);                 // starting height (meters)
 *
 * // 2. Configure and build the YAMS smart motor controller
 * SmartMotorController motor = new SparkMaxController(
 *     new SmartMotorControllerConfig()
 *         .withGearing(new MechanismGearing(10.0))
 *         .withClosedLoopControlPeriod(Milliseconds.of(20)));
 *
 * // 3. Wrap physics model in the supplier and register it
 * ElevatorSimSupplier sim = new ElevatorSimSupplier(elevatorPhysics, motor);
 * motor.getConfig().withSimSupplier(sim);
 * }</pre>
 */
public class ElevatorSimSupplier implements SimSupplier {
  private final ElevatorSim                sim;
  private final SmartMotorControllerConfig<?> config;
  private final MechanismGearing           mechGearing;
  private final DCMotor                    motor;
  private final UUID                       uuid;
  private final Supplier<Double>           motorDutyCycleSupplier;
  /** The duty cycle of every motor in the simulation, from this motor controller's. */
  private final java.util.function.DoubleUnaryOperator mechanismDutyCycle;
  private final Supplier<Double>           pos;
  private final Supplier<Double>           mps;
  private final DerivativeTimeFilter       mpsps;
  private final LinearFilter               supplyCurrentFilter;
  /**
   * Supply current, filtered once per simulation step. Reading it does not step the filter, so
   * every reader of a step, such as the battery, telemetry and followers, sees the same value.
   */
  private double supplyCurrentAmps = 0;
  /** Stator current of the last step, read before it, which uses up the input voltage. */
  private double statorCurrentAmps = 0;
  private final Time                       simPeriod;
  private boolean                          inputFed   = false;
  private boolean                          simUpdated = false;

  /**
   * Construct the ElevatorSim supplier
   *
   * @param simulation           Simulation instance
   * @param smartMotorController SMC for the ElevatorSim.
   */
  public ElevatorSimSupplier(ElevatorSim simulation, SmartMotorController smartMotorController) {
    sim = simulation;
    config = smartMotorController.getConfig();
    mechGearing = config.getGearing();
    motor = smartMotorController.getDCMotor();
    uuid = smartMotorController.m_batterySimUUID;
    // A mechanism's motors apply each motor controller's own output.
    motorDutyCycleSupplier = () -> smartMotorController.getMechanismDutyCycle(smartMotorController.getDutyCycle());
    mechanismDutyCycle = smartMotorController::getMechanismDutyCycle;
    pos = sim::getPosition;
    mps = sim::getVelocity;
    simPeriod = config.getSimulationPeriod();
    // It differentiates the rotor's velocity, so it starts from rest and not from the height.
    mpsps = new DerivativeTimeFilter(0, simPeriod);
    // Based off comment from https://github.com/wpilibsuite/allwpilib/issues/8691
    supplyCurrentFilter = LinearFilter.singlePoleIIR(Milliseconds.of(100).in(Seconds), simPeriod.in(Seconds));
  }

  @Override
  public void updateSimState() {
    if (!isInputFed()) {
      sim.setInputVoltage(motorDutyCycleSupplier.get() * SystemcoreSim.getVInVoltage());
      SystemcoreSim.setVInVoltage(BatterySim.calculateVoltage(uuid, getSupplyCurrent()));
    }
    if (!simUpdated) {
      starveInput();
      if (!RobotState.isEnabled()) {
        // A disabled robot's motors get no power, so the mechanism coasts or falls.
        sim.setInputVoltage(0);
      }
      // Read before the step, which uses up the input voltage the current is drawn with.
      statorCurrentAmps = sim.getMotorCurrent();
      supplyCurrentAmps = supplyCurrentFilter.calculate(motorDutyCycleSupplier.get() * statorCurrentAmps);
      sim.update(simPeriod.in(Seconds));
      feedUpdateSim();
    }
  }

  @Override
  public boolean getUpdatedSim() {
    return simUpdated;
  }

  @Override
  public void feedUpdateSim() {
    simUpdated = true;
  }

  @Override
  public void starveUpdateSim() {
    simUpdated = false;
  }

  @Override
  public boolean isInputFed() {
    return inputFed;
  }

  @Override
  public void feedInput() {
    inputFed = true;
  }

  @Override
  public void starveInput() {
    inputFed = false;
  }

  @Override
  public void setMechanismStatorDutyCycle(double dutyCycle) {
    feedInput();
    sim.setInputVoltage(mechanismDutyCycle.applyAsDouble(dutyCycle) * getMechanismSupplyVoltage().in(Volts));
  }

  @Override
  public Voltage getMechanismSupplyVoltage() {
    return Volts.of(SystemcoreSim.getVInVoltage());
  }

  @Override
  public Voltage getMechanismStatorVoltage() {
    // The voltage the simulated motor was given. Worked out from the mechanism's torque or speed
    // instead, it would be off by the gear ratio, since the motor's equation is for the rotor.
    return Volts.of(sim.getInput(0));
  }

  @Override
  public void setMechanismStatorVoltage(Voltage volts) {
    feedInput();
    final double supplyVolts = getMechanismSupplyVoltage().in(Volts);
    sim.setInputVoltage(supplyVolts == 0 ? volts.in(Volts)
        : mechanismDutyCycle.applyAsDouble(volts.in(Volts) / supplyVolts) * supplyVolts);
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public Angle getMechanismPosition() {
    return config.convertToMechanism(Meters.of(pos.get()));
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public void setMechanismPosition(Angle position) {
    sim.setState(config.convertFromMechanism(position).in(Meters), mps.get());
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public Angle getRotorPosition() {
    return getMechanismPosition().times(mechGearing.getMechanismToRotorRatio());
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public AngularVelocity getMechanismVelocity() {
    return config.convertToMechanism(MetersPerSecond.of(mps.get()));
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public void setMechanismVelocity(AngularVelocity velocity) {
    sim.setState(pos.get(), config.convertFromMechanism(velocity).in(MetersPerSecond));
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public AngularVelocity getRotorVelocity() {
    return getMechanismVelocity().times(mechGearing.getMechanismToRotorRatio());
  }

  @Override
  public Current getStatorCurrent() {
    return Amps.of(statorCurrentAmps);
  }

  @Override
  public Current getSupplyCurrent() {
    // For a BLDC driven by a switching converter, power is conserved across the duty-cycle
    // transformation: supplyVoltage * supplyCurrent = statorVoltage * statorCurrent, and
    // statorVoltage = dutyCycle * supplyVoltage, so supplyCurrent = dutyCycle * statorCurrent.
    // It is filtered once per step, in updateSimState().
    return Amps.of(supplyCurrentAmps);
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public AngularAcceleration getRotorAcceleration() {
    return RotationsPerSecond.per(Microsecond).of(mpsps.derivative(getRotorVelocity().in(RotationsPerSecond)));
  }
}
