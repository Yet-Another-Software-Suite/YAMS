// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Milliseconds;
import org.wpilib.simulation.DriverStationSim;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Volts;

import com.thrifty.canEncoder.CanEncoder;
import com.thrifty.core.Motor.FeedbackSensorType;
import com.thrifty.core.MotorControl;
import com.thrifty.nova.Nova;
import java.util.Arrays;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
import org.wpilib.simulation.AlertSim;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.local.NovaWrapper;
import yams.core.motorcontrollers.simulation.NovaSimSupplier;
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;
import yams.helpers.SmartMotorControllerTestSubsystem;

/**
 * Tests what a {@link NovaWrapper} sends to the Nova, read back from it, and the configs it rejects:
 * the Nova runs every closed loop but an LQR, an exponential profile, a velocity profile and a
 * feedforward without a trapezoidal profile, so options only the SystemCore's closed loop applies
 * are rejected for the others.
 */
public class NovaConfigTest {
  /** Motor rotations per mechanism rotation. */
  private static final double kGearRatio = 12;

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
  }

  @AfterEach
  void endTest() {
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }

  private static SmartMotorControllerConfig config(String name) {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withSubsystem(new SmartMotorControllerTestSubsystem())
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
        .withStatorCurrentLimit(Amps.of(40))
        .withControlMode(ControlMode.CLOSED_LOOP)
        .withClosedLoopController(4, 0, 0)
        .withTelemetry("NovaConfigTest " + name, TelemetryVerbosity.LOW);
  }

  private static void assertEventually(BooleanSupplier condition, String what) throws InterruptedException {
    assertTrue(AbsoluteEncoderCases.eventually(condition), what);
  }

  /** The closed loop runs on the SystemCore, at its 20 ms period, rather than on the Nova at 1 ms. */
  private static void assertOnSystemCore(NovaWrapper smc, String what) {
    assertEquals(20, smc.getClosedLoopControllerPeriod().in(Milliseconds), 1e-9, what + " runs on the SystemCore");
  }

  private static void assertOnNova(NovaWrapper smc, String what) {
    assertEquals(1, smc.getClosedLoopControllerPeriod().in(Milliseconds), 1e-9, what + " runs on the Nova");
  }

  /** Whether the alert that a feedforward isn't applied on the Nova without a trapezoidal profile is active for smc. */
  private static boolean feedforwardWithoutProfileAlert(NovaWrapper smc) {
    return Arrays.stream(AlertSim.getActive())
        .anyMatch(alert -> alert.text.startsWith(smc.getName() + " has a feedforward but no trapezoidal profile"));
  }

  /**
   * The Nova applies its motion profile slot's kS, kV, kA and kG only in a motion profile, so a feedforward without a
   * trapezoidal profile runs on the SystemCore, which applies it, with an alert saying why. One whose gains are all zero
   * counts too, as live tuning can change them, and so does one on SLOT_1, which can be switched to later.
   */
  @Test
  void feedforwardWithoutAMotionProfileRunsOnTheSystemCore() {
    final NovaWrapper velocity = new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("velocity kS and kV").withFeedforward(new SimpleMotorFeedforward(0.1, 1, 0)));
    assertOnSystemCore(velocity, "a velocity loop's kS and kV");
    assertTrue(feedforwardWithoutProfileAlert(velocity), "a velocity loop's kS and kV alert");

    final NovaWrapper arm = new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("arm kG").withFeedforward(new ArmFeedforward(0.1, 0.2, 0, 0)));
    assertOnSystemCore(arm, "an arm's kS and kG");
    assertTrue(feedforwardWithoutProfileAlert(arm), "an arm's kS and kG alert");

    final NovaWrapper zero = new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("zero feedforward").withFeedforward(new SimpleMotorFeedforward(0, 0, 0)));
    assertOnSystemCore(zero, "a feedforward of 0");
    assertTrue(feedforwardWithoutProfileAlert(zero), "a feedforward of 0 alert");

    final NovaWrapper slot1 = new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("slot 1 feedforward").withClosedLoopController(4, 0, 0, ClosedLoopControllerSlot.SLOT_1)
            .withFeedforward(new SimpleMotorFeedforward(0.1, 1, 0), ClosedLoopControllerSlot.SLOT_1));
    assertOnSystemCore(slot1, "a feedforward on SLOT_1");
    assertTrue(feedforwardWithoutProfileAlert(slot1), "a feedforward on SLOT_1 alert");

    final NovaWrapper profiled = new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("feedforward with profile").withFeedforward(new ArmFeedforward(0.1, 0.2, 1, 0.1))
            .withTrapezoidalProfile(RotationsPerSecond.of(1), RotationsPerSecondPerSecond.of(2)));
    assertOnNova(profiled, "a profiled feedforward");
    assertFalse(feedforwardWithoutProfileAlert(profiled), "a profiled feedforward alert");

    final NovaWrapper pid = new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1), config("PID only"));
    assertOnNova(pid, "a PID");
    assertFalse(feedforwardWithoutProfileAlert(pid), "a PID alert");

    // An exponential profile runs on the SystemCore anyway, so its feedforward isn't the reason.
    final NovaWrapper exponential = new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("exponential profile feedforward").withFeedforward(new SimpleMotorFeedforward(0.1, 1, 0))
            .withExponentialProfile(Volts.of(12), RotationsPerSecond.of(10), RotationsPerSecondPerSecond.of(20)));
    assertOnSystemCore(exponential, "an exponential profile");
    assertFalse(feedforwardWithoutProfileAlert(exponential), "an exponential profile alert");

    for (var smc : new NovaWrapper[] {velocity, arm, zero, slot1, profiled, pid, exponential}) {
      smc.close();
    }
    assertFalse(feedforwardWithoutProfileAlert(velocity), "closing clears the alert");
  }

  /**
   * The Nova applies its profile and feedforward only to a position target, so a velocity setpoint with a
   * trapezoidal profile runs on the SystemCore, and the next position setpoint on the Nova again.
   */
  @Test
  void profiledVelocitySetpointRunsOnTheSystemCore() {
    final NovaWrapper smc = new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNEO(1),
        config("profiled velocity").withFeedforward(new SimpleMotorFeedforward(0, 1, 0))
            .withTrapezoidalProfile(RotationsPerSecond.of(1), RotationsPerSecondPerSecond.of(2)));
    assertOnNova(smc, "no setpoint");
    smc.setVelocity(RotationsPerSecond.of(1));
    assertOnSystemCore(smc, "a profiled velocity setpoint");
    smc.setPosition(Rotations.of(1));
    assertOnNova(smc, "a profiled position setpoint");
    smc.setVelocity(RotationsPerSecond.of(1));
    assertOnSystemCore(smc, "a second velocity setpoint");
    smc.close();

    final NovaWrapper pid = new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNEO(1), config("PID velocity"));
    pid.setVelocity(RotationsPerSecond.of(1));
    assertOnNova(pid, "a velocity setpoint without a profile");
    pid.close();
  }

  /**
   * Like the Nova, the simulated Nova applies its motion profile slot's feedforward only in a motion profile, a velocity
   * request's feedforward, and a position request's not at all.
   */
  @Test
  void simulatedNovaAppliesFeedforwardAsTheNovaDoes() throws InterruptedException {
    final Nova nova = DeviceCreator.createNova();
    final NovaWrapper smc = new NovaWrapper(nova, DCMotor.getNeo(1),
        config("simulated feedforward").withClosedLoopController(0, 0, 0)
            .withFeedforward(new ArmFeedforward(0, 2, 0, 0))
            .withTrapezoidalProfile(RotationsPerSecond.of(1), RotationsPerSecondPerSecond.of(2))
            .withMomentOfInertia(Inches.of(12), Pounds.of(1)));
    assertEventually(() -> Math.abs(nova.status().Mp0.getKG() - 2) < 1e-6, "kG on the Nova");
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    final NovaSimSupplier sim = (NovaSimSupplier) smc.getSimSupplier().orElseThrow();

    sim.setControlRequest(MotorControl.voltagePosition(0).withFeedForward(3));
    sim.updateSimState();
    assertEquals(0, sim.getMechanismStatorVoltage().in(Volts), 0.05, "a position request: no kG and no request feedforward");

    sim.setControlRequest(MotorControl.voltageVelocity(0).withFeedForward(3));
    sim.updateSimState();
    assertEquals(3, sim.getMechanismStatorVoltage().in(Volts), 0.05, "a velocity request: its feedforward, but no kG");

    sim.setControlRequest(MotorControl.motionProfile(0));
    sim.updateSimState();
    assertEquals(2, sim.getMechanismStatorVoltage().in(Volts), 0.05, "a motion profile: kG");
    smc.close();
  }

  @Test
  void systemCoreOptionsNeedTheSystemCoresClosedLoop() {
    assertThrows(SmartMotorControllerConfigurationException.class,
        () -> new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1), config("temperature cutoff").withTemperatureCutoff(Celsius.of(70))));
    assertThrows(SmartMotorControllerConfigurationException.class,
        () -> new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1), config("maximum voltage").withClosedLoopControllerMaximumVoltage(Volts.of(6))));
    // An exponential profile runs on the SystemCore, which applies them.
    assertDoesNotThrow(() -> new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("exponential profile temperature cutoff").withTemperatureCutoff(Celsius.of(70))
            .withExponentialProfile(Volts.of(12), RotationsPerSecond.of(10), RotationsPerSecondPerSecond.of(20))));
  }

  /** The closed loop tolerance is the allowable error of the Nova's slots with a PID, in mechanism rotations. */
  @Test
  void toleranceIsTheSlotsAllowableError() throws InterruptedException {
    final Nova nova = DeviceCreator.createNova();
    new NovaWrapper(nova, DCMotor.getNeo(1), config("tolerance").withClosedLoopController(4, 0, 0, ClosedLoopControllerSlot.SLOT_1).withClosedLoopTolerance(Degrees.of(9)));
    assertEventually(() -> Math.abs(nova.status().Pid0.getAllowableError() - 0.025) < 1e-6, "slot 0 allowable error");
    assertEventually(() -> Math.abs(nova.status().Pid1.getAllowableError() - 0.025) < 1e-6, "slot 1 allowable error");
  }

  @Test
  void novaHasTwoSlots() {
    assertThrows(SmartMotorControllerConfigurationException.class,
        () -> new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1), config("slot 2").withClosedLoopController(4, 0, 0, ClosedLoopControllerSlot.SLOT_2)));
  }

  @Test
  void slotOneGainsGoToTheNovasSecondSlot() throws InterruptedException {
    final Nova nova = DeviceCreator.createNova();
    new NovaWrapper(nova, DCMotor.getNeo(1), config("slot 1").withClosedLoopController(6, 0, 0, ClosedLoopControllerSlot.SLOT_1));
    assertEventually(() -> nova.status().Pid1.getP() == 6, "slot 1 kP on the Nova's slot 1");
    assertEventually(() -> nova.status().Pid0.getP() == 4, "slot 0 kP on the Nova's slot 0");
  }

  @Test
  void mechanismLimitsAndWrappingAreTheNovas() throws InterruptedException {
    final Nova limited = DeviceCreator.createNova();
    new NovaWrapper(limited, DCMotor.getNeo(1), config("limits").withSoftLimits(Degrees.of(-90), Degrees.of(45)));
    assertEventually(() -> limited.status().getSoftLimitEnable(), "soft limits enabled");
    assertEventually(() -> Math.abs(limited.status().getSoftLimitForward() - 0.125) < 1e-6, "forward soft limit in mechanism rotations");
    assertEventually(() -> Math.abs(limited.status().getSoftLimitReverse() + 0.25) < 1e-6, "reverse soft limit in mechanism rotations");

    // A Nova wraps an absolute encoder closing its loop by default.
    final Nova notWrapping = DeviceCreator.createNova();
    new NovaWrapper(notWrapping, DCMotor.getNeo(1),
        config("not wrapping").withExternalEncoder(DeviceCreator.createCanEncoder()).withUseExternalFeedbackEncoder(true));
    assertEventually(() -> !notWrapping.status().getAbsWrapping(), "no wrapping");

    final Nova wrapping = DeviceCreator.createNova();
    new NovaWrapper(wrapping, DCMotor.getNeo(1),
        config("wrapping").withExternalEncoder(DeviceCreator.createCanEncoder()).withUseExternalFeedbackEncoder(true)
            .withContinuousWrapping(Rotations.of(0), Rotations.of(1)));
    assertEventually(() -> wrapping.status().getAbsWrapping(), "wrapping enabled");
    assertEventually(() -> !wrapping.status().getSoftLimitEnable(), "no soft limits");
  }

  /**
   * Continuous wrapping runs on the Nova over any range: it wraps an absolute encoder on the mechanism itself, and for
   * its motor's encoder each target is the equivalent nearest the mechanism. Only an absolute encoder read over a range
   * other than [0, 1) without continuous wrapping, or continuously wrapped through gearing, runs on the SystemCore.
   */
  @Test
  void wrappingRunsOnTheNovaWhereItCan() throws InterruptedException {
    final Nova halfNova = DeviceCreator.createNova();
    assertOnNova(new NovaWrapper(halfNova, DCMotor.getNeo(1),
        config("wrapping -0.5 to 0.5").withExternalEncoder(DeviceCreator.createCanEncoder()).withUseExternalFeedbackEncoder(true)
            .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))), "wrapping an absolute encoder -0.5 to 0.5");
    assertEventually(() -> halfNova.status().getAbsWrapping(), "the Nova wraps");
    // A swerve azimuth on a Nova, wrapping its motor's encoder seeded from a CANcoder. It has no feedforward: with
    // one, and no motion profile, it would run on the SystemCore.
    assertOnNova(new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("wrapping the motor's encoder").withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))),
        "wrapping the motor's encoder");
    assertOnSystemCore(new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("reading -0.5 to 0.5").withExternalEncoder(DeviceCreator.createCanEncoder()).withUseExternalFeedbackEncoder(true)
            .withWrapping(Rotations.of(-0.5), Rotations.of(0.5))), "an absolute encoder read over -0.5 to 0.5");
    assertOnSystemCore(new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("geared wrapping").withExternalEncoder(DeviceCreator.createCanEncoder()).withUseExternalFeedbackEncoder(true)
            .withExternalEncoderGearing(new MechanismGearing(GearBox.fromReductionStages(2)))
            .withContinuousWrapping(Rotations.of(0), Rotations.of(1))), "wrapping an absolute encoder geared to the mechanism");
  }

  /**
   * On its motor's encoder, the Nova is sent the target nearest the mechanism, so in simulation it takes the short way:
   * from 3.2 rotations to 3.25 for a target of 0.25, rather than turning back to 0.25.
   */
  @Test
  void motorEncoderWrappingTakesTheShortWay() {
    final NovaWrapper smc = new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("nearest target").withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))
            .withMomentOfInertia(Inches.of(12), Pounds.of(1)));
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    smc.setEncoderPosition(Rotations.of(3.2));
    smc.setPosition(Rotations.of(0.25));
    for (int i = 0; i < 150; i++) {
      smc.simIterate();
    }
    assertEquals(3.25, smc.getRelativeMechanismPosition().in(Rotations), 0.02, "the short way, to 3.25 rotations");
  }

  @Test
  void feedbackSensorAndItsRatio() throws InterruptedException {
    final Nova motorEncoder = DeviceCreator.createNova();
    new NovaWrapper(motorEncoder, DCMotor.getNeo(1), config("motor encoder"));
    assertEventually(() -> motorEncoder.status().getFeedbackSensor() == FeedbackSensorType.INTERNAL, "the motor's encoder closes the loop");
    assertEventually(() -> Math.abs(motorEncoder.status().getSensorToMechanismRatio() - kGearRatio) < 1e-6, "motor rotations per mechanism rotation");

    final Nova canEncoderNova = DeviceCreator.createNova();
    final CanEncoder canEncoder = DeviceCreator.createCanEncoder();
    new NovaWrapper(canEncoderNova, DCMotor.getNeo(1),
        config("CAN encoder").withExternalEncoder(canEncoder).withUseExternalFeedbackEncoder(true)
            .withExternalEncoderGearing(new MechanismGearing(GearBox.fromReductionStages(2))));
    assertEventually(() -> canEncoderNova.status().getFeedbackSensor() == FeedbackSensorType.CAN_ENCODER, "the CAN encoder closes the loop");
    assertEventually(() -> canEncoderNova.status().getCanEncoderId() == canEncoder.status().getCanId(), "paired with the CAN encoder");
    assertEventually(() -> Math.abs(canEncoderNova.status().getSensorToMechanismRatio() - 2) < 1e-6, "CAN encoder rotations per mechanism rotation");
    assertEquals(FeedbackSensorType.CAN_ENCODER, canEncoderNova.status().getFeedbackSensor());
  }

  /** In simulation, a CAN encoder reads the mechanism's sim supplier through ThriftyLib's MotorSim. */
  @Test
  void canEncoderReadsTheSimulatedMechanism() {
    final CanEncoder canEncoder = DeviceCreator.createCanEncoder();
    final NovaWrapper smc = new NovaWrapper(DeviceCreator.createNova(), DCMotor.getNeo(1),
        config("CAN encoder sim").withExternalEncoder(canEncoder)
            .withExternalEncoderGearing(new MechanismGearing(GearBox.fromReductionStages(2))));
    smc.setEncoderPosition(Rotations.of(0.3));
    smc.setEncoderVelocity(RotationsPerSecond.of(1.5));
    assertEquals(0.6, canEncoder.status().getPositionRel(), 1e-6, "CAN encoder rotations");
    assertEquals(3, canEncoder.status().getVelocity(), 1e-6, "CAN encoder rotations per second");
    assertEquals(0.3, smc.getExternalEncoderMechanismPosition().orElseThrow().in(Rotations), 1e-6);
    assertEquals(1.5, smc.getExternalEncoderMechanismVelocity().orElseThrow().in(RotationsPerSecond), 1e-6);
  }
}
