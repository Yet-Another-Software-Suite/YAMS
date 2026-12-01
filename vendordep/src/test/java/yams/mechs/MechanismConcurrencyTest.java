package yams.mechs;

import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTimeoutPreemptively;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Pounds;

import com.revrobotics.spark.SparkMax;
import java.lang.management.ManagementFactory;
import java.lang.management.ThreadMXBean;
import java.time.Duration;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
import org.wpilib.system.Notifier;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mechanisms.Arm;
import yams.commands2.mechanisms.DifferentialMechanism;
import yams.commands2.mechanisms.DoubleJointedArm;
import yams.commands2.mechanisms.Elevator;
import yams.commands2.mechanisms.FlyWheel;
import yams.commands2.mechanisms.Pivot;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.SmartMechanism;
import yams.core.mechanisms.config.ArmConfig;
import yams.core.mechanisms.config.DifferentialMechanismConfig;
import yams.core.mechanisms.config.ElevatorConfig;
import yams.core.mechanisms.config.FlyWheelConfig;
import yams.core.mechanisms.config.PivotConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;
import yams.helpers.SmartMotorControllerTestSubsystem;

/**
 * Every mechanism's simIterate() can run from a Notifier stepping the simulation every millisecond, as a robot's
 * simulation does, while the robot loop drives its motors and runs updateTelemetry(), without ever locking up.
 */
class MechanismConcurrencyTest {

  private final List<SmartMotorController> motors = new ArrayList<>();
  private static int offset = 0;

  private SmartMotorControllerConfig config(String name, SmartMotorControllerTestSubsystem subsys) {
    offset++;
    return (SmartMotorControllerConfig) new SmartMotorControllerConfig()
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(10)))
        .withZeroPower(MotorMode.BRAKE)
        .withStatorCurrentLimit(Amps.of(40))
        .withControlMode(ControlMode.OPEN_LOOP)
        .withMomentOfInertia(Meters.of(0.5), Kilograms.of(2))
        .withSubsystem(subsys)
        .withTelemetry(name + offset, TelemetryVerbosity.LOW);
  }

  private SmartMotorControllerConfig config(String name) {
    SmartMotorControllerTestSubsystem subsys = new SmartMotorControllerTestSubsystem();
    subsys.setName(name + (offset + 1));
    return config(name, subsys);
  }

  private SmartMotorController spark(SmartMotorControllerConfig cfg) {
    SmartMotorController motor = new SparkWrapper(DeviceCreator.createSparkMax(), DCMotor.getNEO(1), cfg);
    motors.add(motor);
    return motor;
  }

  /**
   * Step the mechanism's simulation from a Notifier every millisecond while the robot loop drives its motors, reads
   * them and runs updateTelemetry() 300 times. Fails if the loop takes over 30 s, if the JVM finds deadlocked
   * threads, if either thread throws, or if the Notifier never stepped.
   */
  private void assertNeverLocksUp(SmartMechanism mechanism, SmartMotorController... smcs) {
    AtomicInteger simSteps = new AtomicInteger();
    AtomicReference<Throwable> simError = new AtomicReference<>();
    Notifier simulation =
        new Notifier(
            () -> {
              try {
                mechanism.simIterate();
                simSteps.incrementAndGet();
              } catch (Throwable t) {
                simError.compareAndSet(null, t);
              }
            });
    simulation.setName(mechanism.getName() + " simulation");
    ThreadMXBean threads = ManagementFactory.getThreadMXBean();
    simulation.startPeriodic(0.001);
    try {
      assertTimeoutPreemptively(
          Duration.ofSeconds(30),
          () -> {
            for (int i = 0; i < 300; i++) {
              for (SmartMotorController smc : smcs) {
                smc.setDutyCycle(i % 100 < 50 ? 0.2 : -0.2);
                smc.getMechanismPosition();
                smc.getMechanismVelocity();
              }
              mechanism.updateTelemetry();
              mechanism.getPose3d();
              assertNull(threads.findDeadlockedThreads(), "no threads are deadlocked");
              Thread.sleep(1);
            }
          },
          mechanism.getName() + ": the robot loop locked up while the Notifier stepped the simulation");
    } finally {
      simulation.stop();
      simulation.close();
    }
    assertNull(simError.get(), () -> "the simulation step threw " + simError.get());
    assertTrue(simSteps.get() > 0, "the Notifier stepped the simulation");
  }

  @Test
  void armNeverLocksUp() {
    SmartMotorController motor = spark((SmartMotorControllerConfig) config("ConcurrentArm").withStartingPosition(Degrees.of(0)));
    assertNeverLocksUp(
        new Arm(new ArmConfig().withLength(Meters.of(0.5)).withHardLimits(Degrees.of(-100), Degrees.of(100)), motor),
        motor);
  }

  @Test
  void elevatorNeverLocksUp() {
    SmartMotorController motor =
        spark((SmartMotorControllerConfig) config("ConcurrentElevator").withMechanismCircumference(Meters.of(0.1)).withStartingPosition(Meters.of(0)));
    assertNeverLocksUp(
        new Elevator(new ElevatorConfig().withHardLimits(Meters.of(0), Meters.of(3)).withCarriageWeight(Pounds.of(16)), motor),
        motor);
  }

  @Test
  void pivotNeverLocksUp() {
    SmartMotorController motor = spark((SmartMotorControllerConfig) config("ConcurrentPivot").withStartingPosition(Degrees.of(0)));
    assertNeverLocksUp(new Pivot(new PivotConfig().withHardLimits(Degrees.of(-100), Degrees.of(150)), motor), motor);
  }

  @Test
  void flyWheelNeverLocksUp() {
    SmartMotorController motor = spark(config("ConcurrentFlyWheel"));
    assertNeverLocksUp(new FlyWheel(new FlyWheelConfig().withDiameter(Inches.of(4)), motor), motor);
  }

  @Test
  void doubleJointedArmNeverLocksUp() {
    // A double jointed arm's motors share a subsystem.
    SmartMotorControllerTestSubsystem subsys = new SmartMotorControllerTestSubsystem();
    subsys.setName("ConcurrentDoubleJointedArm" + offset);
    SmartMotorController lower = spark((SmartMotorControllerConfig) config("ConcurrentLower", subsys).withStartingPosition(Degrees.of(90)));
    SmartMotorController upper = spark((SmartMotorControllerConfig) config("ConcurrentUpper", subsys).withStartingPosition(Degrees.of(0)));
    assertNeverLocksUp(
        new DoubleJointedArm(
            new ArmConfig().withLength(Meters.of(0.6)).withHardLimits(Degrees.of(-180), Degrees.of(180)), lower,
            new ArmConfig().withLength(Meters.of(0.4)).withHardLimits(Degrees.of(-180), Degrees.of(180)), upper),
        lower,
        upper);
  }

  @Test
  void differentialMechanismNeverLocksUp() {
    // A differential mechanism's motors share a subsystem.
    SmartMotorControllerTestSubsystem subsys = new SmartMotorControllerTestSubsystem();
    subsys.setName("ConcurrentDifferential" + offset);
    SmartMotorController left = spark(config("ConcurrentLeft", subsys));
    SmartMotorController right = spark(config("ConcurrentRight", subsys));
    assertNeverLocksUp(
        new DifferentialMechanism(
            new DifferentialMechanismConfig(left, right)
                .withStartingPosition(Degrees.of(0), Degrees.of(0))
                .withLength(Inches.of(14))
                .withMOI(Inches.of(14), Pounds.of(2))
                .withTelemetry("ConcurrentDifferential" + offset, TelemetryVerbosity.LOW)),
        left,
        right);
  }

  @BeforeEach
  void beforeTest() {
    MockHardwareExtension.beforeAll();
  }

  @AfterEach
  void afterTest() {
    for (SmartMotorController motor : motors) {
      var subsys = ((SmartMotorControllerConfig) motor.getConfig()).getSubsystem();
      SmartMotorControllerCommandRegistry.removeCommands(subsys);
      CommandScheduler.getInstance().unregisterSubsystem(subsys);
      motor.close();
      DeviceCreator.silence(motor);
      ((SparkMax) motor.getMotorController()).close();
    }
    motors.clear();
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }
}
