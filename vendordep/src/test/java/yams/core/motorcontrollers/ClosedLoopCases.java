// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.A301;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
// import com.thrifty.nova.Nova; // Needs ThriftyLib
import java.util.function.BiFunction;
import java.util.function.DoubleConsumer;
import java.util.stream.Stream;
import org.junit.jupiter.params.provider.Arguments;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.system.DCMotor;
import org.wpilib.system.Timer;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.A301Wrapper;
// import yams.core.motorcontrollers.local.NovaWrapper; // Needs ThriftyLib
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.motorcontrollers.remote.TalonFXSWrapper;
import yams.core.motorcontrollers.remote.TalonFXWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.PeriodicScheduler;
import yams.helpers.SchedulerPumpHelper;
import yams.helpers.SmartMotorControllerTestSubsystem;

/**
 * Every motor controller, for tests that give each one the same closed loop gains in YAMS units and
 * expect the same reaction. The SPARK, Talons and Nova close their loops onboard; the Nova's runs on
 * the SystemCore with an LQR, an exponential profile or a velocity profile.
 */
final class ClosedLoopCases {
  private ClosedLoopCases() {}

  /** 12 motor rotations per mechanism rotation. */
  static final double kRatio = 12;

  static final MechanismGearing kGearing = new MechanismGearing(GearBox.fromReductionStages(3, 4));

  /**
   * Motor rotations per mechanism rotation of an A301: its 64:1 gearbox. Its motor is too small to
   * move the tests' mechanisms through 12:1.
   */
  static final double kA301Ratio = DeviceCreator.kA301Gearbox;

  /** Period of the robot loop and of the simulation, in seconds. */
  static final double kPeriod = 0.020;

  /** {@link #kPeriod}, in nanoseconds. */
  private static final long kPeriodNanos = Math.round(kPeriod * 1e9);

  /**
   * A motor controller to test.
   *
   * @param name Name of the motor controller.
   * @param motor Motor it drives.
   * @param ratio Motor rotations per mechanism rotation.
   * @param slots Number of closed loop slots it has.
   * @param realTime Whether its simulation runs in real time. Phoenix simulates a Talon on its own
   *     clock, which does not stop with WPILib's simulated time.
   * @param create Creates the motor controller.
   */
  record Controller(
      String name,
      DCMotor motor,
      double ratio,
      int slots,
      boolean realTime,
      BiFunction<DCMotor, SmartMotorControllerConfig, SmartMotorController> create) {
    @Override
    public String toString() {
      return name;
    }

    /** Gearing from the motor to the mechanism. */
    MechanismGearing gearing() {
      return new MechanismGearing(GearBox.fromReductionStages(ratio));
    }

    /** Whether this is a SPARK. */
    boolean isSpark() {
      return name.startsWith("Spark");
    }

    /** The closed loop slots it has. */
    Stream<ClosedLoopControllerSlot> slotStream() {
      return Stream.of(ClosedLoopControllerSlot.values()).limit(slots);
    }
  }

  static final Controller[] kControllers = {
    new Controller(
        "SparkMax",
        DCMotor.getNeo(1),
        kRatio,
        4,
        false,
        (motor, cfg) -> new SparkWrapper(DeviceCreator.createSparkMax(), motor, cfg)),
    new Controller(
        "SparkFlex",
        DCMotor.getNeoVortex(1),
        kRatio,
        4,
        false,
        (motor, cfg) -> new SparkWrapper(DeviceCreator.createSparkFlex(), motor, cfg)),
    new Controller(
        "TalonFX",
        DCMotor.getKrakenX60(1),
        kRatio,
        3,
        true,
        (motor, cfg) -> new TalonFXWrapper(DeviceCreator.createTalonFX(), motor, cfg)),
    new Controller(
        "TalonFXS",
        DCMotor.getNeo(1),
        kRatio,
        3,
        true,
        (motor, cfg) -> new TalonFXSWrapper(DeviceCreator.createTalonFXS(), motor, cfg)),
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // new Controller(
        // "Nova",
        // DCMotor.getNeo(1),
        // kRatio,
        // 2,
        // false,
        // (motor, cfg) -> new NovaWrapper(DeviceCreator.createNova(), motor, DeviceCreator.withNovaProfile(cfg, false))),
    // End of what needs ThriftyLib.
    new Controller(
        "A301",
        YMotors.getA301(1),
        kA301Ratio,
        4,
        false,
        (motor, cfg) -> new A301Wrapper(DeviceCreator.createA301(), DeviceCreator.forA301(cfg))),
  };

  /** Every motor controller. */
  static Stream<Controller> controllers() {
    return Stream.of(kControllers);
  }

  /** Every motor controller with each of its closed loop slots. */
  static Stream<Arguments> controllersAndSlots() {
    return controllers()
        .flatMap(controller -> controller.slotStream().map(slot -> Arguments.of(controller, slot)));
  }

  /** A closed loop config with no gains, for the named test. */
  static SmartMotorControllerConfig baseConfig(String name) {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withSubsystem(new SmartMotorControllerTestSubsystem())
        .withGearing(kGearing)
        .withStatorCurrentLimit(Amps.of(80))
        .withZeroPower(MotorMode.BRAKE)
        .withControlMode(ControlMode.CLOSED_LOOP)
        .withTelemetry(name, TelemetryVerbosity.LOW);
  }

  /** Create the motor controller, with its gearing. A SPARK reports its position when this returns. */
  static SmartMotorController create(Controller controller, SmartMotorControllerConfig cfg) {
    final SmartMotorController smc =
        controller.create().apply(controller.motor(), cfg.withGearing(controller.gearing()));
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    if (DeviceCreator.isSpark(smc)) {
      sendPositionEveryMillisecond((SparkBase) smc.getMotorController());
      SchedulerPumpHelper.letDevicesRun(smc);
    }
    return smc;
  }

  /**
   * Create the motor controller for velocity control. A Nova applies a feedforward to velocity
   * control with a velocity profile, which runs on the SystemCore.
   */
  static SmartMotorController createForVelocity(Controller controller, SmartMotorControllerConfig cfg) {
    return create(controller, controller.name().equals("Nova") ? DeviceCreator.withNovaProfile(cfg, true) : cfg);
  }

  static void close(SmartMotorController smc) {
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    SmartMotorControllerCommandRegistry.removeCommands(subsys);
    CommandScheduler.getInstance().unregisterSubsystem(subsys);
    subsys.close();
    smc.close();
    DeviceCreator.silence(smc);
    Object motorController = smc.getMotorController();
    DeviceCreator.closeMotorController(motorController);
  }

  /**
   * Have a SPARK send its position every millisecond instead of every 20, so a closed loop on the
   * SystemCore reads where the mechanism is now, whenever in the 20 ms it runs.
   */
  private static void sendPositionEveryMillisecond(SparkBase spark) {
    final SparkBaseConfig config = spark instanceof SparkFlex ? new SparkFlexConfig() : new SparkMaxConfig();
    config.signals.primaryEncoderPositionPeriodMs(1);
    spark.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  /**
   * How long after each step of the mechanism a SPARK's closed loop on the SystemCore runs, in
   * seconds: long enough for the SPARK to have sent the new position.
   */
  private static final double kSparkLoopDelay = 0.0025;

  /**
   * Have a SPARK's closed loop on the SystemCore, if it has one, run {@link #kSparkLoopDelay} after
   * each step of the mechanism. Between steps, REVLib moves the simulated encoder on at its last
   * velocity, without the acceleration the new output gives it, so the later a loop reads it the
   * stronger the loop acts. When the loop runs is otherwise left to when the test created the motor
   * controller: an ADRC pivot that follows its profile within 3 degrees like this strayed by up to 40
   * degrees when its loop ran just before the step.
   */
  private static void runClosedLoopAfterSteps(SmartMotorController smc, PeriodicScheduler scheduler) {
    if (DeviceCreator.isSpark(smc)) {
      smc.stopClosedLoopController();
      smc.startClosedLoopController();
      scheduler.runFor(Seconds.of(kPeriod - kSparkLoopDelay));
    }
  }

  /**
   * Run the simulation, commanding the setpoint each loop as a robot does.
   *
   * @param controller Motor controller under test.
   * @param smc The motor controller.
   * @param seconds How long to run.
   * @param command Commands the setpoint; run before the first loop and in every loop.
   * @param afterLoop Given the time since the first command, in seconds, after each loop.
   */
  static void run(
      Controller controller,
      SmartMotorController smc,
      double seconds,
      Runnable command,
      DoubleConsumer afterLoop) {
    run(controller, smc, smc::simIterate, seconds, command, afterLoop);
  }

  /**
   * Run the simulation, commanding the setpoint each loop as a robot does.
   *
   * @param controller Motor controller under test.
   * @param smc The motor controller.
   * @param simIterate Steps the simulation: the motor controller's, or its mechanism's.
   * @param seconds How long to run.
   * @param command Commands the setpoint; run before the first loop and in every loop.
   * @param afterLoop Given the time since the first command, in seconds, after each loop.
   */
  static void run(
      Controller controller,
      SmartMotorController smc,
      Runnable simIterate,
      double seconds,
      Runnable command,
      DoubleConsumer afterLoop) {
    final double[] time = {0};
    try (PeriodicScheduler scheduler = new PeriodicScheduler()) {
      runClosedLoopAfterSteps(smc, scheduler);
      command.run();
      final long[] loopStartNanos = {System.nanoTime()};
      scheduler.addPeriodic(
          () -> {
            if (controller.realTime()) {
              // The closed loop just commanded a new output, which Phoenix's own thread applies some
              // milliseconds later. Step the mechanism after that, or it is driven by the last loop's
              // output. Phoenix then needs the rest of the loop to publish where the mechanism moved
              // to: stepping at half the loop or later makes some loops run on an old position. The
              // ADRC oscillates with either delay.
              waitUntil(loopStartNanos[0] + kPeriodNanos * 3 / 10);
            }
            simIterate.run();
            time[0] += kPeriod;
            command.run();
            afterLoop.accept(time[0]);
            if (controller.realTime()) {
              // Keep simulated time with the wall clock, rather than wait a whole period after each
              // step, so Phoenix's clock does not run ahead by the time each step takes. After a
              // stall, such as the first loop loading classes, carry on from now: rushing the next
              // loops to catch up would run them on a position Phoenix has not had time to update.
              loopStartNanos[0] += kPeriodNanos;
              waitUntil(loopStartNanos[0]);
              if (System.nanoTime() - loopStartNanos[0] > kPeriodNanos / 4) {
                loopStartNanos[0] = System.nanoTime();
              }
            }
          },
          Seconds.of(kPeriod));
      scheduler.runFor(Seconds.of(seconds));
    }
  }

  /** Wait until {@link System#nanoTime()} reaches this, if it has not already. */
  private static void waitUntil(long nanos) {
    final double remaining = (nanos - System.nanoTime()) / 1e9;
    if (remaining > 0) {
      Timer.delay(Seconds.of(remaining));
    }
  }

  /**
   * How far a mechanism is from its setpoint while it holds it. A motor controller simulated in real
   * time is judged on its average error: if the test runner stalls, Phoenix's clock runs on without
   * the mechanism and can knock it off its setpoint for a loop or two. The others are judged on their
   * largest error.
   */
  static final class HoldError {
    private final boolean realTime;
    private double worst;
    private double sum;
    private int count;

    HoldError(Controller controller) {
      this.realTime = controller.realTime();
    }

    /** Add one loop's distance from the setpoint. */
    void add(double error) {
      final double distance = Math.abs(error);
      worst = Math.max(worst, distance);
      sum += distance;
      count++;
    }

    /** The error the motor controller is judged on. */
    double judged() {
      return realTime ? sum / Math.max(count, 1) : worst;
    }

    @Override
    public String toString() {
      return realTime
          ? "on average " + sum / Math.max(count, 1) + " (at most " + worst + ") from it"
          : "at most " + worst + " from it";
    }
  }

  /**
   * The average voltage the motor controller applies from {@code from} to {@code to} seconds after
   * the first command. Start half a second in: with many simulated Talons on the CAN bus, a Talon can
   * take a few hundred milliseconds to apply its first output.
   */
  static double averageVoltage(
      Controller controller,
      SmartMotorController smc,
      double from,
      double to,
      Runnable command) {
    final double[] sum = {0, 0};
    run(
        controller,
        smc,
        to,
        command,
        time -> {
          if (time >= from - 1e-9) {
            sum[0] += smc.getVoltage().in(Volts);
            sum[1]++;
          }
        });
    return sum[0] / sum[1];
  }
}
