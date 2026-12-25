// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.helpers;

import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Second;

// import com.ctre.phoenix6.CANBus; // Needs Phoenix 6
// import com.ctre.phoenix6.StatusCode; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.CANcoder; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.CANdi; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.ParentDevice; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.Pigeon2; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.TalonFX; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.TalonFXS; // Needs Phoenix 6
import com.revrobotics.encoder.SplineEncoder;
import com.revrobotics.spark.A301;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.util.CANPorts;
// import com.thrifty.canEncoder.CanEncoder; // Needs ThriftyLib
// import com.thrifty.nova.Nova; // Needs ThriftyLib
import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.Supplier;
import org.wpilib.hardware.bus.CANPort;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot;
import yams.core.motorcontrollers.SmartMotorControllerConfig;

/**
 * Centralised factory for test motor controller devices.
 *
 * <p>REV devices share one JVM-wide counter (not reset per class), and {@value #MAX_REV_ID} is
 * set well above the total number of devices the whole suite creates in one run. REVLib
 * 2027.0.0-beta-1's simulated SPARK only answers on CAN IDs 1 to {@value #MAX_SIMULATED_SPARK_ID}
 * of a bus: one made with a higher ID never drives its output, and nothing says so. The counter
 * does not stop there, so a test process must make at most {@value #MAX_SIMULATED_SPARK_ID} SPARKs,
 * which is one reason CI runs the tests in groups. CTRE devices share
 * another, and once every ID on a simulated CAN bus is used they move on to the next bus. A later
 * device that reused an earlier one's bus and ID would start from the simulated state that device
 * left behind, corrupting its test in a way that only reproduces when the full suite runs (not in
 * isolation). A CANcoder or CANdi made for a Talon shares its ID and bus.
 */
public class DeviceCreator {
  private static final int MAX_REV_ID = 10000;

  /** Highest CAN ID REVLib 2027.0.0-beta-1's simulated SPARK answers on, on each bus. */
  private static final int MAX_SIMULATED_SPARK_ID = 62;
  private static final int MAX_CTRE_ID = 61;

  private static final AtomicInteger revId = new AtomicInteger(1);

  private static final int MAX_DETACHED_ID = 62;

  private static final AtomicInteger detachedId = new AtomicInteger(0);

  private static final AtomicInteger ctreId = new AtomicInteger(0);

  /** Highest CAN ID of a Thrifty device; IDs start at 0. */
  private static final int MAX_THRIFTY_ID = 62;

  /** Number of CAN buses Thrifty devices are spread over. */
  private static final int kThriftyBuses = 5;

  private static final AtomicInteger thriftyId = new AtomicInteger(0);

  private static final AtomicInteger thriftyEncoderId = new AtomicInteger(0);

  /** Simulated CAN buses CTRE devices are spread over. */
  private static final CANPort[] kCtreBuses = {
    CANPort.CAN_S0, CANPort.CAN_S1, CANPort.CAN_S2, CANPort.CAN_S3, CANPort.CAN_S4
  };

  /**
   * Every REV device made in this run, closed or not. REVLib destroys the native handle of a device
   * the garbage collector finds unreachable on its own cleaner thread, which can crash the JVM if a
   * test creates a device meanwhile (REVrobotics/REV-Software-Binaries#32). A device kept here is
   * never destroyed: close() closes the device and leaves its native handle, which only that cleaner
   * destroys, and the cleaner never sees a device that is still reachable.
   */
  private static final Queue<Object> kRevDevices = new ConcurrentLinkedQueue<>();

  /** Keep a REV device reachable for the rest of the run; see {@link #kRevDevices}. */
  private static <T> T keep(T device) {
    kRevDevices.add(device);
    return device;
  }

  /** Say so when a SPARK's CAN ID is past the ones the simulated SPARK answers on. */
  private static void warnPastSimulatedSparkIds(int id) {
    if (id > MAX_SIMULATED_SPARK_ID) {
      System.err.println(
          "Warning: SPARK CAN ID " + id + " is past " + MAX_SIMULATED_SPARK_ID
              + ", the highest the simulated SPARK answers on: this SPARK will not drive its output");
    }
  }

  public static SparkMax createSparkMax() {
    int id = revId.getAndIncrement();
    if (id > MAX_REV_ID) {
      revId.setRelease(1);
      System.err.println("Warning: used maximum device IDs, resetting to 0");
    }
    warnPastSimulatedSparkIds(id);
    return keep(new SparkMax(CANPorts.fromBusId(1), id, MotorType.kBrushless));
  }

  public static SparkFlex createSparkFlex() {
    int id = revId.getAndIncrement();
    if (id > MAX_REV_ID) {
      revId.setRelease(1);
      System.err.println("Warning: used maximum device IDs, resetting to 0");
    }
    warnPastSimulatedSparkIds(id);
    return keep(new SparkFlex(CANPorts.fromBusId(1), id, MotorType.kBrushless));
  }

  /** Next A301 CAN ID. None is reused in a run. */
  private static final AtomicInteger a301Id = new AtomicInteger(1);

  /** Create an A301, on a bus no other device uses. */
  public static A301 createA301() {
    return keep(new A301(CANPorts.fromBusId(2), a301Id.getAndIncrement()));
  }

  /**
   * Motor rotations per output shaft rotation of the A301's 64:1 gearbox, for arms and general use.
   * The A301's gearboxes are 135:1, 64:1, 36:1, 27:1, 13.5:1 and 3:1.
   */
  public static final double kA301Gearbox = 64;

  /**
   * Clear the current limits of a config shared with the other motor controllers, which an A301
   * does not have.
   *
   * @param cfg Config to change.
   * @return The config.
   */
  public static <C extends SmartMotorControllerConfig<?>> C withoutCurrentLimits(C cfg) {
    cfg.withStatorCurrentLimit(null);
    cfg.withSupplyCurrentLimit(null);
    return cfg;
  }

  /**
   * Make a config shared with the other motor controllers one for an A301 on its 64:1 gearbox: see
   * {@link #forA301(SmartMotorControllerConfig, double)}.
   *
   * @param cfg Config to change.
   * @return The config.
   */
  public static <C extends SmartMotorControllerConfig<?>> C forA301(C cfg) {
    return forA301(cfg, kA301Gearbox);
  }

  /**
   * Make a config shared with the other motor controllers one for an A301: without current limits,
   * and geared through an A301 gearbox, since its motor is too small to move the tests' mechanisms
   * through the gearing they give the other motors.
   *
   * @param cfg Config to change.
   * @param gearbox Motor rotations per output shaft rotation of the A301's gearbox.
   * @return The config.
   */
  public static <C extends SmartMotorControllerConfig<?>> C forA301(C cfg, double gearbox) {
    withoutCurrentLimits(cfg);
    cfg.withGearing(new MechanismGearing(GearBox.fromReductionStages(gearbox)));
    return cfg;
  }

  // Creates an encoder a SPARK reads over CAN. REVLib's only detached encoder model is the
  // MAXSpline
  // QuadratureEncoder.
  // Detached encoders take CAN IDs 1 to 62 and are closed by the test that creates them, so their
  // IDs
  // are reused.
  public static SplineEncoder createDetachedEncoder() {
    return keep(new SplineEncoder(
        CANPorts.fromBusId(1), detachedId.getAndIncrement() % MAX_DETACHED_ID + 1));
  }

  // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
  // public static TalonFX createTalonFX() {
    // final int device = ctreId.getAndIncrement();
    // return fresh(new TalonFX(ctreDeviceId(device), ctreBus(device)));
  // }

  // public static TalonFXS createTalonFXS() {
    // final int device = ctreId.getAndIncrement();
    // return fresh(new TalonFXS(ctreDeviceId(device), ctreBus(device)));
  // }
  // End of what needs Phoenix 6.

  // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
  // /**
   // * Create a Thrifty Nova. Like CTRE devices, every CAN ID of a bus is used before the next bus, so
   // * no two Novas in a run share a bus and ID until all of them are used.
   // */
  // public static Nova createNova() {
    // final int device = thriftyId.getAndIncrement();
    // final int idsPerBus = MAX_THRIFTY_ID + 1;
    // if (device > 0 && device % (idsPerBus * kThriftyBuses) == 0) {
      // System.err.println("Warning: used every Thrifty device ID on every bus, reusing them");
    // }
    // return new Nova(
        // device / idsPerBus % kThriftyBuses,
        // device % idsPerBus,
        // com.thrifty.core.Motor.MotorType.NEO);
  // }

  // /**
   // * Create a Thrifty CAN QuadratureEncoder. CAN encoders take their buses and IDs in turn like
   // * {@link #createNova()}, from a counter of their own, so no two in a run share a bus and ID until
   // * all of them are used. ThriftyLib's simulation does not link a CAN encoder to a Nova, so it need
   // * not share the Nova's bus.
   // */
  // public static CanEncoder createCanEncoder() {
    // final int device = thriftyEncoderId.getAndIncrement();
    // final int idsPerBus = MAX_THRIFTY_ID + 1;
    // if (device > 0 && device % (idsPerBus * kThriftyBuses) == 0) {
      // System.err.println("Warning: used every Thrifty CAN encoder ID on every bus, reusing them");
    // }
    // return new CanEncoder(device / idsPerBus % kThriftyBuses, device % idsPerBus);
  // }
  // End of what needs ThriftyLib.

  // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
  // public static Pigeon2 createPigeon2() {
    // final int device = ctreId.getAndIncrement();
    // return fresh(new Pigeon2(ctreDeviceId(device), ctreBus(device)));
  // }

  // /**
   // * Start a CTRE device from its default status signal frequencies, in case an earlier device with
   // * its bus and ID was {@link #silence(Object) silenced}.
   // */
  // private static <T extends ParentDevice> T fresh(T device) {
    // device.resetSignalFrequencies();
    // return device;
  // }

  // /** CAN ID of the {@code device}th CTRE device. */
  // private static int ctreDeviceId(int device) {
    // return device % MAX_CTRE_ID + 1;
  // }

  // /**
   // * CAN bus of the {@code device}th CTRE device: every bus's IDs are used before the next bus, so
   // * no two devices in a run share a bus and ID until all of them are used. A simulated device keeps
   // * its state for the rest of the run, and a later device with its bus and ID would start from it.
   // */
  // private static CANBus ctreBus(int device) {
    // final int bus = device / MAX_CTRE_ID % kCtreBuses.length;
    // if (device > 0 && device % (MAX_CTRE_ID * kCtreBuses.length) == 0) {
      // System.err.println("Warning: used every CTRE device ID on every bus, reusing them");
    // }
    // return new CANBus(kCtreBuses[bus]);
  // }

  // // Creates a CANcoder sharing the same CAN ID as the given TalonFX.
  // public static CANcoder createCANcoderFor(TalonFX talon) {
    // return fresh(new CANcoder(talon.getDeviceID(), talon.getNetwork()));
  // }

  // // Creates a CANcoder sharing the same CAN ID as the given TalonFXS.
  // public static CANcoder createCANcoderFor(TalonFXS talon) {
    // return fresh(new CANcoder(talon.getDeviceID(), talon.getNetwork()));
  // }

  // // Creates a CANdi sharing the same CAN ID as the given TalonFX.
  // public static CANdi createCANdiFor(TalonFX talon) {
    // return fresh(new CANdi(talon.getDeviceID(), talon.getNetwork()));
  // }

  // // Creates a CANdi sharing the same CAN ID as the given TalonFXS.
  // public static CANdi createCANdiFor(TalonFXS talon) {
    // return fresh(new CANdi(talon.getDeviceID(), talon.getNetwork()));
  // }
  // End of what needs Phoenix 6.

  /**
   * Stop a closed motor controller's CTRE devices, the Talon and its CANcoder or CANdi, from sending
   * status signals. A simulated device keeps running after it is closed, and the signals of every
   * device a run has closed fill the simulated CAN bus until a Talon's remote sensor data arrives too
   * late and is reported invalid.
   *
   * @param smc Closed motor controller.
   */
  public static void silence(SmartMotorController smc) {
    silence(smc.getMotorController());
    smc.getConfig().getExternalEncoder().ifPresent(DeviceCreator::silence);
  }

  /**
   * Stop a closed CTRE device from sending status signals; see {@link #silence(SmartMotorController)}.
   *
   * @param device Closed device. Devices of other vendors are left as they are.
   */
  public static void silence(Object device) {
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // if (device instanceof ParentDevice ctreDevice) {
      // // Bus utilization optimization keeps the signals given an update frequency, as YAMS gives the
      // // signals it reads in simulation, so forget their frequencies first.
      // ctreDevice.resetSignalFrequencies();
      // ctreDevice.optimizeBusUtilization(0);
    // }
    // End of what needs Phoenix 6.
  }

  /**
   * Close a test's motor controller device, whichever vendor's it is.
   *
   * @param motorController The device, such as {@link SmartMotorController#getMotorController()}.
   */
  public static void closeMotorController(Object motorController) {
    if (motorController instanceof SparkMax sparkMax) {
      sparkMax.close();
    }
    if (motorController instanceof SparkFlex sparkFlex) {
      sparkFlex.close();
    }
    if (motorController instanceof A301 a301) {
      a301.close();
    }
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // if (motorController instanceof TalonFXS talonFXS) {
      // talonFXS.close();
    // }
    // if (motorController instanceof TalonFX talonFX) {
      // talonFX.close();
    // }
    // End of what needs Phoenix 6.
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // if (motorController instanceof Nova nova) {
      // nova.close();
    // }
    // End of what needs ThriftyLib.
  }

  /**
   * Whether a motor controller wraps a SPARK MAX or SPARK Flex.
   *
   * @param smc Motor controller.
   * @return Whether it is a SparkWrapper.
   */
  public static boolean isSpark(SmartMotorController smc) {
    return isWrapper(smc, "SparkWrapper");
  }

  /**
   * Whether a motor controller wraps a Thrifty Nova.
   *
   * @param smc Motor controller.
   * @return Whether it is a NovaWrapper.
   */
  public static boolean isNova(SmartMotorController smc) {
    return isWrapper(smc, "NovaWrapper");
  }

  /**
   * Whether a motor controller wraps an A301.
   *
   * @param smc Motor controller.
   * @return Whether it is an A301Wrapper.
   */
  public static boolean isA301(SmartMotorController smc) {
    return isWrapper(smc, "A301Wrapper");
  }

  /** Whether a motor controller is the wrapper, or a test's subclass of it. */
  private static boolean isWrapper(SmartMotorController smc, String wrapper) {
    for (Class<?> c = smc.getClass(); c != null; c = c.getSuperclass()) {
      if (c.getSimpleName().equals(wrapper)) {
        return true;
      }
    }
    return false;
  }

  /**
   * Whether a motor controller is a TalonFX or TalonFXS, which Phoenix simulates in real time.
   *
   * @param smc Motor controller.
   * @return Whether it wraps a TalonFX or TalonFXS.
   */
  public static boolean isTalon(SmartMotorController smc) {
    return isTalonFX(smc) || isTalonFXS(smc);
  }

  /**
   * Whether a motor controller wraps a TalonFX.
   *
   * @param smc Motor controller.
   * @return Whether it is a TalonFXWrapper.
   */
  public static boolean isTalonFX(SmartMotorController smc) {
    return isWrapper(smc, "TalonFXWrapper");
  }

  /**
   * Whether a motor controller wraps a TalonFXS.
   *
   * @param smc Motor controller.
   * @return Whether it is a TalonFXSWrapper.
   */
  public static boolean isTalonFXS(SmartMotorController smc) {
    return isWrapper(smc, "TalonFXSWrapper");
  }

  // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
  // /**
   // * Read a CTRE device's configuration, retrying while it times out. A loaded machine can take
   // * longer than Phoenix's default timeout to answer, which leaves the configuration read as its
   // * defaults.
   // *
   // * @param read Reads the configuration with a timeout, such as
   // *             {@code () -> talon.getConfigurator().refresh(config, 1.0)}.
   // * @throws AssertionError if no read succeeds.
   // */
  // public static void refreshConfig(Supplier<StatusCode> read) {
    // StatusCode status = StatusCode.OK;
    // for (int attempt = 0; attempt < 5; attempt++) {
      // status = read.get();
      // if (status.isOK()) {
        // return;
      // }
    // }
    // throw new AssertionError("Could not read the device's configuration: " + status);
  // }
  // End of what needs Phoenix 6.

  /**
   * Give a config for a Nova the motion profile its feedforward needs, as a Nova applies a
   * feedforward only with a motion profile: a trapezoidal profile, run on the Nova, for a position
   * mechanism, or a velocity trapezoidal profile, run on the SystemCore, for a velocity one. A config
   * without a feedforward, or with a motion profile or an LQR, is returned as it is.
   *
   * @param cfg      Config for the Nova.
   * @param velocity Whether the mechanism is controlled by velocity.
   * @return The config.
   */
  public static <C extends SmartMotorControllerConfig<?>> C withNovaProfile(
      C cfg, boolean velocity) {
    boolean feedforward = false;
    for (ClosedLoopControllerSlot slot : ClosedLoopControllerSlot.values()) {
      feedforward |=
          cfg.getArmFeedforward(slot).isPresent()
              || cfg.getElevatorFeedforward(slot).isPresent()
              || cfg.getSimpleFeedforward(slot).isPresent();
    }
    if (!feedforward
        || cfg.getTrapezoidProfile().isPresent()
        || cfg.getExponentialProfile().isPresent()
        || cfg.getLQRClosedLoopController().isPresent()) {
      return cfg;
    }
    final boolean linear = cfg.getLinearClosedLoopControllerUse();
    if (velocity && linear) {
      cfg.withTrapezoidalProfile(
          MetersPerSecondPerSecond.of(50), MetersPerSecondPerSecond.per(Second).of(500));
    } else if (velocity) {
      cfg.withTrapezoidalProfile(
          DegreesPerSecondPerSecond.of(36000), DegreesPerSecondPerSecond.per(Second).of(360000));
    } else if (linear) {
      cfg.withTrapezoidalProfile(MetersPerSecond.of(2), MetersPerSecondPerSecond.of(4));
    } else {
      cfg.withTrapezoidalProfile(DegreesPerSecond.of(720), DegreesPerSecondPerSecond.of(1440));
    }
    return cfg;
  }
}
