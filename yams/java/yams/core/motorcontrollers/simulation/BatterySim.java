// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers.simulation;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.MilliOhms;
import static org.wpilib.units.Units.Ohms;
import static org.wpilib.units.Units.Volts;

import java.util.HashMap;
import java.util.HashSet;
import java.util.UUID;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Resistance;
import org.wpilib.units.measure.Voltage;

/**
 * Battery Simulation that takes the entirety of the robot into account by storing all currently
 * used currents on the robot.
 *
 * <p>Thread safe: every method synchronizes on this class, so mechanisms can run their simulation
 * in their own {@link org.wpilib.system.Notifier}s while sharing the one battery.
 */
public class BatterySim {
  /** Hashmap holding all currents used by the robot. */
  private static HashMap<UUID, Double> currents = new HashMap<>();

  /**
   * Simulations whose current is in a leader's, such as a loosely coupled follower of a mechanism's
   * motor controller, so it is not counted again.
   */
  private static HashSet<UUID> simulatedByLeader = new HashSet<>();
  /** Battery voltage. */
  private static Voltage batteryVoltage = Volts.of(12);
  /** Battery resistance. */
  private static Resistance batteryResistance = MilliOhms.of(20);

  /** Static utility class, not instantiable. */
  private BatterySim() {}

  /**
   * Open circuit voltage of the battery as a function of state of charge (0 to 1), based on a
   * typical FRC sealed lead-acid battery discharge curve. Voltage stays relatively flat for most of
   * the discharge before sagging quickly near depletion.
   */
  private static InterpolatingDoubleTreeMap SOC_TO_VOLTAGE = new InterpolatingDoubleTreeMap();

  static {
    SOC_TO_VOLTAGE.put(0.00, 9.0);
    SOC_TO_VOLTAGE.put(0.05, 10.5);
    SOC_TO_VOLTAGE.put(0.10, 11.5);
    SOC_TO_VOLTAGE.put(0.20, 12.0);
    SOC_TO_VOLTAGE.put(0.40, 12.3);
    SOC_TO_VOLTAGE.put(0.60, 12.5);
    SOC_TO_VOLTAGE.put(0.80, 12.7);
    SOC_TO_VOLTAGE.put(0.90, 12.8);
    SOC_TO_VOLTAGE.put(1.00, 12.9);
  }

  /**
   * Fraction of the nominal (20-hour rate) amp-hour capacity a sealed lead-acid battery actually
   * delivers as a function of discharge current, keyed by current in
   * {@link org.wpilib.units.Units#Amps Amps}. Lead-acid batteries are far less coulombically efficient
   * than lithium chemistries at high discharge rates (the Peukert effect), so a battery rated for
   * 18 Ah at a 0.9 A discharge might only deliver ~11 Ah at a sustained 54 A draw.
   *
   * <p>Defaults are averaged from Bill Peters/PDP (BFG) discharge testing across five FRC battery
   * manufacturers, see <a
   * href="https://www.chiefdelphi.com/t/detailed-frc-battery-comparison-for-2026/508077">Detailed
   * FRC Battery Comparison for 2026</a>.
   */
  private static InterpolatingDoubleTreeMap CURRENT_TO_CAPACITY_FRACTION = new InterpolatingDoubleTreeMap();

  static {
    CURRENT_TO_CAPACITY_FRACTION.put(0.9, 1.000);
    CURRENT_TO_CAPACITY_FRACTION.put(18.0, 0.758);
    CURRENT_TO_CAPACITY_FRACTION.put(27.0, 0.718);
    CURRENT_TO_CAPACITY_FRACTION.put(36.0, 0.679);
    CURRENT_TO_CAPACITY_FRACTION.put(45.0, 0.639);
    CURRENT_TO_CAPACITY_FRACTION.put(54.0, 0.599);
  }

  /** Whether discharge simulation is enabled. */
  private static boolean dischargeEnabled = false;

  /** Capacity of the battery in amp-hours used for discharge simulation. */
  private static double batteryCapacityAmpHours = 18.0;

  /** Amount of charge consumed from the battery so far, in amp-hours. */
  private static double ampHoursUsed = 0.0;

  /**
   * Timestamp of the last discharge integration step, in seconds. {@link Double#NaN} indicates no
   * previous step has been taken yet.
   */
  private static double lastTimestampSeconds = Double.NaN;

  /**
   * Replace the default state-of-charge &rarr; open circuit voltage interpolation table used when
   * discharge simulation is enabled with {@link #enableDischarge(double, Voltage, Resistance)}.
   *
   * <p>Not every battery discharges like YAMS's built-in sealed lead-acid curve. Reach for this
   * method when you want to model something different, for example:
   *
   * <ul>
   * <li>A well-used competition battery that sags earlier and harder than a fresh one.
   * <li>Matching a curve you measured from an actual battery on a load tester, for the most
   * accurate brownout predictions possible.
   * </ul>
   *
   * <pre>{@code
   * // Model a well-used competition battery that sags earlier and more severely than a new one.
   * InterpolatingDoubleTreeMap wornBatteryCurve = new InterpolatingDoubleTreeMap();
   * wornBatteryCurve.put(0.00, 8.0);
   * wornBatteryCurve.put(0.05, 9.5);
   * wornBatteryCurve.put(0.10, 10.5);
   * wornBatteryCurve.put(0.20, 11.2);
   * wornBatteryCurve.put(0.40, 11.6);
   * wornBatteryCurve.put(0.60, 11.9);
   * wornBatteryCurve.put(0.80, 12.2);
   * wornBatteryCurve.put(0.90, 12.4);
   * wornBatteryCurve.put(1.00, 12.6);
   *
   * BatterySim.replaceSOCInterpolation(wornBatteryCurve);
   * // Pair with a reduced usable capacity and higher resistance to match a worn battery.
   * BatterySim.enableDischarge(15.0, Volts.of(12.6), MilliOhms.of(28));
   * }</pre>
   *
   * @param socToVoltage Interpolation table mapping state of charge {@code [0, 1]} to open circuit
   *                     voltage. Call this before
   *                     {@link #enableDischarge(double, Voltage, Resistance)} so discharge simulation uses the new curve from the start.
   */
  public static synchronized void replaceSOCInterpolation(InterpolatingDoubleTreeMap socToVoltage) {
    BatterySim.SOC_TO_VOLTAGE = socToVoltage;
  }

  /**
   * Replace the default discharge current &rarr; capacity fraction interpolation table used to
   * derate the battery's usable amp-hour capacity at high discharge rates (the Peukert effect).
   *
   * <p>Reach for this if you have measured discharge-rate-vs-capacity data for your specific
   * battery, for example from a load tester, rather than the averaged multi-manufacturer defaults.
   *
   * @param currentToCapacityFraction Interpolation table mapping discharge current in Amps to the
   *                                  fraction (0 to 1) of the nominal amp-hour capacity delivered
   *                                  at that current. Call this before {@link #enableDischarge(double, Voltage, Resistance)} so
   *                                  discharge simulation uses the new curve from the start.
   */
  public static synchronized void replaceCapacityDerating(InterpolatingDoubleTreeMap currentToCapacityFraction) {
    BatterySim.CURRENT_TO_CAPACITY_FRACTION = currentToCapacityFraction;
  }

  /**
   * Enable realistic battery discharge simulation. As current is drawn from the battery over time
   * its state of charge will drop, reducing the open circuit voltage and increasing the internal
   * resistance to more realistically model a depleted battery.
   *
   * @param batteryCapacityAmpHours Capacity of the battery in amp-hours (Ah). A typical FRC battery
   *                                is around 18 Ah.
   * @param nomVoltage              Nominal (fully charged) open circuit voltage of the battery.
   * @param nomResistance           Nominal internal resistance of the battery.
   */
  public static synchronized void enableDischarge(double batteryCapacityAmpHours, Voltage nomVoltage, Resistance nomResistance) {
    if (!Double.isFinite(batteryCapacityAmpHours) || batteryCapacityAmpHours <= 0.0) {
      throw new IllegalArgumentException("batteryCapacityAmpHours must be finite and positive.");
    }
    dischargeEnabled = true;
    BatterySim.batteryCapacityAmpHours = batteryCapacityAmpHours;
    BatterySim.batteryResistance = nomResistance;
    BatterySim.batteryVoltage = nomVoltage;
  }

  /**
   * Disable battery discharge simulation, reverting to a constant {@link #batteryVoltage} and
   * {@link #batteryResistance}.
   */
  public static synchronized void disableDischarge() {
    dischargeEnabled = false;
  }

  /** Reset the simulated battery back to a full charge. */
  public static synchronized void resetDischarge() {
    ampHoursUsed = 0.0;
    lastTimestampSeconds = Double.NaN;
  }

  /**
   * Stop counting the given simulation's current draw towards the shared battery load, e.g. once
   * its {@link yams.core.motorcontrollers.SmartMotorController} has been closed. Without this, a
   * closed simulation's last-known current draw would linger in {@link #currents} indefinitely.
   *
   * @param id {@link UUID} of the simulation to remove.
   */
  public static synchronized void removeCurrent(UUID id) {
    currents.remove(id);
    simulatedByLeader.remove(id);
  }

  /**
   * Set whether a simulation's current is in a leader's, so it is not counted again. A mechanism
   * sets it for its motor controller's loosely coupled followers, since its simulation has their
   * motors, and an A301 sets it for the A301s following it.
   *
   * @param id {@link UUID} of the follower's simulation.
   * @param inLeader Whether its current is in its leader's.
   */
  public static synchronized void setSimulatedByLeader(UUID id, boolean inLeader) {
    if (inLeader) {
      simulatedByLeader.add(id);
      currents.remove(id);
    } else {
      simulatedByLeader.remove(id);
    }
  }

  /**
   * Clear every tracked per-consumer current draw and reset discharge simulation to a fresh,
   * fully-charged, disabled state.
   */
  public static synchronized void reset() {
    currents.clear();
    simulatedByLeader.clear();
    dischargeEnabled = false;
    ampHoursUsed = 0.0;
    lastTimestampSeconds = Double.NaN;
  }

  /**
   * Get the simulated state of charge of the battery, from 0 (empty) to 1 (full).
   *
   * @return State of charge of the battery.
   */
  public static synchronized double getStateOfCharge() {
    return Math.clamp(1.0 - (ampHoursUsed / batteryCapacityAmpHours), 0.0, 1.0);
  }

  /**
   * Integrate the total current draw of the robot over the elapsed time since the last call to
   * track amp-hours consumed from the battery, derated by {@link #CURRENT_TO_CAPACITY_FRACTION} so
   * that sustained high currents consume the nominal capacity faster than the raw amp-hours drawn
   * would suggest (the Peukert effect).
   *
   * @param totalCurrentAmps Total current drawn by the robot in
   *                         {@link org.wpilib.units.Units#Amps Amps}.
   */
  private static void updateDischarge(double totalCurrentAmps) {
    double now = Timer.getTimestamp();
    if (!Double.isNaN(lastTimestampSeconds)) {
      double dtHours = (now - lastTimestampSeconds) / 3600.0;
      if (dtHours > 0) {
        Double rawFraction = CURRENT_TO_CAPACITY_FRACTION.get(totalCurrentAmps);
        double capacityFraction =
            (rawFraction != null && Double.isFinite(rawFraction) && rawFraction > 1e-3)
                ? rawFraction
                : 1.0;
        ampHoursUsed += (totalCurrentAmps * dtHours) / capacityFraction;
        ampHoursUsed = Math.clamp(ampHoursUsed, 0.0, batteryCapacityAmpHours);
      }
    }
    lastTimestampSeconds = now;
  }

  /**
   * Calculate the voltage based on the currents used by the robot.
   *
   * @param id      {@link UUID} of the simulation to calculate the voltage for.
   * @param current {@link org.wpilib.units.Units#Amps Amps} used by the robot.
   * @return Voltage of the robot.
   */
  public static synchronized double calculateVoltage(UUID id, double current) {
    if (!simulatedByLeader.contains(id)) {
      currents.put(id, current);
    }
    double[] currentDraws = currents.values().stream().mapToDouble(Double::doubleValue).toArray();

    double openCircuitVoltage = batteryVoltage.in(Volts);
    double internalResistance = batteryResistance.in(Ohms);
    if (dischargeEnabled) {
      double totalCurrentAmps = 0;
      for (double draw : currentDraws) {
        totalCurrentAmps += draw;
      }
      updateDischarge(totalCurrentAmps);

      double stateOfCharge = getStateOfCharge();
      openCircuitVoltage = SOC_TO_VOLTAGE.get(stateOfCharge);
      // Internal resistance rises as the battery depletes, exaggerating voltage sag under load.
      internalResistance *= 1.0 + (2.0 * (1.0 - stateOfCharge));
    }

    return org.wpilib.simulation.BatterySim.calculateLoadedBatteryVoltage(openCircuitVoltage, internalResistance, currentDraws);
  }

  /**
   * Calculate the voltage based on the currents used by the robot.
   *
   * @param id      {@link UUID} of the simulation to calculate the voltage for.
   * @param current {@link org.wpilib.units.Units#Amps Amps} used by the robot.
   * @return Voltage of the robot.
   */
  public static synchronized double calculateVoltage(UUID id, Current current) {
    return calculateVoltage(id, current.in(Amps));
  }
}
