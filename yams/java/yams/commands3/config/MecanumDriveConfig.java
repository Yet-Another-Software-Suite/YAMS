// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.commands3.config;

import org.wpilib.command3.Mechanism;
import yams.core.mechanisms.mecanum.MecanumWheel;

/**
 * Command-based extension of {@link yams.core.mechanisms.config.MecanumDriveConfig} that adds the
 * {@link Mechanism} binding.
 *
 * <h2>Usage Example</h2>
 * <pre>{@code
 * // Build each MecanumWheel (see MecanumWheelConfig), then, in FL, FR, RL, RR order:
 * MecanumDriveConfig config = new MecanumDriveConfig(this, frontLeft, frontRight, rearLeft, rearRight)
 *     .withGyro(gyro::getRotation3d)
 *     .withMaximumChassisSpeed(MetersPerSecond.of(3.5), DegreesPerSecond.of(360))
 *     .withMaximumWheelSpeed(MetersPerSecond.of(4))
 *     .withTranslationController(new PIDController(1.0, 0, 0))
 *     .withRotationController(new PIDController(1.0, 0, 0))
 *     .withStartingPose(new Pose2d());
 * MecanumDrive drive = new MecanumDrive(config);
 * }</pre>
 */
public class MecanumDriveConfig extends yams.core.mechanisms.config.MecanumDriveConfig<MecanumDriveConfig> {
  /** Mecanum drive mechanism. */
  private Mechanism mechanism;

  /**
   * Create the {@link MecanumDriveConfig} for the {@link yams.commands3.mecanum.MecanumDrive}
   *
   * @param mecanumMechanism MecanumDrive mechanism.
   * @param wheels           {@link MecanumWheel}s for the mecanum drive, FL, FR, RL, RR.
   */
  public MecanumDriveConfig(Mechanism mecanumMechanism, MecanumWheel... wheels) {
    super(wheels);
    this.mechanism = mecanumMechanism;
  }

  /**
   * Create the {@link MecanumDriveConfig} for the {@link yams.commands3.mecanum.MecanumDrive}
   *
   * @implNote Must define a Mechanism with {@link #withMechanism(Mechanism)} and wheels with
   *           {@link #withWheels(MecanumWheel...)}
   */
  public MecanumDriveConfig() {
    super();
  }

  private MecanumDriveConfig(MecanumDriveConfig cfg) {
    super(cfg);
  }

  @Override
  protected MecanumDriveConfig self() {
    return this;
  }

  /**
   * Clone the {@link MecanumDriveConfig} without wheels, mechanism, telemetry name, gyro supplier,
   * gyro angular velocity supplier, and gyro inversion.
   *
   * @return New {@link MecanumDriveConfig}
   */
  @Override
  public MecanumDriveConfig clone() {
    return new MecanumDriveConfig(this);
  }

  /**
   * Define a {@link Mechanism} for the {@link yams.commands3.mecanum.MecanumDrive}
   *
   * @param mechanism {@link Mechanism} for the mecanum drive.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public MecanumDriveConfig withMechanism(Mechanism mechanism) {
    this.mechanism = mechanism;
    return this;
  }

  /**
   * Get the mecanum drive mechanism.
   *
   * @return Mecanum drive mechanism.
   */
  public Mechanism getMechanism() {
    return mechanism;
  }
}
