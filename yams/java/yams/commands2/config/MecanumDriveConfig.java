// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.commands2.config;

import org.wpilib.command2.Subsystem;
import yams.core.mechanisms.mecanum.MecanumWheel;

/**
 * Command-based extension of {@link yams.core.mechanisms.config.MecanumDriveConfig} that adds the
 * {@link Subsystem} binding.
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
  /** Mecanum drive subsystem. */
  private Subsystem subsystem;

  /**
   * Create the {@link MecanumDriveConfig} for the {@link yams.commands2.mecanum.MecanumDrive}
   *
   * @param mecanumSubsystem MecanumDrive subsystem.
   * @param wheels           {@link MecanumWheel}s for the mecanum drive, FL, FR, RL, RR.
   */
  public MecanumDriveConfig(Subsystem mecanumSubsystem, MecanumWheel... wheels) {
    super(wheels);
    this.subsystem = mecanumSubsystem;
  }

  /**
   * Create the {@link MecanumDriveConfig} for the {@link yams.commands2.mecanum.MecanumDrive}
   *
   * @implNote Must define a Subsystem with {@link #withSubsystem(Subsystem)} and wheels with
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
   * Clone the {@link MecanumDriveConfig} without wheels, subsystem, telemetry name, gyro supplier,
   * gyro angular velocity supplier, and gyro inversion.
   *
   * @return New {@link MecanumDriveConfig}
   */
  @Override
  public MecanumDriveConfig clone() {
    return new MecanumDriveConfig(this);
  }

  /**
   * Define a {@link Subsystem} for the {@link yams.commands2.mecanum.MecanumDrive}
   *
   * @param subsystem {@link Subsystem} for the mecanum drive.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public MecanumDriveConfig withSubsystem(Subsystem subsystem) {
    this.subsystem = subsystem;
    return this;
  }

  /**
   * Get the mecanum drive subsystem.
   *
   * @return Mecanum drive subsystem.
   */
  public Subsystem getSubsystem() {
    return subsystem;
  }
}
