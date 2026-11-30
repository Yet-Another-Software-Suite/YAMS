// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.commands3.config;

import org.wpilib.command3.Mechanism;
import yams.core.motorcontrollers.SmartMotorController;

/**
 * Command-based extension of {@link yams.core.mechanisms.config.MecanumDriveConfig} that adds the
 * {@link Mechanism} binding.
 *
 * <h2>Usage Example</h2>
 * <pre>{@code
 * // One SmartMotorController per wheel, with any other gearbox motors as its followers:
 * MecanumDriveConfig config = new MecanumDriveConfig(this, frontLeftMotor, frontRightMotor, rearLeftMotor, rearRightMotor)
 *     .withWheelLocations(Inches.of(10), Inches.of(11))
 *     .withWheelDiameter(Inches.of(6))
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
   * @param frontLeft        Front left wheel motor.
   * @param frontRight       Front right wheel motor.
   * @param rearLeft         Rear left wheel motor.
   * @param rearRight        Rear right wheel motor.
   */
  public MecanumDriveConfig(Mechanism mecanumMechanism, SmartMotorController frontLeft, SmartMotorController frontRight, SmartMotorController rearLeft,
      SmartMotorController rearRight) {
    super(frontLeft, frontRight, rearLeft, rearRight);
    this.mechanism = mecanumMechanism;
  }

  /**
   * Create the {@link MecanumDriveConfig} for the {@link yams.commands3.mecanum.MecanumDrive}
   *
   * @implNote Must define a Mechanism with {@link #withMechanism(Mechanism)} and wheel motors with
   *           {@link #withMotors}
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
   * Clone the {@link MecanumDriveConfig} without wheel motors, mechanism, telemetry name, gyro supplier,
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
