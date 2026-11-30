// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.commands3.config;

import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;
import yams.core.motorcontrollers.SmartMotorController;

/**
 * Command-based extension of {@link yams.core.mechanisms.config.MecanumDriveConfig} that adds the
 * {@link Mechanism} binding.
 *
 * <h2>Usage Example</h2>
 * <pre>{@code
 * // One SmartMotorController per wheel, with any other gearbox motors as its followers, and its
 * // location from the robot's center (x forward, y left):
 * MecanumDriveConfig config = MecanumDriveConfig.create(this,
 *         frontLeftMotor, new Translation2d(Inches.of(7), Inches.of(7)),
 *         frontRightMotor, new Translation2d(Inches.of(7), Inches.of(-7)),
 *         backLeftMotor, new Translation2d(Inches.of(-7), Inches.of(7)),
 *         backRightMotor, new Translation2d(Inches.of(-7), Inches.of(-7)))
 *     .withWheelDiameter(Millimeters.of(104))
 *     .withGyro(gyro::getRotation3d)
 *     .withMaximumChassisSpeed(MetersPerSecond.of(2.5), DegreesPerSecond.of(360))
 *     .withMaximumWheelSpeed(MetersPerSecond.of(2.5))
 *     .withTranslationController(new PIDController(4, 0, 0))
 *     .withRotationController(new PIDController(4, 0, 0))
 *     .withStartingPose(new Pose2d());
 * MecanumDrive drive = new MecanumDrive(config);
 * }</pre>
 */
public class MecanumDriveConfig extends yams.core.mechanisms.config.MecanumDriveConfig<MecanumDriveConfig> {
  /** Mecanum drive mechanism. */
  private Mechanism mechanism;

  /**
   * Create the {@link MecanumDriveConfig} for the {@link yams.commands3.mecanum.MecanumDrive}, from each
   * wheel's motor and its location from the robot's center (x forward, y left).
   *
   * <pre>{@code
   * new MecanumDriveConfig(this, Pair.of(frontLeftMotor, new Translation2d(Inches.of(7), Inches.of(7))), ...)
   * }</pre>
   *
   * @param mecanumMechanism MecanumDrive mechanism.
   * @param frontLeft        Front left wheel motor and location.
   * @param frontRight       Front right wheel motor and location.
   * @param backLeft         Back left wheel motor and location.
   * @param backRight        Back right wheel motor and location.
   */
  public MecanumDriveConfig(Mechanism mecanumMechanism, Pair<SmartMotorController, Translation2d> frontLeft, Pair<SmartMotorController, Translation2d> frontRight,
      Pair<SmartMotorController, Translation2d> backLeft, Pair<SmartMotorController, Translation2d> backRight) {
    super(frontLeft, frontRight, backLeft, backRight);
    this.mechanism = mecanumMechanism;
  }

  /**
   * Create the {@link MecanumDriveConfig} for the {@link yams.commands3.mecanum.MecanumDrive}, from each
   * wheel's motor followed by its location from the robot's center (x forward, y left).
   *
   * @param mecanumMechanism  MecanumDrive mechanism.
   * @param frontLeft          Front left wheel motor.
   * @param frontLeftLocation  Front left wheel location.
   * @param frontRight         Front right wheel motor.
   * @param frontRightLocation Front right wheel location.
   * @param backLeft           Back left wheel motor.
   * @param backLeftLocation   Back left wheel location.
   * @param backRight          Back right wheel motor.
   * @param backRightLocation  Back right wheel location.
   * @return New {@link MecanumDriveConfig}.
   */
  public static MecanumDriveConfig create(Mechanism mecanumMechanism, SmartMotorController frontLeft, Translation2d frontLeftLocation, SmartMotorController frontRight,
      Translation2d frontRightLocation, SmartMotorController backLeft, Translation2d backLeftLocation, SmartMotorController backRight, Translation2d backRightLocation) {
    return new MecanumDriveConfig(mecanumMechanism, Pair.of(frontLeft, frontLeftLocation), Pair.of(frontRight, frontRightLocation), Pair.of(backLeft, backLeftLocation),
        Pair.of(backRight, backRightLocation));
  }

  private MecanumDriveConfig(MecanumDriveConfig cfg) {
    super(cfg);
  }

  @Override
  protected MecanumDriveConfig self() {
    return this;
  }

  /**
   * Clone the {@link MecanumDriveConfig} without wheels (set them again with {@link #withWheels}), mechanism, telemetry name, gyro supplier,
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
