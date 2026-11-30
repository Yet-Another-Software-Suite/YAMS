// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * Mecanum drive mechanism classes.
 *
 * <p>{@link yams.core.mechanisms.mecanum.MecanumDrive} is a mecanum drive built on WPILib's
 * {@link org.wpilib.math.kinematics.MecanumDriveKinematics} and
 * {@link org.wpilib.math.estimator.MecanumDrivePoseEstimator}, with closed loop and open loop
 * driving, odometry, vision, drive to pose, simulation and live tuning. Each wheel is a
 * {@link yams.core.mechanisms.mecanum.MecanumWheel} backed by one
 * {@link yams.core.motorcontrollers.SmartMotorController}.
 *
 * <p>Configure the drive with {@link yams.core.mechanisms.config.MecanumDriveConfig} and each wheel
 * with {@link yams.core.mechanisms.config.MecanumWheelConfig}. Robot code uses
 * {@code yams.commands2.mecanum.MecanumDrive} or {@code yams.commands3.mecanum.MecanumDrive}.
 */
package yams.core.mechanisms.mecanum;
