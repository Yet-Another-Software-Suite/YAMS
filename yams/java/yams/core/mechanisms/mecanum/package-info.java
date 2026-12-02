// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * Mecanum drive mechanism classes.
 *
 * <p>{@link yams.core.mechanisms.mecanum.MecanumDrive} is a mecanum drive built on WPILib's
 * {@link org.wpilib.math.kinematics.MecanumDriveKinematics} and
 * {@link org.wpilib.math.estimator.MecanumDrivePoseEstimator}, with closed loop and open loop
 * driving, odometry, vision, drive to pose, simulation and live tuning. Each wheel is one
 * {@link yams.core.motorcontrollers.SmartMotorController}, with any other motors in its gearbox as
 * followers.
 *
 * <p>Configure the drive, its wheel motors and their locations with
 * {@link yams.core.mechanisms.config.MecanumDriveConfig}. Robot code uses
 * {@code yams.commands2.mecanum.MecanumDrive} or {@code yams.commands3.mecanum.MecanumDrive}.
 */
package yams.core.mechanisms.mecanum;
