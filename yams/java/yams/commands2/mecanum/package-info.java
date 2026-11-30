// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * Commands v2 mecanum drive.
 *
 * <p>{@link yams.commands2.mecanum.MecanumDrive} extends the core
 * {@link yams.core.mechanisms.mecanum.MecanumDrive} with {@link org.wpilib.command2.Command}
 * factories that require the {@link org.wpilib.command2.Subsystem} set in its
 * {@link yams.commands2.config.MecanumDriveConfig}. {@link yams.commands2.swerve.SwerveInputStream}
 * turns driver inputs into chassis speeds for it, as for a swerve drive.
 */
package yams.commands2.mecanum;
