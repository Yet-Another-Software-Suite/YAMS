// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.exceptions;

/**
 * Thrown by {@link yams.core.mechanisms.mecanum.MecanumDrive} or
 * {@link yams.core.mechanisms.config.MecanumDriveConfig} when a required field is missing or a config
 * invariant is violated, such as driving to a pose without a translation or rotation controller.
 *
 * <p><b>Resolution:</b> call the {@code MecanumDriveConfig} method the error message names before
 * constructing the {@link yams.core.mechanisms.mecanum.MecanumDrive}.
 *
 * @see yams.core.mechanisms.mecanum.MecanumDrive
 * @see yams.core.mechanisms.config.MecanumDriveConfig
 */
public class MecanumDriveConfigurationException extends RuntimeException {
  /**
   * MecanumDrive configuration exception.
   *
   * @param message        Message to display.
   * @param result         Result of the configuration.
   * @param remedyFunction Remedy function to use.
   */
  public MecanumDriveConfigurationException(String message, String result, String remedyFunction) {
    super(message + "!\n" + result + "\nPlease use MecanumDriveConfig." + remedyFunction + " to fix this error.");
  }
}
