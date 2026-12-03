// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.mechanisms.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation3d;

/**
 * Tests {@link SwerveDriveConfig#withGyro(Object, java.util.function.Supplier)} and
 * {@link SwerveModuleConfig#withAbsoluteEncoder(Object, java.util.function.Supplier)}: the vendor
 * object is kept for {@code getGyro()} and {@code getAbsoluteEncoder()}, the supplier is still
 * read, and setting only a supplier afterwards forgets the object.
 */
public class SwerveDeviceObjectTest {
  private final Object gyroDevice = new Object();
  private final Object encoderDevice = new Object();

  @Test
  void gyroObjectIsKeptAlongsideItsRotation() {
    final var config = new yams.commands2.config.SwerveDriveConfig()
        .withGyro(gyroDevice, () -> new Rotation3d(0, 0, Math.toRadians(30)));
    assertSame(gyroDevice, config.getGyro().orElseThrow());
    assertEquals(30, Math.toDegrees(config.getGyroRotation3d().getZ()), 1e-6);
  }

  @Test
  void gyroSupplierAloneHasNoObject() {
    final var config = new yams.commands2.config.SwerveDriveConfig()
        .withGyro(gyroDevice, Rotation3d::new)
        .withGyro(Rotation3d::new);
    assertTrue(config.getGyro().isEmpty());
  }

  @Test
  void absoluteEncoderObjectIsKeptAlongsideItsAngle() {
    final var config = new SwerveModuleConfig(null, null)
        .withAbsoluteEncoder(encoderDevice, () -> Rotations.of(0.25));
    assertSame(encoderDevice, config.getAbsoluteEncoder().orElseThrow());
    assertEquals(90, config.getRawAbsoluteEncoderAngle().get().in(Degrees), 1e-6);
  }

  @Test
  void absoluteEncoderSupplierAloneHasNoObject() {
    final var config = new SwerveModuleConfig(null, null)
        .withAbsoluteEncoder(encoderDevice, () -> Rotations.of(0.25))
        .withAbsoluteEncoder(() -> Rotations.of(0.25));
    assertTrue(config.getAbsoluteEncoder().isEmpty());
  }
}
