// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.helpers;

import org.junit.jupiter.api.Assumptions;

/**
 * The vendor libraries this build has. vendors.gradle leaves out the wrappers, tests and marked test
 * code of a vendor without a vendordep JSON, so test cases for it are left out too.
 */
public final class Vendors {
  /** REV: SPARK MAX, SPARK Flex and A301. */
  public static final String REV = "rev";

  /** CTRE: TalonFX and TalonFXS. */
  public static final String CTRE = "ctre";

  /** Thrifty Bot: Nova. */
  public static final String THRIFTY = "thrifty";

  private Vendors() {}

  /**
   * Fail a test case for a vendor this build leaves out. For the default arm of a switch whose other
   * arms vendors.gradle may blank.
   *
   * @param vendor The vendor.
   * @param <T> What the switch gives.
   * @return Never returns.
   */
  public static <T> T missing(String vendor) {
    throw new IllegalStateException("This build has no " + vendor + " vendordep");
  }

  /**
   * Skip the test, as this build leaves out the vendor it needs.
   *
   * @param vendor The vendor.
   * @param <T> What the caller returns.
   * @return Never returns.
   */
  public static <T> T skip(String vendor) {
    return Assumptions.abort("This build has no " + vendor + " vendordep");
  }

  /**
   * Whether this build has a vendor's wrappers.
   *
   * @param vendor {@link #REV}, {@link #CTRE} or {@link #THRIFTY}.
   * @return Whether its wrappers were built.
   */
  public static boolean has(String vendor) {
    final String wrapper =
        switch (vendor) {
          case REV -> "yams.core.motorcontrollers.local.SparkWrapper";
          case CTRE -> "yams.core.motorcontrollers.remote.TalonFXWrapper";
          case THRIFTY -> "yams.core.motorcontrollers.local.NovaWrapper";
          default -> throw new IllegalArgumentException("Unknown vendor " + vendor);
        };
    try {
      Class.forName(wrapper, false, Vendors.class.getClassLoader());
      return true;
    } catch (ClassNotFoundException e) {
      return false;
    }
  }
}
