// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.helpers;

import java.lang.reflect.Method;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.stream.Stream;
import org.junit.jupiter.api.extension.ConditionEvaluationResult;
import org.junit.jupiter.api.extension.ExecutionCondition;
import org.junit.jupiter.api.extension.ExtensionContext;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.platform.commons.support.HierarchyTraversalMode;
import org.junit.platform.commons.support.ReflectionSupport;

/**
 * Skips a parameterized test whose cases are all commented out until their vendors have beta
 * vendordeps. JUnit fails a parameterized test with no cases.
 *
 * <p>With every vendor in the build this skips nothing, so a test that loses its cases by mistake
 * fails as usual. Registered in META-INF/services/org.junit.jupiter.api.extension.Extension.
 */
public final class SkipWithoutVendors implements ExecutionCondition {
  /** A wrapper of each vendor, which its build leaves out without the vendor's library. */
  private static final List<String> kVendorWrappers =
      List.of(
          "yams.core.motorcontrollers.local.SparkWrapper",
          "yams.core.motorcontrollers.remote.TalonFXWrapper",
          "yams.core.motorcontrollers.local.NovaWrapper");

  private static final long kVendors =
      kVendorWrappers.stream().filter(name -> load(name) != null).count();

  private static final ConditionEvaluationResult kRun =
      ConditionEvaluationResult.enabled("Has its cases");

  /** Each test's result, as JUnit also asks before every one of its cases. */
  private static final Map<Method, ConditionEvaluationResult> results = new ConcurrentHashMap<>();

  @Override
  public ConditionEvaluationResult evaluateExecutionCondition(ExtensionContext context) {
    if (kVendors == kVendorWrappers.size() || context.getTestMethod().isEmpty()) {
      return kRun;
    }
    return results.computeIfAbsent(
        context.getRequiredTestMethod(), test -> evaluate(context.getRequiredTestClass(), test));
  }

  private static ConditionEvaluationResult evaluate(Class<?> testClass, Method test) {
    final MethodSource source = test.getAnnotation(MethodSource.class);
    if (source == null) {
      return kRun;
    }
    for (String name : source.value()) {
      final Method cases = find(testClass, name);
      if (cases == null) {
        return ConditionEvaluationResult.disabled(name + "() needs a vendor without a beta vendordep");
      }
      // Cases create their vendor's devices, so only ask for them when they cannot have any.
      if (kVendors == 0 && !isEmpty(ReflectionSupport.invokeMethod(cases, null))) {
        return kRun;
      }
    }
    return kVendors == 0
        ? ConditionEvaluationResult.disabled("Every case needs a vendor without a beta vendordep")
        : kRun;
  }

  private static boolean isEmpty(Object cases) {
    return cases instanceof Stream<?> stream && stream.findAny().isEmpty();
  }

  /** The method of the test class, or of another as {@code class#method}; null if it has none. */
  private static Method find(Class<?> testClass, String name) {
    final int hash = name.indexOf('#');
    final Class<?> owner = hash < 0 ? testClass : load(name.substring(0, hash));
    return owner == null
        ? null
        : ReflectionSupport.findMethods(
                owner,
                method -> method.getName().equals(name.substring(hash + 1)),
                HierarchyTraversalMode.TOP_DOWN)
            .stream()
            .findFirst()
            .orElse(null);
  }

  /** The class, without initializing it, or null if the build leaves it out. */
  private static Class<?> load(String name) {
    return ReflectionSupport.tryToLoadClass(name).toOptional().orElse(null);
  }
}
