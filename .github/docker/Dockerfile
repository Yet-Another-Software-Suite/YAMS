# YAMS CI image: one of WPILib's build images, with Gradle, the SystemCore toolchain and the YAMS
# build's Maven dependencies already downloaded, so CI jobs don't download them every run.
# Built and pushed by .github/workflows/ci-image.yml to ghcr.io/yet-another-software-suite/yams-ci,
# once per WPILib image: trixie (from systemcore-cross-debian) and aarch64-trixie (from
# aarch64-cross-debian).
ARG BASE_IMAGE=wpilib/systemcore-cross-debian:trixie
FROM ${BASE_IMAGE}
LABEL org.opencontainers.image.source=https://github.com/Yet-Another-Software-Suite/YAMS
LABEL org.opencontainers.image.description="WPILib's build image with YAMS's Gradle dependencies already downloaded"

# Debian packages the jobs on this image need: doxygen and graphviz for the C++ docs that publish
# builds, and python3 for the CI test summaries. Empty installs nothing.
ARG APT_PACKAGES="doxygen graphviz python3"
# The Gradle runs to make, separated by ";", so their downloads end up in the image, and the folders
# they must create. Each -Ponly... platform flag needs a run of its own.
ARG WARM_TASKS="test --tests yams.core.motorcontrollers.MomentOfInertiaTest installYAMSTestLinuxx86-64DebugGoogleTestExe; publish -Ponlylinuxx86-64; publish -Ponlylinuxsystemcore"
ARG WARM_CHECK="build/install build/maven"

# Actions sets HOME to its own folder in container jobs, so ~/.gradle wouldn't be found. Gradle
# reads GRADLE_USER_HOME instead, and the image's ENV is kept in every job that uses it.
ENV GRADLE_USER_HOME=/opt/gradle-home

RUN if [ -n "$APT_PACKAGES" ]; then \
      apt-get update \
      && apt-get install -y --no-install-recommends $APT_PACKAGES \
      && rm -rf /var/lib/apt/lists/*; \
    fi

# Run the tasks CI runs, so Gradle downloads the wrapper, the toolchain and every dependency they
# need. Then delete the sources and build output: only GRADLE_USER_HOME stays in the image.
# installSystemCoreToolchain gets its own run, as in CI: any other task in the same run is skipped.
COPY yams /warm/yams
COPY vendordep /warm/vendordep
WORKDIR /warm/vendordep
RUN chmod +x gradlew \
 && ./gradlew --no-daemon installSystemCoreToolchain \
 && echo "$WARM_TASKS" | tr ';' '\n' | while read -r tasks; do \
      [ -z "$tasks" ] || ./gradlew --no-daemon $tasks || exit 1; \
    done \
 && for dir in $WARM_CHECK; do test -d "$dir" || exit 1; done \
 && rm -rf /warm "$GRADLE_USER_HOME/daemon" "$GRADLE_USER_HOME/.tmp"
WORKDIR /
