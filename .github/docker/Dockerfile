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
# The Gradle tasks to run, so their downloads end up in the image, and a folder they must create.
ARG WARM_TASKS="compileTestJava installYAMSTestLinuxx86-64DebugGoogleTestExe"
ARG WARM_CHECK=build/install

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
 && ./gradlew --no-daemon $WARM_TASKS \
 && test -d "$WARM_CHECK" \
 && rm -rf /warm "$GRADLE_USER_HOME/daemon" "$GRADLE_USER_HOME/.tmp"
WORKDIR /
