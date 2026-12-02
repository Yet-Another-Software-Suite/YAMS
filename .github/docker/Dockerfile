# YAMS CI image: WPILib's SystemCore build image, with Gradle, the SystemCore toolchain and the
# YAMS build's Maven dependencies already downloaded, so CI jobs don't download them every run.
# Built and pushed by .github/workflows/ci-image.yml to ghcr.io/yet-another-software-suite/yams-ci.
FROM wpilib/systemcore-cross-debian:trixie
LABEL org.opencontainers.image.source=https://github.com/Yet-Another-Software-Suite/YAMS
LABEL org.opencontainers.image.description="WPILib's SystemCore build image with YAMS's Gradle dependencies already downloaded"

# Actions sets HOME to its own folder in container jobs, so ~/.gradle wouldn't be found. Gradle
# reads GRADLE_USER_HOME instead, and the image's ENV is kept in every job that uses it.
ENV GRADLE_USER_HOME=/opt/gradle-home

# doxygen and graphviz for the C++ docs that publish builds, python3 for the CI test summaries.
RUN apt-get update \
 && apt-get install -y --no-install-recommends doxygen graphviz python3 \
 && rm -rf /var/lib/apt/lists/*

# Run the tasks CI runs, so Gradle downloads the wrapper, the toolchain and every dependency they
# need. Then delete the sources and build output: only GRADLE_USER_HOME stays in the image.
# installSystemCoreToolchain gets its own run, as in CI: any other task in the same run is skipped.
COPY yams /warm/yams
COPY vendordep /warm/vendordep
WORKDIR /warm/vendordep
RUN chmod +x gradlew \
 && ./gradlew --no-daemon installSystemCoreToolchain \
 && ./gradlew --no-daemon compileTestJava installYAMSTestLinuxx86-64DebugGoogleTestExe \
 && test -d build/install \
 && rm -rf /warm "$GRADLE_USER_HOME/daemon" "$GRADLE_USER_HOME/.tmp"
WORKDIR /
