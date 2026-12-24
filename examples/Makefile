EXAMPLES_DIR := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))
# Commands v2 and v3 examples, each with the skeleton they are generated from.
COMMANDS2_DIR := $(EXAMPLES_DIR)/commands2
COMMANDS3_DIR := $(EXAMPLES_DIR)/commands3
SKELETON2_DIR := $(COMMANDS2_DIR)/simple_robot-2027
SKELETON3_DIR := $(COMMANDS3_DIR)/simple_robot-2027
# Generated projects must stay two levels below the repository root so the skeleton's YAMS_TESTING
# source paths (../../../yams/java) resolve.
GENERATED_DIR := $(EXAMPLES_DIR)/generated

# Every folder with a java/ subfolder is an example. Commands v3 targets are prefixed with
# "commands3-" so they do not clash with the commands v2 example of the same name.
find-examples = $(shell find $(1) -maxdepth 1 -mindepth 1 -type d \
	-not -name 'generated' -not -name '*cpp*' \
	| xargs -I{} bash -c '[ -d {}/java ] && basename {}' | sort)
ALL_EXAMPLE_PROJECTS := $(call find-examples,$(COMMANDS2_DIR))
ALL_EXAMPLE3_PROJECTS := $(addprefix commands3-,$(call find-examples,$(COMMANDS3_DIR)))
# Examples that cannot build on WPILib's beta until their vendor libraries have beta vendordeps.
# Each vendor's PR removes its examples from these lists.

# Need REVLib
DISABLED_REVLIB := 2025_UQ \
	Everybot_2026 \
	Kitbot_2026 \
	REVCC_2026 \
	a301_arm \
	adrc_mechanisms \
	double_flywheel \
	ftc_robot \
	lqr_mechanisms \
	commands3-Everybot_2026 \
	commands3-Kitbot_2026 \
	commands3-REVCC_2026 \
	commands3-a301_arm \
	commands3-adrc_mechanisms \
	commands3-double_flywheel \
	commands3-ftc_robot \
	commands3-lqr_mechanisms

# Need REVLib and Phoenix 6
DISABLED_REVLIB_PHOENIX6 := advantage_kit \
	collision_jerk_detection \
	power_health_monitoring \
	shoot_on_the_move \
	swerve_skid_detection \
	tilt_scaled_odometry \
	commands3-advantage_kit \
	commands3-collision_jerk_detection \
	commands3-power_health_monitoring \
	commands3-shoot_on_the_move \
	commands3-swerve_skid_detection \
	commands3-tilt_scaled_odometry

# Need ThriftyLib
DISABLED_THRIFTYLIB := nova_arm \
	commands3-nova_arm

# LimelightLib, PathPlannerLib and ChoreoLib have no beta vendordeps yet
DISABLED_NO_BETA := 2026_Camber \
	BroncBotz_2025 \
	BroncBotz_2026 \
	WCPCC_2026 \
	commands3-2026_Camber \
	commands3-BroncBotz_2025 \
	commands3-BroncBotz_2026 \
	commands3-WCPCC_2026

DISABLED_PROJECTS := $(DISABLED_REVLIB) $(DISABLED_REVLIB_PHOENIX6) $(DISABLED_THRIFTYLIB) $(DISABLED_NO_BETA)
EXAMPLE_PROJECTS := $(filter-out $(DISABLED_PROJECTS),$(ALL_EXAMPLE_PROJECTS))
EXAMPLE3_PROJECTS := $(filter-out $(DISABLED_PROJECTS),$(ALL_EXAMPLE3_PROJECTS))
# Examples with their own unit tests (a test/ folder). Their tests simulate devices, so CI builds
# each one in its own job; the examples without tests are built together.
TESTED_PROJECTS := $(foreach proj,$(EXAMPLE_PROJECTS),$(if $(wildcard $(COMMANDS2_DIR)/$(proj)/test),$(proj))) \
	$(foreach proj,$(EXAMPLE3_PROJECTS),$(if $(wildcard $(COMMANDS3_DIR)/$(patsubst commands3-%,%,$(proj))/test),$(proj)))
UNTESTED_PROJECTS := $(filter-out $(TESTED_PROJECTS),$(EXAMPLE_PROJECTS) $(EXAMPLE3_PROJECTS))

.PHONY: all examples build build-one build-untested list list-tested list-skipped clean simulate $(EXAMPLE_PROJECTS) $(EXAMPLE3_PROJECTS)

all: examples

examples: clean $(EXAMPLE_PROJECTS) $(EXAMPLE3_PROJECTS)

build: examples
	@for dir in $(GENERATED_DIR)/*/; do \
		echo "Building $$dir..."; \
		chmod +x "$$dir/gradlew"; \
		(cd "$$dir" && ./gradlew build) || exit 1; \
	done

# Every example target, one per line.
list:
	@printf '%s\n' $(EXAMPLE_PROJECTS) $(EXAMPLE3_PROJECTS)

# The example targets with their own unit tests, one per line, so CI can build each in its own job.
list-tested:
	@$(if $(strip $(TESTED_PROJECTS)),printf '%s\n' $(TESTED_PROJECTS),true)

# The examples that cannot build yet, one per line.
list-skipped:
	@$(if $(strip $(DISABLED_PROJECTS)),printf '%s\n' $(DISABLED_PROJECTS),true)

# Generate and build every example without its own unit tests.
build-untested: list-skipped
	@for proj in $(UNTESTED_PROJECTS); do \
		echo "Building $$proj..."; \
		$(MAKE) --no-print-directory build-one EXAMPLE=$$proj || exit 1; \
	done

# Generate and build a single example: make build-one EXAMPLE=commands3-WCPCC_2026
build-one:
	@test -n "$(EXAMPLE)" || (echo "Set EXAMPLE to one of the targets from 'make list'" && exit 1)
	@rm -rf $(GENERATED_DIR)/$(EXAMPLE)
	@$(MAKE) --no-print-directory $(EXAMPLE)
	@chmod +x "$(GENERATED_DIR)/$(EXAMPLE)/gradlew"
	@cd "$(GENERATED_DIR)/$(EXAMPLE)" && ./gradlew build

simulate: examples
	@for dir in $(GENERATED_DIR)/*/; do \
		echo "Simulating $$dir..."; \
		chmod +x "$$dir/gradlew"; \
		(cd "$$dir" && ./gradlew simulateJava) || exit 1; \
	done

clean:
	rm -rf $(GENERATED_DIR)/*

# $(1): target and generated folder name, $(2): example source folder, $(3): skeleton folder.
define make-example
.PHONY: $(1)
$(1):
	@echo "Generating '$(1)' example project"
	@mkdir -p $(GENERATED_DIR)
	@cp -r $(3) $(GENERATED_DIR)/$(1)
	@rm -rf $(GENERATED_DIR)/$(1)/build $(GENERATED_DIR)/$(1)/bin $(GENERATED_DIR)/$(1)/.gradle
	@rm -rf $(GENERATED_DIR)/$(1)/src/main/java
	@mkdir -p $(GENERATED_DIR)/$(1)/src/main
	@cp -r $(2)/java $(GENERATED_DIR)/$(1)/src/main/java
	@$(if $(wildcard $(2)/deploy),rm -rf $(GENERATED_DIR)/$(1)/src/main/deploy && cp -r $(2)/deploy $(GENERATED_DIR)/$(1)/src/main/deploy)
	@$(if $(wildcard $(2)/build.gradle),cp $(2)/build.gradle $(GENERATED_DIR)/$(1)/build.gradle)
	@$(if $(wildcard $(2)/vendordeps),cp -r $(2)/vendordeps/. $(GENERATED_DIR)/$(1)/vendordeps/)
	@$(if $(wildcard $(2)/test),mkdir -p $(GENERATED_DIR)/$(1)/src/test/java && cp -r $(2)/test/. $(GENERATED_DIR)/$(1)/src/test/java/)
endef

$(foreach proj,$(EXAMPLE_PROJECTS),$(eval $(call make-example,$(proj),$(COMMANDS2_DIR)/$(proj),$(SKELETON2_DIR))))
$(foreach proj,$(EXAMPLE3_PROJECTS),$(eval $(call make-example,$(proj),$(COMMANDS3_DIR)/$(patsubst commands3-%,%,$(proj)),$(SKELETON3_DIR))))
