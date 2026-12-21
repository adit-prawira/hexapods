MUJOCO_ROOT ?= $(HOME)/.mujoco/mujoco-4.0.1
BUILD_DIR ?= build

.PHONY: build run test format clean

build:
	cmake -S . -B $(BUILD_DIR) -DMUJOCO_ROOT=$(MUJOCO_ROOT)
	cmake --build $(BUILD_DIR) --parallel

run: build
	$(BUILD_DIR)/hexapods

test: build
	$(BUILD_DIR)/hexapods --model models/scene.xml --scenario smoke
	$(BUILD_DIR)/hexapods --model models/scene.xml --scenario perturb
	$(BUILD_DIR)/hexapods --model models/hexapod.xml --scenario terrain-morphology
	$(BUILD_DIR)/hexapods --model models/ramp.xml --scenario terrain-morphology
	$(BUILD_DIR)/hexapods --model models/staircase.xml --scenario terrain-morphology
	$(BUILD_DIR)/hexapods --model models/ramp.xml --scenario terrain-ramp
	$(BUILD_DIR)/hexapods --model models/staircase.xml --scenario terrain-staircase
	$(BUILD_DIR)/hexapods --model models/hexapod.xml --scenario terrain-stand
	$(BUILD_DIR)/hexapods --model models/ramp.xml --scenario terrain-stand
	$(BUILD_DIR)/hexapods --model models/staircase.xml --scenario terrain-stand
	$(BUILD_DIR)/hexapods --model models/ramp.xml --scenario level-ramp
	$(BUILD_DIR)/hexapods --scenario fingerprint-include
	$(BUILD_DIR)/hexapods --scenario fingerprint-asset
	$(BUILD_DIR)/hexapods --scenario fingerprint-order
	$(BUILD_DIR)/hexapods --scenario fingerprint-relocation
	$(BUILD_DIR)/hexapods --scenario fingerprint-missing-asset
	$(BUILD_DIR)/hexapods --scenario terrain-switch
	$(BUILD_DIR)/hexapods --scenario terrain-switch-no-op
	$(BUILD_DIR)/hexapods --scenario terrain-switch-rollback
	$(BUILD_DIR)/hexapods --scenario terrain-switch-rollback-actuator
	$(BUILD_DIR)/hexapods --scenario terrain-switch-journal
	$(BUILD_DIR)/hexapods --scenario journal-event-types
	$(BUILD_DIR)/hexapods --scenario determinism
	$(BUILD_DIR)/hexapods --scenario stand
	$(BUILD_DIR)/hexapods --scenario sanity
	$(BUILD_DIR)/hexapods --scenario walk-5m
	$(BUILD_DIR)/hexapods --scenario throughput
	$(BUILD_DIR)/hexapods --scenario slider-determinism
	$(BUILD_DIR)/hexapods --scenario gait-switch
	$(BUILD_DIR)/hexapods --scenario turn-360
	$(BUILD_DIR)/hexapods --scenario speed-range
	$(BUILD_DIR)/hexapods --scenario sit-stand
	$(BUILD_DIR)/hexapods --scenario square-course
	$(BUILD_DIR)/hexapods --scenario dance
	$(BUILD_DIR)/hexapods --scenario contact-observations
	$(BUILD_DIR)/hexapods --scenario ik-workspace
	$(BUILD_DIR)/hexapods --scenario stance-contact
	@echo "all scenario gates passed"

format:
	clang-format -i $(shell find src tests \( -name '*.cpp' -o -name '*.hpp' \))

clean:
	rm -rf $(BUILD_DIR)
