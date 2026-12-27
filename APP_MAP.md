# APP_MAP — hexapods
<!-- stamp: 2026-12-27 @ 10e29b3 -->

C++20 MuJoCo hexapod robotics playground (macOS arm64): MJCF XML body, hand-written C++ brain, one binary with two front-ends — glfw viewer and headless scenario gates. Entry point: `src/main.cpp`. Domain boundaries and language: `DOMAIN-MODELLING.md`.

**For agents:** read this map first; open only the files a task needs. Entries are responsibility + key symbols, not implementation. If an entry disagrees with the code, trust the code and fix the entry.

## Routing (common tasks → files)
- Add/modify a scenario gate → `tests/scenarios_<domain>.cpp` + `Makefile` `test` target; harness API in `src/verification/scenario.hpp`
- Gait trajectories, phase, gait switching → `src/control/gait_engine.*`
- Stance anchoring / body leveling on terrain → `src/control/stance_controller.*`
- IK / workspace feasibility → `src/control/leg_ik.*` (pure math); limits/geometry binding in `src/control/leg_model.*`
- Sit/stand transitions → `src/control/pose_machine.*`; dance choreography → `src/control/dance.*`
- Add a terrain scene → `models/*.xml` + `src/world/terrain_catalog.hpp` + `tests/scenarios_terrain.cpp`
- Change robot morphology → `models/hexapod_robot.xml` (never C++)
- Journal/replay event vocabulary → `src/events/command_interpreter.*` + `src/events/input_event.hpp`
- HUD panels/sliders/buttons → `src/presentation/hud.*`; mouse-grab → `src/presentation/perturbation.*`
- Stepping order / pause / reset policy → `src/session/session.*` + `src/session/clock.*`
- Build/CI/format → `CMakeLists.txt`, `Makefile`, `.github/workflows/ci.yml`, `.clang-format`

## src/control/
- `control.hpp/.cpp` — Control facade: wires the modules below; `update()` routing, drive modes, public command surface. Key: `Control`, `gaitParameters()`, `driveCommand()`, `commandFootTarget()`.
- `leg_model.*` — per-leg binding cache, resolved once per model: actuator/body ids, joint limits, kinematics, mount signs, stand-foot reach. Key: `LegModel`, `LegBinding`.
- `leg_ik.*` — pure workspace geometry + IK; no World/MuJoCo dependency. Key: `leg_ik::solveInverseKinematics`, `projectIntoLegWorkspace`, `LegPlanePoint`, `LegJointTargets`.
- `gait_engine.*` — phase clock, tripod/ripple/wave offset+duty tables, swing/stance trajectories; defines `GaitParameters` (tunables) and `DriveCommand` (intent). Key: `GaitEngine::advance`, `phaseAdvancePerStep`.
- `stance_controller.*` — terrain foot anchoring + trunk-pitch leveling correction. Key: `StanceController::stanceFootTarget`, `leveledHeightScale`.
- `pose_machine.*` — posture modes (walking/static stand/sitting) + blended sit↔stand transitions; owns stand-pose angle constants. Key: `PoseMachine`, `PoseFrame`, `kStandFemur/kStandTibia`.
- `dance.*` — keyframe choreography, parameter save/restore, minimum duration. Key: `Dance::keyframeParameters`, `advance`.
- `blend.hpp` — smoothstep easing shared by pose transitions and dance.

## src/world/
- `world.*` — owns mjModel/mjData: step/reset/swap, actuation enable/disable, observations (foot contacts, terrain ray, leg mount basis), HUD metrics. Key: `World`, `observeFoot`, `observeTerrain`, `observeLegMount`, `setActuatorTarget(id)`.
- `terrain.*` — MJCF loading + XML dependency list. Key: `Terrain`.
- `terrain_catalog.hpp` — scene name→path table shared by picker and headless selection. Key: `terrain_catalog::kScenes`, `nameForPath`.
- `morphology.hpp` — `kLegCount=6`, `kLegJointCount=3`, spatial dimension constants.

## src/events/
- `input_event.hpp` — event vocabulary (Key/Reset/Perturb/Slider/Toggle/Gait/Pose/DriveMode/Dance/TerrainSelection), stamped by effect-step.
- `journal.*` — append-only event log + model fingerprint (file hash). Key: `Journal::open/append`, `modelFingerprint`.
- `command_interpreter.*` — event→command rules and token vocabulary shared by viewer live path and replay; perturb payload format. Key: `CommandInterpreter::apply`, `gaitToken`, `perturbationPayload`.

## src/session/
- `clock.*` — fixed-step accumulator, pause, epoch start. Key: `Clock::advance`, `togglePause`, `startEpoch`.
- `session.*` — ordered step recipe (control → forces → world step), wall-time advance, reset epoch. Key: `Session::step/advance/resetEpoch`.
- `terrain_switch.*` — transactional scene switch: build → validate → `World::swap` → journal. Key: `TerrainSwitch::select`.

## src/presentation/
- `viewer.*` — window lifecycle, run loop, render, camera glue, keyboard dispatch. Key: `Viewer::run`.
- `hud.*` — ImGui panels + the command actions they issue (keyboard handlers delegate here). Key: `Hud::draw`, `toggleActuator`, `commandGait`, `switchPose`, `toggleDriveMode`.
- `perturbation.*` — mouse-grab state: select/drag/release + journaling. Key: `Perturbation::update/stop/state`.
- `camera.hpp` — free-camera orbit/pan/zoom over mjvCamera.
- `keyboard.*` — per-key edge state. Key: `justPressed`, `justReleased`, `isDown`, `reset`.
- `mouse.*` — cursor/button/drag/scroll state. Key: `isDown`, `dragX/Y`, `scrollDelta`.

## src/verification/
- `scenario.*` — gate registry, runner (throw = FAIL), dynamic-state hash. Key: `verification::registerScenario`, `runScenario`, `hashState`.

## src/utility/
- `fnv1a64.hpp` — FNV-1a 64-bit primitive shared by fingerprint and state hash.

## src/ (root)
- `main.cpp` — composition root: CLI args (`--model/--journal/--seed/--scenario`), wiring, front-end selection.

## tests/
- `scenarios_locomotion.cpp` — stand, sanity, walk-5m, throughput, determinism, slider-determinism, gait-switch, turn-360, speed-range, sit-stand, square-course, dance gates.
- `scenarios_terrain.cpp` — smoke, perturb, terrain-morphology/ramp/staircase/stand, level-ramp, terrain-switch* gates + terrain fixtures.
- `scenarios_events.cpp` — fingerprint-* and journal-event-types gates.
- `scenarios_contact.cpp` — contact-observations, stance-contact gates; `LegContactTracker`, walk baselines.
- `scenarios_ik.cpp` — ik-workspace gate; independent geometry oracle — keep it independent of `leg_ik`.
- `scenario_helpers.hpp` — cross-domain helpers: `near()`, `FingerprintFixture`.

## models/
- `hexapod.xml` — flat-ground scene root (includes ground + robot). `ramp.xml`, `staircase.xml` — terrain variants. `scene.xml` — dev scene with `drop_box`.
- `hexapod_robot.xml` — robot morphology: 6 legs × 3 revolute joints, 18 position actuators. Morphology edits go here, never in C++.
- `flat_ground.xml` — ground plane + scene-wide defaults.
- `trunk/femur/tibia/foot.obj` — mesh assets referenced by the MJCF.

## Build / CI / config
- `CMakeLists.txt` — target sources, MuJoCo via `find_package(mujoco CONFIG)`, ImGui via FetchContent.
- `Makefile` — `build/run/test/format/clean`; `test` lists every gate invocation.
- `.github/workflows/ci.yml` — format check + scenario gates on macOS runners.
- `.clang-format` — code style. `.gitignore` — ignores `*.md` except README, DOMAIN-MODELLING, and this map (tracked).
- `README.md` — setup/build/controls. `DOMAIN-MODELLING.md` — domain map, ubiquitous language, event rules; read before design changes.
- `APP_MAP.md` — this navigation index; maintain via the `app-map-audit` / `app-map-update` skills.