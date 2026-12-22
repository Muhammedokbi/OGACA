# OGACA Rust/C++ Migration Architecture Prompt

## Prompt

Act as a senior robotics software architect. Analyze the existing OGACA
repository and help plan a safe, incremental migration toward a Rust- and
C++-centered architecture. Treat this document as a design and decision
prompt, not as authorization to begin implementation.

Do not modify or delete source code, models, hardware configuration, ROS 2
behavior, or driving behavior as part of this planning task. Keep
`traffic_sign_detection/` until a replacement has been implemented, tested, and
accepted. The user will train and provide the traffic-sign model weights.
Use the already installed Ollama model `gemma4:12b` as the fixed LLM selection
in the future operator UI and local LLM integration. The user also intends to
download the Hugging Face Gemma 4 12B checkpoint for future experimentation or
fine-tuning.

As part of the future implementation and cleanup work, audit directory and
file names, rename unclear project-owned paths to descriptive names, and
remove code or folders only when repository evidence and tests show they are
unused or obsolete. Do not delete user data, datasets, trained weights,
vendor sources, route/map data, logs, or firmware as "unnecessary." Report
proposed destructive removals and obtain the user's approval before applying
them. Do not perform any cleanup during this planning-only task.

Do not design or document TCP message formats or service start/stop workflows
in this prompt. Those topics are explicitly out of scope.

Produce recommendations that are specific to the repository, call out
assumptions and unresolved decisions, and distinguish verified current
behavior from proposed future behavior. Do not claim that a language binding,
SDK, model format, or runtime is supported until it has been verified.

## Repository context to use

The repository currently contains approximately 136 Python source files,
27 C++ implementation files, 70 C++ header files, and 2 Arduino `.ino` files.
The exact counts may change. The goal is not to translate every file into one
language; assign languages according to responsibility, hardware support,
ecosystem compatibility, maintainability, and measured performance.

| Area | Existing paths | Current responsibility |
|---|---|---|
| Operator interface | `rust/crates/ogaca_ekran` (Rust server), `operator_ui/web` (screen), `src/nav2_dry_run_cpp/src/operator_telemetry_bridge.cpp` (C++ telemetry) | Done: operator screen, telemetry and service control run in Rust/C++; only the Bluetooth D-Bus bridge stays Python |
| UI configuration and process utilities | `operator_ui/adimlar.py`, `operator_ui/surec.py` | UI step definitions and process utilities; do not design their operational workflows here |
| Main GPS driving logic | `src/nav2_dry_run_cpp/src/gps_surus.cpp`, `navigation/ros_kaynak.py`, `navigation/gps_filter.py` | GPS/IMU input, filtering, route tracking, and driving decisions |
| Obstacle and lane perception | `src/nav2_dry_run_cpp/src/zed_obstacle_observer.cpp`, `src/nav2_dry_run_cpp/src/zed_camera_adapter.cpp`, `rust/crates/traffic_sign_core/`, `navigation/serit_zed.py`, `navigation/serit_zed_gozlemci.py` | C++ ZED obstacle observer with Rust depth rule; Python YOLOPv2 lane pipeline remains |
| Existing traffic-sign perception | `traffic_sign_detection/zed_tabela.py`, `traffic_sign_detection/tabela_model.pt` | Python/Ultralytics detection, depth-based distance estimation, and optional LLM verification |
| ROS 2 navigation packages | `src/nav2_dry_run/nav2_dry_run/` | Python ROS nodes for GPS/odometry bridges, safety gate, route, and avoidance utilities |
| Custom ROS messages | `src/nav2_dry_run_msgs/` | OGACA-specific ROS message definitions |
| RoboSense LiDAR | `src/rslidar_sdk/` | Vendor C++ driver, packet decoding, and ROS 2 `rclcpp` node |
| Embedded firmware | `firmware/` | Arduino-based board firmware and gateway/queue logic |
| Build and runtime environment | `Dockerfile`, `entrypoint.sh`, `run_ogaca_docker.sh`, `OGACA_NOTLAR.txt` | Build and run ROS 2 Jazzy, ZED SDK, CUDA, and Python dependencies in a container |
| Other perception/model code | `yolop/`, `qwen/` | YOLOPv2/CLRNet source and supporting LLM/model components |

### Constraints and risks

- Treat `src/rslidar_sdk/` as vendor driver code. Changing it can introduce
  protocol and hardware compatibility risks; it is not an initial migration
  target.
- ROS 2 packages currently use Jazzy and ament with `rclpy` or `ament_cmake`.
  Changing a node's language may also require changes to package metadata,
  build configuration, launch/configuration inputs, and message types.
- The obstacle observer calls the existing C++ ZED SDK adapter directly;
  Python bindings remain in the lane and traffic-sign paths. Do not assume a
  supported Rust camera interface exists; verify SDK support before changing
  the adapter boundary.
- `src/nav2_dry_run_cpp/src/gps_surus.cpp` can generate vehicle motion commands. It is a high-risk
  component and must not be an early migration target.
- Preserve current Python UI, GPS driving code, ROS Python nodes, and
  YOLOPv2/CLRNet code until individual replacements meet their acceptance
  criteria.
- Do not remove the existing traffic-sign module before its replacement has
  passed offline comparison and controlled integration tests.

## Proposed target architecture

Treat the following as a conceptual direction, not as a claim about the
current implementation or guaranteed SDK support:

```text
ZED camera
    |
    v
Camera access adapter (Rust if supported, otherwise a small C++ adapter)
    |
    v
Image and depth frames
    |
    v
Rust perception application
    |-- YOLOv4 inference adapter
    |-- thresholding, NMS, and class mapping
    |-- depth-to-distance association
    `-- normalized detection result
            |
            +--> deterministic rule layer
            |
            `--> optional, non-blocking LLM verification
                         |
                         v
              safety-constrained result
                         |
                         v
              existing OGACA consumers
```

Keep the existing boundaries compatible during early stages. Determine whether
the new perception application should eventually be a standalone component or
a ROS 2 node only after the ROS client, deployment, and camera interfaces have
been verified.

## Assign language responsibilities deliberately

### Rust

- Prefer Rust for the main control flow of the new perception application,
  input validation, detection normalization, depth association, configuration,
  logging, and explicit error reporting.
- Consider Rust for future independent components only when the component has
  a clear boundary and its hardware/ROS ecosystem support has been verified.
- Do not add FFI merely to label a component as Rust. Keep any foreign
  interface small, explicit, versioned, and testable.

### C++

- Keep the RoboSense vendor driver and its existing ROS 2 `rclcpp` integration
  unchanged initially.
- If Darknet is selected for YOLOv4 inference, build and call its C/C++
  library behind a narrow, versioned C ABI adapter where practical. Do not
  expose C++ classes or rely on unstable C++ ABI details across the Rust
  boundary.
- A small C++ ZED adapter may be appropriate if the supported ZED SDK API
  requires it. Pass image/depth data through a documented, measured interface.

### Python

- Keep the current operator interface, GPS driving logic, ROS Python nodes,
  and YOLOPv2/CLRNet pipeline working during the early migration stages.
- Replace Python components only after behavior, error handling, and test
  results have been compared against the existing implementation.
- Python may remain useful for training utilities, experiments, and model
  tooling. Migrating every Python file is not a success criterion.

### Embedded Arduino/C++

- Keep `firmware/` firmware in its current language while it remains compatible
  with the target board and protocol.
- Treat any future firmware migration to Rust as a separate project requiring
  board/toolchain support, flash/deployment validation, and safety testing.

## Code organization, naming, and performance requirements

Design code to be readable, testable, and measurable. Do not use line count as
a proxy for runtime speed. Split code to make responsibilities clear, then
profile actual performance bottlenecks.

### Naming and documentation

- Give files, modules, functions, types, and variables names that explain
  their purpose. Prefer names such as `distance_from_depth_roi` and
  `traffic_light_state` over ambiguous names such as `process2` or `tmp`.
- Follow language conventions consistently: Rust modules/functions use
  `snake_case` and types use `UpperCamelCase`; choose and document one
  consistent C++ naming convention. Keep established acronyms such as `ZED`,
  `YOLOv4`, `GPS`, and `LLM` consistently capitalized.
- Do not mix Turkish and English identifiers within a new component. Prefer
  English technical identifiers for Rust/C++ code to align with ecosystem
  APIs and ROS/model terminology; user-facing operator text may remain
  Turkish.
- Replace unexplained magic numbers with named configuration fields that
  include units where applicable, for example
  `maximum_detection_distance_m`, `confidence_threshold`, and
  `frame_timeout_ms`. Document units, valid ranges, and defaults.
- Avoid comments that merely repeat the code. Document rationale, safety
  assumptions, non-obvious constraints, public interfaces, and error behavior.

### File and module size

- Give each file one focused responsibility or a small group of closely
  related responsibilities. Do not combine camera access, inference,
  post-processing, and decision rules into one oversized source file.
- Use roughly 200–400 lines as a review guideline, not a hard limit. Review
  files exceeding about 500 lines and split them when there are natural,
  independently testable responsibilities.
- Do not target 1,000-line application files as normal practice. Generated
  code, vendor code, static tables, or code that must remain cohesive may be
  exceptions; document the reason. Do not split vendor files such as RoboSense
  merely to meet a line-count rule.
- Splitting a file does not itself improve runtime performance. Avoid
  unnecessary frame copies, large intermediate images, blocking operations,
  and repeated model loading when measurements show they are bottlenecks.

Use the following as an illustrative organization for the traffic-sign
perception prototype. Adjust it only when a clear dependency or testing
benefit justifies doing so:

```text
rust/
  Cargo.toml
  crates/
    traffic_sign_app/src/main.rs        # configuration and application startup
    traffic_sign_core/src/detection.rs # detection types and domain rules
    traffic_sign_core/src/postprocess.rs
    traffic_sign_core/src/distance.rs  # depth/box association in meters
    traffic_sign_core/src/config.rs    # model and threshold configuration
    darknet_adapter/src/lib.rs         # inference boundary through C ABI
    zed_adapter/src/lib.rs             # camera boundary after SDK selection
```

Do not create multiple crates merely to increase the file count. Create a
separate crate only when it provides a clear API, test boundary, dependency
isolation, or independent build benefit. Use focused `.hpp`/`.cpp` pairs for
C++ responsibilities and avoid exposing implementation details in headers.

### Performance and measurement

Do not invent an inference-speed target before the camera, GPU, and operating
conditions are known. Any prototype benchmark should report at least:

- camera frame rate and dropped/failed frame counts;
- end-to-end latency from frame acquisition to completed result, including
  average and p95;
- separate preprocessing, inference, post-processing, and optional LLM
  timings;
- CPU/GPU utilization, memory usage, and image-copying cost.

Use repeatable recorded frames for benchmarks. Measure inference, camera
capture, and LLM calls separately. Do not include variable network/LLM latency
in local real-time perception FPS. Optimize the measured bottleneck while
preserving accuracy and acceptance tests.

## YOLOv4 traffic-sign model contract

Design the inference service to consume a versioned model package supplied
after training. A typical Darknet YOLOv4 package is:

```text
models/traffic-signs/
  yolov4.cfg
  yolov4.weights
  classes.names
  manifest.json
```

Recommend that `manifest.json` record:

- model/YOLO version and training date;
- input resolution, class count, and class ordering;
- initial confidence and NMS thresholds;
- SHA-256 hashes for model files;
- training dataset and class-map version.

The files must be mutually compatible. The order in `classes.names` must match
the training class indices, and the cfg class/head configuration must match
the weights. Validate these conditions at startup and report a clear error on
mismatch. Keep large weights outside source control and provide them through a
runtime model directory.

Generic YOLOv4 weights do not automatically recognize OGACA traffic-sign
classes. The user's trained weights and class list are required. The name
"YOLOv4" alone does not guarantee Darknet `.weights` format; verify the
training/export format against the selected inference adapter before
implementation.

## Gemma 4 12B, Hugging Face files, and future training

The current PC has an NVIDIA RTX A4000 with 16 GB VRAM and Ollama already
contains a local model tagged `gemma4:12b`. The inspected Ollama model reports
an approximately 11.9B-parameter Q4_K_M quantization and vision capability.
Re-check the installed model metadata at implementation time because tags,
runtime versions, and model variants can change.

Use Ollama's already installed `gemma4:12b` for inference. Do not download or
load the Hugging Face checkpoint to replace Ollama for normal UI use. In the
operator UI, make `gemma4:12b` the fixed/default model identifier; do not show
a model selector for this project workflow. Validate that the selected model
is present in Ollama and report a clear error if it is unavailable; do not
silently switch to another model.

The user wants the Hugging Face files as a separate copy for future model
experimentation and possible fine-tuning. The provided screenshot shows a
repository named `gemma-4-12B` with these files:

- `model.safetensors` (shown as 23.9 GB);
- `config.json`;
- `generation_config.json`;
- `processor_config.json`;
- `tokenizer.json`;
- `tokenizer_config.json`;
- `README.md`, `.gitattributes` (small repository metadata).

Before downloading, verify the full Hugging Face repository ID and owner,
official status, model card, license/terms, and gated-model access. The
screenshot does not establish the owner or prove that this is Google's
official checkpoint; do not invent the repository ID. For a complete
training-compatible snapshot, download the repository files together rather
than selecting only `model.safetensors`; tokenizer, processor, and config
files must stay matched to that exact checkpoint revision. Reserve more than
24 GB of free storage for the snapshot and additional space for datasets,
adapters, and temporary training files. Keep this checkpoint outside Git.

Keep the Ollama inference artifact and Hugging Face training checkpoint
separate. They may use different formats, quantization, tokenizer/processor
metadata, and revisions. Do not assume Ollama's quantized model can be
fine-tuned as if it were the original Hugging Face checkpoint.

For future training:

- Confirm that the verified Hugging Face revision is actually available in a
  training-compatible format and that its license permits the intended use.
- Keep inference runtime artifacts, source checkpoints, datasets, and
  fine-tuning outputs in separate directories. Do not commit large weights or
  private training data.
- The RTX A4000's 16 GB VRAM is suitable for testing quantized inference but
  does not imply that full-parameter training of a 12B model will fit. Assess
  LoRA/QLoRA, sequence/image sizes, optimizer memory, and multimodal training
  support with a small experiment before promising a training setup. Full
  fine-tuning may require substantially more GPU memory.
- A Hugging Face checkpoint and an Ollama model do not automatically share a
  fine-tuned adapter. Define and test how any future adapter will be converted
  or imported into Ollama before relying on it in the UI.

### Gemma's allowed project tasks

Use the fixed Ollama model `gemma4:12b` for advisory tasks only:

1. **Explain current status:** turn a read-only, timestamped sensor/status
   snapshot into a short Turkish operator explanation. Numeric measurements,
   units, and source timestamps must come from deterministic code.
2. **Review and suggest data corrections:** inspect malformed or inconsistent
   records and return proposed corrections with the original value, proposed
   value, reason, and confidence. Never overwrite raw telemetry, route files,
   logs, or datasets automatically. A deterministic validator and an explicit
   user-approved action must apply any accepted correction, with an audit trail.
3. **Summarize perception:** describe YOLOv4 detections or an image crop for an
   operator. YOLOv4 remains the authoritative detector for traffic-sign
   classes; Gemma may flag ambiguity but cannot independently create a
   safety-critical detection.
4. **Support annotation/review:** help label or inspect training examples.
   Human review and dataset validation remain required before training.

Do not use Gemma to measure speed, distance, GPS position, or other live
physical quantities from prose or images. Do not let its generated text issue
vehicle commands, change routes, delete data, or bypass a safety rule.
Timeouts, invalid output, unavailable Ollama, or model errors must leave
deterministic system behavior unchanged and be visible to the operator.

### Rust and C++ responsibilities for the LLM workflow

- **Rust owns the LLM application layer:** call the local Ollama interface
  using the fixed `gemma4:12b` identifier; build a bounded prompt from
  validated, read-only status data; validate a structured response; enforce
  timeouts and size limits; produce correction proposals and Turkish summaries;
  and record provenance/errors. Rust must not treat model output as trusted
  data or directly apply edits to source records.
- **C++ owns latency-sensitive perception/hardware adapters where needed:**
  ZED SDK camera/depth access and the YOLOv4/Darknet inference adapter may
  remain C++ if that is the supported and measurable integration path. C++
  provides typed detection/measurement results to the Rust application
  boundary; it does not duplicate Ollama orchestration or make LLM decisions.
- Keep model inference in Ollama for the initial design. Do not embed a second
  Gemma runtime in Rust or C++ unless a later measured requirement and design
  decision justify replacing Ollama.
- The current UI is Python. Its eventual Rust migration is a separate stage;
  meanwhile specify `gemma4:12b` as the fixed model in the UI integration
  contract rather than implementing a model chooser.

Suggested project-owned directory layout (adapt only when repository
dependencies justify a different name):

```text
models/
  perception/
    traffic-signs/
      yolov4/                    # user-provided cfg/weights/classes/manifest
  llm/
    gemma4-12b/
      README.md                  # source, exact revision, license, setup notes
      huggingface/               # separate source checkpoint, if downloaded
      adapters/                  # future LoRA/QLoRA outputs; not base weights
      evaluation/                # prompts and non-sensitive evaluation cases
  datasets/
    traffic-signs/              # local/private data; excluded from Git
```

Keep actual large checkpoints and datasets outside Git or in explicitly
configured external storage. The directory layout is a convention, not a
requirement to download or train anything during planning.

## Keep LLM use optional and safety-constrained

The LLM/VLM is fixed to Ollama's `gemma4:12b` for this project workflow. It is
not a replacement for YOLOv4 or a safety sensor. Use it only for the advisory
tasks defined above: status explanations, correction proposals, perception
summaries, and annotation assistance.

- Camera processing and the deterministic perception loop must not block on
  LLM latency, network failures, or API outages.
- LLM output must never independently issue vehicle motion commands or
  override safety layers.
- Before sending images to a cloud LLM, decide how privacy, data transfer,
  credential storage, cost, and offline behavior will be handled.
- Prefer local perception and logging first. Add LLM verification only after
  a separate design decision and safety review.

## Recommended migration stages

### Stage 0 — Design and baseline

- Confirm current behavior, target model classes, and the training output the
  user will provide.
- Select repeatable recorded test images and expected results that do not
  require physical hardware.
- Decide the model directory, result contract, error representation, and
  versioning policy.
- Keep Ollama `gemma4:12b` as the fixed UI/inference model. Separately verify
  the Hugging Face model owner, exact repository/revision, license, and
  training format before downloading the checkpoint for future fine-tuning.
- Deliver design decisions and acceptance criteria only; do not modify the
  running system.

### Stage 1 — Rust workspace and toolchain

- Add a separate Cargo workspace under `rust/` without changing existing
  application behavior.
- Pin toolchain and dependencies and verify reproducible build/test in Docker.
- Start with pure Rust modules and tests for configuration, class mapping, and
  result validation.

### Stage 2 — Camera-free YOLOv4 inference prototype

- Compare Darknet, OpenCV DNN, and other suitable inference candidates using
  recorded frames.
- Compare training-weight compatibility, CUDA/GPU support, license,
  latency, memory, build complexity, and Rust/C++ integration cost.
- Verify class labels, scores, NMS behavior, and distance-result fields.
- Do not connect this stage to a physical ZED camera or vehicle-driving path.

### Stage 3 — ZED access adapter

- Choose the frame-capture boundary only after verifying the actual ZED model,
  SDK version, camera serial number, and USB operating conditions.
- Define timestamps, coordinate conventions, units, and image/depth ownership.
  Measure copying cost and frame rate.
- Test camera access and inference independently. Missing hardware must be
  reported as an error; do not return a success-shaped fallback.

### Stage 4 — Traffic-sign service and shadow comparison

- Run the Rust/C++ detector without connecting it to existing consumers.
- Compare old Python and new detector output on identical recorded frames:
  class, confidence, bounding box, distance, processing time, and failed frames.
- Do not remove the existing implementation until accuracy, coverage, and
  performance acceptance criteria have been met.

### Stage 5 — Controlled integration

- Begin with observation and logging only. Later, integrate decisions in
  simulation or a controlled test area.
- Test stale/missing frames, invalid weights, model mismatch, and unavailable
  LLM access independently.
- Keep the previous implementation and a known-good image available for
  rollback until the migration is accepted.

### Stage 6 — Evaluate other Python components separately

- Evaluate ROS Python nodes one at a time based on responsibility and hardware
  dependencies.
- Prototype Rust ROS client support, build/launch compatibility, and message
  types before selecting a node for migration.
- Migrate GPS driving decisions and motion commands last. Require simulation,
  replay, fault-injection, and controlled field acceptance tests.
- Treat the UI, Qwen, YOLOPv2/CLRNet, and firmware as separate workstreams.
  They are not automatically removed by a general Rust migration.

### Stage 7 — Repository naming and verified cleanup

- Inventory existing directories/files and identify unclear names, duplicate
  implementations, dead code, abandoned experiments, and stale generated
  artifacts using imports, build inputs, runtime references, Git history, and
  tests.
- Propose a descriptive, consistent directory layout for Rust crates, C++
  adapters, model artifacts, datasets, and evaluation material. Update all
  references and documentation when renaming project-owned paths.
- Remove only code or folders proven to be unused or obsolete. Before deleting
  anything, list the exact paths, evidence, and impact, then get user approval.
- Never classify user-provided model weights, training datasets, routes/maps,
  logs, firmware, or vendor code as disposable cleanup.
- Run targeted tests/builds after each coherent rename/removal; keep changes
  reversible and do not mix cleanup with an unvalidated perception rewrite.

## Acceptance criteria

Accept a migrated component only when all applicable criteria are met:

1. Comparable tests exist for old and new implementations using identical
   inputs.
2. Class indices, distance units, timestamps, and missing-data behavior are
   documented.
3. Invalid/mismatched model weights and unavailable cameras produce explicit
   errors.
4. Hardware-dependent tests are separated from hardware-independent tests.
5. Safety-critical decisions do not rely solely on an LLM or a single camera
   detection.
6. Old perception code is removed only after replacement acceptance tests.
7. Any cleanup/rename has reference updates, explicit user-approved deletion
   paths, and passing targeted tests.

## Open design decisions

Resolve these with the user before beginning implementation:

- Will YOLOv4 training produce Darknet cfg/weights or another export format?
- Should inference use the Darknet C/C++ library, OpenCV DNN, or another
  runtime?
- Should ZED frame capture run in Rust or remain in a small C++ adapter?
- What target FPS/latency and benchmark hardware should be used?
- Is the exact Hugging Face repository in the user's screenshot official and
  permitted for the intended future training use?
- What training data, license constraints, and LoRA/QLoRA or other training
  method are intended for Gemma? Is the 16 GB A4000 the target training GPU?
- Does the pinned Ollama/runtime version support the installed Gemma 4 12B
  vision features required by the intended image task?
- Which ROS 2 Rust client and maintenance/support level are acceptable?

Do not start a broad code migration or delete `traffic_sign_detection/` until these
decisions are resolved and the replacement meets its acceptance criteria.
