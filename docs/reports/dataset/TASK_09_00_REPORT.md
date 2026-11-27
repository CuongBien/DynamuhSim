# TASK 09.00 · Đối chiếu đặc tả episode với mã nguồn

## Kết luận

Audit delta và closeout TASK 09.00 theo COMMON_CONTRACT và chỉ đạo researcher. Baseline 08F và bản đồ P1–P5 đã có được đối chiếu với checkout hiện tại. Phần bổ sung gồm ranh giới planned ID/attempt ID, plan/release bất biến, parity Local–Colab, split và data scaling. TASK 09.01 có thể bắt đầu với Scenario Card, Hydra, hình học MuJoCo và profile preflight Local đã kiểm. Cổng Colab được theo dõi riêng. Hướng nghiên cứu là Action-Conditioned World Model + MPPI, kiểm định MPPI không WM trước khi dùng M1, M2 và M3. [TASK 09.00](../../tasks/dataset/TASK_09_00.md) · [COMMON_CONTRACT](../../tasks/dataset/COMMON_CONTRACT.md)

Ma trận có **147 hàng** kiểm, gồm **20 IMPLEMENTED, 53 PARTIAL, 58 MISSING, 8 CONFLICT, 7 OPTIONAL và 1 UNVERIFIED**. Toàn bộ 21 trường P2.3 là MISSING. Runtime và hai recorder hiện hành cung cấp thành phần tái sử dụng cho các task tiếp theo. [Ma trận P1–P5](../../schemas/EPISODE_IMPLEMENTATION_MATRIX.md)

## Provenance và đặc tả nghiên cứu

| Mục | Kết quả kiểm |
| --- | --- |
| Repository, branch và commit | `https://github.com/CuongBien/DynamuhSim.git`, `mujoco` tracking `origin/mujoco` theo ref cục bộ, HEAD `219a1a5b241f835cc92c16c4666fc5925c6066fb`. Audit cũ đối chiếu mã tại `eea92801ef7e653fbae0e37c9503f5fe1a0cccaf`. So diff giữa hai commit xác nhận `src`, `sim`, `configs`, `scripts`, `tests`, `pyproject.toml` và `uv.lock` giống nhau. |
| Working tree trước audit | Ở lượt delta trước, index và working tree sạch. Closeout bắt đầu với các thay đổi tài liệu đã có; giữ nguyên AGENTS.md, COMMON_CONTRACT.md và 147 hàng ma trận. DOCX chuẩn đã được theo dõi tại `docs/research/PBL6_DATASET_SPECIFICATION.docx`. |
| Gitlinks | `Python-RVO2` `c2c46ba8d59556aa10faf03479293236efea154d`, `SocNavGym` `95fbc9cebe4357201145a7d0a28c7736c0efe6cf`. Hai entry mode 160000. `git submodule status` lỗi vì thiếu mapping cho Python-RVO2. |
| Interpreter | CPython 3.12.3, ABI `cpython-312-x86_64-linux-gnu`, Linux x86_64, glibc 2.39. `.venv` không bật system site packages, môi trường shell gốc có `PYTHONPATH` của ROS. |
| Dependency repo trong `.venv` | `narrow-nav 0.1.0`, `hydra-core 1.3.8`, `omegaconf 2.3.1`, `antlr4-python3-runtime 4.9.3`, `PyYAML 6.0.3`, `numpy 2.5.4`, `mujoco/mujoco-core/mujoco-studio 4.0.0`, `glfw 2.11.0`, `PyOpenGL 3.1.10`, `pytest 9.2.0`, `ruff 0.17.4`, `uv 0.13.7`. Kiểm bằng `python -m pip list --local --format=freeze` và chẩn đoán runtime. |
| Dependency phụ trợ trong `.venv` | `absl-py 2.5.1`, `etils 1.15.0`, `fsspec 2026.9.0`, `iniconfig 2.3.1`, `packaging 26.3`, `pip 24.0`, `pluggy 1.7.0`, `Pygments 2.21.0`, `setuptools 84.2.1`, `typing_extensions 4.16.0`, `websockets 17.4`, `wheel 0.48.0`, `zipp 4.1.2`. |
| Native backend Local dùng cho 09.00 | `.venv` thiếu JuPedSim, Python-RVO2 và Shapely. Venv tạm dùng cùng dependency repo cộng `jupedsim 1.4.2+task04u` (API version 1.4.2), `pyrvo2 0.0.0`, `shapely 2.1.2`, `Deprecated 1.2.18` và `wrapt 1.17.3`. Dùng artifact lưu trữ 08F và wheel của các dependency bổ trợ. |
| Bằng chứng binary | Hash wheel/archive khớp checksum 08F. SHA-256 binary JuPedSim `5ebdd4593786734392fefa0c3748f4431d3de53fb857614f6a36a8919b23ec65`, RVO2 `af2aac265a6fee5bd01fdb1dbeb14df557b3f9c36a43aff0ee0deb9b9012ccf3`. Bridge kiểm API/build provenance ở runtime. |
| Inventory test | 37 tệp `test_*.py` trong `testpaths=tests`: 12 unit, 10 integration và 15 simulation. Gồm hợp đồng core/config/seed, import và provenance, model/geometry/timing/control/contact/teleop/depth, backend người và benchmark. Demo độc lập `humans/tests` và suite vendor ở ngoài testpaths. |

Nguồn chuẩn là bản PBL6 (2) được lưu trong repo, SHA-256 `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64`. Đã đọc lại nội dung XML gồm sáu bảng và 56 công thức OMML, so toàn bộ bản trích xuất với lượt audit trước và render lại 15 trang. P1 ở trang 1–3, P2.1 trang 3–7, P2.2 trang 7–9, P2.3 trang 9–12, P3 trang 13–14, P4 trang 14 và P5 trang 14–15. Biểu thức `M̂₂ ∈` ở trang 13 thiếu vế phải trong cả XML lẫn bản render. Bảng 6.2 ghi [30,80,80]. Miền giá trị cần researcher xác nhận. [Đặc tả Word](../../research/PBL6_DATASET_SPECIFICATION.docx)

Tài liệu repo đã đối chiếu gồm AGENTS, TASK 09.00, COMMON_CONTRACT, danh mục task, README, pyproject, lộ trình, ADR MuJoCo-only, schemas runtime, module boundaries, dependency rules, data flow, runtime, giao thức kiểm định mô phỏng/hành vi, Data QA, Baseline Matrix, Human Model Final và kết luận 08F. Các nhận định triển khai dùng mã nguồn và test của HEAD này. Báo cáo 08F là bằng chứng lịch sử của snapshot đã khóa `0d86e376fff8ec54c6c9dd3b08330e283b2ad042`, gồm 180 cặp đối chứng đã so prefix và can thiệp vật lý. Verifier chạy lại trên checkout hiện tại đạt 900 slot duy nhất, 9.474 checksum và 9 replay lưu trữ khớp. Bàn giao 08F là artifact đã khóa checksum và được đọc theo snapshot lịch sử. [Kết luận 08F](../human_models/TASK_08F_REPORT.md) · [Gói tái lập](../../benchmarks/REPRODUCIBILITY_PACKAGE.md)

## Năng lực có thể tái sử dụng và phần còn thiếu

| Thành phần dùng lại ở API hiện có | Phần cần mở rộng theo P1–P5 |
| --- | --- |
| `compile_plan`, Hydra, `build_world`, geometry inspector và polygon khả dụng. `EpisodeMetadata` và các seed stream có thể giữ nguyên cho khởi tạo. | Layout/family IDs, diện tích và bottleneck ổn định, RNG state tại anchor, shortest feasible path. `paired_key` có action, `advance_slot_id` nối các nhánh benchmark vào reference; hai trường hiện tại chưa biểu diễn family chung của dataset. [Planner](../../../scripts/benchmarks/plan.py#L151-L327) · [Scenario Card](../../../src/narrow_nav/evaluation/scenario_cards.py#L263-L330) |
| `GroundTruthState`, roster, registry, GT 10 Hz benchmark, solver contact và clearance. `DriveProfile` và các lệnh requested/limited/executed có semantics riêng. | Group ID, profile và nhãn H1–H3, desired-motion trace theo semantics nhất quán, validity và visibility độc lập, GT BEV, feasibility GT, tensor tương lai. [GT runtime](../../../src/narrow_nav/simulation/mujoco/adapter.py#L237-L295) · [Kênh benchmark](../../../src/narrow_nav/evaluation/runner.py#L70-L111) |
| Scripted và native ORCA với robot proxy cập nhật từ GT. JuPedSim SFM/AVM/CSM V2 có rebase actor và state ở callback qua 04U. | Bốn engine chuyển động đã chạy native. Mức hợp tác H1–H3 và hiện thực phản ứng người vẫn cần thiết kế tham số theo engine và kiểm định độc lập. Kinematic disc/skin chưa mô phỏng xoay vai thay đổi footprint. [Registry](../../../src/narrow_nav/humans/registry.py#L6-L26) · [ORCA](../../../src/narrow_nav/humans/backends/orca.py#L102-L162) · [JuPedSim](../../../src/narrow_nav/humans/jupedsim_bridge/coupled_backend.py#L246-L338) |
| D435i native có intrinsics, nhiễu, mask, timing, fixture EGL và reference sạch. Writer depth có staging và manifest. | Profile P2.2 khác shape/range/latency/noise. LiDAR/IMU/odom chỉ có slot unavailable nếu được yêu cầu, encoder/tracker chưa có nguồn công bố. Cần timing/availability queue, reader có quyền, metrics và joint persistence. [D435i](../../../src/narrow_nav/simulation/mujoco/depth_camera.py#L101-L164) · [Slot](../../../src/narrow_nav/simulation/lifecycle.py#L153-L168) · [Recorder](../../../src/narrow_nav/simulation/record_depth.py#L146-L254) |
| Schedules đã kiểm và fixture paired từ reset. Benchmark có đánh giá tiếp xúc, TTC, chuyển động, đường đi và hard flags. | MPPI, trace 21 trường, action branches tại anchor, mapping candidate/applied/future GT, termination P5, cửa sổ M1–M3, split, leakage checks và release dataset. Kết quả SPL 08F là null ở cả 900 lượt vì thiếu shortest path. [Common-prefix fixture](../../../tests/integration/test_jupedsim_universal.py#L384-L412) · [Metrics](../../../src/narrow_nav/evaluation/metrics.py#L125-L300) · [08F](../human_models/TASK_08F_REPORT.md) |

## Luồng runtime từ reset đến lưu episode

| Bước | Đường chạy đã đọc và phạm vi thực tế |
| --- | --- |
| 1. Nạp scenario | `compose_config` compose Hydra, resolve/validate. `SimulationLifecycle.load` sao chép config, build scene, tạo timing, drive, sensor slots và nạp collision. [Loader](../../../src/narrow_nav/simulation/configuration.py#L358-L451) · [Lifecycle](../../../src/narrow_nav/simulation/lifecycle.py#L133-L191) |
| 2. Dựng world | `build_world` ghép MJCF, geom collision và assets từ scene; adapter compile `MjSpec` và giữ model/data/registry. [Builder](../../../src/narrow_nav/simulation/world_builder.py#L389-L462) · [Adapter load](../../../src/narrow_nav/simulation/mujoco/adapter.py#L67-L126) |
| 3. Khởi tạo robot | Builder chọn mecanum khi cấu hình; gắn pose spawn, bốn actuator. Adapter gọi `mj_resetData`/`mj_forward`; GT reset xác nhận roster và goal chưa đạt. [Builder](../../../src/narrow_nav/simulation/world_builder.py#L125-L164) · [Reset native](../../../src/narrow_nav/simulation/mujoco/adapter.py#L133-L189) · [Reset runtime](../../../src/narrow_nav/simulation/lifecycle.py#L263-L310) |
| 4. Khởi tạo người | `MuJoCoEngine(human_backend=...)` bật kinematic khi inject đúng backend. Lifecycle reset backend với seed, roster và geometry sau khi chuẩn bị snapshot/observation đầu tiên rồi mới công bố reset. JuPedSim lập simulation/agent ở callback đầu. [Engine](../../../src/narrow_nav/simulation/mujoco_engine.py#L12-L23) · [Backend reset](../../../src/narrow_nav/simulation/lifecycle.py#L282-L310) · [JuPedSim](../../../src/narrow_nav/humans/jupedsim_bridge/coupled_backend.py#L219-L257) |
| 5. Sinh sensor | D435i capture ở t=0 và sau substep tới hạn. Dùng scene đã cập nhật và renderer native, tạo payload có nhiễu và payload sạch riêng. [Capture khi reset](../../../src/narrow_nav/simulation/mujoco/adapter.py#L170-L189) · [Substep](../../../src/narrow_nav/simulation/mujoco/adapter.py#L366-L414) · [D435i](../../../src/narrow_nav/simulation/mujoco/depth_camera.py#L137-L162) |
| 6. Công bố quan sát | `_make_observation` kiểm source, frame, shape, capture/index và availability. Chọn đo mới nhất hoặc giữ slot đo cũ. `Observation` cấm mẫu tương lai. `sensor_samples` giữ mọi mẫu mới của step, gồm cả khi kênh camera nhanh hơn robot. [Observation](../../../src/narrow_nav/core/observations.py#L43-L117) · [Publication](../../../src/narrow_nav/simulation/lifecycle.py#L312-L356) |
| 7. Submit action | Bên gọi tạo `RobotAction` đúng body frame và timestamp đầu tick. Protocol `RobotPolicy.propose(Observation)` tồn tại; engine nhận action trực tiếp, benchmark lấy lệnh từ schedule. [Action](../../../src/narrow_nav/core/actions.py#L12-L25) · [Protocol](../../../src/narrow_nav/core/protocols.py#L231-L257) · [Runner](../../../src/narrow_nav/evaluation/runner.py#L85-L92) |
| 8. Giới hạn | `DriveProfile.limit` kiểm giới hạn twist, bánh và gia tốc. Lệnh đã hạn chế là mục tiêu actuator, với requested giữ giá trị gốc. [Limiter](../../../src/narrow_nav/simulation/robot_controller.py#L43-L86) · [Lifecycle](../../../src/narrow_nav/simulation/lifecycle.py#L422-L454) |
| 9. Đề xuất người | Callback nhận `HumanContext` chiếu từ GT `t_k`. Giữ requested/limited qua tick xen giữa và đổi timestamp sang đầu khoảng hiện tại. [Context](../../../src/narrow_nav/core/states.py#L163-L214) · [Callback](../../../src/narrow_nav/simulation/lifecycle.py#L386-L419) |
| 10. Thực thi physics | Adapter ghi target bánh và chạy đủ substep. Root mocap người dịch theo vận tốc limited, guard hình học có thể giữ pose. MuJoCo tiến động lực học robot. Skin cập nhật theo pose/tốc độ đã thực thi. [Physics](../../../src/narrow_nav/simulation/mujoco/adapter.py#L296-L403) |
| 11. Trích xuất GT | Adapter trích `GroundTruthState` cuối tick; lifecycle xác nhận stamp/roster và tính executed từ delta pose/yaw. [State extraction](../../../src/narrow_nav/simulation/mujoco/adapter.py#L237-L275) · [Executed](../../../src/narrow_nav/simulation/state_extractor.py#L9-L31) |
| 12. Contact/interaction | Mark solver pairs `dist ≤ 0` có constraint, gộp theo ID trong substep, thêm signed clearance tại biên. Event có timestamp substep. Kinematic người–tường/người–người ngoài mask solver và có guard/clearance riêng. [Solver](../../../src/narrow_nav/simulation/mujoco/adapter.py#L277-L294) · [Timestamp](../../../src/narrow_nav/simulation/mujoco/adapter.py#L366-L382) · [Clearance](../../../src/narrow_nav/simulation/collision_monitor.py#L13-L64) |
| 13. Kết thúc | Sau toàn tick ưu tiên robot contact nếu bật, sau đó goal, rồi tick budget. Callback/vật lý đầu ra lỗi ghi `failed` và giữ prefix đã công bố. Offline mới tính freeze. [Runtime](../../../src/narrow_nav/simulation/lifecycle.py#L376-L384) · [Kết thúc](../../../src/narrow_nav/simulation/lifecycle.py#L482-L529) · [Progress](../../../src/narrow_nav/evaluation/metrics.py#L57-L68) |
| 14. Lưu episode | Runner benchmark ghi intent, resolved config, trace/action mỗi control tick, GT 10 Hz, contact, manifest và validity. Manifest chỉ ghi availability sensor ở reset. Recorder D435i ghi NPZ/JSONL rồi rename staging khi hoàn thành, có thể lưu prefix lỗi runtime. [Benchmark writer](../../../src/narrow_nav/evaluation/runner.py#L16-L23) · [Attempt](../../../src/narrow_nav/evaluation/runner.py#L70-L178) · [Depth persistence](../../../src/narrow_nav/simulation/record_depth.py#L146-L254) |

**Recorder depth.** `record_depth_episode` tự tạo `MuJoCoEngine()` ở L157, nên chọn YAML người khác vẫn dùng stationary. Tham số `command` là một twist lặp cố định; recorder lấy ID/stamp từ robot GT và không gọi `RobotPolicy`. Nó lưu depth đo kèm `capture_time_ns`, `available_time_ns`, frame và mask ở NPZ; JSONL ghi biên công bố và slot/sample index; NPZ sạch ở GT riêng. Index được ghép theo episode/frame/capture. Người và robot GT, contacts, cờ dừng, requested/limited/executed vẫn được ghi theo boundary. Recorder yêu cầu payload khi có capture và mẫu valid ở reset. Thiếu payload hợp lệ làm nhánh ghi kết thúc bằng lỗi, vì vậy writer hiện phù hợp với độ trễ bằng 0 của D435i. TASK 09.11 có thể dùng cấu trúc staging, channel separation và metadata làm nền, với engine/policy do caller lắp và quy tắc lưu availability/QA cho mọi kênh. [Boundary](../../../src/narrow_nav/simulation/record_depth.py#L39-L143) · [Vòng ghi](../../../src/narrow_nav/simulation/record_depth.py#L146-L254)

## Toàn vẹn khoa học và dữ liệu

| Đồng hồ | Kết quả audit |
| --- | --- |
| Physics | Mặc định 2 ms (500 Hz); native float được đối chiếu với logic ns, contact giữ timestamp từng substep. |
| Robot | 50 ms (20 Hz); requested/limited/executed mang mốc đầu khoảng, state/observation mang mốc cuối. Lệnh tại `t_k` chạy tới `t_{k+1}`. |
| Người | 100 ms (10 Hz callback mặc định); active yêu cầu là bội robot period, giữ lệnh giữa callback. JuPedSim hiện chấp nhận callback 50 hoặc 100 ms, clock nội bộ 10 ms. |
| Capture depth | 50 ms mặc định khi bật D435i, do `observation_dt_ns`; có thể lệch biên robot. Logic capture chạy trên lưới physics. |
| Availability và publication | D435i đang dùng availability=capture. Caller thấy slot tại biên robot. Mẫu có thể mới sẵn sàng trước biên công bố, và một tick có thể thu nhiều mẫu. Chưa có mô hình trễ tổng quát hay xử lý stale theo tuổi mẫu trong runtime. |
| Dataset | Benchmark xuất GT tại timestamp chia hết cho 100 ms. Chưa có GT/observation/action join đa kênh 10 Hz. Giữ native periods và xuất lịch 10 Hz riêng. |

[Timing config](../../../configs/simulation/mujoco.yaml#L1-L7) · [Đồng hồ runtime](../../../src/narrow_nav/simulation/timing.py#L12-L63) · [Clock JuPedSim](../../../src/narrow_nav/humans/jupedsim_bridge/clock.py) · [GT 10 Hz](../../../src/narrow_nav/evaluation/runner.py#L80-L109)

**Biên GT/Observation.** Kiểu `Observation` chỉ chứa stamp và sensor slots, kiểm `available ≤ observation.time`; `RobotPolicy.propose` chỉ được cấp kiểu này. `SimulationStepResult` và engine getter là quyền rộng hơn cho caller điều phối, nên bên lắp policy phải chỉ chuyển cổng quan sát và mission được phép, tránh truyền cả engine, step result, clean và executed. Backend người được cấp GT có chủ đích qua `HumanContext`. Các entry point lịch lệnh dùng GT để lấy ID/stamp, metrics hoặc chẩn đoán, còn giá trị twist đến từ schedule/cấu hình. Chưa có reader/policy/WM thực thi phân quyền cho pipeline nghiên cứu, và `noise.enabled=false` là lựa chọn profile đo lý tưởng cần giữ provenance khi chấm. [Kiểu Observation](../../../src/narrow_nav/core/observations.py#L100-L117) · [Cổng policy](../../../src/narrow_nav/core/protocols.py#L231-L269) · [Getters](../../../src/narrow_nav/simulation/lifecycle.py#L538-L556)

| Frame | Quy ước và ảnh hưởng |
| --- | --- |
| `world` | Tay phải, XY mặt điều hướng, +Z lên, yaw dương từ +X sang +Y và wrap [−π,π). Robot GT pose và human pose/goal dùng frame này. |
| `robot_base` | +X tiến, +Y trái, +Z lên. Twist robot tức thời được quay về body theo yaw ở snapshot. Velocity world trong benchmark trace để dùng TTC/metrics. Executed twist lấy pose delta tại base đầu khoảng, khác vận tốc tức thời. |
| Vận tốc người | GT world XY lấy chênh pose substep mới nhất cho người kinematic, reset zero. Requested/limited ở world, executed là trung bình theo khoảng control. |
| `depth_optical` | +X phải, +Y xuống, +Z tiến, Z quang học theo mét, ảnh top-down. Gắn theo intrinsics/mount có calibration. Độ sâu quang học khác slant range của tia. |
| LiDAR | Site MJCF `base_scan_origin` tại mount cao 0,20 m theo profile. Chưa có frame scan công bố, zero angle, ordering, handedness hoặc timestamp ray. |
| Odometry | Chưa có estimate hay frame odom. Tên `base_link` trong P2.2 cần ánh xạ xác nhận với `robot_base` và mốc tham chiếu/epoch; không lấy origin từ pose vật lý trong reader suy luận. |
| Nhãn M1, M2 và MPPI | Chốt M1 là delta từ mốc/phép quay nào, BEV lock tại anchor hay theo từng pose tương lai, và frame/origin của local costmap/predicted states. Tách pose/transform ước lượng được cấp lúc plan khỏi transform GT cho nhãn. |

[State/action v1](../../schemas/STATE_AND_ACTION_SCHEMA.md) · [Transform world/body](../../../src/narrow_nav/core/geometry.py#L9-L37) · [GT adapter](../../../src/narrow_nav/simulation/mujoco/adapter.py#L237-L275) · [Frame depth](../../MUJOCO_D435I_DEPTH.md)

**Supervision có điều kiện hành động.** Schedule benchmark là kích thích biết trước. Tại anchor, MPPI tương lai sẽ cung cấp candidate ID và chuỗi lệnh biết được tại đó. `requested`/filtered/limited ghi các lệnh theo từng khoảng đã xảy ra; `executed` và hành vi người tương lai đo từ physics. Replanning hoặc safety override có thể làm chuỗi applied khác candidate ban đầu. Replay từ reset cần cùng world/layout, pose, config, backend native, các RNG stream và prefix lệnh; đối chiếu vật lý, trạng thái backend, mẫu sensor và hàng đợi đến anchor. Để tạo nhãn cho một candidate, phải liên kết với nhánh thực sự chạy MuJoCo dưới chính sách can thiệp đã duyệt. Rollout MPPI nội bộ thuộc trace lập kế hoạch. Giữ sai khác candidate/applied, điều kiện dừng và phần horizon hợp lệ để reader nhận đúng semantics. [Schedule và branch](../../../src/narrow_nav/evaluation/scenario_cards.py#L160-L193) · [Fixture replay](../../../tests/integration/test_jupedsim_universal.py#L384-L412)

**Chống leakage.** Plan chỉ ghi `seed_split: evaluation` cho benchmark và các khóa ghép đối chứng. Dataset còn thiếu split manifest, quy tắc nhóm layout/family, kiểm cửa sổ chồng lấn và reader theo vai trò. Gán split nhất quán theo episode, branch family và nhóm scene trước khi cắt. Cửa sổ chồng trong cùng nguồn luôn cùng split. Khi làm input tại từng mốc, dùng `available_time_ns` để loại mẫu tương lai, không forward-fill từ sample chưa công bố. GT/clean/visibility oracle, H1–H3, executed tương lai và nhãn phải nằm ở luồng supervision/QA. Kiểm leakage với prefix chung bị cố ý tách, cùng layout khác biến thể, mẫu có capture trước nhưng available sau anchor, và các khóa GT cố ý chèn vào input. [Plan fields](../../../src/narrow_nav/evaluation/scenario_cards.py#L308-L330) · [Schema episode](../../schemas/EPISODE_SCHEMA.md)

**Phân loại dữ liệu.** `runner.execute` coi goal/contact/timeout là kết thúc có thể hợp lệ nếu không lỗi và khớp provenance. `evaluate` giữ `infrastructure_valid`, `human_physics_valid`, `scenario_label_valid`, `episode_task_pass` riêng. Khi bổ sung deadlock terminal, failure nhiệm vụ có bản ghi hợp lệ là supervision có giá trị theo nhãn/QA. Lỗi hạ tầng, thiếu kênh nghiên cứu và nhãn không quan sát được cần trạng thái riêng. Giữ prefix lỗi cho chẩn đoán, giữ mẫu hợp lệ có collision/deadlock theo chính sách dòng dữ liệu, và ghi ngưỡng/denominator cho tập chấm thành công. [Metadata và validity](../../../src/narrow_nav/evaluation/runner.py#L122-L178) · [Metrics](../../../src/narrow_nav/evaluation/metrics.py#L172-L216)

## Sổ quyết định closeout

Các ID D01–D19 giữ thứ tự của 19 mục audit trước. Phân loại thể hiện quyết định thực sự cần ở bước này. Hồ sơ kiểm dòng mã và 147 hàng P1–P5 nằm trong [ma trận triển khai](../../schemas/EPISODE_IMPLEMENTATION_MATRIX.md). Các cấu hình provisional áp dụng cho fixture hoặc thí nghiệm có ghi provenance. Researcher duyệt thay đổi có ảnh hưởng đến mục tiêu, schema chính thức, protocol cuối hoặc release.

| ID · Chủ đề | Phân loại | Căn cứ và hướng xử lý | Task phụ trách và tác động critical path |
| --- | --- | --- | --- |
| D01 · Footprint và biên | PROVISIONAL_CONFIG | P1 ghi b_r=0,35 m và b_h=0,60 m (r_h=0,30 m). Runtime khởi tạo từ `robots.radius_m=0.18` và `scenarios.human_profile.radius_m=0.25` trong fixture `head_on`. Dùng projection của collider MuJoCo làm bằng chứng hình học và giữ profile đã kiểm chứng cho fixture. Bề rộng nghiên cứu, bao va chạm, planning margin `d_safe` và personal space được đo/ghi theo nghĩa riêng. | 09.01 đo footprint theo hướng và kiểm swept footprint. Sàng hình học làm ngay được. Giữ profile kích thước riêng của mỗi fixture đã khóa. |
| D02 · Geometry, khởi tạo và path | RESOLVED_BY_SPEC | Giữ sáu Card FA/ND/BC/IN/OT/MG, cửa hẹp, góc khuất, giao lộ và nhóm người. Giữ đủ w=0,9/1,2/1,5/1,7/1,9/2,1 m theo P1. Binding 0,6/1,6/1,8 m và roster MG 7 người thuộc fixture lịch sử. Kiểm đi vừa theo footprint, phân tầng spatially feasible, temporally feasible có witness, infeasible theo giới hạn đã tuyên bố và unknown. Tự tính diện tích/path bằng hình học tĩnh. | 09.01 thực hiện phương pháp trong phần P1 bên dưới. 09.10 dùng path reference. Cổng hợp lệ phụ thuộc fixture, không phụ thuộc việc mọi scene đều thành công. |
| D03 · Dung sai mục tiêu | RESOLVED_BY_SPEC | P5 nêu điều kiện nhiệm vụ `d < 0.30 m`. Bản kê ví dụ dùng 0,20 m. Runtime cũ kiểm `<= 0.10 m` theo config. Dùng điều kiện chính của P5 cho profile mới và test hai phía biên, contact đồng tick ngăn ghi success. | 09.10 thực thi/kiểm, 09.01 biết goal region khi chuẩn bị fixture. |
| D04 · Depth | RESOLVED_BY_SPEC | P2.2 quy định [128,160], 0,30–6 m, trễ 40 ms. Profile cũ [240,424], 0,105–6 m, trễ 0 và nhiễu disparity được bảo toàn. TASK 09.04 đã bổ sung `d435i_lidar_p22` với crop tâm bảo toàn pixel vuông + nearest sampling, biến đổi intrinsics chuẩn pinhole và hàng đợi nhân quả 40 ms (`missing`/`valid`/`stale`). | 09.04 đã đạt cổng Local; 09.06 đồng bộ đa cảm biến, 09.12 dựng cửa sổ. |
| D05 · LiDAR | PROVISIONAL_CONFIG | P2.2 giữ 360 tia, 0,15–12 m, ±2 cm và dropout 1–2%. TASK 09.04 đã triển khai `Lidar2DCapture` native bằng `mj_multiRay` tại `base_scan_origin` (`σ=0,01 m` ≈ ±2 cm @ 2σ, dropout 1,5%, 10 Hz) và tách `CleanLidarScan` QA, phân biệt rõ profile mô phỏng với phần cứng thật X3/A2. | 09.04 đã đạt cổng Local; 09.06 đồng bộ và tracking; 09.13 chốt tham số production. |
| D06 · Đồng hồ 20/10 Hz | RESOLVED_BY_SPEC | COMMON_CONTRACT giữ nhịp native và 10 Hz cho dataset. Giữ 2 ms physics, 50 ms control, 100 ms human cho fixture. History 21 quan sát/20 khoảng, future 30 khoảng/30 state. Quy ước lệnh trong 100 ms xử lý ở D12. | 09.06/09.12 chịu trách nhiệm đồng bộ. 09.10 giữ contact substep. |
| D07 · Proprioception D=6/16 | PROVISIONAL_CONFIG | P2.2 liệt kê hai mức và nhóm thành phần. Dùng sáu feature ego-motion đã liệt kê làm fixture tối thiểu; đánh giá biến thể 16 có IMU và bánh theo cùng split. Giá trị đến từ sensor và estimator. So lỗi, latency và ID/OOD trước khi khóa D. | 09.05 có raw stream, 09.12 có test ablation. Độc lập với P1. |
| D08 · Track, goal, heading và mask | DEFERRED_TO_OWNER_TASK | P2.2 nêu track sáu thành phần và uncertainty, Bảng 6.2 ghi track tùy chọn. Dùng ID track riêng từ quan sát, tách visibility với validity và dùng goal/heading từ cổng quan sát hoặc mission hợp lệ. | 09.06/09.12 có dữ liệu thực để chốt cung cấp feature. |
| D09 · M1 và desired motion | PROVISIONAL_CONFIG | P2.1 có trạng thái người x/y/vx/vy; P3 nêu đầu ra ΔXY. TASK 09.02 và 09.03 đã khóa `desired_velocity` khả dụng trên ORCA trước giải và `unavailable` (`null`, `valid_mask=False`) trên JuPedSim SFM/AVM/CSM (không sao chép `requested`), cùng padding roster `Nmax=6`. | 09.02/09.03 đã đạt cổng Local; 09.12 dựng tensor ΔXY tương lai 30 bước. |
| D10 · BEV M2 | PROVISIONAL_CONFIG | DOCX Bảng 6.2 giữ [30,80,80] và biểu thức XML kết thúc ở ∈. TASK 09.03 đã triển khai `rasterize_gt_bev` theo baseline provisional 6 × 6 m, 0,075 m/ô, nhị phân `uint8`, khóa `anchor_robot_base` và tách lớp static/dynamic QA. | 09.03 đã đạt cổng Local; 09.12 dựng horizon 30 bước; chờ researcher xác nhận miền giá trị M2 sau ∈ trước release. |
| D11 · Requested, limited, executed | RESOLVED_BY_CODE | `SimulationLifecycle.step` và `DriveProfile.limit` cho thấy requested là đầu vào ở đầu tick, limited là target đã áp giới hạn, executed lấy từ thay đổi pose vật lý. Giữ ba kênh. MPPI sau này khóa selected/optimized và ghi apply timestamp và safety reason. | 09.07/09.08 phụ trách trace chưa có. P1 độc lập. |
| D12 · Candidate và replanning | PROVISIONAL_CONFIG | Bảng 6.2 yêu cầu candidate tại anchor và P4 yêu cầu phản ứng thực. Fixture đầu tiên có thể giữ requested cùng giá trị qua hai tick 50 ms mỗi khoảng 100 ms. Ghi cả hai applied tick vì limiter/safety có thể thay; dùng mask khi mục tiêu conditioning theo applied không khớp convention. So prefix và cắt tại terminal. | 09.09 kiểm can thiệp; 09.12 kiểm căn cửa sổ. 21 trường P2.3 giữ MISSING tới 09.07/09.08. |
| D13 · Step–Slide–Rotate | RESOLVED_BY_CODE | TASK 09.02 (T10) đã kiểm định trực tiếp collider vật lý là hình trụ `r=0,25 m` bất biến yaw (0°/30°/45°/90°) và Quaternius chỉ có clip visual `idle`/`walk`/`run` không thay đổi va chạm. `step_slide_rotate` bị loại trừ theo phiên bản trong `cooperation_v1` và `capability_matrix.json`. | 09.02 đã đóng cổng Local; chỉ mở lại nếu researcher duyệt đổi collider dị hướng ở phiên bản sau. |
| D14 · Timeout, contact và AC | PROVISIONAL_CONFIG | P5 dùng `S_path/v_xe × {1,5;2,0}` và dừng khi contact. Fixture lập kế hoạch dùng hệ số 2,0 thuộc PBL6, tốc độ reference dương ghi ở profile và làm tròn lên mốc kiểm điều khiển. Với fixture 6 m, tốc độ 0,35 m/s và tick 50 ms, ngân sách thử là 34,30 s sau làm tròn. Giữ timestamp contact substep. Chốt ngữ nghĩa AC dựa trên loại collider quan sát được. | 09.01 cấp path/tốc độ, 09.10 kiểm precedence và timeout. Config smoke 20 s và benchmark 30 s tiếp tục có provenance riêng. |
| D15 · Chờ, deadlock và PSC | RESEARCHER_DECISION_REQUIRED | P5 định nghĩa v<0,05 m/s liên tục >5 s. Benchmark dùng no-progress, ngưỡng stall khác và bỏ intentional wait. P5 có hai hướng trình bày PSC (vi phạm và tuân thủ). Fixture ghi các số đo riêng theo định nghĩa nguồn. Phê duyệt chỉ khi protocol cuối muốn đổi cách gán failure/do chờ hoặc chọn metric tổng hợp khi công bố. | 09.10 thử fixture cửa/nhóm, 09.13 khóa protocol grading. Kết quả collision/deadlock/timeout hợp lệ vẫn được giữ. |
| D16 · Future depth/robot trajectory | RESOLVED_BY_SPEC | Bảng 6.2 nêu hai đầu ra chưa khóa, robot future có dấu hỏi. Baseline chỉ dùng các mục tiêu đã xác định M1–M3. Giữ cơ hội đánh giá đầu ra tùy chọn nếu profile chính thức cần. | 09.12 chỉ mở thêm khi có quyết định protocol. |
| D17 · Phạm vi MPPI baseline | RESOLVED_BY_SPEC | COMMON_CONTRACT và chỉ đạo researcher khóa MPPI không WM trước, không search passing bay hay triển khai reverse navigation. Giữ các collider hốc sẵn có và fixture Reverse 08F. Kiểm giới hạn tiến, chờ, lateral/yaw trong frame đã khai báo. | 09.01 dùng geometry thực; 09.07 nghiệm thu baseline. Không cần triển khai planner trong 09.00/09.00E. |
| D18 · Split và scaling | PROVISIONAL_CONFIG | Mốc 2.000/5.000/10.000 là quy mô kế hoạch tổng provisional để lập ngân sách. Báo số train, evaluation và window riêng. Với ví dụ fixed-eval 500/500/1.000, mốc 2.000 tổng không có train; giữ các group/family cùng split và các tập train lồng nhau. Chốt quy mô cuối dựa trên pilot và data scaling. | 09.01 thiết kế prefix; 09.12 khóa membership; 09.13–09.15 đo coverage và phê duyệt release. |
| D19 · Local–Colab | DEFERRED_TO_OWNER_TASK | Local dùng 04U/RVO2 native được xác minh theo báo cáo 09.00E. Cần chạy workflow trên Colab, xác minh Drive và đối chiếu parity. | 09.00E/09.11C trước khi thu Colab chính thức. Local entry của 09.01 dùng cổng Local riêng. |

## Profile kỹ thuật đầu vào P1

- **Identity và provenance.** Dùng stable planned ID, attempt ID riêng, shared `branch_family_id` theo gốc đối chứng, seed độc lập theo stream, config fingerprint, versions, commit và dirty status. Giữ Card/world/layout và roster actor; mở rộng prefix vẫn giữ identity và split. [Hợp đồng vận hành](../../schemas/EPISODE_SCHEMA.md#hợp-đồng-vận-hành-dự-kiến-trong-task-09)
- **World, footprint và feasibility.** Dùng aperture/info của collider đã compile và các map 08F. Khảo sát min width trên tuyến và bottleneck theo layout. Giữ pose, goal và tốc độ theo từng actor; lấy `v0` từ reset đã kiểm. Chọn tốc độ người trong miền P1 1,0 ± 0,3 m/s khi sinh profile mới, giữ các reference cũ theo provenance riêng. Phân loại bằng geometry và witness theo thời gian. Để runtime xác định outcome tự nhiên, kể cả success, collision, deadlock và timeout hợp lệ.
- **Diện tích và path.** Lấy đa giác đi được bằng sàn trừ collider tĩnh trong world, cache theo geometry version và công bố miền đo. Tạo configuration space cho actor theo footprint, dùng erosion theo đĩa như phép sàng nếu khai rõ xấp xỉ. Cho shortest feasible path dùng visibility graph trên polygon đã co hoặc A* trên navmesh/grid có sai số đã kiểm. Xác minh các đoạn bằng swept footprint theo hướng; ca thiếu witness hoặc biến đổi yaw phức tạp còn UNKNOWN. Metric P1 dùng map tĩnh; khoảng hở động thu từ thực thi. [Phép buffer hình học](https://shapely.readthedocs.io/en/stable/reference/shapely.buffer.html) · [Collision masks MuJoCo](https://mujoco.readthedocs.io/en/latest/XMLreference.html#body-geom-contype)
- **Đánh giá nhỏ.** Dùng fixture hành lang tĩnh 10 m với spawn/goal trên centerline để kiểm sáu aperture theo PBL6. Kết quả geometry analytical nằm trong `p1_geometry.json` của 09.00E. Đây là bằng chứng cho phép tính aperture/diện tích/path trực tiếp, chưa phải generator multi-card hoặc witness đi qua người. Cửa hẹp ND và các geometry không thẳng tiếp tục dùng fixture 08F, kể cả slot có giới hạn nhãn.

## BEV M2 provisional cho TASK 09.03

Lưới 80 × 80 × 30 mốc phủ 6 × 6 m ở 0,075 m/ô. Ground-truth occupancy nhị phân đánh dấu tường, vật cản và người như P2.1. Prediction là xác suất [0,1]. Dùng frame robot cố định tại anchor (+X tiến, +Y trái), trục lưới và index theo convention có test. Chuyển geometry các mốc tương lai vào cùng frame. Kiểm rìa bằng fixture yaws khác nhau, chiếu footprint, cửa hẹp và tác nhân đi ra ngoài lưới. Kiểm ghép MPPI transform theo frame/time. Anchor ở ngoài tầm nhìn camera vẫn có nhãn GT, còn input WM/MPPI tuân biên quan sát. Phần horizon sau terminal dùng chính sách eligible/mask, không thêm trạng thái giả.

Kiểm XML `word/document.xml` xác nhận OMML kết thúc ngay ở ∈. Tính 6/80 = 0,075 m, góc lưới cách tâm khoảng 4,24 m. D435i native có HFOV khoảng 90°, thu ở phía trước với range trên 6 m, nên 6 m không bảo đảm quan sát toàn grid. Giới hạn dịch thẳng 0,6 m/s trong 3 s cho 1,8 m trước khi cộng footprint, còn người 1,4 m/s có thể dịch 4,2 m. Kết quả này hỗ trợ kiểm grid 6 m và cắt biên. Độ chính xác raster, tỷ lệ OCC ngoài lưới và hiệu quả MPPI cần fixture 09.03/09.12. [DOCX PBL6](../../research/PBL6_DATASET_SPECIFICATION.docx) · [Profile D435i](../../../configs/sensors/d435i.yaml) · [Giới hạn Mecanum](../../../configs/robots/mecanum_robot.yaml)

## Ngân sách thu và hạ tầng

Colab Pro là môi trường thu chính dự kiến. Google Drive 5 TB là dung lượng kế hoạch researcher cung cấp; dung lượng thực tế, throughput và quota được đo ở Colab trước khi phân công thu. Plan ban đầu hỗ trợ tối đa 10.000 logical episode. Cấu hình mặc định batch 100; các mốc smoke 10, integration pilot 100, research pilot 500, baseline đề xuất 2.000, extended 5.000 và full 10.000 là tham số điều phối. Pilot đo coverage, dung lượng, lỗi và episode/window đủ điều kiện trước khi khóa quy mô và split.

Một phép tính dung lượng cho profile native hiện có. Depth 424×240 với float32 và mask bool tốn khoảng 0,509 MB/frame trước nén. Hai stream đo/sạch ở 20 Hz trong 20 s tốn khoảng 407 MB raw mỗi episode, xấp xỉ 4,07 TB cho 10.000 episode, trước các kênh khác. Ngân sách 5 TB tương đương khoảng 500 MB/episode nếu dành toàn bộ cho mốc 10.000. Đây là phép kiểm quy mô, không phải dung lượng release dự báo. Pilot phải đo byte sau nén, độ dài thực, MPPI trace, overhead lưu trữ và khoảng trống khi ghi/đọc lại. [Kiểu lưu depth hiện có](../../../src/narrow_nav/simulation/record_depth.py#L28-L37)

Giữ scratch giới hạn, RAM giới hạn, headless, manifest và checksum bền vững, ghi từng shard nhỏ, đọc lại rồi đánh dấu hoàn tất, resume theo planned ID cùng seed và loại bản trùng khi hợp nhất. Local–Colab dùng cùng plan/release theo profile tương thích; cửa sổ train sinh lazy theo snapshot và split đã khóa. Dữ liệu có thể được xử lý trong Colab và lưu Drive. [Lộ trình](../../ROADMAP.md) · [TASK 09.11B](../../tasks/dataset/TASK_09_11B.md) · [TASK 09.11C](../../tasks/dataset/TASK_09_11C.md)

## Thay đổi tài liệu và ranh giới thực thi

- Ma trận giữ 147 hàng của đặc tả, cập nhật nguồn Word và phân biệt P1 `episode_id` hiện có với planned ID của lớp thu dữ liệu. Các tên như `EpisodeMetadata.episode_id`, `compile_plan`, `_run_locked` và hai recorder được đối chiếu để mô tả đúng khả năng. [Ma trận](../../schemas/EPISODE_IMPLEMENTATION_MATRIX.md)
- Schema episode bổ sung bất biến vận hành dự kiến cho planned ID, attempt ID, plan/release bất biến và Local–Colab. Runtime tạo `<run_id>:<episode_ordinal>` khi reset. Benchmark có `slot_id`, `execution_key` và attempt theo thư mục. `execution_key` bao gồm lock runtime nên phục vụ reuse của benchmark trong run tương thích. Hợp đồng mới là yêu cầu cho lớp orchestration. [Hợp đồng vận hành](../../schemas/EPISODE_SCHEMA.md#hợp-đồng-vận-hành-dự-kiến-trong-task-09) · [ID runtime](../../../src/narrow_nav/core/metadata.py#L63-L95) · [Slot benchmark](../../../src/narrow_nav/evaluation/scenario_cards.py#L308-L330) · [Reuse benchmark](../../../scripts/benchmarks/plan.py#L395-L417) · [Lock và attempt benchmark](../../../scripts/benchmarks/plan.py#L439-L503)
- Roadmap cập nhật đủ thứ tự task và điều kiện 09.00E, giữ lịch sử PPO và 08F. Provenance, lệnh và kết quả test của audit delta được ghi trong báo cáo này. Lượt delta trước chỉ cập nhật tài liệu. Closeout bổ sung công cụ chẩn đoán 09.00E và giữ nguyên luật runtime, config, test, DOCX và artifact 08F. [Roadmap](../../ROADMAP.md) · [Bàn giao 08F](../../handoff/TASK_09_ENTRY_CONTRACT.md)

## Đầu vào TASK 09.01

1. Dùng `evaluation.scenario_cards.compile_plan`, `simulation.configuration.compose_config` và `validate_scene_config` cho Card, world/layout và roster. Dùng `build_world`, `inspect_world` và hình học XY để kiểm aperture, footprint, spawn/goal và khả năng đi tới. Các binding 08F là fixture đối chứng có provenance.
2. Giữ `EpisodeMetadata` và phép dẫn xuất seed của `core.seed`. Master plan giữ planned ID, seed, split và cấu hình khi retry, và attempt ID mới quy chiếu về planned ID. Định danh layout và branch family phải ổn định theo chính sách nhóm đã chốt. Ghi cấu hình đã resolve, geometry fingerprint, mã nguồn, phiên bản backend và seed theo mục đích. Tách deadline episode khỏi nhịp native.
3. Dùng chỉ đạo đã ghi ở phần profile kỹ thuật P1, giữ phân biệt footprint đo từ collider, margin planning và personal space. Tự động hóa area/path và kiểm geometry/witness theo từng Card. D01/D14 là cấu hình thử nghiệm có provenance cho fixture.
4. Chuẩn bị fixture đường thẳng, detour, layout ngắt nối, cửa hẹp, shortest path và kiểm prefix plan khi đổi batch/worker. Local preflight 09.00E đã đạt cho profile kiểm thử native dùng ở entry 09.01. Profile nghiên cứu đi qua các cổng QA trước production. [TASK 09.01](../../tasks/dataset/TASK_09_01.md) · [TASK 09.00E](../../tasks/dataset/TASK_09_00E.md)

## Phụ thuộc và task phụ trách từ 09.00E đến 09.15

Các điều kiện dưới đây theo danh mục task. Ví dụ, phần M2 của 09.03/09.12 chờ quyết định BEV, còn trích xuất pose và kiểm cấu hình tiếp tục theo các cổng riêng. [Danh mục TASK 09](../../tasks/dataset/README.md)

| Task phụ trách | Điều kiện vào | Phần phải nghiệm thu trước khi task phụ thuộc sử dụng |
| --- | --- | --- |
| [09.00E](../../tasks/dataset/TASK_09_00E.md) · Preflight | 09.00, phần audit runtime. | Phiên bản native, assets, render headless, profile và parity theo nền tảng. Xác nhận Local và Colab độc lập. Profile Local kiểm thử đạt ở 09.00E; Colab chưa thực thi. |
| [09.01](../../tasks/dataset/TASK_09_01.md) · Scenario và master plan | 09.00, 09.00E Local cho test native. | Card/world, footprint, spawn/goal, reachability, witness khả thi, shortest feasible path, provenance, planned ID và split/group. Cổng Local đã đạt. Fixture P1 có thể chạy với profile provisional và phải kiểm trước khi khóa. |
| [09.02](../../tasks/dataset/TASK_09_02.md) · Hành vi người | 09.01 và preflight của backend. | Mapping H1–H3 theo engine, nhãn cấu hình và fixture so phản ứng dưới cùng kích thích. |
| [09.03](../../tasks/dataset/TASK_09_03.md) · GT và nhãn nguồn | 09.01, 09.02 cho nhãn hành vi. | GT pose/ID, tính hợp lệ của actor, BEV và oracle cách ly. Phần visibility theo stream hoàn thiện ở 09.06. |
| [09.04](../../tasks/dataset/TASK_09_04.md) · Depth và LiDAR | 09.00E, quyết định calibration từ 09.00. | Khóa frame, range, mask, intrinsics, noise, latency và đối chiếu clean trong QA. |
| [09.05](../../tasks/dataset/TASK_09_05.md) · IMU, encoder, odometry | 09.00E, core/runtime. | Nguồn đo native, time/frame/unit, estimator và kiểm drift/slip với nhãn QA. |
| [09.06](../../tasks/dataset/TASK_09_06.md) · Đồng bộ và tracking | 09.03, 09.04, 09.05. | Capture/available, phối hợp sensor, occlusion và mất track. Không dùng GT trong input inference. |
| [09.07](../../tasks/dataset/TASK_09_07.md) · MPPI baseline | 09.01, 09.04–09.06. | MPPI không WM, estimated state/costmap từ đầu vào hợp lệ, giới hạn và safety đã duyệt. Khóa baseline công bằng trước so sánh. |
| [09.08](../../tasks/dataset/TASK_09_08.md) · Trace MPPI | 09.07. | Đủ 21 trường P2.3, timestamps, trạng thái và kiểm liên kết plan-to-apply. |
| [09.09](../../tasks/dataset/TASK_09_09.md) · Nhánh tương tác | 09.02, 09.06, 09.07, 09.08. | Prefix replay, trạng thái backend/RNG/queues và sự khớp candidate biết tại anchor với nhánh được thực thi. |
| [09.10](../../tasks/dataset/TASK_09_10.md) · Kết thúc và đánh giá | 09.01, 09.03. Fixture từ 09.07/09.09. | Biên và thứ tự dừng, intentional wait/deadlock, metrics và phân loại mission/QA/infra. |
| [09.11](../../tasks/dataset/TASK_09_11.md) · Runner/writer/reader | Các cổng bắt buộc 09.01–09.10. | Một episode có đủ kênh, kiểm round-trip, SHA, quyền reader, atomic publish trên local filesystem và retry an toàn. |
| [09.11B](../../tasks/dataset/TASK_09_11B.md) · Thu tăng dần và merge | 09.01, 09.11. | Range/count/target rõ, reservation, đọc lại shard bền vững, resume không trùng, coordinator phát hiện conflict, snapshot bất biến. |
| [09.11C](../../tasks/dataset/TASK_09_11C.md) · Colab | 09.00E, 09.11B. | Cùng collector và plan, kiểm ghi/publish/read-back trên Colab và parity theo profile đã duyệt. |
| [09.12](../../tasks/dataset/TASK_09_12.md) · Cửa sổ WM và split | 09.11B, 09.09, 09.03, 09.06. | Shapes Bảng 6.2, 21/20/30/30, causal input, mask terminal/mismatch, split theo group và index lặp lại được. |
| [09.13](../../tasks/dataset/TASK_09_13.md) · Pilot và QA | 09.01–09.12. Cổng 09.11C nếu dùng cloud. | Pilot đúng quy mô được duyệt, coverage/physics/sensor/label, merge/restore, leakage và tương thích nền tảng. |
| [09.14](../../tasks/dataset/TASK_09_14.md) · Thu chính thức và release | 09.13 qua cổng production. | Thu theo quy mô được duyệt, snapshot bất biến có membership, split, checksum và loader index. |
| [09.15](../../tasks/dataset/TASK_09_15.md) · Data scaling và bàn giao | 09.12, 09.13 và snapshot 09.14. | Nested train, fixed evaluation, số lượng episode/window thực và giao thức đối chứng WM/MPPI, sim-to-real. |

## Kiểm chứng thực tế ở lượt audit delta

Chạy từ gốc repository. Log và cấu hình đã resolve lưu ngoài repo tại `/tmp/narrow_nav_0900_delta.gYz15T`. Venv native `/tmp/narrow_nav_0900/native` dùng các dependency chính của `.venv` qua `.pth`, bổ sung wheel 04U và binary Python-RVO2 từ artifact 08F đã đối chiếu checksum. [Gói tái lập 08F](../../benchmarks/REPRODUCIBILITY_PACKAGE.md)

```bash
audit=/tmp/narrow_nav_0900_delta.gYz15T
native=/tmp/narrow_nav_0900/native/bin/python

git status --short --branch
git rev-parse HEAD
git diff --exit-code eea92801ef7e653fbae0e37c9503f5fe1a0cccaf..HEAD -- src sim configs scripts tests pyproject.toml uv.lock
sha256sum docs/research/PBL6_DATASET_SPECIFICATION.docx

source .venv/bin/activate
env -u DISPLAY -u WAYLAND_DISPLAY pytest -q -ra > "$audit/baseline_console.log" 2>&1
env -u DISPLAY -u WAYLAND_DISPLAY python -m pytest -q -ra > "$audit/final_repo.log" 2>&1
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -m pytest -q -ra
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -m pytest -q -ra \
  tests/integration/test_simulation_contract.py::test_public_backend_contract_has_no_privileged_sensor_data \
  tests/unit/test_core_actions.py::test_observation_rejects_sensor_sample_before_availability \
  tests/simulation/test_d435i_depth.py::test_recorded_dataset_separates_clean_depth_and_matches_policy_input

env -u PYTHONPATH .venv/bin/narrow-nav-config robots=mecanum_robot humans=csm_jupedsim sensors=d435i > "$audit/resolved.yaml"
sha256sum "$audit/resolved.yaml"
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl "$native" -m narrow_nav.simulation.smoke --ticks 4 --vx 0.3 robots=mecanum_robot humans=csm_jupedsim sensors=d435i
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -m scripts.benchmarks.plan plan --phase 2 --bindings configs/benchmarks/bindings.yaml --output "$audit/phase_2.json"
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -m scripts.benchmarks.plan dry-run --manifest "$audit/phase_2.json"
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -m scripts.benchmarks.verify_release runs/task_08f/release_manifest.json --root .
env -u PYTHONPATH "$native" -m pip --disable-pip-version-check check
.venv/bin/ruff check .
git diff --check
```

Cấu hình smoke đã resolve dùng seed 42, `worlds=corridor`, `scenarios=head_on`, Mecanum, CSM V2 active và D435i. Bước physics/robot/người/depth lần lượt là 2/50/100/50 ms. `resolved.yaml` có SHA-256 `7e66c0c0ef0342f72d2d0469707c94a8580b77c39b3ec6bb7bec0ab10043aac0`. `smoke_native.json` ghi 4 tick, 100 substep và 0,2 s mô phỏng. `human_01` dịch khoảng 0,045 m theo −X. Depth có nguồn và IMU/LiDAR/odometry báo unavailable. Đây là smoke kỹ thuật của 09.00.

| Gate TASK 09.00 | Trạng thái | Bằng chứng lần chạy này |
| --- | --- | --- |
| T01 · Coverage P1–P5 | PASS | Kiểm 147 ID, sáu bảng Word, mapping Bảng 6.2 và đủ 21 tên P2.3. Phần miền M2 bị khuyết có ghi quyết định và blocker riêng. |
| T02 · Source evidence | PASS | Kiểm 73 hàng IMPLEMENTED/PARTIAL có evidence trỏ tới file/cụm dòng có thật. Đối chiếu symbol depth, lifecycle, human backend, timing và recorder/trace. Diff giữa hai SHA xác nhận evidence mã giữ nguyên. |
| T03 · Regression core/runtime/depth/human | PASS | Full suite native và smoke bên dưới. |
| T04 · No-GT boundary | PASS | 3 passed, 0 fail, 0 skip. Kiểm public observation, `available_time_ns` và tách clean depth trong recorder. `no_gt.log`. Reader inference tương lai cần test khi có code. |
| T05 · Dependencies/blockers có owner | PASS | Đối chiếu 18 task phụ thuộc và phần bị chặn với danh mục. 900/900 slot benchmark lịch sử resolve được, 0 blocked và 0 preparation errors. `plan.log`, `dry_run.log`. |
| T06 · Tài liệu theo capability thực | PASS | Kiểm liên kết/dòng mã, sơ đồ data flow và bất biến giữa schema/roadmap/report. P2.3 vẫn MISSING. Local–Colab thuộc cổng tương lai. Artifact 08F đạt checksum. |

| Kiểm bổ sung | Trạng thái | Kết quả và log |
| --- | --- | --- |
| Full suite native 04U trước và sau | PASS | 318 passed mỗi lượt, 0 fail. `baseline_native.log`, `final_native.log`. |
| Full suite native 04U | SKIP | 4 mỗi lượt, gồm hai test stock/04S rejection, một test fingerprint stock 04R và một test stock interpreter. |
| Suite `.venv` bằng `python -m pytest` | PASS | 249 passed, 0 fail. `final_repo.log`. |
| Suite `.venv` | SKIP | 24 vì thiếu JuPedSim/RVO2/Shapely và các điều kiện build. Xem `final_repo.log`. |
| Console entry point `pytest` trong `.venv` | FAIL có từ baseline | Exit 2, lỗi import `scripts` và `experiments` trong collection, 7 ca báo skip trước khi dừng. `baseline_console.log`. Dùng `python -m pytest` để chạy cùng suite. |
| Verifier 08F, pip native, Ruff và Git diff | PASS | Verifier xác nhận 900 slot, 9.474 checksum và 9 replay trong artifact. Native `pip check` báo dependency hợp lệ. Ruff và diff check exit 0. `verify_08f.log`, `ruff_before.log`, `checks.log`. |
| Đặc tả M2 và profile P1 | BLOCKED cho phần phụ thuộc | M2 chờ miền giá trị và lựa chọn BEV. Profile P1 nghiên cứu chờ các quyết định trong sổ. Phần kiểm hình học, metadata và các nhãn độc lập có cổng riêng. |
| Local–Colab production parity | Chưa thực hiện trong 09.00 | 09.00E và 09.11C phụ trách cổng nền tảng. Bằng chứng native của lượt này chỉ từ Local. |

Phép kiểm tài liệu dùng `python3 "$audit/check_delta.py"` và `git diff --check`. Script đối chiếu bản trích `spec.txt` với ma trận, xác minh line ranges với mã nguồn, kiểm task theo danh mục và báo liên kết/anchor bị hỏng. Log nằm ở `checks.log`. Bản trích XML và bản render phục vụ audit trong thư mục tạm. Báo cáo giữ dữ liệu benchmark và fixtures ở vị trí 08F.

## Quyết định nghiệm thu

**09.00 `PASS` cho closeout.** Đủ 19 mục có phân loại, căn cứ, quyết định kỹ thuật hoặc owner và tác động critical path. 147 hàng ma trận và DOCX giữ nguyên. M2 chuyển sang 09.03/09.12 theo baseline provisional. TASK 09.01 có thể bắt đầu và chạy test native ở profile Local 09.00E. Cổng Colab vẫn `NOT_EXECUTED_ON_COLAB`; nó áp dụng trước khi thu/merge chính thức trên Colab. Quyết định protocol cuối ở D15 nằm ở 09.10/09.13. [Sổ quyết định](#sổ-quyết-định-closeout) · [Đầu vào 09.01](#đầu-vào-task-0901) · [Báo cáo và kiểm chứng 09.00E](TASK_09_00E_REPORT.md)
