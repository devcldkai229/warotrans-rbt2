# Code lấy từ RBT-001

Nguồn: repo `warotrans` (RBT-001) @ `d44bd23e18abb43b7148ef8fa33f845afc638c22`.

## Copy nguyên (giữ tên, không sửa logic)

| RBT-002 | RBT-001 | Thay đổi |
|---|---|---|
| `ros2_ws/src/warotrans_msgs/` | `ros2_ws/src/warotrans_msgs/` | từ 2026-11-17 đồng bộ bằng `tools/sync_from_rbt1.py` như các core package |
| `warotrans_rbt002_hardware/battery_soc.py` | `warotrans_hardware/warotrans_hardware/battery_soc.py` | không đổi. Cấu hình `divider_gain=1` vì RRC Lite báo thẳng mV của pack |
| `warotrans_rbt002_hardware/test/test_battery_soc.py` | `warotrans_hardware/test/test_battery_soc.py` | chỉ đổi đường import |

## Phỏng theo (adapted)

| RBT-002 | Lấy gì từ RBT-001 |
|---|---|
| `warotrans_rbt002_hardware/wheel_odom.py` | `wheel_odom_node.py`: tích phân midpoint, delta theo đồng hồ MCU, xử lý wrap và MCU reset, từ chối tham số ≤ 0, `base_footprint` |
| `warotrans_rrc_lite/rrc_lite_node.py`, `base_controller_node.py` | `esp32_bridge_node.py`: thread đọc, reconnect, kiểm tra publisher duy nhất, `motors_enabled`, gửi 0 khi shutdown |
| `warotrans_rbt002_description` | `warotrans_description`: geometry.yaml với `null` = chưa đo, báo lỗi rõ ràng. Thay xacro bằng `urdf_gen.py` vì Pi không cài xacro |
| `warotrans_rbt002_control_gateway` | `demo/backend/app/ros_gateway.py` + `main.py`: rclpy spin trên thread, FastAPI, WebSocket |
| `docs/*` | quy tắc "CHƯA XÁC NHẬN", thứ tự nguồn sự thật, TF contract |

## Chưa dùng
- `warotrans_teleop`: thay bằng gateway mới (WebSocket, lease, calibration)

## Core package dùng chung (copy nguyên trạng, đồng bộ bằng `tools/sync_from_rbt1.py`)

`warotrans_navigation` (chỉ mang bundle bản đồ đang vận hành), `warotrans_localization`, `warotrans_slam`, `warotrans_lane_planner`, `warotrans_fleet`, `warotrans_msgs`. `tools/set_initial_pose.py` copy từ `warotrans/tools`.

Quy tắc:
- **Không sửa các package này ở đây.**
- Mọi khác biệt của RBT-002 nằm trong `warotrans_rbt002_bringup/config/rbt002/*.yaml` (overlay) và trong tham số launch.
- Nếu RBT-002 cần một giá trị mà RBT-001 đang hardcode, sửa ở repo warotrans (chuyển thành tham số) rồi sync lại.

| Ngày | Việc | Nguồn | Thay đổi | Ghi chú |
|---|---|---|---|---|
| 2026-11-15 | core sync | `fix/final-rbt1-precise-arrival@d44bd23` + working tree chưa commit (bản precise-arrival đang chạy trên RBT-001) | +156 ~0 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet; maps map_one_v013 |
| 2026-11-15 | core sync | `fix/final-rbt1-precise-arrival@d44bd23` + working tree chưa commit | +0 ~1 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet; maps map_one_v013 |
| 2026-11-17 | core sync | `feature/rbt2-params@6579cf3` + working tree chưa commit | +2 ~2 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs; maps map_one_v013 |
| 2026-11-17 | core sync | `feature/rbt2-params@0fa5f7c` + working tree chưa commit | +13 ~7 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs; maps map_one_v014 |
| 2026-11-17 | core sync | `feature/evidence-edge@af194ef` + working tree chưa commit | +25 ~2 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014 |
| 2026-11-17 | core sync | `feature/evidence-edge@acadfac` + working tree chưa commit | +0 ~3 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014 |
| 2026-11-17 | core sync | `feature/evidence-edge@acadfac` + working tree chưa commit | +0 ~4 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014 |
| 2026-11-17 | core sync | `feature/robot-network@205e248` | +0 ~3 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014 |
| 2026-11-24 | core sync | `feature/web-map-building@99282e6` + working tree chưa commit (dựng map từ web: mapping_session.py, mapping_ros.py; `navigation.launch.py` lấy bản HEAD, không mang thay đổi local của RBT-001) | +14 ~84 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014 |
| 2026-11-21 | patch | `fix/evidence-run-poll@4162f37` (5 files only, no core sync) | +0 ~5 -0 | warotrans_camera, warotrans_evidence_agent |
| 2026-11-24 | core sync | `feature/zone-chain-robot@69bbb2d` | +15 ~61 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v019, map_one_v022 |
| 2026-11-24 | core sync | `feature/zone-chain-robot@19a70a8` | +8 ~1 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_fleet_layer, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v019, map_one_v022 |
| 2026-11-24 | core sync | `feature/technical-e2e@50f1240` | +17 ~17 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v021 |
| 2026-11-24 | core sync | `feature/technical-e2e@b1b976b` | +0 ~3 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v021 |
| 2026-11-24 | core sync | `feature/technical-e2e@de985fb` | +0 ~3 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v021 |
| 2026-11-25 | core sync | `feature/technical-e2e@e3e7c72` | +0 ~1 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v021 |
| 2026-11-25 | core sync | `feature/technical-e2e@c6d27e9` | +0 ~4 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v021 |
| 2026-11-25 | core sync | `feature/technical-e2e@71d0e5c` | +0 ~2 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v021 |
| 2026-11-25 | core sync | `@292d7fe` | +0 ~230 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_fleet_layer, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v019, map_one_v021, map_one_v022 |
| 2026-11-25 | core sync | `feature/map-one-v024@429526f` | +14 ~71 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_fleet_layer, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v019, map_one_v021, map_one_v022, map_one_v024 |
| 2026-11-25 | core sync | `feature/map-one-v024@5c24fcc` | +0 ~4 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_fleet_layer, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v019, map_one_v021, map_one_v022, map_one_v024 |
| 2026-11-25 | core sync | `feature/fleet-less-sensitive@cf6154d` | +0 ~8 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_fleet_layer, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v019, map_one_v021, map_one_v022, map_one_v024 |
| 2026-11-25 | core sync | `feature/fleet-less-sensitive@4c97261` | +0 ~2 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_fleet_layer, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v019, map_one_v021, map_one_v022, map_one_v024 |
| 2026-11-25 | core sync | `feature/fleet-less-sensitive@94ae9a3` | +0 ~1 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_fleet_layer, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v019, map_one_v021, map_one_v022, map_one_v024 |
| 2026-11-26 | core sync | `feature/robot-system-actions@f655773` | +4 ~240 -0 | warotrans_navigation, warotrans_localization, warotrans_slam, warotrans_lane_planner, warotrans_fleet, warotrans_msgs, warotrans_fleet_layer, warotrans_camera, warotrans_evidence_agent; maps map_one_v014, map_one_v019, map_one_v021, map_one_v022, map_one_v024 |
| 2026-12-05 | partial sync | `release@6f76658+dirty` | +2 ~2 -0 | warotrans_evidence_agent only (robot log stream + black box: logwatch.py, agent_node.py, package.xml, test_logwatch.py) |
| 2026-12-06 | partial sync | `release@ad5fe75+dirty` | +3 ~3 -0 | warotrans_fleet only (cruise speed per NAVIGATE: cruise_speed.py, cruise_speed_ros.py, command_contract.py, move_command_handler.py, robot_gateway_node.py, test_cruise_speed.py) |
| 2026-12-08 | partial sync | `release@fec215a` | +2 ~5 -0 | warotrans_evidence_agent only (production: spool per environment/generation, orphan quarantine, outbound live relay: live_relay.py, agent_node.py, recorder_api.py, spool.py, uploader.py, test_agent.py, test_cloud_prod.py); tools cloud.env.example, harden_pi.sh (now in TOOL_FILES). nav2_params.yaml / fleet tests / semantic_map_adapter.py differences NOT carried (out of scope) |
