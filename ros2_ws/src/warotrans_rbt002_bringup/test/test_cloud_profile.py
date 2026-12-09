"""Production camera profile of fleet.launch.py (MODE=cloud). The helper is taken out of the launch file by AST so the
test runs without ROS installed."""
import ast
import os

LAUNCH = os.path.join(os.path.dirname(__file__), "..", "launch", "fleet.launch.py")


def _helper():
    with open(LAUNCH, encoding="utf-8") as f:
        tree = ast.parse(f.read())
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "cloud_profile_overrides")
    ns = {"os": os}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), LAUNCH, "exec"), ns)
    return ns["cloud_profile_overrides"]


def test_defaults_bind_camera_to_loopback_and_size_for_uplink():
    camera, agent = _helper()({})
    assert camera == {"host": "127.0.0.1", "width": 640, "height": 480, "framerate": 8, "quality": 70}
    assert agent["width"] == 640 and agent["height"] == 480 and agent["framerate"] == 8
    assert agent["quota_gb"] == 2.0
    assert agent["upload_rate_limit_mbytes_per_s"] == 0.5


def test_env_overrides_keep_camera_and_agent_metadata_in_step():
    camera, agent = _helper()({"WARO_CAMERA_WIDTH": "960", "WARO_CAMERA_HEIGHT": "540", "WARO_CAMERA_FPS": "10",
                               "WARO_CAMERA_QUALITY": "75", "WARO_SPOOL_QUOTA_GB": "4",
                               "WARO_UPLOAD_MBYTES_PER_S": "1.0"})
    assert camera["host"] == "127.0.0.1"
    assert (camera["width"], camera["height"], camera["framerate"]) == (agent["width"], agent["height"], agent["framerate"]) == (960, 540, 10)
    assert agent["quota_gb"] == 4.0 and agent["upload_rate_limit_mbytes_per_s"] == 1.0


def test_launch_declares_cloud_profile_off_by_default():
    with open(LAUNCH, encoding="utf-8") as f:
        src = f.read()
    assert 'DeclareLaunchArgument("cloud_profile", default_value="false"' in src


def _node_keyed():
    with open(LAUNCH, encoding="utf-8") as f:
        tree = ast.parse(f.read())
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "node_keyed_params")
    ns = {"os": os}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), LAUNCH, "exec"), ns)
    return ns["node_keyed_params"]


def test_cloud_overrides_are_node_keyed_so_rbt002_yaml_cannot_win(tmp_path):
    """R091226001: a "/**" dict lost to rbt002.yaml's camera_stream: section (camera 1280x720@15, agent 640x480@8)."""
    import yaml

    path = _node_keyed()("camera_stream", {"width": 640, "height": 480, "framerate": 8}, out_dir=str(tmp_path))
    with open(path, encoding="utf-8") as f:
        assert yaml.safe_load(f) == {"camera_stream": {"ros__parameters": {"width": 640, "height": 480, "framerate": 8}}}
    with open(LAUNCH, encoding="utf-8") as f:
        src = f.read()
    assert 'node_keyed_params("camera_stream", camera_cloud)' in src
    assert 'node_keyed_params("evidence_agent"' in src
    assert "[camera_cloud] if camera_cloud" not in src
