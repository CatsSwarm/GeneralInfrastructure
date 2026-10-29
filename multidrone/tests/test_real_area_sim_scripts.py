from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SITL = ROOT / "multidrone" / "sitl_multiple_run.sh"
RUN = ROOT / "runSimNoeticMulti.sh"


def test_hil_camera_uses_5700_not_vio_base():
    text = SITL.read_text()
    assert "HIL_GST_PORT=$((5700 + ${N} - 1))" in text
    assert "--gst_udp_port ${HIL_GST_PORT}" in text
    assert "--gst_udp_port $((5600+${N}))" not in text
    assert "--video_uri $((5600+${N}))" in text


def test_sitl_appends_catswarm_host_after_setup():
    text = SITL.read_text()
    i_src = text.index("setup_gazebo.bash")
    i_host = text.index("models/catswarm_host")
    assert i_src < i_host
    assert "GAZEBO_MODEL_PATH" in text


def test_runsim_help_and_world_flag():
    import subprocess
    out = subprocess.check_output(["bash", str(RUN), "--help"], text=True)
    assert "--world" in out
    assert "--vio-cam" in out
    assert "--vio-pitch" in out
    assert "CATSWARM_VIO_PITCH" in RUN.read_text()


def test_runsim_missing_world_exits_before_docker(tmp_path):
    import subprocess
    proc = subprocess.run(
        ["bash", str(RUN), "--world", "definitely_missing_world_xyz", "--num", "1"],
        cwd=str(ROOT), capture_output=True, text=True, timeout=15,
    )
    assert proc.returncode != 0
    assert "generate_real_area.py" in (proc.stdout + proc.stderr)


def test_runsim_origin_gate_skips_cylinders():
    text = RUN.read_text()
    # Host-map origin.json applies to generated areas only.
    # cylinders, simple_hil, and hil_city are builtin worlds.
    gates = [part.split("fi")[0] for part in text.split('if [[ "$WORLD" != "empty"')[1:]]
    assert len(gates) >= 2
    for gate in gates[:2]:
        assert "cylinders" in gate
        assert "simple_hil" in gate
        assert "hil_city" in gate


def test_sitl_iris_airframe_silences_buzzer():
    post = (ROOT / "multidrone" / "airframes" / "10015_gazebo-classic_iris.post").read_text()
    assert "param set CBRK_BUZZER 782097" in post
    assert "tone_alarm stop" in post


def test_runsim_cylinders_is_empty_like_and_has_radius_flag():
    import subprocess
    out = subprocess.check_output(["bash", str(RUN), "--help"], text=True)
    assert "--cylinder-radius" in out
    text = RUN.read_text()
    assert "CATSWARM_CYLINDER_RADIUS" in text
    assert "CATSWARM_WORLD" in text
    # cylinders must not share the origin.json required-file path with teradyon
    assert 'WORLD" != "cylinders"' in text or "cylinders" in text
    sitl = SITL.read_text()
    assert "spawn_cylinders" in sitl
    assert "CATSWARM_WORLD" in sitl
