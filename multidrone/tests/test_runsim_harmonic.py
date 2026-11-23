import os
import stat
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
RUN = ROOT / "runSimHarmonicMulti.sh"
CLASSIC = ROOT / "runSimNoeticMulti.sh"
HARMONIC = ROOT / "multidrone" / "harmonic"
sys.path.insert(0, str(HARMONIC))

from gen_model import _scale_airframe  # noqa: E402


def _flags(script: Path) -> set[str]:
    out = subprocess.check_output(["bash", str(script), "--help"], text=True)
    return {w.rstrip(",") for w in out.split() if w.startswith("--") and w != "--"}


def test_help_covers_every_classic_flag_the_gui_may_pass():
    # --sim is consumed by the dispatcher; --help is both.
    needed = {"--help", "--kill", "--num", "--file", "--world", "--cylinder-radius", "--vio-cam", "--vio-pitch"}
    assert needed <= {f.split("=")[0] for f in _flags(RUN)}
    assert needed <= {f.split("=")[0] for f in _flags(CLASSIC)}


@pytest.mark.parametrize("world", ["citysim", "gaza", "gaza_city"])
def test_unported_world_exits_before_docker(world):
    proc = subprocess.run(
        ["bash", str(RUN), "--world", world, "--num", "1"],
        capture_output=True, text=True, timeout=15,
    )
    assert proc.returncode == 1
    assert world in proc.stderr and "classic" in proc.stderr


def test_missing_image_names_the_build_script(tmp_path):
    stub = tmp_path / "docker"
    stub.write_text('#!/bin/bash\n[ "$1" = "image" ] && exit 1\nexit 0\n')
    stub.chmod(stub.stat().st_mode | stat.S_IXUSR)
    env = {**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}"}
    proc = subprocess.run(
        ["bash", str(RUN), "--num", "1"], env=env, capture_output=True, text=True, timeout=15
    )
    assert proc.returncode == 1
    assert "build_image.sh" in proc.stderr


def test_kill_removes_both_containers(tmp_path):
    log = tmp_path / "docker.log"
    stub = tmp_path / "docker"
    stub.write_text(f'#!/bin/bash\necho "$*" >> "{log}"\n')
    stub.chmod(stub.stat().st_mode | stat.S_IXUSR)
    xhost = tmp_path / "xhost"  # never touch the real X access list from a test
    xhost.write_text("#!/bin/bash\n")
    xhost.chmod(xhost.stat().st_mode | stat.S_IXUSR)
    env = {**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}"}
    subprocess.run(["bash", str(RUN), "--kill"], env=env, capture_output=True, text=True, timeout=15)
    calls = log.read_text()
    assert "rm -f px4-harmonic-sim" in calls and "rm -f px4-noetic-sim-ros" in calls


def test_yolo_bridge_and_camera_env_follow_the_classic_launcher():
    text = RUN.read_text()
    assert 'CATSWARM_YOLO_DET:-1}" = "1"' in text and "multidrone/run_yolo.sh" in text
    assert '--env="CATSWARM_YOLO_DET=' in text and '--env="CATSWARM_VIO_PITCH=' in text
    out = subprocess.check_output(["bash", str(RUN), "--help"], text=True)
    assert "CATSWARM_YOLO_DET" in out and "CATSWARM_GZ_SHADOWS" in out


def test_host_yolo_process_is_stopped_on_cleanup():
    text = RUN.read_text()
    assert 'kill "$YOLO_PID"' in text


@pytest.mark.parametrize('positions,home,diagnostic',[
    ('nan 0\n',None,'finite'),('0 0\n','0','PX4_HOME_LAT')])
def test_aqaba_rejects_bad_start_before_external_side_effects(tmp_path,positions,home,diagnostic):
    log=tmp_path/'external.log'
    for tool in ('docker','xhost'):
        stub=tmp_path/tool;stub.write_text(f'#!/bin/bash\necho "$*" >> "{log}"\n')
        stub.chmod(0o755)
    path=tmp_path/'positions.txt';path.write_text(positions)
    env={**os.environ,'PATH':f'{tmp_path}:{os.environ["PATH"]}'}
    for key in ('PX4_HOME_LAT','PX4_HOME_LON','PX4_HOME_ALT'):env.pop(key,None)
    if home is not None:env['PX4_HOME_LAT']=home
    result=subprocess.run(['bash',str(RUN),'--world=aqaba','--num=1','--file',str(path)],
                          env=env,capture_output=True,text=True,timeout=15)
    assert result.returncode!=0
    assert diagnostic in result.stderr
    assert not log.exists(), log.read_text()


def test_aqaba_dry_run_uses_aligned_home_and_bundled_vehicles():
    env={**os.environ,'CATSWARM_GZ_DRY_RUN':'1'}
    for key in ('PX4_HOME_LAT','PX4_HOME_LON','PX4_HOME_ALT'):env.pop(key,None)
    result=subprocess.run(['bash',str(ROOT/'multidrone/harmonic/sitl_multiple_run_gz.sh'),
                           '-w','aqaba','-n','4','-p',str(ROOT/'multidrone/positions.txt')],
                          env=env,capture_output=True,text=True,timeout=15,check=True)
    assert 'world=aqaba' in result.stdout
    assert 'model=x250_flow' in result.stdout
    assert 'home=29.525025,35.00795,25.0 scan_cars=0' in result.stdout
    assert 'pose=0,9,0.13,0,0,0' in result.stdout


def test_x250_scales_airframe_physics_without_scaling_sensor_measurements():
    model = ET.fromstring("""
      <model>
        <link name="base_link">
          <inertial><mass>2</mass><inertia><ixx>.032</ixx><iyy>.032</iyy><izz>.032</izz></inertia></inertial>
          <visual><pose>.2 0 .1 0 0 0</pose><geometry><mesh><scale>1 1 1</scale></mesh></geometry></visual>
          <collision><geometry><box><size>.4 .2 .1</size></box></geometry></collision>
          <sensor><ray><range><max>35</max></range></ray></sensor>
        </link>
        <link name="rotor_0"><pose>.174 -.174 .06 0 0 0</pose></link>
        <plugin><motorConstant>8e-6</motorConstant><momentConstant>.016</momentConstant></plugin>
      </model>
    """)
    _scale_airframe(model, 0.5)
    assert model.findtext("link/inertial/mass") == "0.25"
    assert model.findtext("link/inertial/inertia/ixx") == "0.001"
    assert model.findtext("link/visual/pose").split()[:3] == ["0.1", "0", "0.05"]
    assert model.findtext("link/visual/geometry/mesh/scale") == "0.5 0.5 0.5"
    assert model.findtext("link/collision/geometry/box/size") == "0.2 0.1 0.05"
    assert model.findtext("link/sensor/ray/range/max") == "35"
    assert model.findtext("link[@name='rotor_0']/pose").split()[:3] == ["0.087", "-0.087", "0.03"]
    assert model.findtext("plugin/motorConstant") == "1e-06"
    assert model.findtext("plugin/momentConstant") == "0.008"


def test_x250_scales_sensor_link_housings_so_lidar_sees_ground():
    # Regression: an unscaled optical-flow housing moved 2 cm under the lidar (-inf ranges).
    model = ET.fromstring("""
      <model>
        <link name="flow_link"><pose>0.03 0 -0.1 0 0 0</pose>
          <visual><geometry><box><size>0.034 0.034 0.01</size></box></geometry></visual>
        </link>
        <link name="lidar_sensor_link"><pose>0 0 -0.05 0 1.57 0</pose></link>
      </model>
    """)
    _scale_airframe(model, 0.5)
    flow_x = float(model.findtext("link[@name='flow_link']/pose").split()[0])
    half = float(model.findtext("link[@name='flow_link']/visual/geometry/box/size").split()[0]) / 2
    assert model.findtext("link[@name='flow_link']/visual/geometry/box/size") == "0.017 0.017 0.005"
    assert flow_x - half > 0.0, "flow housing must not sit under the lidar beam at x=0"


def test_aqaba_small_drones_spawn_facing_air_defenses():
    import json,math
    env={**os.environ,'CATSWARM_GZ_DRY_RUN':'1'}
    for key in ('PX4_HOME_LAT','PX4_HOME_LON','PX4_HOME_ALT'):env.pop(key,None)
    result=subprocess.run(['bash',str(ROOT/'multidrone/harmonic/sitl_multiple_run_gz.sh'),'-w','aqaba_small','-n','2'],
                          env=env,capture_output=True,text=True,timeout=15,check=True)
    radars=json.loads((ROOT/'multidrone/harmonic/worlds/aqaba_small_scene.json').read_text())['radars']
    assert radars
    tx=sum(r['pose'][0] for r in radars)/len(radars); ty=sum(r['pose'][1] for r in radars)/len(radars)
    poses=[line.split('pose=')[1].split(',') for line in result.stdout.splitlines() if line.startswith('px4 -i')]
    assert len(poses)==2
    for x,y,_,_,_,yaw in poses:
        x,y,yaw=float(x),float(y),float(yaw)
        assert math.cos(yaw)*(tx-x)+math.sin(yaw)*(ty-y)>.999*math.hypot(tx-x,ty-y)


@pytest.mark.parametrize('with_z',[False,True])
def test_aqaba_crlf_blank_lines_keep_validated_drone_positions(tmp_path,with_z):
    path=tmp_path/'windows-positions.txt'
    rows=[f'0 {y}'+(' 0.83' if with_z else '') for y in (0,3,6,9)]
    path.write_bytes(('# Windows positions\r\n'+rows[0]+'\r\n\r\n'+'\r\n'.join(rows[1:])+'\r\n').encode())
    env={**os.environ,'CATSWARM_GZ_DRY_RUN':'1'}
    for key in ('PX4_HOME_LAT','PX4_HOME_LON','PX4_HOME_ALT'):env.pop(key,None)
    result=subprocess.run(['bash',str(ROOT/'multidrone/harmonic/sitl_multiple_run_gz.sh'),
                           '-w','aqaba','-n','4','-p',str(path)],
                          env=env,capture_output=True,text=True,timeout=15,check=True)
    assert 'Loaded 4 positions from file' in result.stdout
    z = "0.83" if with_z else "0.13"
    assert [line for line in result.stdout.splitlines() if line.startswith('px4 -i')] == [
        f'px4 -i 1 pose=0,0,{z},0,0,0',f'px4 -i 2 pose=0,3,{z},0,0,0',
        f'px4 -i 3 pose=0,6,{z},0,0,0',f'px4 -i 4 pose=0,9,{z},0,0,0']


def test_x500_fallback_keeps_original_spawn_height():
    env = {**os.environ, "CATSWARM_GZ_DRY_RUN": "1", "VEHICLE_MODEL": "x500_flow"}
    result = subprocess.run(
        ["bash", str(ROOT / "multidrone/harmonic/sitl_multiple_run_gz.sh"), "-w", "empty", "-n", "1"],
        env=env, capture_output=True, text=True, timeout=15, check=True,
    )
    assert "model=x500_flow" in result.stdout
    assert "pose=0,3,0.83,0,0,0" in result.stdout
