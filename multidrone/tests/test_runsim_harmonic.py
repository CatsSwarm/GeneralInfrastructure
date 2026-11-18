import os
import stat
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
RUN = ROOT / "runSimHarmonicMulti.sh"
CLASSIC = ROOT / "runSimNoeticMulti.sh"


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
    assert 'home=29.525025,35.00795,25.0 scan_cars=0' in result.stdout
    assert 'pose=0,9,0.83,0,0,0' in result.stdout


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
    assert [line for line in result.stdout.splitlines() if line.startswith('px4 -i')] == [
        'px4 -i 1 pose=0,0,0.83,0,0,0','px4 -i 2 pose=0,3,0.83,0,0,0',
        'px4 -i 3 pose=0,6,0.83,0,0,0','px4 -i 4 pose=0,9,0.83,0,0,0']
