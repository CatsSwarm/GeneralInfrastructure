import os
import shutil
import stat
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RUN = ROOT / "runSimNoeticMulti.sh"


def _script(path: Path, body: str) -> None:
    path.write_text("#!/bin/bash\n" + body)
    path.chmod(path.stat().st_mode | stat.S_IXUSR)


def _sandbox(tmp_path: Path) -> tuple[Path, dict]:
    """Copy of the launcher next to a stub Harmonic launcher, with host-touching tools stubbed."""
    shutil.copy(RUN, tmp_path / "runSimNoeticMulti.sh")
    _script(tmp_path / "runSimHarmonicMulti.sh", 'echo "HARMONIC $*"\n')
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    log = tmp_path / "calls.log"
    for tool in ("docker", "pkill", "xhost", "lsof", "rm"):
        _script(stubs / tool, f'echo "{tool} $*" >> "{log}"\n')
    env = {**os.environ, "PATH": f"{stubs}:{os.environ['PATH']}"}
    env.pop("CATSWARM_SIM_BACKEND", None)
    return tmp_path / "runSimNoeticMulti.sh", env


def _run(script: Path, env: dict, *args: str):
    return subprocess.run(
        ["bash", str(script), *args], env=env, capture_output=True, text=True, timeout=20
    )


def test_help_lists_sim_flag_and_classic_default(tmp_path):
    script, env = _sandbox(tmp_path)
    out = _run(script, env, "--help").stdout
    assert "--sim" in out
    assert "classic" in out and "harmonic" in out


def test_unknown_sim_value_exits_nonzero(tmp_path):
    script, env = _sandbox(tmp_path)
    proc = _run(script, env, "--sim=gazebo9", "--num", "1")
    assert proc.returncode != 0
    assert "gazebo9" in proc.stderr


def test_harmonic_flag_dispatches_without_sim_arg(tmp_path):
    script, env = _sandbox(tmp_path)
    proc = _run(script, env, "--num", "3", "--sim=harmonic", "--world", "empty")
    assert proc.returncode == 0
    assert proc.stdout.strip() == "HARMONIC --num 3 --world empty"


def test_env_selects_harmonic_and_flag_overrides_it(tmp_path):
    script, env = _sandbox(tmp_path)
    env["CATSWARM_SIM_BACKEND"] = "harmonic"
    assert _run(script, env, "--num", "2").stdout.startswith("HARMONIC")
    # --sim=classic beats the env; --help proves the classic script ran, not the stub.
    out = _run(script, env, "--sim", "classic", "--help").stdout
    assert "HARMONIC" not in out and "Usage" in out


def test_kill_removes_both_containers(tmp_path):
    script, env = _sandbox(tmp_path)
    _run(script, env, "--kill")
    calls = (tmp_path / "calls.log").read_text()
    assert "rm -f px4-noetic-sim-ros" in calls
    assert "rm -f px4-harmonic-sim" in calls
