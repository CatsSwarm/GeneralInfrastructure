import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RUN = ROOT / 'multidrone/run_yolo.sh'


def _python(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('#!/bin/bash\nprintf "%s\\n" "$0" "$@"\n')
    path.chmod(0o755)
    return path


def test_dedicated_environment_wins_over_generic_python(tmp_path):
    gpu = _python(tmp_path / 'gpu/bin/python')
    generic = _python(tmp_path / 'generic')
    out = subprocess.check_output(['bash', str(RUN), '--jpeg-url', 'http://localhost:5700'], text=True,
        env={**os.environ, 'CATSWARM_YOLO_VENV': str(gpu.parents[1]), 'PYTHON': str(generic), 'CATSWARM_YOLO_PYTHON': ''})
    assert out.splitlines()[0] == str(gpu)
    assert 'yolo_det_bridge.py' in out
    assert '--jpeg-url\nhttp://localhost:5700' in out


def test_explicit_yolo_python_override_wins(tmp_path):
    gpu = _python(tmp_path / 'gpu/bin/python')
    explicit = _python(tmp_path / 'explicit')
    out = subprocess.check_output(['bash', str(RUN)], text=True,
        env={**os.environ, 'CATSWARM_YOLO_VENV': str(gpu.parents[1]), 'CATSWARM_YOLO_PYTHON': str(explicit)})
    assert out.splitlines()[0] == str(explicit)


def test_both_simulators_use_the_shared_yolo_launcher():
    for script in ('runSimNoeticMulti.sh', 'runSimHarmonicMulti.sh'):
        assert 'multidrone/run_yolo.sh' in (ROOT / script).read_text()


def test_setup_refuses_to_replace_shared_flight_python(tmp_path):
    log = tmp_path / 'python_called'
    stub = tmp_path / 'python3'
    stub.write_text(f'#!/bin/bash\ntouch "{log}"\nexit 97\n')
    stub.chmod(0o755)
    proc = subprocess.run(['bash', str(ROOT / 'multidrone/setup_yolo_gpu.sh')],
        env={**os.environ, 'PATH': f'{tmp_path}:{os.environ["PATH"]}',
             'CATSWARM_YOLO_VENV': str(ROOT.parent / 'venv')},
        capture_output=True, text=True, timeout=5)
    assert proc.returncode == 1 and 'shared' in proc.stderr
    assert not log.exists()
