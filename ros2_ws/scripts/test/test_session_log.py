import importlib.util
import io
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import shutil
import pytest

LOGGER = Path(__file__).resolve().parents[1] / 'session_log.py'
SPEC = importlib.util.spec_from_file_location('session_log', LOGGER)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def test_console_preserves_other_errors_and_summarizes_only_exact_sdk_message():
    output=io.BytesIO();clock=[0.]
    console=MODULE.Console(output,clock=lambda:clock[0])
    noisy=b'[bridge-2] [ERRO][Kinematics] '+MODULE.NOISY+b'\n'
    console.write(noisy)
    for _ in range(1000):console.write(noisy)
    console.write(b'joint2 exceeds limits\n')
    assert output.getvalue().count(MODULE.NOISY)==1
    assert b'joint2 exceeds limits' in output.getvalue()
    clock[0]=5.;console.flush_summary()
    assert '重复 1000 次'.encode() in output.getvalue()


def test_full_log_preserves_stdout_stderr_duplicates_tail_and_exit_code(tmp_path):
    code='import os;os.write(1, '+repr((MODULE.NOISY+b'\n')*200)+');os.write(2,b"stderr failure\\n");os.write(1,b"tail");raise SystemExit(7)'
    child=tmp_path/'child.py';child.write_text(code)
    result=subprocess.run([sys.executable,str(LOGGER),'--mode','first','--',sys.executable,str(child)],
        env=dict(os.environ,TIANJI_LOG_ROOT=str(tmp_path)),capture_output=True,timeout=10)
    assert result.returncode==7
    logs=list(tmp_path.glob('*/complete.log'));assert len(logs)==1
    raw=logs[0].read_bytes()
    assert raw.count(MODULE.NOISY)==200
    assert b'stderr failure\ntail' in raw and b'exit_code=7' in raw
    assert result.stdout.count(MODULE.NOISY)==1
    assert '重复 199 次'.encode() in result.stdout


def test_interrupt_reaches_child_and_log_finishes(tmp_path):
    marker=tmp_path/'ready'
    code='import signal,time,pathlib;signal.signal(signal.SIGINT,lambda *a:exit(130));pathlib.Path('+repr(str(marker))+').touch();time.sleep(30)'
    process=subprocess.Popen([sys.executable,str(LOGGER),'--mode','second','--',sys.executable,'-c',code],
        env=dict(os.environ,TIANJI_LOG_ROOT=str(tmp_path)),stdout=subprocess.PIPE,stderr=subprocess.PIPE,
        start_new_session=True)
    try:
        end=time.monotonic()+5
        while not marker.exists() and time.monotonic()<end:time.sleep(.01)
        assert marker.exists()
        process.send_signal(signal.SIGINT)
        process.communicate(timeout=5)
        assert process.returncode==130
        assert b'exit_code=130' in next(tmp_path.glob('*/complete.log')).read_bytes()
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
            process.communicate(timeout=5)


def test_unwritable_log_root_does_not_start_child(tmp_path):
    blocked=tmp_path/'file';blocked.write_text('not a directory')
    marker=tmp_path/'child_started'
    result=subprocess.run([sys.executable,str(LOGGER),'--mode','first','--',
        sys.executable,'-c','from pathlib import Path;Path('+repr(str(marker))+').touch()'],
        env=dict(os.environ,TIANJI_LOG_ROOT=str(blocked)),capture_output=True,timeout=5)
    assert result.returncode==1 and not marker.exists()


@pytest.mark.parametrize('mode',['first','second'])
def test_real_startup_wrappers_capture_both_launch_streams_without_ros(tmp_path,mode):
    workspace=tmp_path/'test workspace';scripts=workspace/'scripts';scripts.mkdir(parents=True)
    original=LOGGER.parent
    for name in ('session_log.py','run_all_common.sh'):
        shutil.copy2(original/name,scripts/name)
    entry=workspace/f'run_all_{mode}.sh'
    shutil.copy2(original.parent/entry.name,entry)
    for package in ('gento_driver','scene','gripper'):
        xml=workspace/'install'/package/'share'/package/'package.xml'
        xml.parent.mkdir(parents=True);xml.touch()
    for name in ('run_gripper_frist.sh','run_gripper_second.sh'):
        script=scripts/name
        script.write_text('#!/bin/bash\necho "gripper stdout"\necho "gripper stderr" >&2\nsleep .3\n')
        script.chmod(0o755)
    robot=scripts/'run_real_robot.sh'
    robot.write_text('#!/bin/bash\necho "robot stdout"\necho "robot stderr" >&2\nsleep .1\nexit 3\n')
    robot.chmod(0o755)
    result=subprocess.run(['bash',str(entry)],capture_output=True,timeout=5)
    assert result.returncode==3
    logs=list((workspace/'log'/'runtime').glob('*/complete.log'))
    assert len(logs)==1
    raw=logs[0].read_bytes()
    for text in (b'gripper stdout',b'gripper stderr',b'robot stdout',b'robot stderr'):
        assert text in raw and text in result.stdout
    assert b'exit_code=3' in raw
