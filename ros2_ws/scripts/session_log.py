#!/usr/bin/env python3
"""Save complete startup/runtime output; rate-limit one noisy SDK line on screen."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import selectors
import shlex
import signal
import subprocess
import sys
import time


NOISY = b'FX_InvKine_Pilot: Target is out of workspace, and Joint4 is near singularity'


class Console:
    def __init__(self, output, clock=time.monotonic):
        self.output = output
        self.clock = clock
        self.last = None
        self.suppressed = 0

    def write(self, line):
        if NOISY in line:
            if self.last is not None:
                self.suppressed += 1
                self.flush_summary()
                return
            self.last = self.clock()
        self.output.write(line)
        self.output.flush()

    def flush_summary(self, force=False):
        if self.suppressed and (force or self.clock() - self.last >= 5.):
            self.output.write(
                f'[session_log] 上述 SDK 工作空间/J4奇异报错重复 {self.suppressed} 次；完整内容已记录。\n'.encode())
            self.output.flush()
            self.suppressed = 0
            self.last = self.clock()


def run(mode, command, root):
    directory = root / (datetime.now().strftime('%Y-%m-%d_%H-%M-%S_%f') + f'_{mode}_{os.getpid()}')
    directory.mkdir(parents=True, exist_ok=False)
    path = directory / 'complete.log'
    console = Console(sys.stdout.buffer)
    # Open before starting any children: logging failure must not start the robot.
    with path.open('wb', buffering=0) as log:
        def announce(message):
            line = f'[session_log] {message}\n'.encode()
            log.write(line)
            console.write(line)
        announce(f'完整日志: {path}')
        announce(f'start={datetime.now().astimezone().isoformat()} mode={mode} command={shlex.join(command)}')
        environment = dict(os.environ, TIANJI_SESSION_LOG_ACTIVE='1', gripper_mode=mode,
                           PYTHONUNBUFFERED='1', RCUTILS_LOGGING_BUFFERED_STREAM='0')
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   env=environment, start_new_session=True)
        forwarded = set()
        def forward(sig, frame):
            if sig not in forwarded:
                forwarded.add(sig)
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    pass
        handlers = {sig: signal.signal(sig, forward) for sig in (signal.SIGINT, signal.SIGTERM)}
        pending = b''
        try:
            with selectors.DefaultSelector() as selector:
                selector.register(process.stdout, selectors.EVENT_READ)
                while selector.get_map():
                    for key, _ in selector.select(timeout=.2):
                        chunk = os.read(key.fd, 65536)
                        if not chunk:
                            selector.unregister(key.fileobj)
                            break
                        log.write(chunk)  # Persist every byte before filtering the screen.
                        pending += chunk
                        while b'\n' in pending:
                            line, pending = pending.split(b'\n', 1)
                            console.write(line + b'\n')
                        if len(pending) > 1048576:
                            console.write(pending)
                            pending = b''
                    console.flush_summary()
            if pending:
                console.write(pending)
            result = process.wait()
        except BaseException:
            # Never abandon robot processes if logging or the console fails.
            forward(signal.SIGINT, None)
            process.wait()
            raise
        finally:
            process.stdout.close()
            for sig, handler in handlers.items():
                signal.signal(sig, handler)
        console.flush_summary(force=True)
        result = result if result >= 0 else 128 - result
        announce(f'end={datetime.now().astimezone().isoformat()} exit_code={result}')
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('first', 'second'), required=True)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command:
        parser.error('missing startup command')
    root = Path(os.environ.get('TIANJI_LOG_ROOT', Path(__file__).resolve().parents[1] / 'log' / 'runtime')).expanduser().resolve()
    try:
        return run(args.mode, command, root)
    except OSError as exc:
        print(f'[session_log] 日志/启动失败: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
