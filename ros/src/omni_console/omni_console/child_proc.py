"""A robot node the console starts and stops itself, as a child process (Dec 2: the face, from the Face tab, without
restarting the robot's software). ROS-free: the command is the node's executable and its --ros-args, given by the
launch (mission_node's parameters), so the node runs exactly as the launch would have run it.

start() runs it in its own process group (so a stop reaches its children too), its output appended to a log file;
stop() sends SIGINT to the group and SIGKILL after STOP_WAIT_S, in a thread unless wait=True (the console's executor
never blocks). The group id is written beside the log, so a console that died without stopping it (a crash, SIGKILL)
reaps the orphan at its next start instead of running a second copy beside it.
"""

from __future__ import annotations

import os
import signal
import subprocess
import threading
import time
from pathlib import Path

STOP_WAIT_S = 5.0


class ChildProc:
    def __init__(self, name: str, cmd: list, log_path, popen=subprocess.Popen, log=print):
        self.name, self.cmd = name, list(cmd)
        self.log_path = Path(log_path)
        self.popen, self.log = popen, log
        self.proc = None
        self.lock = threading.Lock()
        self.reap_orphan()

    @property
    def pgid_file(self) -> Path:
        return self.log_path.with_suffix(".pgid")

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def died(self) -> bool:
        """Started by us and ended by itself (not stopped)."""
        return self.proc is not None and self.proc.poll() is not None

    def last_line(self) -> str:
        """The log's last non-empty line: why it died, usually."""
        try:
            lines = [ln for ln in self.log_path.read_text(errors="replace").splitlines() if ln.strip()]
        except OSError:
            return ""
        return lines[-1][:300] if lines else ""

    def start(self) -> tuple[bool, str]:
        with self.lock:
            if self.alive():
                return True, f"{self.name} is running"
            try:
                self.log_path.parent.mkdir(parents=True, exist_ok=True)
                out = open(self.log_path, "ab")
                out.write(f"\n== {time.strftime('%H:%M:%S')} {' '.join(self.cmd)}\n".encode())
                out.flush()
                self.proc = self.popen(self.cmd, stdout=out, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                       start_new_session=True)
                out.close()
            except OSError as e:
                self.proc = None
                return False, f"Couldn't start {self.name}: {e}"
            try:
                self.pgid_file.write_text(str(self.proc.pid))      # its own session: pgid == pid
            except OSError:
                pass
            return True, f"{self.name} started"

    def stop(self, wait: bool = False) -> str:
        with self.lock:
            p, self.proc = self.proc, None
        if p is None or p.poll() is not None:
            self.pgid_file.unlink(missing_ok=True)
            return f"{self.name} isn't running"

        def kill():
            _signal_group(p.pid, signal.SIGINT)
            try:
                p.wait(timeout=STOP_WAIT_S)
            except Exception:                                      # noqa: BLE001  (subprocess.TimeoutExpired)
                _signal_group(p.pid, signal.SIGKILL)
                try:
                    p.wait(timeout=2.0)
                except Exception:                                  # noqa: BLE001
                    pass
            self.pgid_file.unlink(missing_ok=True)

        if wait:
            kill()
        else:
            threading.Thread(target=kill, daemon=True).start()
        return f"{self.name} stopped"

    def reap_orphan(self):
        """A copy left by an earlier console: its process group, if any member still runs our command."""
        try:
            pgid = int(self.pgid_file.read_text())
        except (OSError, ValueError):
            return
        self.pgid_file.unlink(missing_ok=True)
        exe = os.path.basename(self.cmd[0]).encode() if self.cmd else b""
        for d in Path("/proc").glob("[0-9]*"):
            try:
                if os.getpgid(int(d.name)) == pgid and exe and exe in (d / "cmdline").read_bytes():
                    self.log(f"{self.name}: stopping the copy an earlier console left (process group {pgid})")
                    _signal_group(pgid, signal.SIGKILL)
                    return
            except (OSError, ValueError, AttributeError):
                continue


def _signal_group(pgid: int, sig):
    try:
        os.killpg(pgid, sig)
    except (ProcessLookupError, PermissionError, OSError, AttributeError):   # AttributeError: no killpg (Windows)
        pass
