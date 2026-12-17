"""Child processes of a flight, each logging to its own file."""

import os
import signal
import subprocess
import threading


class Processes:
    def __init__(self, log_dir):
        self._dir = log_dir
        self._running = []

    def start(self, name, command, on_line=None, env=None):
        """Start a process group; its output goes to <name>.log and, line by line, to on_line."""
        process = subprocess.Popen(
            [str(part) for part in command], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, errors='replace', start_new_session=True, env={**os.environ, **(env or {})},
            cwd=self._dir)
        thread = threading.Thread(target=self._log, args=(name, process, on_line), daemon=True)
        thread.start()
        self._running.append((name, process, thread))
        return process

    def _log(self, name, process, on_line):
        with open(self._dir / f'{name}.log', 'w') as log:
            for line in process.stdout:
                log.write(line)
                log.flush()
                if on_line:
                    on_line(line.rstrip())

    def died(self):
        """Names of processes that ended although nobody stopped them."""
        return [name for name, process, _ in self._running if process.poll() is not None]

    def stop(self, process):
        """Stop one process group and wait for the end of its log."""
        for sig, patience in ((signal.SIGINT, 3), (signal.SIGKILL, 3)):
            try:
                os.killpg(process.pid, sig)
                process.wait(patience)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                pass
        for entry in self._running[:]:
            _, running, thread = entry
            if running is process:
                thread.join(2)
                self._running.remove(entry)

    def stop_all(self):
        for _, process, _ in reversed(self._running[:]):
            self.stop(process)
