"""Host-side, local-only bridge for the RViz session restart button."""
import fcntl
import json
from pathlib import Path
import re
import shlex
import socket
import stat
import subprocess
import threading
import time


class RestartBridge:
    def __init__(self, root, host, remote_root, runner=None, fallback_host=None):
        for target in [host] + ([fallback_host] if fallback_host else []):
            if not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.@-]*', target):
                raise ValueError('Invalid Jetson SSH target')
        if (not re.fullmatch(r'/mnt/data/[A-Za-z0-9_/-]+', remote_root) or
                remote_root == '/mnt/data/robot_ws' or '/..' in remote_root):
            raise ValueError('Invalid Jetson project directory')
        self.runtime = Path(root) / 'runtime'
        self.path = self.runtime / 'restart-session.sock'
        self.host, self.remote_root = host, remote_root
        self.fallback_host = fallback_host
        self.runner = runner or subprocess.run
        self.stopping = threading.Event()
        self.workers = []

    def __enter__(self):
        self.runtime.mkdir(exist_ok=True)
        if self.path.exists():
            if not stat.S_ISSOCK(self.path.stat().st_mode):
                raise ValueError('Restart socket path is occupied by a non-socket file')
            with socket.socket(socket.AF_UNIX) as probe:
                probe.settimeout(.2)
                try:
                    probe.connect(str(self.path))
                except (ConnectionRefusedError, FileNotFoundError):
                    self.path.unlink()
                else:
                    raise ValueError('Another RViz restart bridge is already running')
        self.server = socket.socket(socket.AF_UNIX)
        self.server.bind(str(self.path))
        self.path.chmod(0o600)
        self.server.listen(4)
        self.server.settimeout(.2)
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()
        return self

    def __exit__(self, *_):
        self.stopping.set()
        self.server.close()
        self.thread.join(1)
        if self.path.exists():
            self.path.unlink()
        # An already accepted restart finishes even when the viewer is closed.
        for worker in self.workers:
            worker.join(1)

    def serve(self):
        while not self.stopping.is_set():
            try:
                connection, _ = self.server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            worker = threading.Thread(target=self.handle, args=(connection,))
            self.workers = [w for w in self.workers if w.is_alive()]
            self.workers.append(worker)
            worker.start()

    @staticmethod
    def send(connection, state, message):
        packet = json.dumps({'state': state, 'message': message}, ensure_ascii=False) + '\n'
        connection.sendall(packet.encode('utf-8'))

    def handle(self, connection):
        with connection:
            connection.settimeout(2)
            try:
                data = b''
                while b'\n' not in data and len(data) <= 1024:
                    block = connection.recv(1025 - len(data))
                    if not block:
                        return
                    data += block
                if len(data) > 1024 or json.loads(data.decode('utf-8')) != {'action': 'restart'}:
                    self.send(connection, 'error', 'Yêu cầu khởi động lại không hợp lệ.')
                    return
                with (self.runtime / 'restart-session.lock').open('a') as lock:
                    try:
                        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    except BlockingIOError:
                        self.send(connection, 'error', 'Một phiên khởi động lại đang chạy; không gửi lặp.')
                        return
                    self.send(connection, 'running', 'Đang dừng và khởi động lại Jetson. AUTO sẽ tắt.')
                    started = time.time()
                    state, message = self.restart()
                    record = {'started': started, 'finished': time.time(),
                              'state': state, 'message': message}
                    temporary = self.runtime / 'restart-session-last.tmp'
                    temporary.write_text(json.dumps(record, ensure_ascii=False, indent=2) + '\n')
                    temporary.replace(self.runtime / 'restart-session-last.json')
                    try:
                        self.send(connection, state, message)
                    except OSError:
                        pass
            except (ValueError, OSError):
                # Malformed/disconnected local clients never trigger a retry.
                return

    def restart(self):
        host = self.host
        if self.fallback_host:
            # Select one transport before sending any stop/start command; never
            # repeat a possibly executed restart after an SSH timeout.
            address = self.fallback_host.rsplit('@', 1)[-1]
            try:
                with socket.create_connection((address, 22), timeout=.7):
                    host = self.fallback_host
            except OSError:
                pass
        command = ('cd ' + shlex.quote(self.remote_root) +
                   ' && ./tools/robot stop --role jetson && ./tools/robot start --role jetson')
        args = ['ssh', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
                '-o', 'ConnectTimeout=8', '-o', 'ServerAliveInterval=3',
                '-o', 'ServerAliveCountMax=2', host, command]
        try:
            result = self.runner(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 universal_newlines=True, timeout=70)
        except subprocess.TimeoutExpired:
            return 'error', 'Hết thời gian chờ SSH. Kiểm tra trạng thái Jetson trước khi thử lại.'
        except OSError as error:
            return 'error', 'Không mở được SSH: ' + str(error)
        if result.returncode:
            detail = (result.stdout or '').strip()[-1600:]
            return 'error', 'Chưa khởi động lại thành công. ' + detail
        return 'done', 'Đã mở phiên mới. Giữ robot đứng yên và đặt lại 2D Pose Estimate. AUTO đang tắt.'
