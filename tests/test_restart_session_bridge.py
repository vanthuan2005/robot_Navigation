import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from restart_session_bridge import RestartBridge


class RestartBridgeTests(unittest.TestCase):
    def request(self, bridge, action='restart'):
        client = socket.socket(socket.AF_UNIX)
        client.settimeout(3)
        client.connect(str(bridge.path))
        client.sendall((json.dumps({'action': action}) + '\n').encode())
        return client, client.makefile('r')

    def test_restart_is_serialized_and_never_sends_auto(self):
        release = threading.Event()
        calls = []
        def runner(args, **kwargs):
            calls.append(args)
            release.wait(3)
            return SimpleNamespace(returncode=0, stdout='started')
        with tempfile.TemporaryDirectory() as root:
            with RestartBridge(root, 'rbslam@172.20.10.3', '/mnt/data/robot_Navigation', runner) as bridge:
                client, stream = self.request(bridge)
                try:
                    self.assertEqual(json.loads(stream.readline())['state'], 'running')
                    other, other_stream = self.request(bridge)
                    with other, other_stream:
                        self.assertEqual(json.loads(other_stream.readline())['state'], 'error')
                    release.set()
                    self.assertEqual(json.loads(stream.readline())['state'], 'done')
                finally:
                    release.set()
                    stream.close()
                    client.close()
                self.assertEqual(len(calls), 1)
                self.assertEqual(calls[0][-1], 'cd /mnt/data/robot_Navigation && ./tools/robot stop --role jetson && ./tools/robot start --role jetson')
                self.assertNotIn('arm_auto', ' '.join(calls[0]))
                self.assertEqual(bridge.path.stat().st_mode & 0o777, 0o600)
            self.assertFalse((Path(root) / 'runtime/restart-session.sock').exists())

    def test_invalid_request_does_not_run_and_ssh_error_is_reported(self):
        calls = []
        def runner(args, **kwargs):
            calls.append(args)
            return SimpleNamespace(returncode=255, stdout='Connection timed out')
        with tempfile.TemporaryDirectory() as root:
            with RestartBridge(root, 'rbslam@172.20.10.3', '/mnt/data/robot_Navigation', runner) as bridge:
                client, stream = self.request(bridge, 'arm_auto')
                with client, stream:
                    self.assertEqual(json.loads(stream.readline())['state'], 'error')
                self.assertEqual(calls, [])
                client, stream = self.request(bridge)
                with client, stream:
                    self.assertEqual(json.loads(stream.readline())['state'], 'running')
                    response = json.loads(stream.readline())
                    self.assertEqual(response['state'], 'error')
                    self.assertIn('Connection timed out', response['message'])
                record = json.loads((Path(root) / 'runtime/restart-session-last.json').read_text())
                self.assertEqual(record['state'], 'error')

    def test_timeout_is_not_retried(self):
        calls = []
        def runner(args, **kwargs):
            calls.append(args)
            raise subprocess.TimeoutExpired(args, 70)
        with tempfile.TemporaryDirectory() as root:
            bridge = RestartBridge(root, 'rbslam@172.20.10.3', '/mnt/data/robot_Navigation', runner)
            self.assertEqual(bridge.restart()[0], 'error')
            self.assertEqual(len(calls), 1)

    def test_lan_is_selected_before_restart_and_failure_is_not_replayed(self):
        calls = []
        def runner(args, **kwargs):
            calls.append(args)
            return SimpleNamespace(returncode=255, stdout='Connection lost')
        with tempfile.TemporaryDirectory() as root:
            bridge = RestartBridge(root, 'rbslam@172.20.10.3', '/mnt/data/robot_Navigation',
                                   runner, fallback_host='rbslam@192.168.20.2')
            with patch('restart_session_bridge.socket.create_connection'):
                self.assertEqual(bridge.restart()[0], 'error')
            self.assertEqual(len(calls), 1)
            self.assertEqual(calls[0][-2], 'rbslam@192.168.20.2')


if __name__ == '__main__':
    unittest.main()
