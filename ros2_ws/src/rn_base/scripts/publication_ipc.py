"""Private, bounded, nonblocking IPC for ROS publication subprocesses.

The inherited socketpair is the only input. Pickle is never read from an
external socket, file or network peer. ROS/DDS never runs in the sending path.
"""
from collections import OrderedDict
import argparse
import errno
import json
import os
import pickle
import select
import socket
import subprocess
import sys
import time


MAX_PACKET = 65536


def send_packet(channel, key, payload):
    packet = pickle.dumps((time.monotonic(), key, payload), protocol=4)
    if len(packet) > MAX_PACKET:
        raise ValueError('Publication packet exceeds bounded IPC size')
    try:
        channel.send(packet)
        return True
    except OSError as exc:
        if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.ENOBUFS,
                         errno.EPIPE, errno.ECONNREFUSED):
            return False
        raise


def receive_latest(channel, max_age=.15):
    latest = OrderedDict()
    for _ in range(512):
        try:
            packet = channel.recv(MAX_PACKET)
        except BlockingIOError:
            break
        if not packet:
            break
        created, key, payload = pickle.loads(packet)
        if key == 'stop' or 0 <= time.monotonic()-created <= max_age:
            latest[key] = (created, payload)
    return latest


class PublicationProcess:
    def __init__(self, worker, config, timeout=15.):
        self.socket, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.dropped = 0
        self.closed = False
        self.process = subprocess.Popen(
            [sys.executable, str(worker), '--ipc-fd', str(child.fileno()),
             '--parent-pid', str(os.getpid()), '--config', json.dumps(config)],
            pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL)
        child.close()
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            messages = self.feedback()
            if 'ready' in messages:
                return
            if self.process.poll() is not None:
                self.close()
                raise RuntimeError('ROS publication worker exited during initialization')
            select.select([self.socket], [], [], min(.05, max(0., end-time.monotonic())))
        self.close()
        raise RuntimeError('ROS publication worker did not initialize in time')

    def send(self, key, payload):
        if self.closed:
            return False
        accepted = send_packet(self.socket, key, payload)
        self.dropped += int(not accepted)
        return accepted

    def feedback(self):
        if self.closed:
            return {}
        messages = {key: payload for key, (_, payload) in receive_latest(self.socket, max_age=15.).items()}
        code = self.process.poll()
        if code is not None:
            messages['error'] = 'Publication worker exited: '+str(code)
        return messages

    def close(self):
        if self.closed:
            return
        self.send('stop', None)
        self.closed = True
        try:
            self.process.wait(timeout=.5)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=.5)
        self.socket.close()


def worker_channel():
    parser = argparse.ArgumentParser()
    parser.add_argument('--ipc-fd', type=int, required=True)
    parser.add_argument('--parent-pid', type=int, required=True)
    parser.add_argument('--config', required=True)
    args = parser.parse_args()
    cpuset = os.environ.get('RN_PUBLICATION_CPUSET', '')
    if cpuset:
        cpus = set()
        for part in cpuset.split(','):
            bounds = [int(value) for value in part.split('-')]
            if len(bounds) == 1: cpus.add(bounds[0])
            elif len(bounds) == 2 and 0 <= bounds[0] <= bounds[1] < os.cpu_count():
                cpus.update(range(bounds[0], bounds[1]+1))
            else: raise ValueError('Invalid publication CPU affinity')
        os.sched_setaffinity(0, cpus)
    channel = socket.socket(fileno=args.ipc_fd)
    channel.setblocking(False)
    return channel, args.parent_pid, json.loads(args.config)
