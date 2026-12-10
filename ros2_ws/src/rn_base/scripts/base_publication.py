"""DDS telemetry runs in another process, outside the UART Python interpreter."""
from pathlib import Path
import json
import os
import select
import time

from publication_ipc import PublicationProcess, receive_latest, send_packet, worker_channel


class RemotePublisher:
    def __init__(self, topic_name):
        self.topic_name = topic_name


class BasePublication:
    def __init__(self, publish_raw=False):
        self.worker = PublicationProcess(Path(__file__), {'role': 'telemetry', 'raw': publish_raw})
        try:
            self.wheel_worker = PublicationProcess(Path(__file__), {'role': 'wheel'})
        except Exception:
            self.worker.close()
            raise
        self.error = ''

    @property
    def process(self):
        return self.worker.process

    @property
    def dropped(self):
        return self.worker.dropped+self.wheel_worker.dropped

    @property
    def wheel_process(self):
        return self.wheel_worker.process

    def publisher(self, topic):
        return RemotePublisher(topic)

    def publish(self, publisher, message):
        # Only copy plain data here. Loading ROS type support / CDR serialization
        # in the UART interpreter can stall its first receive/heartbeat cycle.
        worker = self.wheel_worker if publisher.topic_name == '/base/wheel_state_latest' else self.worker
        worker.send(publisher.topic_name, message.data)

    def publish_joint(self, publisher, stamp_ns, names, positions, velocities):
        self.worker.send(publisher.topic_name,
                         (stamp_ns, names, positions, velocities))

    def poll(self):
        for name, worker in (('telemetry', self.worker), ('wheel', self.wheel_worker)):
            data = worker.feedback()
            if 'error' in data:
                self.error = name+': '+str(data['error'])

    def close(self):
        self.wheel_worker.close()
        self.worker.close()


def main():
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    channel, parent, config = worker_channel()
    if 'RN_WHEEL_PUBLICATION_NICE' in os.environ:
        priority = int(os.environ['RN_WHEEL_PUBLICATION_NICE']) if config['role'] == 'wheel' else 0
        if not -10 <= priority <= 19:
            raise ValueError('Invalid publication nice priority')
        os.setpriority(os.PRIO_PROCESS, 0, priority)
    rclpy.init(args=[])
    wheel_only = config['role'] == 'wheel'
    node = rclpy.create_node('base_wheel_output' if wheel_only else 'base_telemetry_output')
    latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    definitions = [('/base/wheel_state_latest', String, latest)] if wheel_only else [('/wheel_states', JointState, 10),
                   ('/base/wheel_state_raw', String, 10),
                   ('/base/status', String, transient)]
    if not wheel_only and not config.get('raw',False):definitions=[('/base/status',String,transient)]
    publishers = {topic: (node.create_publisher(kind, topic, qos), kind)
                  for topic, kind, qos in definitions}
    previous_publish = {}
    previous_receive_ns = time.monotonic_ns()
    sched_fd = None
    try:
        if wheel_only:
            sched_fd = os.open('/proc/thread-self/schedstat', os.O_RDONLY | os.O_CLOEXEC)
    except OSError:
        pass
    def runqueue_wait():
        if sched_fd is None:
            return 0
        try:
            return int(os.pread(sched_fd, 128, 0).split()[1])
        except (OSError, ValueError, IndexError):
            return 0
    send_packet(channel, 'ready', True)
    try:
        while rclpy.ok() and os.getppid() == parent:
            select.select([channel], [], [], .05)
            messages = receive_latest(channel)
            received_ns = time.monotonic_ns()
            receive_period_ns = received_ns-previous_receive_ns
            previous_receive_ns = received_ns
            if 'stop' in messages:
                break
            for topic, (created, data) in messages.items():
                if time.monotonic()-created > .15:
                    continue
                publisher, kind = publishers[topic]
                if kind is JointState:
                    stamp_ns, names, positions, velocities = data
                    message = JointState()
                    message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
                    message.name, message.position, message.velocity = names, positions, velocities
                else:
                    if wheel_only:
                        # Same-host monotonic trace only; never alter sensor time.
                        traced = json.loads(data)
                        traced['wheel_ipc_enqueue_monotonic_ns'] = int(created*1e9)
                        traced['wheel_worker_receive_monotonic_ns'] = time.monotonic_ns()
                        traced.setdefault('uart_poll_trace', {})['ros_wheel_worker'] = dict(
                            previous_publish, receive_period_ns=receive_period_ns)
                        data = json.dumps(traced)
                    message = String(data=data)
                publish_start = time.monotonic_ns()
                cpu_start = time.thread_time_ns()
                wait_start = runqueue_wait()
                publisher.publish(message)
                previous_publish = dict(publish_wall_ns=time.monotonic_ns()-publish_start,
                    publish_cpu_ns=time.thread_time_ns()-cpu_start,
                    publish_runqueue_ns=runqueue_wait()-wait_start)
    except Exception as exc:
        send_packet(channel, 'error', str(exc))
        raise
    finally:
        if sched_fd is not None:
            os.close(sched_fd)
        node.destroy_node()
        rclpy.try_shutdown()
        channel.close()


if __name__ == '__main__':
    main()
