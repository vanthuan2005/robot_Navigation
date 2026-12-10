"""UART time mapping and bounded telemetry under an intentionally blocked DDS sink."""
from pathlib import Path
import sys
import os
import time
import socket
import tempfile
import signal
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/rn_base/scripts'))
from base_host import McuClock
from publication_ipc import PublicationProcess, receive_latest, send_packet


class McuClockTest(unittest.TestCase):
    def test_delayed_batch_keeps_acquisition_time_and_expires(self):
        clock = McuClock()
        clock.observe(42, 1000, 10_000_000_000, 1_000_000_000)
        ros, mono, age = clock.observe(42, 1020, 10_080_000_000, 1_080_000_000)
        self.assertEqual((ros, mono, age), (10_020_000_000, 1_020_000_000, 60.))
        with self.assertRaisesRegex(ValueError, 'backlog'):
            clock.observe(42, 1040, 10_200_000_000, 1_200_000_000)
        # A new receipt must not silently move the anchor after the fault.
        with self.assertRaises(ValueError):
            clock.observe(42, 1060, 10_220_000_000, 1_220_000_000)

    def test_startup_rx_offset_refines_until_clock_is_frozen(self):
        clock = McuClock()
        clock.observe(42, 1000, 10_000_000_000, 1_000_000_000, refine=True)
        # First packet waited 70 ms longer than this next packet.
        mapped, mono, age = clock.observe(42, 1080, 10_010_000_000, 1_010_000_000, refine=True)
        self.assertEqual((mapped, mono, age), (10_010_000_000, 1_010_000_000, 0.))
        clock.freeze()
        mapped, mono, age = clock.observe(42, 1100, 10_025_000_000, 1_025_000_000, refine=True)
        self.assertEqual(mapped, 10_030_000_000)
        self.assertEqual(age, -5.)
        # A running clock cannot be retimed to hide backlog.
        with self.assertRaises(ValueError):
            clock.observe(42, 1120, 10_200_000_000, 1_200_000_000, refine=True)

    def test_wrap_reboot_and_backwards_clock(self):
        clock = McuClock()
        clock.observe(42, 0xfffffff0, 10_000_000_000, 1_000_000_000)
        self.assertEqual(clock.observe(42, 4, 10_020_000_000, 1_020_000_000)[2], 0.)
        with self.assertRaisesRegex(ValueError, 'backwards'):
            clock.observe(42, 3, 10_030_000_000, 1_030_000_000)
        self.assertEqual(clock.observe(43, 3, 20_000_000_000, 2_000_000_000)[0], 20_000_000_000)


class PublicationTest(unittest.TestCase):
    def test_receiver_keeps_latest_values_and_rejects_expired_packets(self):
        sender, receiver = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        sender.setblocking(False); receiver.setblocking(False)
        try:
            send_packet(sender, 'stale', 1)
            time.sleep(.06)
            send_packet(sender, 'wheel', 1)
            send_packet(sender, 'wheel', 2)
            result = receive_latest(receiver, max_age=.05)
            self.assertEqual(set(result), {'wheel'})
            self.assertEqual(result['wheel'][1], 2)
        finally:
            sender.close(); receiver.close()

    def test_paused_worker_cannot_block_sender_and_socket_is_bounded(self):
        scripts = str(Path(__file__).resolve().parents[1]/'ros2_ws/src/rn_base/scripts')
        source = ("import sys,select\nsys.path.insert(0,"+repr(scripts)+")\n"
                  "from publication_ipc import worker_channel,receive_latest,send_packet\n"
                  "channel,parent,config=worker_channel()\nsend_packet(channel,'ready',True)\n"
                  "while True:\n select.select([channel],[],[],.05)\n"
                  " if 'stop' in receive_latest(channel):break\n")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'worker.py';path.write_text(source)
            worker = PublicationProcess(path, {})
            try:
                os.kill(worker.process.pid, signal.SIGSTOP)
                started = time.monotonic()
                for i in range(10000):worker.send('wheel', i)
                self.assertLess(time.monotonic()-started, 1.)
                self.assertGreater(worker.dropped, 0)
            finally:
                os.kill(worker.process.pid, signal.SIGCONT)
                worker.close()
            self.assertIsNotNone(worker.process.returncode)


if __name__ == '__main__':
    unittest.main()
