"""ROS 2 integration checks using PTYs only; no hardware is opened.

Run after sourcing the built workspace: python3 tests/test_ros_integration.py
"""
import os
import pty
import select
import signal
import subprocess
import tempfile
import threading
import time
import unittest
import json
import statistics

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, Empty, String
from ist_drive_interfaces.srv import ServoControl

STATE_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def sbus(mode="joy", swa=True, lost=False):
    channels = [992] * 16
    channels[1] = 1500
    channels[4] = {"joy": 172, "stop": 992, "navigation": 1811}[mode]
    channels[5] = 1811
    channels[6] = 172 if swa else 1811
    payload = sum(value << (11 * i) for i, value in enumerate(channels))
    return b"\x0f" + payload.to_bytes(22, "little") + bytes([12 if lost else 0, 0])


def crc(payload):
    value = 0xFFFF
    for byte in payload:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return value.to_bytes(2, "little")


class FakeMotorBus:
    def __init__(self, master, wire_baud=0):
        self.master = master
        self.regs = {(addr, reg): value for addr in range(1, 5)
                     for reg, value in {11: 480 + addr, 12: 300 + addr, 34: 0x1200 + addr}.items()}
        self.requests = []
        self.invalid = []
        self.error = None
        self.drop = lambda addr, reg, value: False
        self.read_drop = lambda addr, reg: False
        self.wire_baud = wire_baud
        self.events = []
        self.running = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        data = b""
        while self.running:
            if not select.select([self.master], [], [], 0.02)[0]:
                continue
            data += os.read(self.master, 1024)
            while len(data) >= 8:
                request, data = data[:8], data[8:]
                assert crc(request[:6]) == request[6:]
                addr, function = request[:2]
                reg = int.from_bytes(request[2:4], "big")
                value = int.from_bytes(request[4:6], "big")
                if self.wire_baud:
                    # Model request+reply serialization at 8N1 and an assumed
                    # 2ms driver turnaround. This is not a hardware measurement.
                    time.sleep((16 if function == 6 else 15) * 10 / self.wire_baud + 0.002)
                self.events.append((time.monotonic(), addr, function, reg, value))
                if function == 6:
                    if reg not in {0, 1, 2, 3, 4, 5, 6, 7, 10, 15, 19, 20, 21, 22, 24, 25} or (reg == 0 and value not in (0, 1, 2)) or (reg == 1 and not 50 <= value <= 65535):
                        self.invalid.append((addr, reg, value))
                        continue
                    dropped = self.drop(addr, reg, value)
                    self.requests.append((addr, reg, value, dropped))
                    if dropped:
                        continue
                    self.regs[addr, reg] = value
                    reply = request
                else:
                    if self.read_drop(addr, reg):
                        continue
                    value = self.regs.get((addr, reg), 0)
                    if reg == 9:
                        value = self.regs.get((addr, 1), 0) if self.regs.get((addr, 0), 2) != 2 else 0
                    reply = bytes([addr, 3, 2]) + value.to_bytes(2, "big")
                    reply += crc(reply)
                os.write(self.master, reply)

    def close(self):
        self.running = False
        self.thread.join(timeout=1)


class Integration(unittest.TestCase):
    def setUp(self):
        self.node = rclpy.create_node("integration_probe")
        self.processes = []
        self.logs = []
        self.fds = []
        self.buses = []
        self.namespace = "/test_" + self._testMethodName

    def tearDown(self):
        for process in reversed(self.processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        for bus in self.buses:
            bus.close()
        for fd in self.fds:
            os.close(fd)
        for log in self.logs:
            log.close()
        self.node.destroy_node()

    def port(self):
        master, slave = pty.openpty()
        self.fds.extend([master, slave])
        return master, os.ttyname(slave)

    def launch(self, package, executable, **parameters):
        path = os.path.join(get_package_prefix(package), "lib", package, executable)
        args = [path, "--ros-args", "-r", "__ns:=" + self.namespace]
        for key, value in parameters.items():
            args.extend(["-p", f"{key}:={value}"])
        log = tempfile.TemporaryFile(mode="w+")
        self.logs.append(log)
        process = subprocess.Popen(args, stdout=log, stderr=log)
        self.processes.append(process)
        return process

    def listen(self, kind, topic, qos=1):
        messages = []
        self.node.create_subscription(kind, self.namespace + "/" + topic,
                                      lambda msg: messages.append(msg), qos)
        return messages

    def publisher(self, kind, topic):
        return self.node.create_publisher(kind, self.namespace + "/" + topic, 1)

    def run_for(self, seconds, action=lambda: None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            action()
            rclpy.spin_once(self.node, timeout_sec=0.005)
            time.sleep(0.005)

    def test_radio_events_and_watchdog(self):
        master, port = self.port()
        modes = self.listen(String, "joy/requested_mode", STATE_QOS)
        switches = self.listen(Bool, "joy/swa", STATE_QOS)
        beats = self.listen(Empty, "joy/heartbeat")
        output = self.listen(Twist, "cmd_vel")
        actual = self.listen(String, "mode", STATE_QOS)
        nav = self.publisher(Twist, "move_base/cmd_vel")
        self.launch("radiolink_joy", "radiolink_joy_node", port=port)
        self.launch("ist_drive_controller", "drive_controller")
        self.run_for(1)
        self.run_for(0.8, lambda: os.write(master, sbus()))
        self.assertEqual([m.data for m in modes], ["joy"])
        self.assertEqual([m.data for m in switches], [True])
        self.assertGreater(len(beats), 10)
        self.assertGreater(output[-1].linear.x, 0)
        self.run_for(0.4, lambda: os.write(master, sbus(swa=False)))
        self.assertEqual([m.data for m in modes], ["joy"])
        self.assertEqual([m.data for m in switches], [True, False])
        self.run_for(0.4, lambda: os.write(master, sbus("stop", swa=False)))
        self.assertEqual([m.data for m in modes], ["joy", "stop"])
        self.assertEqual(actual[-1].data, "stop")
        self.assertEqual(output[-1].linear.x, 0)
        self.assertEqual(output[-1].angular.z, 0)
        self.assertEqual([m.data for m in switches], [True, False])
        command = Twist()
        command.linear.x = 0.2

        def navigation():
            os.write(master, sbus("navigation"))
            nav.publish(command)

        self.run_for(0.5, navigation)
        self.assertEqual([m.data for m in modes], ["joy", "stop", "navigation"])
        self.assertAlmostEqual(output[-1].linear.x, 0.2)
        # Keep navigation input alive while stopping only the SBUS stream.
        self.run_for(0.5, lambda: nav.publish(command))
        self.assertEqual(modes[-1].data, "stop")
        self.assertFalse(switches[-1].data)
        self.assertEqual(actual[-1].data, "stop")
        self.assertEqual(output[-1].linear.x, 0)
        self.run_for(0.5, navigation)
        self.assertEqual(actual[-1].data, "navigation")
        self.assertAlmostEqual(output[-1].linear.x, 0.2)
        self.run_for(0.3, lambda: os.write(master, sbus(lost=True)))
        self.assertEqual(modes[-1].data, "stop")
        self.assertFalse(switches[-1].data)
        self.assertEqual(output[-1].linear.x, 0)
        self.run_for(0.4, lambda: os.write(master, sbus()))
        # A late subscriber receives the current state without periodic publication.
        late = self.listen(Bool, "joy/swa", STATE_QOS)
        self.run_for(0.4, lambda: os.write(master, sbus()))
        self.assertEqual([m.data for m in late], [True])
        self.processes[0].kill()
        self.processes[0].wait()
        self.run_for(0.5)
        self.assertEqual(actual[-1].data, "stop")
        self.assertEqual(output[-1].linear.x, 0)

    def start_motor(self, **parameters):
        master, port = self.port()
        bus = FakeMotorBus(master, parameters.pop("wire_baud", 0))
        self.buses.append(bus)
        errors = self.listen(String, "motor/info", 5)
        pub = self.publisher(Twist, "cmd_vel")
        process = self.launch("mobile_rs485", "mobile_rs485_node", port=port, **parameters)
        self.run_for(10, lambda: pub.publish(Twist()))
        self.assertIsNone(process.poll())
        self.assertTrue(all(bus.regs.get((i, 0)) == 2 for i in range(1, 5)))
        self.assertFalse(bus.invalid)
        for i in range(1, 5):
            self.assertEqual(bus.regs[i, 5], 1)
            self.assertEqual(bus.regs[i, 21], 10)
            self.assertEqual(bus.regs.get((i, 24), 0), 0)
            self.assertEqual(bus.regs[i, 15], parameters.get("max_motor_rpm", 3000))
        return bus, errors, pub

    def test_startup_alarm_or_missing_reply_blocks_motion(self):
        for missing in (False, True):
            with self.subTest(missing=missing):
                self.namespace = "/startup_alarm_" + str(int(missing))
                master, port = self.port()
                bus = FakeMotorBus(master)
                self.buses.append(bus)
                if missing:
                    bus.read_drop = lambda addr, reg: addr == 3 and reg == 18
                else:
                    bus.regs[3, 18] = 0x1234  # Persistent fault, even after STOP.
                brakes = self.listen(Bool, "motor/brake", STATE_QOS)
                pub = self.publisher(Twist, "cmd_vel")
                process = self.launch("mobile_rs485", "mobile_rs485_node", port=port)
                command = Twist()
                command.linear.x = 0.2
                end = time.monotonic() + 14
                while process.poll() is None and time.monotonic() < end:
                    self.run_for(0.1, lambda: pub.publish(command))
                self.assertIsNotNone(process.poll())
                self.assertNotEqual(process.returncode, 0)
                self.assertTrue(brakes)
                self.assertFalse(any(not msg.data for msg in brakes))
                self.assertFalse(any(reg == 1 or (reg == 0 and value != 2)
                                     for _, reg, value, _ in bus.requests))
                self.assertEqual({e[1] for e in bus.events if e[2:4] == (3, 18)}, {1, 2, 3, 4})
                self.logs[-1].seek(0)
                log = self.logs[-1].read()
                self.assertIn("Startup alarm check failed addr=3", log)
                self.assertIn("reply=missing" if missing else "code=0x1234", log)

    def test_slow_voltage_temperature_and_startup_version(self):
        bus, info, pub = self.start_motor(wire_baud=19200)
        command = Twist()
        command.linear.x = 0.3
        # Cover two complete five-second sweeps, including the last drive/field.
        self.run_for(10.5, lambda: pub.publish(command))
        final_setup = max(e[0] for e in bus.events if e[2] == 6 and e[3] not in {0, 1})
        periods = []
        for addr in range(1, 5):
            version_reads = [e for e in bus.events if e[1:4] == (addr, 3, 34)]
            self.assertEqual(len(version_reads), 1)
            self.assertLess(final_setup, version_reads[0][0])
            first_run = min(e[0] for e in bus.events if e[1:4] == (addr, 6, 0) and e[4] != 2)
            alarm_reads_before_motion = [e for e in bus.events if e[1:4] == (addr, 3, 18) and e[0] < first_run]
            self.assertTrue(alarm_reads_before_motion)
            for reg, field, expected in ((11, "voltage_v", (480 + addr) / 10),
                                         (12, "temperature_c", (300 + addr) / 10)):
                reads = [e[0] for e in bus.events if e[1:4] == (addr, 3, reg)]
                self.assertGreaterEqual(len(reads), 2)
                for before, after in zip(reads, reads[1:]):
                    periods.append(after - before)
                    self.assertGreater(after - before, 4.4)
                    self.assertLess(after - before, 5.6)
                expected_message = f"diagnostic addr={addr} {field}={expected:.1f}"
                self.assertTrue(any(m.data == expected_message for m in info), expected_message)
        print(f"VOLTAGE_TEMPERATURE_PERIOD_SECONDS min={min(periods):.3f} max={max(periods):.3f}", flush=True)
        # No operation/target-RPM/stall/PID reads, and no PID/stall writes.
        self.assertFalse(any(e[2] == 3 and e[3] in {0, 8, 13, 14, 19} for e in bus.events))
        self.assertFalse(any(reg in {13, 14, 19} for _, reg, _, _ in bus.requests))
        # A missing slow diagnostic is explicitly unavailable, not a stale value.
        bus.read_drop = lambda addr, reg: addr == 1 and reg == 11
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline and not any(
                m.data == "diagnostic addr=1 voltage_v=unavailable" for m in info):
            self.run_for(0.05, lambda: pub.publish(command))
        self.assertTrue(any(m.data == "diagnostic addr=1 voltage_v=unavailable" for m in info))
        self.assertTrue(self.servo(0, False).success)
        self.assertFalse(bus.invalid)

    def test_speed_failure_threshold_and_reset(self):
        bus, errors, pub = self.start_motor()
        command = Twist()
        command.linear.x = 0.2
        attempts = [0]

        def intermittent(addr, reg, value):
            if addr == 2 and reg == 1 and value > 0:
                attempts[0] += 1
                return attempts[0] % 3 != 0
            return False

        bus.drop = intermittent
        self.run_for(3, lambda: pub.publish(command))
        self.assertGreater(attempts[0], 5)
        self.assertFalse(any("BL80R command failed" in e.data for e in errors))
        attempts[0] = 0

        def fail_speed(addr, reg, value):
            if addr == 2 and reg == 1 and value > 0:
                attempts[0] += 1
                return True
            return False

        bus.drop = fail_speed
        self.run_for(2.5, lambda: pub.publish(command))
        self.assertLessEqual(attempts[0], 5)
        self.assertTrue(any("BL80R command failed addr=2" in e.data for e in errors))
        self.assertTrue(all(bus.regs[i, 0] == 2 for i in range(1, 5)))
        self.assertFalse(bus.invalid)
        bus.drop = lambda *args: False
        self.run_for(0.5, lambda: pub.publish(command))
        self.assertTrue(all(bus.regs[i, 0] == 2 for i in range(1, 5)))

    def test_stop_write_failure_retries_and_latches(self):
        brakes = self.listen(Bool, "motor/brake", STATE_QOS)
        bus, errors, pub = self.start_motor()
        command = Twist()
        command.linear.x = 0.2
        self.run_for(1, lambda: pub.publish(command))
        failures = [0]

        def fail_stop(addr, reg, value):
            if addr == 2 and reg == 0 and value == 2 and failures[0] < 3:
                failures[0] += 1
                return True
            return False

        bus.drop = fail_stop
        # No command input: exercise the emergency/watchdog stop path.
        self.run_for(3.5)
        self.assertEqual(failures[0], 3)
        self.assertTrue(brakes[-1].data)
        self.assertTrue(any("모터 정지 명령 실패" in e.data for e in errors))
        self.assertTrue(all(bus.regs[i, 0] == 2 for i in range(1, 5)))
        self.assertFalse(bus.invalid)
        self.run_for(0.5, lambda: pub.publish(command))
        self.assertTrue(all(bus.regs[i, 0] == 2 for i in range(1, 5)))

    def servo(self, node_id, enabled):
        client = self.node.create_client(ServoControl, self.namespace + "/cmd/servo_control")
        self.assertTrue(client.wait_for_service(timeout_sec=2))
        future = client.call_async(ServoControl.Request(node_id=node_id, mode=enabled))
        end = time.monotonic() + 4
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.assertTrue(future.done())
        result = future.result()
        self.node.destroy_client(client)
        return result

    def test_servo_brake_reversal_and_minimum_speed(self):
        brakes = self.listen(Bool, "motor/brake", STATE_QOS)
        bus, errors, pub = self.start_motor(external_brake_enabled="true")
        self.assertFalse(brakes[-1].data)
        self.assertTrue(all(bus.regs.get((i, 7), 0) == 0 for i in range(1, 5)))
        command = Twist()
        command.linear.x = 0.2
        self.run_for(1.2, lambda: pub.publish(command))
        self.assertEqual([bus.regs[i, 0] for i in range(1, 5)], [0, 1, 0, 1])
        self.assertTrue(self.servo(1, False).success)
        self.run_for(0.8, lambda: pub.publish(command))
        self.assertEqual(bus.regs[1, 0], 2)
        self.assertEqual(bus.regs[2, 0], 1)
        self.assertFalse(self.servo(5, True).success)
        self.assertTrue(self.servo(1, True).success)
        self.run_for(0.1)
        self.assertEqual(bus.regs[1, 0], 2)  # enable does not replay stale input
        self.run_for(0.5, lambda: pub.publish(command))
        command.linear.x = -0.2
        self.run_for(1.5, lambda: pub.publish(command))
        self.assertEqual([bus.regs[i, 0] for i in range(1, 5)], [1, 0, 1, 0])
        self.assertTrue(self.servo(0, False).success)
        self.run_for(0.3, lambda: pub.publish(command))
        self.assertTrue(brakes[-1].data)
        self.assertTrue(all(bus.regs[i, 0] == 2 for i in range(1, 5)))
        self.assertTrue(self.servo(0, True).success)
        command.linear.x = 0.001  # below 50 motor RPM: no invented minimum movement
        self.run_for(0.5, lambda: pub.publish(command))
        self.assertTrue(all(bus.regs[i, 0] == 2 for i in range(1, 5)))
        self.assertFalse(bus.invalid)
        # Inject an unspecified alarm code: latch it, request BRK, reject enable.
        bus.regs[1, 18] = 0x1234
        self.run_for(2.8, lambda: pub.publish(command))
        self.assertTrue(brakes[-1].data)
        self.assertFalse(self.servo(0, True).success)
        self.assertTrue(any("4660" in m.data for m in errors))
        self.assertFalse(bus.invalid)

    def test_setup_readback_failure_keeps_brake(self):
        master, port = self.port()
        bus = FakeMotorBus(master)
        self.buses.append(bus)
        bus.drop = lambda addr, reg, value: reg == 5
        brakes = self.listen(Bool, "motor/brake", STATE_QOS)
        process = self.launch("mobile_rs485", "mobile_rs485_node", port=port)
        self.run_for(3)
        self.assertIsNotNone(process.poll())
        self.assertNotEqual(process.returncode, 0)
        self.assertFalse(any(not m.data for m in brakes))
        self.assertFalse(any(reg == 0 and value in (0, 1) for _, reg, value, _ in bus.requests))
        self.assertFalse(bus.invalid)

    def test_invalid_bl40_settings_rejected_without_io(self):
        master, port = self.port()
        for parameters in ({"baud": 14400}, {"baud": 115200}, {"current_limit_a": 15.0}, {"pole_pairs": 16}, {"accel_time_ms": 10001}):
            process = self.launch("mobile_rs485", "mobile_rs485_node", port=port, **parameters)
            process.wait(timeout=3)
            self.assertNotEqual(process.returncode, 0)
        self.assertFalse(select.select([master], [], [], 0)[0])

    def test_19200_command_and_stop_timing(self):
        bus, errors, pub = self.start_motor(wire_baud=19200, baud=19200,
            max_motor_rpm=4500,  # Keep the previous timing benchmark's 2m/s load unchanged.
            profile_accel_rpm_s=150.0, profile_decel_rpm_s=300.0,
            profile_stop_decel_rpm_s=150.0)
        command = Twist()
        command.linear.x = 2.0
        start = time.monotonic()
        self.run_for(1.8, lambda: pub.publish(command))
        runs = [e for e in bus.events if e[0] >= start and e[2:4] == (6, 0) and e[4] != 2]
        self.assertEqual({e[1] for e in runs}, {1, 2, 3, 4})
        speeds = [e[0] for e in bus.events if start < e[0] < start + 1.2 and e[1:4] == (1, 6, 1)]
        intervals = [(b - a) * 1000 for a, b in zip(speeds, speeds[1:])]
        stop_start = time.monotonic()
        self.run_for(2.8, lambda: pub.publish(Twist()))
        stops = [e for e in bus.events if e[0] >= stop_start and e[2:] == (6, 0, 2)]
        self.assertEqual({e[1] for e in stops}, {1, 2, 3, 4})
        service_ms = []
        client = self.node.create_client(ServoControl, self.namespace + "/cmd/servo_control")
        self.assertTrue(client.wait_for_service(timeout_sec=2))
        def call_servo(enabled):
            future = client.call_async(ServoControl.Request(node_id=0, mode=enabled))
            end = time.monotonic() + 3
            while not future.done() and time.monotonic() < end:
                # Keep input fresh: a STOP service must not wait for cmd timeout.
                if not enabled:
                    pub.publish(command)
                rclpy.spin_once(self.node, timeout_sec=0.005)
            self.assertTrue(future.done())
            if not future.result().success:
                self.logs[-1].seek(0)
                self.fail(future.result().message + "\n" + self.logs[-1].read())
        for _ in range(4):
            self.run_for(0.5, lambda: pub.publish(command))
            before = time.monotonic()
            call_servo(False)
            service_ms.append((time.monotonic() - before) * 1000)
            self.assertTrue(all(bus.regs[i, 0] == 2 for i in range(1, 5)))
            call_servo(True)
        result = {
            "startup_all_run_ack_ms": round(max(e[0] for e in runs) * 1000 - start * 1000, 1),
            "speed_update_median_ms": round(statistics.median(intervals), 1),
            "speed_update_max_ms": round(max(intervals), 1),
            "normal_stop_all_ack_ms_from_2mps": round((max(e[0] for e in stops) - stop_start) * 1000, 1),
            "servo_disable_response_ms": [round(t, 1) for t in service_ms],
        }
        print("TIMING_19200 " + json.dumps(result), flush=True)
        self.assertFalse(bus.invalid)
        self.assertFalse(any("실패" in m.data or "불일치" in m.data for m in errors))
        self.assertLess(max(service_ms), 450, result)
        self.assertLess(result["startup_all_run_ack_ms"], 300, result)
        self.assertLess(result["speed_update_max_ms"], 250, result)
        # A missing feedback reply must not queue a full four/eight-read round
        # ahead of ServoControl. Keep motion input alive during the request.
        self.run_for(0.6, lambda: pub.publish(command))
        dropped = threading.Event()
        def lose_one_read(addr, reg):
            if reg == 9 and not dropped.is_set():
                dropped.set()
                return True
            return False
        bus.read_drop = lose_one_read
        deadline = time.monotonic() + 2
        while not dropped.is_set() and time.monotonic() < deadline:
            self.run_for(0.01, lambda: pub.publish(command))
        self.assertTrue(dropped.is_set())
        # Do not include discovery or let it hide the in-flight timeout.
        self.assertTrue(client.service_is_ready())
        before = time.monotonic()
        call_servo(False)
        failed_read_ms = (time.monotonic() - before) * 1000
        self.node.destroy_client(client)
        print(f"TIMING_19200_STOP_DURING_LOST_READ_MS {failed_read_ms:.1f}", flush=True)
        self.assertLess(failed_read_ms, 500)


if __name__ == "__main__":
    rclpy.init()
    try:
        unittest.main(verbosity=2)
    finally:
        rclpy.shutdown()
