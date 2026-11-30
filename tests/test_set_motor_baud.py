"""BL80R baud setup checks against a baud-aware Linux PTY, never real hardware.

Run after sourcing the built workspace: python3 tests/test_set_motor_baud.py
"""
import fcntl
import os
import pty
import select
import struct
import termios
import subprocess
import threading
import unittest

from ament_index_python.packages import get_package_prefix

BAUD_REGISTERS = {9600: 0, 19200: 2}
REGISTER_BAUDS = {value: baud for baud, value in BAUD_REGISTERS.items()}


def crc(data):
    result = 0xFFFF
    for byte in data:
        result ^= byte
        for _ in range(8):
            result = (result >> 1) ^ (0xA001 if result & 1 else 0)
    return result.to_bytes(2, "little")


class BaudDrive:
    def __init__(self, bauds=(9600, 9600, 9600, 9600)):
        self.master, self.slave = pty.openpty()
        self.port = os.ttyname(self.slave)
        self.bauds = dict(enumerate(bauds, 1))
        self.behaviors = {}
        self.registers = {(addr, reg): value for addr, baud in self.bauds.items()
                          for reg, value in {0: 2, 6: BAUD_REGISTERS.get(baud, 0), 9: 0}.items()}
        self.requests = []
        self.writes = []
        self.errors = []
        self.running = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        data = b""
        try:
            while self.running:
                if not select.select([self.master], [], [], 0.01)[0]:
                    continue
                data += os.read(self.master, 1024)
                while len(data) >= 8:
                    request, data = data[:8], data[8:]
                    if crc(request[:6]) != request[6:]:
                        raise ValueError(f"Invalid request CRC: {request!r}")
                    addr, function, reg, value = struct.unpack(">BBHH", request[:6])
                    # PTYs do not enforce physical baud; explicitly inspect the host's
                    # termios setting and ignore requests at a mismatched rate.
                    settings = termios.tcgetattr(self.slave)
                    rates = {termios.B9600: 9600, termios.B19200: 19200}
                    input_baud, output_baud = rates.get(settings[4]), rates.get(settings[5])
                    self.requests.append((addr, function, reg, value, output_baud))
                    if input_baud != self.bauds.get(addr) or output_baud != self.bauds.get(addr):
                        continue
                    if function == 3 and value == 1 and (addr, reg) in self.registers:
                        reply = bytes([addr, 3, 2]) + self.registers[addr, reg].to_bytes(2, "big")
                        reply += crc(reply)
                    elif function == 6:
                        self.writes.append((addr, reg, value))
                        if reg != 6 or value not in REGISTER_BAUDS:
                            raise ValueError(f"Unexpected write: {request!r}")
                        if self.behaviors.get(addr) != "ack_only":
                            self.registers[addr, 6] = value
                            if self.behaviors.get(addr) != "deferred":
                                self.bauds[addr] = REGISTER_BAUDS[value]
                        if self.behaviors.get(addr) == "lost_ack":
                            continue
                        reply = request
                    else:
                        raise ValueError(f"Unexpected request: {request!r}")
                    os.write(self.master, reply)
        except Exception as error:
            self.errors.append(error)

    def close(self):
        self.running = False
        self.thread.join(timeout=1)
        os.close(self.slave)
        os.close(self.master)
        if self.errors:
            raise AssertionError(self.errors)


class BaudSetup(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.binary = os.path.join(get_package_prefix("mobile_rs485"),
                                  "lib", "mobile_rs485", "set_motor_baud")

    def drive(self, **kwargs):
        drive = BaudDrive(**kwargs)
        self.addCleanup(drive.close)
        return drive

    def run_setup(self, drive, target=19200):
        return subprocess.run([self.binary, str(target), drive.port],
                              capture_output=True, text=True, timeout=12)

    def test_default_and_single_baud_argument_configure_all_four(self):
        if os.path.lexists("/dev/ttyRS485"):
            self.skipTest("Never replace an existing real device")
        for arguments in ([], ["19200"]):
            with self.subTest(arguments=arguments):
                drive = self.drive()
                os.symlink(drive.port, "/dev/ttyRS485")
                try:
                    result = subprocess.run([self.binary] + arguments,
                                            capture_output=True, text=True, timeout=12)
                finally:
                    os.unlink("/dev/ttyRS485")
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertEqual(drive.writes, [(i, 6, 2) for i in range(1, 5)])
                self.assertTrue(all(baud == 19200 for baud in drive.bauds.values()))

    def test_mixed_bauds_skip_already_configured_and_rerun_is_read_only(self):
        drive = self.drive(bauds=(9600, 19200, 9600, 19200))
        result = self.run_setup(drive)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(drive.writes, [(1, 6, 2), (3, 6, 2)])
        self.assertIn("SKIP addr=2", result.stdout)
        self.assertIn("SKIP addr=4", result.stdout)
        self.assertEqual(self.run_setup(drive).returncode, 0)
        self.assertEqual(drive.writes, [(1, 6, 2), (3, 6, 2)])

    def test_supported_targets_keep_documented_register_values(self):
        drive = self.drive()
        for target in (19200, 9600, 19200):
            result = self.run_setup(drive, target)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertTrue(all(baud == target for baud in drive.bauds.values()))
        self.assertEqual(len(drive.writes), 12)
        self.assertEqual([value for _, _, value in drive.writes], [2] * 4 + [0] * 4 + [2] * 4)

    def test_missing_motor_fails_but_other_motors_are_configured(self):
        drive = self.drive(bauds=(9600, 0, 19200, 9600))
        result = self.run_setup(drive)
        self.assertEqual(result.returncode, 1)
        self.assertEqual(drive.writes, [(1, 6, 2), (4, 6, 2)])
        self.assertIn("verified=3", result.stdout)
        self.assertIn("failed=1", result.stdout)
        self.assertEqual({request[4] for request in drive.requests}, {9600, 19200})

    def test_lost_write_echo_verifies_without_rewriting(self):
        drive = self.drive()
        drive.behaviors[1] = "lost_ack"
        result = self.run_setup(drive)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(drive.writes, [(i, 6, 2) for i in range(1, 5)])
        self.assertIn("not confirmed", result.stdout)

    def test_power_cycle_required_is_not_reported_as_verified(self):
        drive = self.drive()
        drive.behaviors[3] = "deferred"
        result = self.run_setup(drive)
        self.assertEqual(result.returncode, 3, result.stdout + result.stderr)
        self.assertEqual(drive.writes, [(i, 6, 2) for i in range(1, 5)])
        self.assertIn("NOT YET VERIFIED addr=3", result.stderr)
        self.assertEqual(self.run_setup(drive).returncode, 3)
        self.assertEqual(len(drive.writes), 4)
        drive.bauds[3] = 19200  # Simulated power cycle applies the saved register.
        self.assertEqual(self.run_setup(drive).returncode, 0)
        self.assertEqual(len(drive.writes), 4)

    def test_ack_without_applying_setting_fails(self):
        drive = self.drive()
        drive.behaviors[2] = "ack_only"
        result = self.run_setup(drive)
        self.assertEqual(result.returncode, 1)
        self.assertNotIn("VERIFIED addr=2", result.stdout)
        self.assertEqual(len(drive.writes), 4)

    def test_running_or_nonzero_feedback_refuses_write(self):
        drive = self.drive()
        drive.registers[1, 0] = 0
        drive.registers[3, 9] = 10
        result = self.run_setup(drive)
        self.assertEqual(result.returncode, 1)
        self.assertEqual(drive.writes, [(2, 6, 2), (4, 6, 2)])
        self.assertIn("must already be stopped", result.stderr)

    def test_invalid_arguments_send_nothing(self):
        drive = self.drive()
        for target in (14400, 115200, "19200junk", 0):
            self.assertEqual(self.run_setup(drive, target).returncode, 2)
        result = subprocess.run([self.binary, drive.port, "1", "9600", "19200"],
                                capture_output=True, timeout=3)
        self.assertEqual(result.returncode, 2)
        self.assertEqual(drive.requests, [])

    def test_pending_other_baud_setting_is_not_overwritten(self):
        drive = self.drive()
        drive.registers[1, 6] = 1
        result = self.run_setup(drive)
        self.assertEqual(result.returncode, 1)
        self.assertEqual(drive.writes, [(i, 6, 2) for i in (2, 3, 4)])

    def test_busy_port_never_sends_requests(self):
        drive = self.drive()
        fcntl.flock(drive.slave, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result = self.run_setup(drive)
        self.assertEqual(result.returncode, 1)
        self.assertEqual(drive.requests, [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
