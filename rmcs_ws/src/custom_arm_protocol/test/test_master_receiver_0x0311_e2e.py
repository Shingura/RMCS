#!/usr/bin/env python3
"""Pure-software PTY E2E test for main-arm 0x0311 ImageTransmissionLink -> CustomArmTerminalReceiver."""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
import pty
import queue
import re
import signal
import struct
import subprocess
import tempfile
import threading
import time
import unittest

DJI_CRC8_TABLE = (
    0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83, 0xC2, 0x9C, 0x7E, 0x20, 0xA3, 0xFD, 0x1F, 0x41,
    0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E, 0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC,
    0x23, 0x7D, 0x9F, 0xC1, 0x42, 0x1C, 0xFE, 0xA0, 0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,
    0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D, 0x7C, 0x22, 0xC0, 0x9E, 0x1D, 0x43, 0xA1, 0xFF,
    0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5, 0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07,
    0xDB, 0x85, 0x67, 0x39, 0xBA, 0xE4, 0x06, 0x58, 0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,
    0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6, 0xA7, 0xF9, 0x1B, 0x45, 0xC6, 0x98, 0x7A, 0x24,
    0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B, 0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9,
    0x8C, 0xD2, 0x30, 0x6E, 0xED, 0xB3, 0x51, 0x0F, 0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,
    0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92, 0xD3, 0x8D, 0x6F, 0x31, 0xB2, 0xEC, 0x0E, 0x50,
    0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C, 0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE,
    0x32, 0x6C, 0x8E, 0xD0, 0x53, 0x0D, 0xEF, 0xB1, 0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,
    0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49, 0x08, 0x56, 0xB4, 0xEA, 0x69, 0x37, 0xD5, 0x8B,
    0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4, 0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16,
    0xE9, 0xB7, 0x55, 0x0B, 0x88, 0xD6, 0x34, 0x6A, 0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,
    0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7, 0xB6, 0xE8, 0x0A, 0x54, 0xD7, 0x89, 0x6B, 0x35,
)

DJI_CRC16_TABLE = (
    0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF, 0x8C48, 0x9DC1, 0xAF5A, 0xBED3,
    0xCA6C, 0xDBE5, 0xE97E, 0xF8F7, 0x1081, 0x0108, 0x3393, 0x221A, 0x56A5, 0x472C, 0x75B7, 0x643E,
    0x9CC9, 0x8D40, 0xBFDB, 0xAE52, 0xDAED, 0xCB64, 0xF9FF, 0xE876, 0x2102, 0x308B, 0x0210, 0x1399,
    0x6726, 0x76AF, 0x4434, 0x55BD, 0xAD4A, 0xBCC3, 0x8E58, 0x9FD1, 0xEB6E, 0xFAE7, 0xC87C, 0xD9F5,
    0x3183, 0x200A, 0x1291, 0x0318, 0x77A7, 0x662E, 0x54B5, 0x453C, 0xBDCB, 0xAC42, 0x9ED9, 0x8F50,
    0xFBEF, 0xEA66, 0xD8FD, 0xC974, 0x4204, 0x538D, 0x6116, 0x709F, 0x0420, 0x15A9, 0x2732, 0x36BB,
    0xCE4C, 0xDFC5, 0xED5E, 0xFCD7, 0x8868, 0x99E1, 0xAB7A, 0xBAF3, 0x5285, 0x430C, 0x7197, 0x601E,
    0x14A1, 0x0528, 0x37B3, 0x263A, 0xDECD, 0xCF44, 0xFDDF, 0xEC56, 0x98E9, 0x8960, 0xBBFB, 0xAA72,
    0x6306, 0x728F, 0x4014, 0x519D, 0x2522, 0x34AB, 0x0630, 0x17B9, 0xEF4E, 0xFEC7, 0xCC5C, 0xDDD5,
    0xA96A, 0xB8E3, 0x8A78, 0x9BF1, 0x7387, 0x620E, 0x5095, 0x411C, 0x35A3, 0x242A, 0x16B1, 0x0738,
    0xFFCF, 0xEE46, 0xDCDD, 0xCD54, 0xB9EB, 0xA862, 0x9AF9, 0x8B70, 0x8408, 0x9581, 0xA71A, 0xB693,
    0xC22C, 0xD3A5, 0xE13E, 0xF0B7, 0x0840, 0x19C9, 0x2B52, 0x3ADB, 0x4E64, 0x5FED, 0x6D76, 0x7CFF,
    0x9489, 0x8500, 0xB79B, 0xA612, 0xD2AD, 0xC324, 0xF1BF, 0xE036, 0x18C1, 0x0948, 0x3BD3, 0x2A5A,
    0x5EE5, 0x4F6C, 0x7DF7, 0x6C7E, 0xA50A, 0xB483, 0x8618, 0x9791, 0xE32E, 0xF2A7, 0xC03C, 0xD1B5,
    0x2942, 0x38CB, 0x0A50, 0x1BD9, 0x6F66, 0x7EEF, 0x4C74, 0x5DFD, 0xB58B, 0xA402, 0x9699, 0x8710,
    0xF3AF, 0xE226, 0xD0BD, 0xC134, 0x39C3, 0x284A, 0x1AD1, 0x0B58, 0x7FE7, 0x6E6E, 0x5CF5, 0x4D7C,
    0xC60C, 0xD785, 0xE51E, 0xF497, 0x8028, 0x91A1, 0xA33A, 0xB2B3, 0x4A44, 0x5BCD, 0x6956, 0x78DF,
    0x0C60, 0x1DE9, 0x2F72, 0x3EFB, 0xD68D, 0xC704, 0xF59F, 0xE416, 0x90A9, 0x8120, 0xB3BB, 0xA232,
    0x5AC5, 0x4B4C, 0x79D7, 0x685E, 0x1CE1, 0x0D68, 0x3FF3, 0x2E7A, 0xE70E, 0xF687, 0xC41C, 0xD595,
    0xA12A, 0xB0A3, 0x8238, 0x93B1, 0x6B46, 0x7ACF, 0x4854, 0x59DD, 0x2D62, 0x3CEB, 0x0E70, 0x1FF9,
    0xF78F, 0xE606, 0xD49D, 0xC514, 0xB1AB, 0xA022, 0x92B9, 0x8330, 0x7BC7, 0x6A4E, 0x58D5, 0x495C,
    0x3DE3, 0x2C6A, 0x1EF1, 0x0F78,
)


def dji_crc8(data: bytes) -> int:
    crc = 0xFF
    for byte in data:
        crc = DJI_CRC8_TABLE[crc ^ byte]
    return crc


def dji_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc = ((crc >> 8) ^ DJI_CRC16_TABLE[(crc ^ byte) & 0xFF]) & 0xFFFF
    return crc


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_custom_arm_uplink(
    seq: int,
    mode: int,
    enable: bool,
    estop: bool,
    gripper_closed: bool,
    angles: tuple[float, ...],
) -> bytes:
    assert len(angles) == 7
    flags = (1 if enable else 0) | ((1 if estop else 0) << 1) | ((1 if gripper_closed else 0) << 2)
    header = struct.pack("<2sBBHH", b"OW", 1, 0x01, seq & 0xFFFF, 32)
    body = struct.pack("<BBH7f", mode, 0, flags, *angles)
    crc = crc16_ccitt_false(header + body)
    return header + body + struct.pack("<H", crc)


def wrap_referee_frame(command_id: int, seq: int, payload: bytes) -> bytes:
    hdr_wo_crc8 = struct.pack("<BHB", 0xA5, len(payload), seq & 0xFF)
    hdr = hdr_wo_crc8 + struct.pack("<B", dji_crc8(hdr_wo_crc8))
    body = hdr + struct.pack("<H", command_id) + payload
    return body + struct.pack("<H", dji_crc16(body))


RX_STATUS_RE = re.compile(
    r"^RX_STATUS state=(\S+) active=(\d) gripper=(\d) "
    r"j0=(\S+) j1=(\S+) j2=(\S+) j3=(\S+) j4=(\S+) j5=(\S+) j6=(\S+)$"
)


@dataclass(frozen=True)
class RxStatus:
    state: str
    active: bool
    gripper: bool
    joints: tuple[float, ...]


class MasterReceiverHarnessRunner:
    """Runs rmcs_executor wired to a Linux PTY pair simulating the image-transmission UART."""

    def __init__(self) -> None:
        self._tmpdir = tempfile.TemporaryDirectory(prefix="rmcs_master_0311_")
        self.yaml_path = os.path.join(self._tmpdir.name, "params.yaml")
        self.master_fd, self.slave_fd = pty.openpty()
        self.slave_path = os.ttyname(self.slave_fd)
        self._proc: subprocess.Popen[str] | None = None
        self._status_queue: queue.Queue[RxStatus] = queue.Queue()
        self._reader_thread: threading.Thread | None = None
        self._ref_seq = 0

    def __enter__(self) -> "MasterReceiverHarnessRunner":
        yaml_text = f"""rmcs_executor:
  ros__parameters:
    update_rate: 1000.0
    components:
      - rmcs_core::referee::ImageTransmissionLink -> image_transmission
      - rmcs_core::controller::arm::CustomArmTerminalReceiver -> custom_arm_receiver
      - rmcs_core::controller::arm::CustomArmReceiverTestHarness -> custom_arm_rx_harness

image_transmission:
  ros__parameters:
    path: "{self.slave_path}"

custom_arm_receiver:
  ros__parameters:
    watchdog_timeout_ms: 250.0
    seq_resync_timeout_ms: 1000.0
    max_engage_joint_error_rad: 0.25
"""
        with open(self.yaml_path, "w", encoding="utf-8") as f:
            f.write(yaml_text)

        self._proc = subprocess.Popen(
            [
                "ros2",
                "run",
                "rmcs_executor",
                "rmcs_executor",
                "--ros-args",
                "--params-file",
                self.yaml_path,
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
        )

        self._reader_thread = threading.Thread(target=self._read_stdout, daemon=True)
        self._reader_thread.start()
        return self

    def _read_stdout(self) -> None:
        assert self._proc is not None and self._proc.stdout is not None
        for line in self._proc.stdout:
            line = line.strip()
            m = RX_STATUS_RE.match(line)
            if m:
                joints = tuple(float(m.group(4 + i)) for i in range(7))
                self._status_queue.put(
                    RxStatus(
                        state=m.group(1),
                        active=(m.group(2) == "1"),
                        gripper=(m.group(3) == "1"),
                        joints=joints,
                    )
                )

    def send_raw(self, data: bytes) -> None:
        os.write(self.master_fd, data)

    def send_referee(self, command_id: int, payload: bytes) -> None:
        self._ref_seq = (self._ref_seq + 1) & 0xFF
        self.send_raw(wrap_referee_frame(command_id, self._ref_seq, payload))

    def wait_for(self, predicate, timeout_s: float = 4.0) -> RxStatus:
        deadline = time.monotonic() + timeout_s
        last: RxStatus | None = None
        while time.monotonic() < deadline:
            remaining = max(0.01, deadline - time.monotonic())
            try:
                status = self._status_queue.get(timeout=min(0.2, remaining))
                last = status
                if predicate(status):
                    return status
            except queue.Empty:
                continue
        raise AssertionError(f"timed out waiting for RX_STATUS condition; last={last}")

    def drain_recent(self, duration_s: float) -> list[RxStatus]:
        items: list[RxStatus] = []
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            try:
                items.append(self._status_queue.get(timeout=0.05))
            except queue.Empty:
                continue
        return items

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        if self._proc is not None and self._proc.poll() is None:
            try:
                os.killpg(self._proc.pid, signal.SIGTERM)
                self._proc.wait(timeout=3.0)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    os.killpg(self._proc.pid, signal.SIGKILL)
                    self._proc.wait(timeout=2.0)
                except Exception:
                    pass
        if self._reader_thread is not None:
            self._reader_thread.join(timeout=1.0)
        if self._proc is not None and self._proc.stdout is not None:
            self._proc.stdout.close()
        for fd in (self.master_fd, self.slave_fd):
            try:
                os.close(fd)
            except OSError:
                pass
        self._tmpdir.cleanup()


class MasterReceiver0311E2ETest(unittest.TestCase):
    def test_full_0x0311_pty_pipeline(self) -> None:
        with MasterReceiverHarnessRunner() as runner:
            # 1. Startup -> waiting; noise + legacy 0x0302 must keep state=waiting.
            st0 = runner.wait_for(lambda s: s.state == "waiting")
            self.assertFalse(st0.active)

            runner.send_raw(b"\x01\x02\xff\x00noise_bytes\xa5\x00")
            runner.send_referee(0x0302, b"\x11\x22" * 15)
            observed = runner.drain_recent(0.20)
            self.assertTrue(all(s.state == "waiting" and not s.active for s in observed))

            # 2. Unaligned 0x0311 (joint_1=0.80 rad vs actual 0.0 > 0.25) -> waiting_alignment.
            far_angles = (0.80, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            runner.send_referee(
                0x0311,
                encode_custom_arm_uplink(
                    seq=10, mode=1, enable=True, estop=False, gripper_closed=False, angles=far_angles
                ),
            )
            st_align = runner.wait_for(lambda s: s.state == "waiting_alignment")
            self.assertFalse(st_align.active)
            self.assertTrue(all(math.isnan(v) for v in st_align.joints))

            # 3. Aligned 0x0311 (within 0.25 rad) -> active, then fast motion + gripper toggle.
            near_angles = (0.10, -0.05, 0.15, -0.10, 0.08, 0.12, -0.04)
            runner.send_referee(
                0x0311,
                encode_custom_arm_uplink(
                    seq=11, mode=1, enable=True, estop=False, gripper_closed=False, angles=near_angles
                ),
            )
            st_active = runner.wait_for(lambda s: s.state == "active" and s.active)
            for got, exp in zip(st_active.joints, near_angles):
                self.assertAlmostEqual(got, exp, places=3)

            ramped_angles = (0.90, -0.75, 0.45, -1.20, 0.65, -0.30, 0.55)
            runner.send_referee(
                0x0311,
                encode_custom_arm_uplink(
                    seq=12, mode=1, enable=True, estop=False, gripper_closed=True, angles=ramped_angles
                ),
            )
            st_ramped = runner.wait_for(
                lambda s: s.active and s.gripper and abs(s.joints[0] - 0.90) < 1e-3
            )
            for got, exp in zip(st_ramped.joints, ramped_angles):
                self.assertAlmostEqual(got, exp, places=3)

            # 4. Inner OW CRC-16 bit-flip inside valid DJI 0x0311 frame AND older reordered seq=9
            # must both be rejected without altering ramped_angles.
            bad_inner = bytearray(
                encode_custom_arm_uplink(
                    seq=13,
                    mode=1,
                    enable=True,
                    estop=False,
                    gripper_closed=False,
                    angles=(-1.0,) * 7,
                )
            )
            bad_inner[16] ^= 0x08
            runner.send_referee(0x0311, bytes(bad_inner))
            runner.send_referee(
                0x0311,
                encode_custom_arm_uplink(
                    seq=9, mode=1, enable=True, estop=False, gripper_closed=False, angles=(0.0,) * 7
                ),
            )
            after_bad = runner.drain_recent(0.15)
            self.assertGreater(len(after_bad), 0)
            for s in after_bad:
                self.assertTrue(s.active)
                self.assertTrue(s.gripper)
                self.assertAlmostEqual(s.joints[0], 0.90, places=3)

            # 5. ESTOP -> immediate estop, active=0, targets NaN.
            runner.send_referee(
                0x0311,
                encode_custom_arm_uplink(
                    seq=14, mode=1, enable=True, estop=True, gripper_closed=True, angles=ramped_angles
                ),
            )
            st_estop = runner.wait_for(lambda s: s.state == "estop" and not s.active)
            self.assertTrue(all(math.isnan(v) for v in st_estop.joints))

            # 6. Watchdog timeout (>250ms silence) -> timeout, active=0, targets NaN.
            st_timeout = runner.wait_for(lambda s: s.state == "timeout" and not s.active, timeout_s=1.5)
            self.assertTrue(all(math.isnan(v) for v in st_timeout.joints))

            # 7. Silence > 1.0s then sender reboots at seq=0 (aligned near 0.0) -> resync & active.
            time.sleep(1.1)
            reboot_angles = (0.05, -0.05, 0.02, 0.0, -0.03, 0.04, -0.02)
            runner.send_referee(
                0x0311,
                encode_custom_arm_uplink(
                    seq=0, mode=1, enable=True, estop=False, gripper_closed=False, angles=reboot_angles
                ),
            )
            st_recovered = runner.wait_for(lambda s: s.state == "active" and s.active)
            self.assertFalse(st_recovered.gripper)
            for got, exp in zip(st_recovered.joints, reboot_angles):
                self.assertAlmostEqual(got, exp, places=3)


if __name__ == "__main__":
    unittest.main()
