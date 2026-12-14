#!/usr/bin/env python3
"""Comprehensive pure-software E2E test suite for custom_arm_protocol + rmcs_terminal_bridge."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import os
import random
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest

IPC_HEADER_FMT = ">2sBBHHQQq"
IPC_HEADER_SIZE = struct.calcsize(IPC_HEADER_FMT)
IPC_MAGIC = b"TL"
IPC_PROTO_VERSION = 1

MSG_HELLO = 1
MSG_HELLO_ACK = 2
MSG_UP_DATA = 3
MSG_HEALTH = 6

CAP_UP_DATA = 1 << 0
CAP_DOWN_DATA = 1 << 1
CAP_HEALTH = 1 << 2

CHANNEL_CUSTOM_CONTROL = 1

ARM_MAGIC = b"OW"
ARM_VERSION = 1
ARM_MSG_UPLINK = 0x01
ARM_BODY_LEN = 32
ARM_FRAME_SIZE = 42

MODE_IDLE = 0
MODE_JOINT_SYNC = 1

FLAG_ENABLE = 1 << 0
FLAG_ESTOP = 1 << 1
FLAG_GRIPPER_CLOSED = 1 << 2


def encode_varint(value: int) -> bytes:
    out = bytearray()
    while True:
        byte = value & 0x7F
        value >>= 7
        if value:
            out.append(byte | 0x80)
        else:
            out.append(byte)
            return bytes(out)


def decode_varint(buf: bytes, pos: int) -> tuple[int, int]:
    result = 0
    shift = 0
    while True:
        if pos >= len(buf):
            raise ValueError("truncated varint")
        b = buf[pos]
        pos += 1
        result |= (b & 0x7F) << shift
        if not (b & 0x80):
            return result, pos
        shift += 7
        if shift >= 64:
            raise ValueError("varint overflow")


def parse_protobuf_fields(buf: bytes) -> dict[int, list[int | bytes]]:
    fields: dict[int, list[int | bytes]] = {}
    pos = 0
    while pos < len(buf):
        tag, pos = decode_varint(buf, pos)
        field_num = tag >> 3
        wire_type = tag & 0x07
        if wire_type == 0:
            val, pos = decode_varint(buf, pos)
            fields.setdefault(field_num, []).append(val)
        elif wire_type == 2:
            length, pos = decode_varint(buf, pos)
            if pos + length > len(buf):
                raise ValueError("truncated length-delimited field")
            fields.setdefault(field_num, []).append(buf[pos : pos + length])
            pos += length
        elif wire_type == 1:
            if pos + 8 > len(buf):
                raise ValueError("truncated 64-bit field")
            pos += 8
        elif wire_type == 5:
            if pos + 4 > len(buf):
                raise ValueError("truncated 32-bit field")
            pos += 4
        else:
            raise ValueError(f"unsupported wire_type={wire_type}")
    return fields


def encode_hello_body(proto_version: int, capabilities: int, client_version: str) -> bytes:
    out = bytearray()
    out.extend(b"\x08" + encode_varint(proto_version))
    out.extend(b"\x10" + encode_varint(capabilities))
    cv = client_version.encode("utf-8")
    out.extend(b"\x1a" + encode_varint(len(cv)) + cv)
    return bytes(out)


def pack_ipc_frame(msg_type: int, session_id: int, seq: int, body: bytes) -> bytes:
    header = struct.pack(
        IPC_HEADER_FMT,
        IPC_MAGIC,
        IPC_PROTO_VERSION,
        msg_type,
        0,
        len(body),
        session_id,
        seq,
        time.monotonic_ns(),
    )
    return header + body


def unpack_ipc_frame(raw: bytes) -> tuple[int, int, int, bytes]:
    if len(raw) < IPC_HEADER_SIZE:
        raise ValueError(f"IPC frame too short: {len(raw)}")
    magic, version, msg_type, _flags, body_len, session_id, seq, _t_ns = struct.unpack(
        IPC_HEADER_FMT, raw[:IPC_HEADER_SIZE]
    )
    if magic != IPC_MAGIC:
        raise ValueError(f"bad IPC magic: {magic!r}")
    if version != IPC_PROTO_VERSION:
        raise ValueError(f"bad IPC proto_version: {version}")
    if len(raw) != IPC_HEADER_SIZE + body_len:
        raise ValueError(f"IPC body_len mismatch: header={body_len} actual={len(raw) - IPC_HEADER_SIZE}")
    return msg_type, session_id, seq, raw[IPC_HEADER_SIZE:]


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


@dataclass(frozen=True)
class DecodedArmFrame:
    seq: int
    mode: int
    reserved: int
    enable: bool
    estop: bool
    gripper_closed: bool
    angles: tuple[float, ...]
    raw: bytes


@dataclass(frozen=True)
class ReceivedUpFrame:
    ipc_seq: int
    t_src_ns: int
    t_recv_ns: int
    arm: DecodedArmFrame


def decode_custom_arm_frame(frame: bytes) -> DecodedArmFrame:
    if len(frame) != ARM_FRAME_SIZE:
        raise ValueError(f"unexpected custom_arm_protocol size: {len(frame)} != {ARM_FRAME_SIZE}")
    magic, version, msg_type, seq, body_len = struct.unpack("<2sBBHH", frame[:8])
    if magic != ARM_MAGIC:
        raise ValueError(f"bad ARM magic: {magic!r}")
    if version != ARM_VERSION:
        raise ValueError(f"bad ARM version: {version}")
    if msg_type != ARM_MSG_UPLINK:
        raise ValueError(f"unexpected ARM msg_type: {msg_type}")
    if body_len != ARM_BODY_LEN:
        raise ValueError(f"bad ARM body_len: {body_len}")

    wire_crc = struct.unpack("<H", frame[40:42])[0]
    calc_crc = crc16_ccitt_false(frame[:40])
    if wire_crc != calc_crc:
        raise ValueError(f"CRC mismatch: wire=0x{wire_crc:04X} calc=0x{calc_crc:04X}")

    mode, reserved, flags = struct.unpack("<BBH", frame[8:12])
    angles = struct.unpack("<7f", frame[12:40])
    if not all(math.isfinite(a) for a in angles):
        raise ValueError(f"non-finite joint angles: {angles}")
    if mode not in (MODE_IDLE, MODE_JOINT_SYNC):
        raise ValueError(f"invalid mode: {mode}")

    return DecodedArmFrame(
        seq=seq,
        mode=mode,
        reserved=reserved,
        enable=(flags & FLAG_ENABLE) != 0,
        estop=(flags & FLAG_ESTOP) != 0,
        gripper_closed=(flags & FLAG_GRIPPER_CLOSED) != 0,
        angles=angles,
        raw=frame,
    )


class ExecutorRunner:
    """Manages an isolated rmcs_executor instance for a test scenario."""

    def __init__(self, scenario: str = "normal", send_rate_hz: float = 75.0) -> None:
        self.scenario = scenario
        self.send_rate_hz = send_rate_hz
        self._tmpdir = tempfile.TemporaryDirectory(prefix="rmcs_e2e_")
        self.socket_path = os.path.join(self._tmpdir.name, "control.sock")
        self.yaml_path = os.path.join(self._tmpdir.name, "params.yaml")
        self.log_path = os.path.join(self._tmpdir.name, "executor.log")
        self._proc: subprocess.Popen[bytes] | None = None
        self._log_file = None

    def __enter__(self) -> "ExecutorRunner":
        yaml_text = f"""rmcs_executor:
  ros__parameters:
    update_rate: 1000.0
    components:
      - rmcs_terminal_bridge::TerminalBridgeRx -> terminal_bridge
      - rmcs_core::controller::arm::MockArmSource -> mock_arm_source
      - rmcs_core::controller::arm::CustomArmTerminalSender -> custom_arm_terminal_sender

mock_arm_source:
  ros__parameters:
    scenario: "{self.scenario}"

terminal_bridge:
  ros__parameters:
    socket_path: {self.socket_path}
    socket_mode: "0600"
    allowed_uid: -1
    send_rate_hz: {self.send_rate_hz}
    health_rate_hz: 1.0
    protocol_rev: "2027-V1.0.0"
    handshake_timeout_ms: 2000
"""
        with open(self.yaml_path, "w", encoding="utf-8") as f:
            f.write(yaml_text)

        self._log_file = open(self.log_path, "wb")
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
            stdout=self._log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        return self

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
        if self._log_file is not None:
            self._log_file.close()
        self._tmpdir.cleanup()


class BridgeClient:
    """Minimal SOCK_SEQPACKET client speaking teleop_ipc + custom_arm_protocol."""

    def __init__(
        self, socket_path: str, rcvbuf_bytes: int | None = None, allow_ipc_gaps: bool = False
    ) -> None:
        self.socket_path = socket_path
        self.rcvbuf_bytes = rcvbuf_bytes
        self.allow_ipc_gaps = allow_ipc_gaps
        self.sock: socket.socket | None = None
        self.session_id = int.from_bytes(os.urandom(8), "little") or 1
        self.prev_ipc_seq: int | None = None
        self.ipc_gaps = 0
        self.health_count = 0

    def connect(self, timeout_s: float = 5.0) -> None:
        deadline = time.monotonic() + timeout_s
        last_err: Exception | None = None
        while time.monotonic() < deadline:
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            try:
                if self.rcvbuf_bytes is not None:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, self.rcvbuf_bytes)
                sock.connect(self.socket_path)
                self.sock = sock
                self.sock.settimeout(2.0)
                return
            except OSError as exc:
                sock.close()
                last_err = exc
                time.sleep(0.05)
        raise RuntimeError(f"failed to connect to {self.socket_path}: {last_err}")

    def handshake(self, proto_version: int = 1) -> str:
        assert self.sock is not None
        hello_body = encode_hello_body(
            proto_version=proto_version,
            capabilities=CAP_UP_DATA | CAP_DOWN_DATA | CAP_HEALTH,
            client_version="custom-arm-e2e-test",
        )
        self.sock.sendall(pack_ipc_frame(MSG_HELLO, self.session_id, 1, hello_body))
        ack_raw = self.sock.recv(4096)
        msg_type, _peer_sid, _ipc_seq, ack_body = unpack_ipc_frame(ack_raw)
        if msg_type != MSG_HELLO_ACK:
            raise RuntimeError(f"expected HELLO_ACK (2), got {msg_type}")
        ack_fields = parse_protobuf_fields(ack_body)
        rev = ack_fields.get(3, [b""])[0]
        return rev.decode("utf-8", errors="replace") if isinstance(rev, bytes) else ""

    def _parse_packet(self, raw: bytes, t_recv_ns: int) -> ReceivedUpFrame | None:
        msg_type, _sid, ipc_seq, body = unpack_ipc_frame(raw)
        if self.prev_ipc_seq is not None:
            if ipc_seq <= self.prev_ipc_seq:
                raise AssertionError(
                    f"IPC seq non-monotonic: prev={self.prev_ipc_seq} curr={ipc_seq}"
                )
            if ipc_seq > self.prev_ipc_seq + 1:
                self.ipc_gaps += ipc_seq - self.prev_ipc_seq - 1
                if not self.allow_ipc_gaps:
                    raise AssertionError(f"IPC seq gap: prev={self.prev_ipc_seq} curr={ipc_seq}")
        self.prev_ipc_seq = ipc_seq

        if msg_type == MSG_HEALTH:
            self.health_count += 1
            return None
        if msg_type != MSG_UP_DATA:
            return None

        up_fields = parse_protobuf_fields(body)
        channel = up_fields.get(1, [0])[0]
        if channel != CHANNEL_CUSTOM_CONTROL:
            raise AssertionError(f"unexpected UpData channel: {channel}")
        t_src_vals = up_fields.get(2, [0])
        t_src_ns = int(t_src_vals[0]) if isinstance(t_src_vals[0], int) else 0
        payload = up_fields.get(3, [b""])[0]
        if not isinstance(payload, bytes):
            raise AssertionError("UpData.payload missing or not bytes")

        cc_fields = parse_protobuf_fields(payload)
        arm_bytes = cc_fields.get(1, [b""])[0]
        if not isinstance(arm_bytes, bytes):
            raise AssertionError("CustomControl.data missing or not bytes")

        return ReceivedUpFrame(
            ipc_seq=ipc_seq,
            t_src_ns=t_src_ns,
            t_recv_ns=t_recv_ns,
            arm=decode_custom_arm_frame(arm_bytes),
        )

    def recv_next(self, timeout_s: float = 0.5) -> ReceivedUpFrame | None:
        assert self.sock is not None
        self.sock.settimeout(timeout_s)
        raw = self.sock.recv(4096)
        if not raw:
            raise EOFError("peer closed UDS connection")
        return self._parse_packet(raw, time.monotonic_ns())

    def collect_for(self, duration_s: float) -> list[ReceivedUpFrame]:
        frames: list[ReceivedUpFrame] = []
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            try:
                item = self.recv_next(timeout_s=0.3)
            except TimeoutError:
                continue
            if item is not None:
                frames.append(item)
        return frames

    def collect_count(self, count: int, timeout_s: float = 3.0) -> list[ReceivedUpFrame]:
        frames: list[ReceivedUpFrame] = []
        deadline = time.monotonic() + timeout_s
        while len(frames) < count and time.monotonic() < deadline:
            try:
                item = self.recv_next(timeout_s=0.3)
            except TimeoutError:
                continue
            if item is not None:
                frames.append(item)
        return frames

    def drain_nonblocking(self) -> list[ReceivedUpFrame]:
        assert self.sock is not None
        frames: list[ReceivedUpFrame] = []
        self.sock.setblocking(False)
        try:
            while True:
                try:
                    raw = self.sock.recv(4096)
                except BlockingIOError:
                    break
                if not raw:
                    break
                item = self._parse_packet(raw, time.monotonic_ns())
                if item is not None:
                    frames.append(item)
        finally:
            self.sock.setblocking(True)
        return frames

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            finally:
                self.sock = None


class TerminalBridgeE2ETest(unittest.TestCase):
    def test_01_normal_steady_state(self) -> None:
        with ExecutorRunner(scenario="normal") as env:
            client = BridgeClient(env.socket_path)
            try:
                client.connect()
                rev = client.handshake()
                self.assertEqual(rev, "2027-V1.0.0")

                frames = client.collect_for(2.0)
                self.assertGreaterEqual(len(frames), 120)
                self.assertGreaterEqual(client.health_count, 1)

                latencies_ms = [(f.t_recv_ns - f.t_src_ns) / 1e6 for f in frames]
                latencies_sorted = sorted(latencies_ms)
                p50 = latencies_sorted[len(latencies_sorted) // 2]
                p99 = latencies_sorted[min(len(latencies_sorted) - 1, int(len(latencies_sorted) * 0.99))]
                self.assertLess(p99, 50.0)

                prev_seq: int | None = None
                gripper_states = set()
                for f in frames:
                    self.assertEqual(f.arm.mode, MODE_JOINT_SYNC)
                    self.assertTrue(f.arm.enable)
                    self.assertFalse(f.arm.estop)
                    gripper_states.add(f.arm.gripper_closed)
                    if prev_seq is not None:
                        delta = (f.arm.seq - prev_seq) & 0xFFFF
                        self.assertGreater(delta, 0)
                        self.assertLess(delta, 200)
                    prev_seq = f.arm.seq

                self.assertEqual(gripper_states, {False, True})
                print(
                    f"\n  [steady] frames={len(frames)} health={client.health_count} "
                    f"latency p50={p50:.3f}ms p99={p99:.3f}ms",
                    flush=True,
                )
            finally:
                client.close()

    def test_02_disconnect_and_reconnect(self) -> None:
        with ExecutorRunner(scenario="normal") as env:
            c1 = BridgeClient(env.socket_path)
            c2 = BridgeClient(env.socket_path)
            try:
                c1.connect()
                self.assertEqual(c1.handshake(), "2027-V1.0.0")
                first_batch = c1.collect_count(15)
                self.assertGreaterEqual(len(first_batch), 15)
                last_seq_c1 = first_batch[-1].arm.seq
                c1.close()

                time.sleep(0.25)

                c2.connect()
                self.assertEqual(c2.handshake(), "2027-V1.0.0")
                second_batch = c2.collect_count(30)
                self.assertGreaterEqual(len(second_batch), 30)

                delta = (second_batch[0].arm.seq - last_seq_c1) & 0xFFFF
                self.assertGreater(delta, 0)
                print(
                    f"\n  [reconnect] c1_last_seq={last_seq_c1} c2_first_seq={second_batch[0].arm.seq} "
                    f"c2_frames={len(second_batch)}",
                    flush=True,
                )
            finally:
                c1.close()
                c2.close()

    def test_03_new_connection_replaces_old(self) -> None:
        with ExecutorRunner(scenario="normal") as env:
            c1 = BridgeClient(env.socket_path)
            c2 = BridgeClient(env.socket_path)
            try:
                c1.connect()
                self.assertEqual(c1.handshake(), "2027-V1.0.0")
                initial = c1.collect_count(8)
                self.assertGreaterEqual(len(initial), 8)

                # Connect second client while c1 is still open -> bridge must replace c1.
                c2.connect()
                self.assertEqual(c2.handshake(), "2027-V1.0.0")
                c2_frames = c2.collect_count(20)
                self.assertGreaterEqual(len(c2_frames), 20)

                c1_closed = False
                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline:
                    try:
                        c1.recv_next(timeout_s=0.2)
                    except (EOFError, ConnectionResetError, BrokenPipeError, OSError):
                        c1_closed = True
                        break
                    except TimeoutError:
                        continue
                self.assertTrue(c1_closed, "expected old connection c1 to be closed after replacement")
                print(f"\n  [replace] c1 closed cleanly, c2 received {len(c2_frames)} frames", flush=True)
            finally:
                c1.close()
                c2.close()

    def test_04_slow_consumer_burst_stall_and_recovery(self) -> None:
        with ExecutorRunner(scenario="normal") as env:
            client = BridgeClient(env.socket_path, rcvbuf_bytes=4096)
            try:
                client.connect()
                self.assertEqual(client.handshake(), "2027-V1.0.0")
                pre = client.collect_count(12)
                self.assertGreaterEqual(len(pre), 12)
                pre_last_seq = pre[-1].arm.seq

                # Stall reading for 1.2s so kernel UDS buffer fills and bridge drops via EAGAIN.
                client.allow_ipc_gaps = True
                time.sleep(1.2)
                drained = client.drain_nonblocking()
                first_post = client.collect_count(1)
                self.assertEqual(len(first_post), 1)
                self.assertGreaterEqual(client.ipc_gaps, 10)

                # Once drained and caught up, subsequent frames must have zero IPC gaps.
                client.allow_ipc_gaps = False
                post = first_post + client.collect_for(0.6)

                self.assertGreaterEqual(len(post), 30)
                last_seq_before_post = drained[-1].arm.seq if drained else pre_last_seq
                total_seq_jump = (post[0].arm.seq - pre_last_seq) & 0xFFFF
                # 1.2s at 1000Hz means ~1200 sender ticks elapsed; with 75Hz send & small buffer,
                # queued drained frames must be well below 90 (~1.2s) and sequence advances cleanly.
                self.assertGreater(total_seq_jump, 800)
                self.assertLess(len(drained), 85)

                post_latencies_ms = [(f.t_recv_ns - f.t_src_ns) / 1e6 for f in post]
                self.assertLess(max(post_latencies_ms), 50.0)
                self.assertGreater((post[-1].arm.seq - last_seq_before_post) & 0xFFFF, 0)
                print(
                    f"\n  [slow-consumer] drained={len(drained)} ipc_gaps={client.ipc_gaps} "
                    f"seq_jump={total_seq_jump} post_frames={len(post)} "
                    f"max_post_lat={max(post_latencies_ms):.3f}ms",
                    flush=True,
                )
            finally:
                client.close()

    def test_05_wireless_loss_blackout_jitter_and_corruption(self) -> None:
        rng = random.Random(20261214)
        with ExecutorRunner(scenario="normal") as env:
            client = BridgeClient(env.socket_path)
            try:
                client.connect()
                self.assertEqual(client.handshake(), "2027-V1.0.0")
                frames = client.collect_for(2.8)
                self.assertGreaterEqual(len(frames), 170)
            finally:
                client.close()

        t0_ns = frames[0].t_src_ns
        events: list[tuple[float, int, bytes, bool]] = []
        blackout_dropped = 0
        random_dropped = 0
        corrupted_injected = 0

        for idx, item in enumerate(frames):
            send_s = (item.t_src_ns - t0_ns) / 1e9
            if 1.0 <= send_s < 1.35:
                blackout_dropped += 1
                continue
            if rng.random() < 0.20:
                random_dropped += 1
                continue

            jitter_s = rng.uniform(0.020, 0.160)
            arrival_s = send_s + jitter_s
            wire = bytearray(item.arm.raw)
            is_corrupt = False
            if rng.random() < 0.10:
                byte_pos = rng.randrange(len(wire))
                bit_mask = 1 << rng.randrange(8)
                wire[byte_pos] ^= bit_mask
                is_corrupt = True
                corrupted_injected += 1
            events.append((arrival_s, idx, bytes(wire), is_corrupt))

        events.sort(key=lambda e: (e[0], e[1]))
        self.assertGreater(blackout_dropped, 10)
        self.assertGreater(random_dropped, 10)
        self.assertGreater(corrupted_injected, 3)

        # Simulated main-arm receiver: CRC16 + seq monotonicity + 200ms watchdog.
        corrupt_accepted = 0
        corrupt_rejected = 0
        stale_accepted = 0
        stale_rejected = 0
        accepted_count = 0
        watchdog_trips = 0
        recovered_after_blackout = False

        last_valid_seq: int | None = None
        last_valid_s: float | None = None
        in_watchdog_safe = False
        gripper_states = set()

        max_time_s = events[-1][0] + 0.05
        event_idx = 0
        now_s = 0.0
        while now_s <= max_time_s:
            while event_idx < len(events) and events[event_idx][0] <= now_s:
                arrival_s, _orig_idx, payload, is_corrupt = events[event_idx]
                event_idx += 1
                try:
                    decoded = decode_custom_arm_frame(payload)
                except ValueError:
                    corrupt_rejected += 1
                    continue

                if is_corrupt:
                    corrupt_accepted += 1
                    continue

                if last_valid_seq is not None:
                    delta = (decoded.seq - last_valid_seq) & 0xFFFF
                    if delta == 0 or delta >= 0x8000:
                        stale_rejected += 1
                        continue

                last_valid_seq = decoded.seq
                last_valid_s = arrival_s
                accepted_count += 1
                gripper_states.add(decoded.gripper_closed)
                if in_watchdog_safe:
                    in_watchdog_safe = False
                    if arrival_s >= 1.35:
                        recovered_after_blackout = True

            if last_valid_s is not None and not in_watchdog_safe and (now_s - last_valid_s) > 0.200:
                in_watchdog_safe = True
                watchdog_trips += 1

            now_s += 0.010

        self.assertEqual(corrupt_accepted, 0)
        self.assertEqual(corrupt_rejected, corrupted_injected)
        self.assertEqual(stale_accepted, 0)
        self.assertGreaterEqual(stale_rejected, 5)
        self.assertGreaterEqual(watchdog_trips, 1)
        self.assertTrue(recovered_after_blackout)
        self.assertEqual(gripper_states, {False, True})
        print(
            f"\n  [wireless-sim] tx={len(frames)} blackout_drop={blackout_dropped} "
            f"rand_drop={random_dropped} corrupt_rej={corrupt_rejected}/{corrupted_injected} "
            f"reordered_rej={stale_rejected} watchdog_trips={watchdog_trips} accepted={accepted_count}",
            flush=True,
        )

    def test_06_fault_injection_nan_estop_and_recovery(self) -> None:
        with ExecutorRunner(scenario="fault_cycle") as env:
            client = BridgeClient(env.socket_path)
            try:
                client.connect()
                self.assertEqual(client.handshake(), "2027-V1.0.0")
                frames = client.collect_for(2.6)
                self.assertGreaterEqual(len(frames), 160)

                normal_sync_indices: list[int] = []
                nan_fallback_indices: list[int] = []
                estop_indices: list[int] = []

                for i, f in enumerate(frames):
                    arm = f.arm
                    self.assertTrue(all(math.isfinite(a) for a in arm.angles))
                    if arm.estop:
                        self.assertEqual(arm.mode, MODE_IDLE)
                        estop_indices.append(i)
                    elif not arm.enable:
                        self.assertEqual(arm.mode, MODE_IDLE)
                        self.assertEqual(arm.angles, (0.0,) * 7)
                        nan_fallback_indices.append(i)
                    else:
                        self.assertEqual(arm.mode, MODE_JOINT_SYNC)
                        self.assertTrue(any(abs(a) > 1e-4 for a in arm.angles))
                        normal_sync_indices.append(i)

                self.assertGreater(len(normal_sync_indices), 20)
                self.assertGreater(len(nan_fallback_indices), 20)
                self.assertGreater(len(estop_indices), 20)
                self.assertTrue(
                    any(idx > estop_indices[0] for idx in normal_sync_indices),
                    "expected recovery to normal kJointSync after NaN/ESTOP phases",
                )
                print(
                    f"\n  [fault-cycle] normal_sync={len(normal_sync_indices)} "
                    f"nan_fallback={len(nan_fallback_indices)} estop={len(estop_indices)}",
                    flush=True,
                )
            finally:
                client.close()

    def test_07_handshake_version_mismatch_rejected(self) -> None:
        with ExecutorRunner(scenario="normal") as env:
            bad_client = BridgeClient(env.socket_path)
            good_client = BridgeClient(env.socket_path)
            try:
                bad_client.connect()
                rev = bad_client.handshake(proto_version=99)
                self.assertEqual(rev, "2027-V1.0.0")

                closed = False
                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline:
                    try:
                        raw = bad_client.sock.recv(4096)  # type: ignore[union-attr]
                        if not raw:
                            closed = True
                            break
                    except (EOFError, ConnectionResetError, BrokenPipeError, OSError):
                        closed = True
                        break
                    except TimeoutError:
                        continue
                self.assertTrue(closed, "expected bridge to close connection after hello version mismatch")
                bad_client.close()

                good_client.connect()
                self.assertEqual(good_client.handshake(proto_version=1), "2027-V1.0.0")
                frames = good_client.collect_count(20)
                self.assertGreaterEqual(len(frames), 20)
                print(
                    f"\n  [version-mismatch] rejected v99 cleanly, v1 received {len(frames)} frames",
                    flush=True,
                )
            finally:
                bad_client.close()
                good_client.close()


if __name__ == "__main__":
    unittest.main()
