from __future__ import annotations

import logging
import select
import socket
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Protocol

SATEL_TEMP_POLL_INTERVAL_MS = 120 * 1000
HEARTBEAT_INTERVAL_MS = 12 * 1000

SPECIAL_VALUE = 0xFE
SPECIAL_ESCAPE = 0xF0
FRAME_PREFIX = bytes((0xFE, 0xFE))
FRAME_SUFFIX = bytes((0xFE, 0x0D))
MAX_FRAME_SIZE = 4096


@dataclass(frozen=True)
class SatelModel:
    model_id: int
    name: str
    zones: int
    outputs: int


MODELS: List[SatelModel] = [
    SatelModel(0, "Integra 24", 24, 20),
    SatelModel(1, "Integra 32", 32, 32),
    SatelModel(2, "Integra 64", 64, 64),
    SatelModel(3, "Integra 128", 128, 128),
    SatelModel(4, "Integra 128 WRL SIM300", 128, 128),
    SatelModel(132, "Integra 128 WRL LEON", 128, 128),
    SatelModel(66, "Integra 64 Plus", 64, 64),
    SatelModel(67, "Integra 128 Plus", 128, 128),
    SatelModel(72, "Integra 256 Plus", 256, 256),
]
MODEL_INDEX_BY_ID = {model.model_id: idx for idx, model in enumerate(MODELS)}

ERROR_CODES: Dict[int, str] = {
    1: "requesting user code not found",
    2: "no access",
    3: "selected user does not exist",
    4: "selected user already exists",
    5: "wrong code or code already exists",
    6: "telephone code already exists",
    7: "changed code is the same",
    8: "other errors",
    17: "can not arm, but can use force arm",
    18: "can not arm",
}


class SatelError(Exception):
    pass


class SatelConnectionError(SatelError):
    pass


class SatelProtocolError(SatelError):
    pass


class SatelEventHandler(Protocol):
    def on_connected(self) -> None:
        ...

    def on_zone_violation(self, idx: int, violated: bool) -> None:
        ...

    def on_output_state(self, idx: int, state: bool) -> None:
        ...

    def on_arm_state(self, partition: int, armed: bool) -> None:
        ...

    def on_alarm(self, active: bool) -> None:
        ...

    def on_temperature(self, idx: int, celsius: float) -> None:
        ...

    def on_zone_name(self, idx: int, name: str, partition: int) -> None:
        ...

    def on_temperature_name(self, idx: int, name: str) -> None:
        ...

    def on_output_name(self, idx: int, name: str, is_switch: bool, is_blind: bool) -> None:
        ...


class NullSatelEventHandler:
    def on_connected(self) -> None:
        return

    def on_zone_violation(self, idx: int, violated: bool) -> None:
        return

    def on_output_state(self, idx: int, state: bool) -> None:
        return

    def on_arm_state(self, partition: int, armed: bool) -> None:
        return

    def on_alarm(self, active: bool) -> None:
        return

    def on_temperature(self, idx: int, celsius: float) -> None:
        return

    def on_zone_name(self, idx: int, name: str, partition: int) -> None:
        return

    def on_temperature_name(self, idx: int, name: str) -> None:
        return

    def on_output_name(self, idx: int, name: str, is_switch: bool, is_blind: bool) -> None:
        return


class SatelIntegraClient:
    def __init__(
        self,
        host: str,
        port: int,
        user_code: str,
        poll_interval_ms: int,
        *,
        logger: Optional[logging.Logger] = None,
        event_handler: Optional[SatelEventHandler] = None,
    ) -> None:
        self.host = host.strip()
        self.port = port
        self.poll_interval_ms = max(500, poll_interval_ms)

        self.logger = logger or logging.getLogger(__name__)
        self.event_handler = event_handler or NullSatelEventHandler()

        self._lock = threading.Lock()
        self._socket: Optional[socket.socket] = None
        self._address: Optional[tuple[str, int]] = None

        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._user_code = self._encode_user_code(user_code)
        self._new_data = bytearray(6)

        self._model_index = -1
        self._data32 = False

        self._zones_last_state = [False] * 256
        self._outputs_last_state = [False] * 256
        self._is_output_switch = [False] * 256
        self._is_temperature = [False] * 256
        self._is_partitions = [False] * 32
        self._arm_last_state = [False] * 32
        self._alarm_last = False

        self.last_heartbeat = 0

        if not user_code:
            self.logger.warning("No user code was provided. Arm/disarm/switch operations will fail.")

    @property
    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        if self.is_running:
            return

        self._resolve_address()
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._worker_loop, name="SatelIntegra", daemon=True)
        self._thread.start()
        self.event_handler.on_connected()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread:
            self._thread.join(timeout=10)
            self._thread = None
        self._disconnect()

    def arm_partition(self, partition: int, mode: int = 0) -> bool:
        if mode < 0 or mode > 3:
            raise ValueError(f"Invalid arm mode: {mode}")
        self._validate_partition(partition)

        cmd = bytearray(13)
        cmd[0] = 0x80 + mode
        cmd[1:9] = self._user_code

        byte_number = (partition - 1) // 8
        bit_number = (partition - 1) % 8
        cmd[9 + byte_number] = 0x01 << bit_number

        self.send_command(bytes(cmd), expected_data_len=1)
        self._arm_last_state[partition - 1] = True
        self.logger.info("Partition %d armed", partition)
        return True

    def disarm_partition(self, partition: int) -> bool:
        self._validate_partition(partition)

        cmd = bytearray(13)
        cmd[0] = 0x84
        cmd[1:9] = self._user_code

        byte_number = (partition - 1) // 8
        bit_number = (partition - 1) % 8
        cmd[9 + byte_number] = 0x01 << bit_number

        self.send_command(bytes(cmd), expected_data_len=1)
        self._arm_last_state[partition - 1] = False
        self.logger.info("Partition %d disarmed", partition)
        return True

    def switch_output(self, output_id: int, turn_on: bool) -> bool:
        if output_id < 1:
            raise ValueError("output_id must be >= 1")

        cmd = bytearray(41)
        cmd[1:9] = self._user_code

        effective_id = output_id
        command_turn_on = turn_on

        # Virtual common blind ids are represented as 1025+ in the C++ implementation.
        if effective_id > 1024:
            effective_id -= 1024
            if command_turn_on:
                effective_id += 1
            command_turn_on = True

        cmd[0] = 0x88 if command_turn_on else 0x89

        byte_number = (effective_id - 1) // 8
        bit_number = (effective_id - 1) % 8
        cmd[9 + byte_number] = 0x01 << bit_number

        self.send_command(bytes(cmd), expected_data_len=1)

        if output_id <= 1024 and 0 <= effective_id - 1 < len(self._outputs_last_state):
            self._outputs_last_state[effective_id - 1] = command_turn_on

        self.logger.info("Switched output %d to %s", effective_id, "on" if command_turn_on else "off")
        return True

    def write_general_switch(self, object_id: int, unit_code: int, command_on: bool, *, arm_mode: int = 0) -> bool:
        if unit_code == 2:
            if command_on:
                return self.arm_partition(object_id, mode=arm_mode)
            return self.disarm_partition(object_id)

        if unit_code == 1:
            return self.switch_output(object_id, turn_on=command_on)

        return False

    def read_new_data(self) -> bool:
        try:
            payload = self.send_command(bytes((0x7F,)), expected_data_len=6)
            self._new_data[:] = payload[:6]
            return True
        except SatelError as exc:
            self.logger.error("Get info about new data failed: %s", exc)
            return False

    def get_info(self) -> bool:
        try:
            version_payload = self.send_command(bytes((0x7E,)), expected_data_len=15)
            model_id = version_payload[1]
            self._model_index = MODEL_INDEX_BY_ID.get(model_id, -1)
            if self._model_index < 0:
                self.logger.error("Unknown model '%02x'", model_id)
                return False

            self.logger.info("Model %s", MODELS[self._model_index].name)

            rtc_payload = self.send_command(bytes((0x1A,)), expected_data_len=10)
            self.logger.info(
                "RTC %02x%02x-%02x-%02x %02x:%02x:%02x",
                rtc_payload[1],
                rtc_payload[2],
                rtc_payload[3],
                rtc_payload[4],
                rtc_payload[5],
                rtc_payload[6],
                rtc_payload[7],
            )

            ethm_payload = self.send_command(bytes((0x7C,)), expected_data_len=13)
            self._data32 = ((ethm_payload[12] & 1) == 1) and (self._model_index == 8)
            self.logger.info(
                "ETHM-1 ver. %s (32-byte mode = %s)",
                self._format_version(ethm_payload[1:12]),
                str(self._data32).lower(),
            )
            return True
        except SatelError as exc:
            self.logger.error("Get info about Integra failed: %s", exc)
            return False

    def read_zones_state(self, first_time: bool = False) -> bool:
        if self._model_index < 0:
            return False

        zones_count = MODELS[self._model_index].zones
        if zones_count > 256 and not self._data32:
            zones_count = 256

        cmd = bytes((0x00, 0x00)) if self._data32 else bytes((0x00,))
        expected_len = 33 if self._data32 else 17

        try:
            payload = self.send_command(cmd, expected_data_len=expected_len)
        except SatelError as exc:
            self.logger.error("Read zones failed: %s", exc)
            return False

        for index in range(zones_count):
            if self._stop_event.is_set():
                break

            byte_number = index // 8
            bit_number = index % 8
            violated = ((payload[byte_number + 1] >> bit_number) & 0x01) == 1

            if first_time:
                self.last_heartbeat = int(time.time())
                name_payload = self._read_zone_name_payload(index)
                if name_payload is None:
                    self.logger.error("Receive info about zone %d failed", index + 1)
                    continue

                partition = max(0, min(31, name_payload[20] - 1))
                self._is_partitions[partition] = True
                self._report_zone_violation(index + 1, violated)

                zone_name = self._decode_name(name_payload[4:20])
                self.event_handler.on_zone_name(index + 1, zone_name, partition + 1)

                if "ATD100" in zone_name:
                    self._is_temperature[index] = True
                    self.event_handler.on_temperature_name(index + 1, zone_name)
            elif self._zones_last_state[index] != violated:
                self._report_zone_violation(index + 1, violated)

        return True

    def read_temperatures(self, first_time: bool = False) -> bool:
        if self._model_index < 0:
            return False

        zones_count = MODELS[self._model_index].zones
        if zones_count > 256 and not self._data32:
            zones_count = 256

        for index in range(zones_count):
            if self._stop_event.is_set():
                break
            if not self._is_temperature[index]:
                continue

            cmd = bytes((0x7D, 0 if index == 255 else index + 1))
            try:
                payload = self.send_command(cmd, expected_data_len=4)
            except SatelError as exc:
                self.logger.error("Read temperature for zone %d failed: %s", index + 1, exc)
                return False

            temperature_raw = (payload[2] << 8) + payload[3]
            if temperature_raw in (0, 65535):
                continue

            if first_time:
                self.last_heartbeat = int(time.time())
                name_payload = self._read_zone_name_payload(index)
                if name_payload is None:
                    self.logger.error("Receive info about temperature zone %d failed", index + 1)
                    continue
                zone_name = self._decode_name(name_payload[4:20])
                self.event_handler.on_temperature_name(index + 1, zone_name)

            self._report_temperature(index + 1, temperature_raw)

        return True

    def read_outputs_state(self, first_time: bool = False) -> bool:
        if self._model_index < 0:
            return False

        outputs_count = MODELS[self._model_index].outputs
        if outputs_count > 256 and not self._data32:
            outputs_count = 256

        cmd = bytes((0x17, 0x00)) if self._data32 else bytes((0x17,))
        expected_len = 33 if self._data32 else 17

        try:
            payload = self.send_command(cmd, expected_data_len=expected_len)
        except SatelError as exc:
            self.logger.error("Read outputs failed: %s", exc)
            return False

        find_blind_output = False
        for index in range(outputs_count):
            if self._stop_event.is_set():
                break

            byte_number = index // 8
            bit_number = index % 8
            output_state = ((payload[byte_number + 1] >> bit_number) & 0x01) == 1

            if first_time:
                output_payload = self._read_output_name_payload(index)
                if output_payload is None:
                    self.logger.error("Receive info about output %d failed", index + 1)
                    continue

                output_type = output_payload[3]
                if output_type == 0x00:
                    continue

                is_switch = output_type in (24, 25, 105, 106) or (64 <= output_type <= 79)
                self._is_output_switch[index] = is_switch

                is_blind = output_type in (105, 106)
                output_name = self._decode_name(output_payload[4:20])

                if is_blind:
                    if not find_blind_output:
                        self._report_output_state(index + 1 + 1024, output_state)
                        self.event_handler.on_output_name(index + 1 + 1024, f"Common {output_name}", True, True)
                    find_blind_output = not find_blind_output

                self._report_output_state(index + 1, output_state)
                self.event_handler.on_output_name(index + 1, output_name, is_switch, is_blind)
            elif self._outputs_last_state[index] != output_state:
                self._report_output_state(index + 1, output_state)

        return True

    def read_arm_state(self, first_time: bool = False) -> bool:
        try:
            payload = self.send_command(bytes((0x0A,)), expected_data_len=5)
        except SatelError as exc:
            self.logger.error("Get armed partitions failed: %s", exc)
            return False

        for index in range(32):
            byte_number = index // 8
            bit_number = index % 8
            armed = ((payload[byte_number + 1] >> bit_number) & 0x01) == 1

            if (first_time or self._arm_last_state[index] != armed) and self._is_partitions[index]:
                self._report_arm_state(index + 1, armed)

        return True

    def read_alarm(self, first_time: bool = False) -> bool:
        try:
            payload = self.send_command(bytes((0x13,)), expected_data_len=5)
        except SatelError as exc:
            self.logger.error("Get alarm partitions failed: %s", exc)
            return False

        alarm_active = any(payload[i] for i in range(1, 5))
        if first_time or self._alarm_last != alarm_active:
            self._report_alarm(alarm_active)

        return True

    def read_events(self) -> bool:
        cmd = bytearray((0x8C, 0xFF, 0xFF, 0xFF))
        try:
            payload = self.send_command(bytes(cmd), expected_data_len=15)
        except SatelError as exc:
            self.logger.error("Read events failed: %s", exc)
            return False

        while payload[1] & 32:
            cmd[1] = payload[9]
            cmd[2] = payload[10]
            cmd[3] = payload[11]
            try:
                payload = self.send_command(bytes(cmd), expected_data_len=15)
            except SatelError as exc:
                self.logger.error("Read next events page failed: %s", exc)
                return False

        return True

    def send_command(self, cmd: bytes, *, expected_data_len: Optional[int] = None) -> bytes:
        with self._lock:
            self._connect()
            if self._socket is None:
                raise SatelConnectionError("Socket is not available")

            frame = self._build_frame(cmd)
            self.logger.debug("TX cmd: %s", self._format_bytes(cmd))
            self.logger.debug("TX frame: %s", self._format_bytes(frame))

            try:
                self._socket.sendall(frame)
            except OSError as exc:
                self._disconnect()
                raise SatelConnectionError(f"Send command {cmd[0]:02X} failed") from exc

            raw_frame = self._recv_frame(timeout_sec=3.0)
            self.logger.debug("RX frame: %s", self._format_bytes(raw_frame))
            payload = self._parse_frame(raw_frame)
            self.logger.debug("RX payload: %s", self._format_bytes(payload))

            if payload and payload[0] == 0xEF:
                code = payload[1] if len(payload) > 1 else 8
                if code in (0x00, 0xFF):
                    return b""
                error = ERROR_CODES.get(code, "other errors")
                raise SatelProtocolError(f"Device returned error: {error}")

            if expected_data_len is not None and len(payload) != expected_data_len:
                raise SatelProtocolError(
                    f"Bad data length for command {cmd[0]:02X}: expected {expected_data_len}, got {len(payload)}"
                )

            return payload

    def _worker_loop(self) -> None:
        self.logger.info("Worker started")

        try:
            if not self.get_info():
                return

            self.read_zones_state(first_time=True)
            self.read_alarm(first_time=True)
            self.read_arm_state(first_time=True)
            self.read_temperatures(first_time=True)
            self.read_outputs_state(first_time=True)

            heartbeat_interval = 0
            poll_counter = 0
            temp_counter = 0
            interval = min(self.poll_interval_ms, HEARTBEAT_INTERVAL_MS)

            while not self._stop_event.wait(interval / 1000.0):
                poll_counter += interval
                temp_counter += interval
                heartbeat_interval += interval

                if heartbeat_interval >= HEARTBEAT_INTERVAL_MS:
                    self.last_heartbeat = int(time.time())
                    heartbeat_interval = 0

                if poll_counter >= self.poll_interval_ms:
                    poll_counter = 0
                    if self.read_new_data():
                        if self._new_data[3] & 0x08:
                            self.read_alarm()
                        if self._new_data[2] & 0x04:
                            self.read_arm_state()
                        if self._new_data[1] & 0x01:
                            self.read_zones_state()
                        if self._new_data[3] & 0x80:
                            self.read_outputs_state()

                if temp_counter >= SATEL_TEMP_POLL_INTERVAL_MS:
                    temp_counter = 0
                    self.read_temperatures()
        except Exception:
            self.logger.exception("Unhandled exception in worker loop")
        finally:
            self._disconnect()
            self.logger.info("Worker stopped")

    def _read_zone_name_payload(self, index: int) -> Optional[bytes]:
        cmd = bytes((0xEE, 0x05, 0 if index == 255 else index + 1))
        try:
            return self.send_command(cmd, expected_data_len=21)
        except SatelError:
            return None

    def _read_output_name_payload(self, index: int) -> Optional[bytes]:
        cmd = bytes((0xEE, 0x04, 0 if index == 255 else index + 1))
        try:
            return self.send_command(cmd, expected_data_len=20)
        except SatelError:
            return None

    def _report_zone_violation(self, idx: int, violated: bool) -> None:
        self._zones_last_state[idx - 1] = violated
        self.event_handler.on_zone_violation(idx, violated)

    def _report_output_state(self, idx: int, state: bool) -> None:
        if idx <= 1024 and idx - 1 < len(self._outputs_last_state):
            self._outputs_last_state[idx - 1] = state
        self.event_handler.on_output_state(idx, state)

    def _report_arm_state(self, partition: int, armed: bool) -> None:
        self._arm_last_state[partition - 1] = armed
        self.event_handler.on_arm_state(partition, armed)

    def _report_alarm(self, active: bool) -> None:
        self._alarm_last = active
        self.event_handler.on_alarm(active)

    def _report_temperature(self, idx: int, raw_temp: int) -> None:
        celsius = float(raw_temp - 0x6E) / 2.0
        self.event_handler.on_temperature(idx, celsius)

    def _resolve_address(self) -> None:
        if not self.host:
            raise ValueError("Host must not be empty")
        if not (1 <= self.port <= 65535):
            raise ValueError("Port must be in range 1..65535")

        try:
            resolved = socket.gethostbyname(self.host)
        except socket.gaierror as exc:
            raise SatelConnectionError(f"Cannot resolve host name: {self.host}") from exc

        self._address = (resolved, self.port)

    def _connect(self) -> None:
        if self._socket is not None:
            return

        if self._address is None:
            self._resolve_address()

        assert self._address is not None
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            sock.connect(self._address)
            sock.setblocking(False)
        except OSError as exc:
            sock.close()
            raise SatelConnectionError(f"Unable to connect to {self.host}:{self.port}") from exc

        self.logger.info("Connected to %s:%d", self.host, self.port)
        self._socket = sock

    def _disconnect(self) -> None:
        if self._socket is not None:
            try:
                self._socket.close()
            except OSError:
                pass
            self._socket = None

    def _recv_frame(self, timeout_sec: float) -> bytes:
        if self._socket is None:
            raise SatelConnectionError("Socket is not connected")

        deadline = time.monotonic() + timeout_sec
        buffer = bytearray()

        while time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            readable, _, _ = select.select([self._socket], [], [], remaining)
            if not readable:
                continue

            try:
                chunk = self._socket.recv(1024)
            except BlockingIOError:
                continue
            except OSError as exc:
                self._disconnect()
                raise SatelConnectionError("Connection lost while receiving") from exc

            if not chunk:
                self._disconnect()
                raise SatelConnectionError("Connection closed by remote host")

            buffer.extend(chunk)
            if len(buffer) > MAX_FRAME_SIZE:
                raise SatelProtocolError("Received frame exceeds maximum allowed size")

            start = buffer.find(FRAME_PREFIX)
            if start == -1:
                if len(buffer) > 2:
                    del buffer[:-2]
                continue

            end = buffer.find(FRAME_SUFFIX, start + 2)
            if end == -1:
                continue

            return bytes(buffer[start : end + 2])

        raise SatelConnectionError("Timed out waiting for response frame")

    @staticmethod
    def _parse_frame(frame: bytes) -> bytes:
        if len(frame) < 6:
            raise SatelProtocolError("Received frame is too short")
        if not (frame.startswith(FRAME_PREFIX) and frame.endswith(FRAME_SUFFIX)):
            raise SatelProtocolError("Received bad frame (prefix or suffix)")

        body = frame[2:-2]
        unescaped = bytearray()

        i = 0
        while i < len(body):
            current = body[i]
            if current == SPECIAL_VALUE and i + 1 < len(body) and body[i + 1] == SPECIAL_ESCAPE:
                unescaped.append(SPECIAL_VALUE)
                i += 2
                continue
            unescaped.append(current)
            i += 1

        if len(unescaped) < 3:
            raise SatelProtocolError("Frame payload with CRC is too short")

        payload = bytes(unescaped[:-2])
        crc_hi = unescaped[-2]
        crc_lo = unescaped[-1]

        calculated = calculate_crc(payload)
        if crc_hi != ((calculated >> 8) & 0xFF) or crc_lo != (calculated & 0xFF):
            raise SatelProtocolError("Received bad CRC")

        return payload

    @staticmethod
    def _build_frame(cmd_payload: bytes) -> bytes:
        crc = calculate_crc(cmd_payload)
        with_crc = bytearray(cmd_payload)
        with_crc.append((crc >> 8) & 0xFF)
        with_crc.append(crc & 0xFF)

        escaped = bytearray()
        for value in with_crc:
            escaped.append(value)
            if value == SPECIAL_VALUE:
                escaped.append(SPECIAL_ESCAPE)

        return FRAME_PREFIX + bytes(escaped) + FRAME_SUFFIX

    @staticmethod
    def _encode_user_code(user_code: str) -> bytes:
        if not user_code:
            return bytes((0x0F,) * 8)

        packed = 0
        for i in range(16):
            packed <<= 4
            if i < len(user_code) and user_code[i].isdigit():
                packed += ord(user_code[i]) - ord("0")
            else:
                packed += 0x0F

        out = bytearray(8)
        for i in range(8):
            out[i] = (packed >> ((7 - i) * 8)) & 0xFF
        return bytes(out)

    @staticmethod
    def _decode_name(name_bytes: bytes) -> str:
        return name_bytes.decode("cp1250", errors="replace").rstrip(" ")

    @staticmethod
    def _format_version(version_bytes: bytes) -> str:
        sanitized = [chr(b) if 32 <= b <= 126 else "." for b in version_bytes]
        return "".join(sanitized)

    @staticmethod
    def _format_bytes(data: bytes) -> str:
        return " ".join(f"{value:02X}" for value in data)

    @staticmethod
    def _validate_partition(partition: int) -> None:
        if partition < 1 or partition > 32:
            raise ValueError("partition must be in range 1..32")


def calculate_crc(payload: bytes) -> int:
    crc = 0x147A
    for value in payload:
        crc = ((crc << 1) | (crc >> 15)) & 0xFFFF
        crc = crc ^ 0xFFFF
        crc = (crc + (crc >> 8) + value) & 0xFFFF
    return crc


__all__ = [
    "SatelError",
    "SatelConnectionError",
    "SatelProtocolError",
    "SatelEventHandler",
    "NullSatelEventHandler",
    "SatelModel",
    "SatelIntegraClient",
    "calculate_crc",
]