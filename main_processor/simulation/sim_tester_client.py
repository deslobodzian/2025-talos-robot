"""Stdlib loopback HTTP/1.1 and RFC 6455 WebSocket clients for `studio_bridge`.

Drives the live simulation strictly through `POST /api/sim/ds` and receives
live telemetry & `PCS1`/`PCS2` game-piece frames over `/telemetry` with zero
third-party dependencies.

REQ-R4, REQ-DEV-05, REQ-DEV-43, REQ-SAFE-49.
"""

from __future__ import annotations

import base64
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
import hashlib
import http.client
import json
import os
import select
import socket
import struct
import time
from typing import Any

from sim_tester_grading import (
    MIN_PCS2_PIECES_COUNT,
    MIN_WS_TELEMETRY_FRAMES_COUNT,
)
from sim_tester_metrics import (
    PiecesTracker,
    WS_FIN_BIT,
    WS_MASK_BIT,
    WS_OPCODE_BINARY,
    WS_OPCODE_CLOSE,
    WS_OPCODE_PING,
    WS_OPCODE_PONG,
    WS_OPCODE_TEXT,
    decode_pcs_frame,
    parse_ws_frames,
    percentile,
)

LOOPBACK_HOST = "127.0.0.1"
HTTP_TIMEOUT_S = 5.0
WS_HANDSHAKE_TIMEOUT_S = 5.0
WS_WAIT_TIMEOUT_S = 4.0
WS_RECV_CHUNK_BYTES = 16_384
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
WS_KEY_NONCE_BYTES = 16
WS_MASK_KEY_BYTES = 4

SIM_DS_AXIS_COUNT = 6
SIM_DS_DEFAULT_STATION = 1
SIM_DS_P95_QUANTILE = 0.95
MS_PER_S = 1000.0


@dataclass
class SimDsStats:
    """Cumulative `POST /api/sim/ds` delivery and latency statistics."""

    post_count: int = 0
    http_error_count: int = 0
    last_sequence: int = 0
    monotonic_sequence: bool = True
    latencies_ms: list[float] = field(default_factory=list)

    def record(
        self, status: int, body: Mapping[str, Any] | None, latency_ms: float
    ) -> None:
        self.post_count += 1
        self.latencies_ms.append(latency_ms)
        if status != 200 or not isinstance(body, Mapping) or body.get("ok") is not True:
            self.http_error_count += 1
            return
        seq = body.get("sequence")
        if not isinstance(seq, int) or isinstance(seq, bool) or seq <= self.last_sequence:
            self.monotonic_sequence = False
        else:
            self.last_sequence = seq

    def p95_latency_ms(self) -> float:
        return percentile(self.latencies_ms, SIM_DS_P95_QUANTILE)


def build_sim_ds_payload(
    *,
    mode: str,
    enabled: bool,
    axes: Sequence[float] = (0.0,) * SIM_DS_AXIS_COUNT,
    buttons: int = 0,
    povs: Sequence[int] = (-1,),
    override_joysticks: bool = True,
    release: bool = False,
    estop: bool = False,
    clear_estop: bool = False,
    alliance: str = "blue",
    station: int = SIM_DS_DEFAULT_STATION,
) -> dict[str, Any]:
    """Construct a wire-valid `POST /api/sim/ds` JSON body (`sim_ds.cc`)."""
    padded_axes = [
        float(axes[i]) if i < len(axes) else 0.0 for i in range(SIM_DS_AXIS_COUNT)
    ]
    return {
        "mode": mode,
        "enabled": bool(enabled) and mode != "disabled" and not estop and not release,
        "estop": bool(estop),
        "clear_estop": bool(clear_estop),
        "release": bool(release),
        "alliance": alliance,
        "station": int(station),
        "override_joysticks": bool(override_joysticks) and not release,
        "joysticks": [
            {
                "port": 0,
                "connected": True,
                "axes": padded_axes,
                "buttons": int(buttons),
                "povs": [int(p) for p in povs],
            }
        ],
    }


class StudioClient:
    """Persistent loopback HTTP/1.1 client for `studio_bridge`."""

    def __init__(self, port: int, timeout_s: float = HTTP_TIMEOUT_S) -> None:
        self.port = port
        self._timeout_s = timeout_s
        self._conn: http.client.HTTPConnection | None = None

    def close(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            finally:
                self._conn = None

    def __enter__(self) -> StudioClient:
        return self

    def __exit__(self, _exc_type: Any, _exc: Any, _tb: Any) -> None:
        self.close()

    def _connect(self) -> http.client.HTTPConnection:
        if self._conn is None:
            self._conn = http.client.HTTPConnection(
                LOOPBACK_HOST, self.port, timeout=self._timeout_s
            )
        return self._conn

    def request(
        self,
        method: str,
        path: str,
        *,
        body: bytes | None = None,
        headers: Mapping[str, str] | None = None,
    ) -> tuple[int, dict[str, str], bytes]:
        req_headers = dict(headers or {})
        for attempt in range(2):
            conn = self._connect()
            try:
                conn.request(method, path, body=body, headers=req_headers)
                resp = conn.getresponse()
                payload = resp.read()
                reply_headers = {k.lower(): v for k, v in resp.getheaders()}
                return resp.status, reply_headers, payload
            except (http.client.HTTPException, OSError):
                self.close()
                if attempt == 1:
                    raise
        raise RuntimeError("unreachable HTTP retry state")

    def get_json(self, path: str) -> tuple[int, Any]:
        status, _headers, raw = self.request("GET", path)
        if not raw:
            return status, None
        try:
            return status, json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return status, None

    def post_sim_ds(
        self, payload: Mapping[str, Any]
    ) -> tuple[int, Mapping[str, Any] | None, float]:
        encoded = json.dumps(payload).encode("utf-8")
        started_s = time.perf_counter()
        status, _headers, raw = self.request(
            "POST",
            "/api/sim/ds",
            body=encoded,
            headers={"Content-Type": "application/json"},
        )
        latency_ms = (time.perf_counter() - started_s) * MS_PER_S
        parsed: Any = None
        if raw:
            try:
                parsed = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                parsed = None
        return status, parsed if isinstance(parsed, Mapping) else None, latency_ms

    def get_auto(self) -> tuple[int, Mapping[str, Any] | None]:
        """Fetch live autonomous selector state from `GET /api/auto`."""
        status, doc = self.get_json("/api/auto")
        return status, doc if isinstance(doc, Mapping) else None

    def post_auto_select(
        self, routine_index: int, *, seed_pose: bool = False
    ) -> tuple[int, Mapping[str, Any] | None]:
        """Send a disabled-write routine selection via `POST /api/auto/select`."""
        encoded = json.dumps(
            {"routine_index": int(routine_index), "seed_pose": bool(seed_pose)}
        ).encode("utf-8")
        status, _headers, raw = self.request(
            "POST",
            "/api/auto/select",
            body=encoded,
            headers={
                "Content-Type": "application/json",
                "Host": f"{LOOPBACK_HOST}:{self.port}",
            },
        )
        parsed: Any = None
        if raw:
            try:
                parsed = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                parsed = None
        return status, parsed if isinstance(parsed, Mapping) else None


class TelemetryWsClient:
    """Minimal pure-stdlib RFC 6455 WebSocket client for `/telemetry`."""

    def __init__(self, port: int, path: str = "/telemetry") -> None:
        self.port = port
        self.path = path
        self.handshake_ok = False
        self.text_frame_count = 0
        self.binary_frame_count = 0
        self.pieces = PiecesTracker()
        self._sock: socket.socket | None = None
        self._buffer = bytearray()

    @property
    def total_frame_count(self) -> int:
        return self.text_frame_count + self.binary_frame_count

    def connect(self, timeout_s: float = WS_HANDSHAKE_TIMEOUT_S) -> bool:
        self.close()
        sock = socket.create_connection((LOOPBACK_HOST, self.port), timeout=timeout_s)
        sock.settimeout(timeout_s)
        key = base64.b64encode(os.urandom(WS_KEY_NONCE_BYTES)).decode("ascii")
        expected_accept = base64.b64encode(
            hashlib.sha1((key + WS_GUID).encode("ascii")).digest()
        ).decode("ascii")
        upgrade_req = (
            f"GET {self.path} HTTP/1.1\r\n"
            f"Host: {LOOPBACK_HOST}:{self.port}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        ).encode("ascii")
        sock.sendall(upgrade_req)

        raw = bytearray()
        while b"\r\n\r\n" not in raw:
            chunk = sock.recv(4096)
            if not chunk:
                sock.close()
                return False
            raw.extend(chunk)
        sep = raw.index(b"\r\n\r\n")
        header_text = bytes(raw[:sep]).decode("latin-1")
        remainder = raw[sep + 4 :]

        lines = header_text.split("\r\n")
        status_ok = bool(lines) and " 101 " in lines[0]
        header_map: dict[str, str] = {}
        for line in lines[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                header_map[k.strip().lower()] = v.strip()
        if not (status_ok and header_map.get("sec-websocket-accept") == expected_accept):
            sock.close()
            return False

        self._sock = sock
        self._buffer = bytearray(remainder)
        self.handshake_ok = True
        self._process_buffer()
        return True

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def __enter__(self) -> TelemetryWsClient:
        self.connect()
        return self

    def __exit__(self, _exc_type: Any, _exc: Any, _tb: Any) -> None:
        self.close()

    def _send_masked_frame(self, opcode: int, payload: bytes) -> None:
        if self._sock is None:
            return
        mask = os.urandom(WS_MASK_KEY_BYTES)
        header = bytearray([WS_FIN_BIT | opcode])
        length = len(payload)
        if length < 126:
            header.append(WS_MASK_BIT | length)
        elif length < 65536:
            header.append(WS_MASK_BIT | 126)
            header.extend(struct.pack("!H", length))
        else:
            header.append(WS_MASK_BIT | 127)
            header.extend(struct.pack("!Q", length))
        header.extend(mask)
        masked = bytes(b ^ mask[i % WS_MASK_KEY_BYTES] for i, b in enumerate(payload))
        self._sock.sendall(bytes(header) + masked)

    def _process_buffer(self) -> None:
        for opcode, payload in parse_ws_frames(self._buffer):
            if opcode == WS_OPCODE_TEXT:
                self.text_frame_count += 1
            elif opcode == WS_OPCODE_BINARY:
                self.binary_frame_count += 1
                pcs = decode_pcs_frame(payload)
                if pcs is not None:
                    self.pieces.ingest(pcs)
            elif opcode == WS_OPCODE_PING:
                self._send_masked_frame(WS_OPCODE_PONG, payload)
            elif opcode == WS_OPCODE_CLOSE:
                self.close()
                break

    def drain(self, timeout_s: float = 0.0) -> None:
        """Read any currently buffered frames without blocking past `timeout_s`."""
        if self._sock is None:
            return
        first = True
        while self._sock is not None:
            wait = timeout_s if first else 0.0
            first = False
            readable, _, _ = select.select([self._sock], [], [], wait)
            if not readable:
                break
            chunk = self._sock.recv(WS_RECV_CHUNK_BYTES)
            if not chunk:
                self.close()
                break
            self._buffer.extend(chunk)
            self._process_buffer()

    def wait_for_telemetry(
        self,
        *,
        min_frames: int = MIN_WS_TELEMETRY_FRAMES_COUNT,
        min_pieces: int = MIN_PCS2_PIECES_COUNT,
        require_v2: bool = True,
        timeout_s: float = WS_WAIT_TIMEOUT_S,
    ) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            v2_ok = not require_v2 or self.pieces.v2_frames_seen > 0
            if (
                self.total_frame_count >= min_frames
                and self.pieces.pieces_count >= min_pieces
                and v2_ok
            ):
                return True
            remaining = max(0.0, min(0.1, deadline - time.monotonic()))
            self.drain(timeout_s=remaining)
            if self._sock is None:
                break
        v2_ok = not require_v2 or self.pieces.v2_frames_seen > 0
        return (
            self.total_frame_count >= min_frames
            and self.pieces.pieces_count >= min_pieces
            and v2_ok
        )
