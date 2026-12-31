"""AWR2944 serial capture and optional sensor configuration."""

from collections import deque
import glob
import math
import os
from pathlib import Path
import struct
import threading
import time
from typing import Any, Callable

from . import radar_protocol as reader


FRAME_PERIOD_S = .05  # radar.cfg frameCfg: 20 Hz
SETTLE_S = .1  # let the body come to rest and frames measured during the motion arrive
LIVE_S = .5  # no frame for this long: the stream is not running, do not wait for it


def detect_radar_port(interface: str) -> str | None:
    """Use the XDS110 interface identity; never guess from serial port order."""
    matches = sorted(glob.glob(f"/dev/serial/by-id/*Texas_Instruments_XDS110*-if{interface}*"))
    return matches[0] if len(matches) == 1 else None


def decode_points(packet: bytes, num_obj: int, num_tlvs: int, max_points: int | None = None,
                  drop_invalid: bool = True):
    """Every finite [x, y, z, doppler] of one frame with its SNR, and the count before any cap.

    All points are kept unless ``max_points`` is a positive integer. ``drop_invalid=False`` keeps
    non-finite points too, as nulls, so that indexes match the packet."""
    xyzd, snr = reader.parse_packet(packet, num_obj, num_tlvs)
    points: list[list[float]] = []
    snr_db: list[float | None] = []
    for row, value in zip(xyzd, snr):
        if drop_invalid and not all(math.isfinite(v) for v in row):
            continue
        points.append([round(v, 4) if math.isfinite(v) else None for v in row])
        snr_db.append(None if value is None else round(value, 2))
    count = len(points)
    if isinstance(max_points, int) and max_points > 0:
        points, snr_db = points[:max_points], snr_db[:max_points]
    return points, snr_db, count


class RadarStream:
    """AWR2944 밀리미터파 레이더 포인트 클라우드를 백그라운드에서 수신합니다."""

    def __init__(self, cfg: dict[str, Any], mock: bool = False,
                 on_frame: Callable[[dict[str, Any]], None] | None = None):
        self.cfg = cfg
        self.mock = mock
        self.enabled = bool(cfg.get("enabled", True))

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

        self._sample: dict[str, Any] | None = None
        self._sample_mono: float | None = None
        self.on_frame = on_frame  # every uncapped live frame, called on the capture thread
        self.merge_frames = int(cfg.get("merge_frames", 10))
        self._recent: deque = deque(maxlen=self.merge_frames)
        self._still_since = 0.0
        self._initializing: bool = False
        self._error: str | None = None if self.enabled else "disabled"

    def start(self) -> None:
        if not self.enabled:
            return
        target = self._run_mock if self.mock else self._run_live
        self._thread = threading.Thread(target=self._run, args=(target,), daemon=True, name="sensor-radar")
        self._thread.start()

    def _run(self, target) -> None:
        try:
            target()
        except Exception as exc:
            with self._lock:
                self._error = f"{type(exc).__name__}: {exc}"

    @property
    def ready(self) -> bool:
        with self._lock:
            return not self.enabled or self._sample is not None or (
                not self._initializing and self._error is not None
                and self._error != "Waiting for radar frames (check sensorStart)"
            )

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _resolve_port(self) -> str | None:
        port_cfg = self.cfg.get("port", "auto")
        if port_cfg and port_cfg != "auto":
            return str(port_cfg)
        return detect_radar_port("03")

    def _resolve_cli_port(self) -> str | None:
        cli_cfg = self.cfg.get("cli_port", "auto")
        if cli_cfg and cli_cfg != "auto":
            return str(cli_cfg)
        return detect_radar_port("00")

    def _send_radar_cfg(self) -> tuple[bool, str]:
        """레이더가 정지 상태일 때 CLI 포트(-if00)로 cfg 및 sensorStart를 전송합니다."""
        import serial

        cli_port = self._resolve_cli_port()
        if not cli_port or (cli_port.startswith("/dev/") and not os.path.exists(cli_port)):
            return False, f"Radar CLI port not found ({cli_port or 'auto'})"

        cfg_path = Path(self.cfg["cfg_path"])

        if not cfg_path.exists():
            return False, f"Radar cfg file not found: {cfg_path}"

        cli_baud = int(self.cfg.get("cli_baud", 115200))
        data_baud = int(self.cfg.get("baud", 3125000))

        def _send_cmd(ser_cli: serial.Serial, cmd: str, timeout: float = 3.0) -> bool:
            ser_cli.reset_input_buffer()
            ser_cli.write((cmd + "\n").encode("ascii"))
            ser_cli.flush()
            resp = ""
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and not self._stop.is_set():
                chunk = ser_cli.read(ser_cli.in_waiting or 1)
                if chunk:
                    resp += chunk.decode(errors="ignore")
                    if "Done" in resp and "mmwDemo:/>" in resp:
                        return True
                    if "Error" in resp and "mmwDemo:/>" in resp:
                        return False
            return "Done" in resp

        try:
            with serial.Serial(cli_port, cli_baud, timeout=0.05) as ser_cli:
                time.sleep(0.2)
                ser_cli.reset_input_buffer()
                ser_cli.reset_output_buffer()

                _send_cmd(ser_cli, "sensorStop", timeout=2.0)
                if not _send_cmd(ser_cli, f"configDataPort {data_baud} 1", timeout=2.0):
                    return False, "Radar configDataPort failed"

                for raw_line in cfg_path.read_text(encoding="utf-8").splitlines():
                    line = raw_line.strip()
                    if not line or line.startswith("%"):
                        continue
                    if line.startswith("sensorStart") or line.startswith("configDataPort") or line.startswith("sensorStop"):
                        continue
                    if not _send_cmd(ser_cli, line, timeout=3.0):
                        return False, f"Radar cfg command failed: {line}"

                if not _send_cmd(ser_cli, "sensorStart", timeout=5.0):
                    return False, "Radar sensorStart failed"
                return True, f"Started with {cfg_path.name}"
        except Exception as exc:
            return False, f"Radar init error: {type(exc).__name__}: {exc}"

    def _run_live(self) -> None:
        import serial

        baud = int(self.cfg.get("baud", 3125000))
        max_points = self.cfg.get("max_points")

        while not self._stop.is_set():
            port_name = self._resolve_port()
            if not port_name or (port_name.startswith("/dev/") and not os.path.exists(port_name)):
                with self._lock:
                    self._error = f"Radar data port not found ({port_name or 'auto'})"
                self._stop.wait(2.0)
                continue

            try:
                with serial.Serial(port_name, baud, timeout=0.1) as ser:
                    buf = bytearray()
                    dropped = 0
                    init_attempted = False
                    opened_mono = time.monotonic()
                    with self._lock:
                        if self._sample is None:
                            self._error = "Waiting for radar frames (check sensorStart)"

                    while not self._stop.is_set():
                        chunk = ser.read(min(max(ser.in_waiting, 1), 65536))
                        if not chunk:
                            if (
                                not init_attempted
                                and self._sample is None
                                and bool(self.cfg.get("auto_init", True))
                                and (time.monotonic() - opened_mono) >= 0.4
                            ):
                                init_attempted = True
                                self._initializing = True
                                try:
                                    with self._lock:
                                        self._error = "Initializing radar cfg..."
                                    ok, msg = self._send_radar_cfg()
                                    with self._lock:
                                        if not ok and self._sample is None:
                                            self._error = msg
                                    ser.reset_input_buffer()
                                finally:
                                    self._initializing = False
                            continue
                        buf.extend(chunk)

                        while True:
                            idx = buf.find(reader.MAGIC)
                            if idx < 0:
                                if len(buf) > 7:
                                    del buf[:-7]
                                break
                            if idx > 0:
                                del buf[:idx]
                            if len(buf) < reader.HEADER_SIZE:
                                break

                            total_len = struct.unpack_from("<I", buf, 12)[0]
                            if not reader.HEADER_SIZE <= total_len <= 1_000_000:
                                del buf[0]
                                dropped += 1
                                continue
                            if len(buf) < total_len:
                                break

                            packet = bytes(buf[:total_len])
                            if not reader.packet_is_valid(packet):
                                del buf[0]
                                dropped += 1
                                continue

                            del buf[:total_len]
                            frame_num, num_obj, num_tlvs = reader.parse_header(packet)
                            now = time.time()
                            pts_list, snr_list, total_valid = decode_points(
                                packet, num_obj, num_tlvs, max_points)
                            self._accept({
                                "port": port_name,
                                "frame": int(frame_num),
                                "count": total_valid,
                                "points_xyzd": pts_list,
                                "snr_db": snr_list,
                                "dropped_packets": dropped,
                                "timestamp": now,
                            })
                            if self.on_frame is not None:
                                full, full_snr, _ = decode_points(packet, num_obj, num_tlvs, drop_invalid=False)
                                self.on_frame({
                                    "frame": int(frame_num), "timestamp": now, "dropped_packets": dropped,
                                    "points_xyzd": full, "snr_db": full_snr,
                                    "noise_db": reader.parse_noise(packet, num_tlvs),
                                })
            except Exception as exc:
                with self._lock:
                    self._error = f"{type(exc).__name__}: {exc}"
                if not self._stop.is_set():
                    self._stop.wait(2.0)

    def _run_mock(self) -> None:
        frame = 0
        while not self._stop.is_set():
            frame += 1
            self._accept({
                "port": "mock",
                "frame": frame,
                "count": 2,
                "points_xyzd": [
                    [0.0, 0.85, 0.05, 0.0],
                    [0.18, 1.20, 0.02, 0.0],
                ],
                "snr_db": [18.5, 14.2],
                "dropped_packets": 0,
                "timestamp": time.time(),
            })
            self._stop.wait(FRAME_PERIOD_S)

    def _accept(self, sample: dict[str, Any]) -> None:
        now = time.monotonic()
        with self._lock:
            self._sample = sample
            self._sample_mono = now
            self._recent.append((now, sample))
            self._error = None

    def motion_finished(self) -> None:
        """Frames up to now were seen from another pose, so they are no longer merged."""
        with self._lock:
            self._still_since = time.monotonic() + SETTLE_S

    def _still_frames(self) -> list[dict[str, Any]]:
        """Newest frames (oldest first) since the last motion; call with the lock held."""
        if self._sample_mono is None:
            return []
        oldest = max(self._still_since, self._sample_mono - 2 * self.merge_frames * FRAME_PERIOD_S)
        return [sample for received, sample in self._recent if received >= oldest]

    def wait_merged(self) -> None:
        """After a motion, wait until enough standing frames exist; returns at once without live frames."""
        deadline = time.monotonic() + SETTLE_S + 2 * self.merge_frames * FRAME_PERIOD_S
        while not self._stop.is_set():
            with self._lock:
                now = time.monotonic()
                live = self._sample_mono is not None and now - self._sample_mono < LIVE_S
                if not live or len(self._still_frames()) >= self.merge_frames or now >= deadline:
                    return
            time.sleep(.01)

    def snapshot(self) -> dict[str, Any]:
        """The newest frames taken while standing, merged; ``point_frames`` gives each point's source frame.

        Points of ``frame`` are the current view (obstacles); the older ones add density (places)."""
        with self._lock:
            sample = self._sample
            mono = self._sample_mono
            frames = self._still_frames() or ([sample] if sample is not None else [])
            err = self._error

        if sample is None:
            return {
                "available": False,
                "frame": None,
                "frames_merged": 0,
                "count": 0,
                "points_xyzd": [],
                "point_frames": [],
                "snr_db": [],
                "timestamp": None,
                "age_s": None,
                "error": err or "No radar frame received yet",
            }

        return {
            "available": True,
            "frame": sample["frame"],
            "frames_merged": len(frames),
            "count": sum(item["count"] for item in frames),
            "points_xyzd": [list(point) for item in frames for point in item["points_xyzd"]],
            "point_frames": [item["frame"] for item in frames for _ in item["points_xyzd"]],
            "snr_db": [value for item in frames for value in item["snr_db"]],
            "dropped_packets": sample["dropped_packets"],
            "timestamp": sample["timestamp"],
            "age_s": round(time.monotonic() - mono, 4) if mono is not None else None,
            "error": err,
        }
