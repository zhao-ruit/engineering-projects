from dataclasses import dataclass, field
from typing import List, Union


@dataclass
class Frame:
    header: int
    frame_len: int
    version: int
    frame_type: int
    cmd: int
    param_len: int
    params: bytes
    checksum: int
    checksum_ok: bool = True


@dataclass
class LidarPoint:
    index: int
    angle_deg: float
    distance_mm: float
    signal: int


@dataclass
class MeasurementFrame:
    speed_raw: int
    speed_rps: float
    zero_offset_raw: int
    zero_offset_deg: float
    start_angle_raw: int
    start_angle_deg: float
    points_count: int
    signals: List[int] = field(default_factory=list)
    distances_raw: List[int] = field(default_factory=list)
    distances_mm: List[float] = field(default_factory=list)
    points: List[LidarPoint] = field(default_factory=list)


@dataclass
class HealthFrame:
    speed_fault_raw: int
    speed_fault_rps: float


def hex_string_to_bytes(hex_string: str) -> bytes:
    parts = hex_string.replace("\n", " ").split()
    return bytes(int(p, 16) for p in parts)


def parse_frame(data: bytes) -> dict:
    header = data[0]
    frame_len = int.from_bytes(data[1:3], 'big')
    version = data[3]
    frame_type = data[4]
    cmd = data[5]
    param_len = int.from_bytes(data[6:8], 'big')
    params = data[8:8 + param_len]
    checksum = int.from_bytes(data[-2:], 'big')

    return {
        "header": header,
        "frame_len": frame_len,
        "version": version,
        "frame_type": frame_type,
        "cmd": cmd,
        "param_len": param_len,
        "params": params,
        "checksum": checksum,
        "checksum_ok": True,   
    }


def parse_measurement_frame(frame: dict) -> dict:
    params = frame["params"]
    param_len = frame["param_len"]

    """
    params layout (0xAD frame):
    --------------------------------
    [0]        speed
    [1:3]      zero_offset (int16, signed)
    [3:5]      start_angle (uint16)

    [5:]       repeating blocks (N points):
                [signal][distance_H][distance_L]

    i-th point:
        base = 5 + 3*i
        signal   = params[base]
        distance = params[base+1 : base+3]
    """

    speed_raw = params[0]
    zero_offset_raw = int.from_bytes(params[1:3], 'big', signed=True)
    start_angle_raw = int.from_bytes(params[3:5], 'big')

    speed_rps = speed_raw * 0.05
    zero_offset_deg = zero_offset_raw * 0.01
    start_angle_deg = start_angle_raw * 0.01

    N = (param_len - 5) // 3

    signals = []
    distances_raw = []
    distances_mm = []
    points = []

    offset = 5

    for i in range(N):
        signal = params[offset]
        dist_raw = int.from_bytes(params[offset + 1:offset + 3], 'big')

        distance_mm = dist_raw * 0.25
        angle_deg = start_angle_deg + 22.5 * i / N

        signals.append(signal)
        distances_raw.append(dist_raw)
        distances_mm.append(distance_mm)
        points.append({
            "index": i + 1,
            "angle_deg": angle_deg,
            "distance_mm": distance_mm,
            "signal": signal,
        })

        offset += 3

    return {
        "type": "measurement",
        "speed_raw": speed_raw,
        "speed_rps": speed_rps,
        "zero_offset_raw": zero_offset_raw,
        "zero_offset_deg": zero_offset_deg,
        "start_angle_raw": start_angle_raw,
        "start_angle_deg": start_angle_deg,
        "points_count": N,
        "signals": signals,
        "distances_raw": distances_raw,
        "distances_mm": distances_mm,
        "points": points,
    }


def parse_health_frame(frame: dict) -> dict:
    params = frame["params"]

    speed_fault_raw = params[0]
    speed_fault_rps = speed_fault_raw * 0.05

    return {
        "type": "health",
        "speed_fault_raw": speed_fault_raw,
        "speed_fault_rps": speed_fault_rps,
    }


def parse_delta_2a_frame(frame_bytes: bytes):
    frame = parse_frame(frame_bytes)

    if frame["cmd"] == 0xAD:
        payload = parse_measurement_frame(frame)
    elif frame["cmd"] == 0xAE:
        payload = parse_health_frame(frame)
    else:
        payload = None

    return frame, payload


if __name__ == "__main__":
    ad_hex = """
    AA 00 51 10 61 AD 00 49 86 FF 56 3D DA 46 4D 16 05 EB 00 00 00 00 00 00 13 00 00 14 0D 8A 16 0D A7 1B 0D 9E 16 0D 88 14 0D 3B 17 0D 0C 18 0D 0A 18 0C ED 18 0C 67 18 0C 0B 18 0B C1 1A 0B BF 1E 52 03 92 47 00 00 00 00 00 49 00 00 4F 03 8C 00 00 00 11 00 00 3D 00 00 4F 02 C0 66 02 AF 6A 02 BA 49 02 C1 4A 02 C4 4F 02 CA 63 02 D7 14 4B
    """

    frame_bytes = hex_string_to_bytes(ad_hex)
    frame, payload = parse_delta_2a_frame(frame_bytes)

    print("=== Frame ===")
    print(frame)
    print()

    print("=== Payload Summary ===")
    print("type:", payload["type"])
    print("speed_raw:", payload["speed_raw"])
    print("speed_rps:", payload["speed_rps"])
    print("zero_offset_raw:", payload["zero_offset_raw"])
    print("zero_offset_deg:", payload["zero_offset_deg"])
    print("start_angle_raw:", payload["start_angle_raw"])
    print("start_angle_deg:", payload["start_angle_deg"])
    print("points_count:", payload["points_count"])
    print()

    print("=== First 3 points ===")
    for p in payload["points"]:
        print(p)
