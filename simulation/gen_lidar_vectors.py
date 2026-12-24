"""Writes platform_shared/lidar_vectors.json: byte streams as the LD500 sends them, and the LidarScan messages the
firmware must make of each.

Which packets belong to which scan, and where a point lies about the robot, are stated here by hand, so the file checks
the firmware's assembler and both sides' angles instead of repeating them. The checksum is lidar_slam.py's, which the
real lidar's stream passed.

    uv run python gen_lidar_vectors.py
"""
import json
import struct
from pathlib import Path

from lidar_slam import HEADER, POINTS_PER_PACKET, VERLEN, crc8
from src.hexapod.backends.messages import pb

OUT = Path(__file__).resolve().parents[1] / "platform_shared" / "lidar_vectors.json"
ABOUT = ("LD500 byte streams and the socket_message.Message frames, each a lidar_scan, that the firmware makes of them "
         "with every packet read at t_us and the lidar's zero at the body angle mounting; directions states where the "
         "lidar's angles point on the robot. Angles are in 0.01 deg. Written by simulation/gen_lidar_vectors.py; checked by the firmware's "
         "test_lidar and by simulation/tests/test_lidar.py.")
T_US = 5_000_000
FORWARD = 9000  # the lidar's zero points to the robot's front

# 0.01 deg. The lidar counts clockwise from its own zero, the body counter-clockwise from its right (docs/conventions.md).
DIRECTIONS = [
    {"side": "front", "mounting": FORWARD, "lidar": 0, "body": 9000},
    {"side": "right", "mounting": FORWARD, "lidar": 9000, "body": 0},
    {"side": "rear", "mounting": FORWARD, "lidar": 18000, "body": 27000},
    {"side": "left", "mounting": FORWARD, "lidar": 27000, "body": 18000},
    {"side": "a little left of the front", "mounting": FORWARD, "lidar": 35900, "body": 9100},
    {"side": "right, the lidar's zero to the right", "mounting": 0, "lidar": 0, "body": 0},
    {"side": "rear, the lidar's zero to the right", "mounting": 0, "lidar": 9000, "body": 27000},
]


def revolution(packets: int, start_ms: int, first_angle: int = 40, far: bool = False) -> list[dict]:
    """Packets evenly spaced over a turn; first_angle, in 0.01 deg, is the first point's: at 40 the turn
    ends short of 0 degrees."""
    pitch = 36000 / packets
    span = pitch * (POINTS_PER_PACKET - 1) / POINTS_PER_PACKET
    return [{
        "start": round(first_angle + i * pitch) % 36000,
        "end": round(first_angle + i * pitch + span) % 36000,
        "ms": (start_ms + round(i * 2.4)) % 30000,
        "points": [(65535 if far and k == 0 else 0 if k == 5 else 400 + 13 * i + k, (7 * i + k) % 256)
                   for k in range(POINTS_PER_PACKET)],
    } for i in range(packets)]


def raw(packet: dict) -> bytes:
    body = struct.pack("<BBHH", HEADER, VERLEN, 3600, packet["start"])
    body += b"".join(struct.pack("<HB", *point) for point in packet["points"])
    body += struct.pack("<HH", packet["end"], packet["ms"])
    return body + bytes([crc8(body)])


def scan(seq: int, packets: list[dict], bad_packets: int = 0, continued: bool = False, mounting: int = FORWARD) -> str:
    points = [point for packet in packets for point in packet["points"]]
    return pb.Message(lidar_scan=pb.LidarScan(
        seq=seq, t_us=T_US, duration_ms=(packets[-1]["ms"] - packets[0]["ms"]) % 30000, continued=continued,
        bad_packets=bad_packets, packet_angles=[(mounting - angle) % 36000 for packet in packets
                                               for angle in (packet["start"], packet["end"])],
        distances=[distance if distance < 16384 else 0 for distance, _ in points],
        intensities=bytes(intensity for _, intensity in points))).SerializeToString(deterministic=True).hex()


def vectors() -> list[dict]:
    joined = lambda packets: b"".join(raw(packet) for packet in packets)
    out = []

    def add(name: str, stream: bytes, scans: list[str], mounting: int = FORWARD) -> None:
        out.append({"name": name, "mounting": mounting, "stream": stream.hex(), "scans": scans})

    # Three turns of 40 packets. The first packet's points lie past 0 degrees, so each scan is one turn; the first,
    # which may have begun before the reading did, and the last, which nothing ended, are not sent.
    turns = [revolution(40, 96 * i) for i in range(3)]
    add("one scan a revolution", joined(sum(turns, [])), [scan(1, turns[1])])

    # The first packet spans 356 to 364 degrees of the lidar's, so it opens the scan. This lidar's zero points 210.5
    # degrees round the body, whose own 0 then falls inside another packet.
    turns = [revolution(40, 96 * i, first_angle=35600) for i in range(3)]
    add("a packet across 0 degrees opens its scan", joined(sum(turns, [])), [scan(1, turns[1], mounting=21050)], 21050)

    # Packet 10 of the scan has a flipped bit and packet 20 lost a byte; noise stands before the stream, with a false
    # header in it. The scan keeps its other 38 packets.
    turns = [revolution(40, 96 * i) for i in range(3)]
    middle = [raw(packet) for packet in turns[1]]
    middle[10] = middle[10][:30] + bytes([middle[10][30] ^ 0x10]) + middle[10][31:]
    middle[20] = middle[20][:25] + middle[20][26:]
    kept = [packet for i, packet in enumerate(turns[1]) if i not in (10, 20)]
    add("damaged packets are left out", bytes([1, HEADER, 2, HEADER]) + joined(turns[0]) + b"".join(middle) + joined(turns[2]),
        [scan(1, kept, bad_packets=2)])

    # A turn of 60 packets goes out as 46 and 14. A full part does not wait for its turn to end, so the last turn's
    # first part goes out too.
    turns = [revolution(60, 144 * i) for i in range(3)]
    add("a slow revolution goes out in two parts", joined(sum(turns, [])),
        [scan(1, turns[1][:46], continued=True), scan(2, turns[1][46:]), scan(3, turns[2][:46], continued=True)])

    # 0.3 s of the stream is lost in the second turn, whose rest must not join a later turn's.
    turns = [revolution(40, 96 * i) for i in range(6)]
    add("a revolution with a long gap is dropped",
        joined(turns[0] + turns[1][:10] + turns[4][11:] + turns[5] + revolution(40, 576)), [scan(1, turns[5])])

    turns = [revolution(40, 29850 + 96 * i, far=True) for i in range(3)]
    add("the lidar's clock starts again and far points read as none", joined(sum(turns, [])), [scan(1, turns[1])])
    return out


if __name__ == "__main__":
    OUT.write_text(json.dumps({"about": ABOUT, "t_us": T_US, "directions": DIRECTIONS, "vectors": vectors()}, indent=1) + "\n", newline="\n")
    print(f"wrote {OUT}")
