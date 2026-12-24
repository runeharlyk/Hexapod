"""Measures what the lidar costs the robot, and says whether it passes: internal RAM, control-loop overruns and scans.

    uv run python lidar_load_test.py --robot 192.168.1.39

Put the robot in STAND first, so that its control loop does its full work; this script sends no motion of any kind.
It opens the camera stream, then alternates phases without and with the lidar's scans, and compares them. The robot
counts its own ticks and overruns (AnalyticsData), so a poor link costs no measurement. The exit code is 0 for PASS,
1 for FAIL and 2 for INVALID, a run that proves nothing; every figure goes to a JSON file.
"""
import argparse
import asyncio
import json
import math
import sys
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path

import websockets

from src.hexapod.backends.messages import pb
from src.robot.lidar import RevolutionJoiner, returns, subscribe, unsubscribe

UINT32 = 2 ** 32
SILENCE_S = 5.0
CAMERA_BOUNDARY = b"--hexapodframe"
SERVO_MODES = (pb.STAND, pb.WALK, pb.WALK_NN, pb.ANIMATE)

# Proposed limits. The camera's driver takes its DMA buffer, at most 8 KB, in one piece (sdkconfig.defaults), and
# with about 5 KB free the camera and some workers failed to start (docs/hardware-acceptance.md).
MIN_FREE_INTERNAL = 20 * 1024
MIN_DMA_BLOCK = 8 * 1024
MAX_EXTRA_OVERRUN_RATE = 0.001
MIN_SCAN_HZ = 8.0
MAX_BAD_PACKET_SHARE = 0.01
MAX_MISSED_SHARE = 0.2


@dataclass
class Phase:
    lidar: bool
    seconds: float = 0.0
    ticks: int = 0
    overruns: int = 0
    busy_us: int = 0
    free_internal: int = 0
    dma_block: int = 0
    camera_frames: int = 0
    scans: int = 0
    revolutions: int = 0
    missed_scans: int = 0
    points_per_revolution: float = 0.0
    bad_packets: int = 0
    packets: int = 0
    modes: list[str] = field(default_factory=list)


class Robot:
    """One WebSocket client: the newest analytics and mode, and the scans since they were last cleared."""

    def __init__(self, socket):
        self._socket = socket
        self.analytics: list[pb.AnalyticsData] = []
        self.modes: list[int] = []
        self.scans: list[pb.LidarScan] = []

    async def listen(self) -> None:
        while True:
            message = pb.Message.FromString(await asyncio.wait_for(self._socket.recv(), SILENCE_S))
            kind = message.WhichOneof("message")
            if kind == "analytics":
                self.analytics.append(message.analytics)
            elif kind == "mode":
                self.modes.append(message.mode.mode)
            elif kind == "lidar_scan":
                self.scans.append(message.lidar_scan)

    async def send(self, frame: bytes) -> None:
        await self._socket.send(frame)

    async def next_analytics(self) -> pb.AnalyticsData:
        count = len(self.analytics)
        while len(self.analytics) == count:
            await asyncio.sleep(0.01)
        return self.analytics[-1]


class Camera:
    """Watches the MJPEG stream as a browser would, and counts its frames."""

    def __init__(self, host: str):
        self._host = host
        self.frames = 0

    async def watch(self) -> None:
        while True:
            try:
                await self._stream()
            except (OSError, asyncio.IncompleteReadError):
                pass
            await asyncio.sleep(1)

    async def _stream(self) -> None:
        name, _, port = self._host.partition(":")
        reader, writer = await asyncio.open_connection(name, int(port or 80))
        try:
            writer.write(f"GET /api/camera/stream HTTP/1.1\r\nHost: {self._host}\r\n\r\n".encode())
            await writer.drain()
            tail = b""
            while chunk := await reader.read(65536):
                seen = tail + chunk
                self.frames += seen.count(CAMERA_BOUNDARY)
                tail = seen[-(len(CAMERA_BOUNDARY) - 1):]
        finally:
            writer.close()


async def measure(robot: Robot, camera: Camera, lidar: bool, seconds: float) -> Phase:
    await robot.send(subscribe("lidar_scan") if lidar else unsubscribe("lidar_scan"))
    # Two frames after the change: the first may hold a sample from before it.
    await robot.next_analytics()
    first = await robot.next_analytics()
    begin, started, frames = len(robot.analytics) - 1, time.monotonic(), camera.frames
    modes = len(robot.modes)
    robot.scans.clear()
    last = first
    while time.monotonic() - started < seconds:
        last = await robot.next_analytics()
    samples = robot.analytics[begin:]
    joiner = RevolutionJoiner()
    scans = list(robot.scans)
    revolutions = [revolution for scan in scans if (revolution := joiner.add(scan)) is not None]
    if last.uptime < first.uptime:
        raise ConnectionError("the robot restarted during the test")
    return Phase(
        lidar=lidar,
        seconds=time.monotonic() - started,
        ticks=(last.control_ticks - first.control_ticks) % UINT32,
        overruns=(last.control_overruns - first.control_overruns) % UINT32,
        busy_us=(last.control_busy_us - first.control_busy_us) % UINT32,
        free_internal=min(s.free_heap for s in samples),
        dma_block=min(s.max_alloc_dma for s in samples),
        camera_frames=camera.frames - frames,
        scans=len(scans),
        revolutions=len(revolutions),
        missed_scans=joiner.missed,
        points_per_revolution=sum(len(returns(r)[1]) for r in revolutions) / max(len(revolutions), 1),
        bad_packets=scans[-1].bad_packets - scans[0].bad_packets if scans else 0,
        packets=sum(len(scan.packet_angles) // 2 for scan in scans),
        # The mode in force as the phase began, and every change in it.
        modes=[pb.ModesEnum.Name(m) if m in pb.ModesEnum.values() else str(m) for m in robot.modes[max(modes - 1, 0):]],
    )


@dataclass
class Check:
    """One measured figure beside its limit, so that a result close to it shows."""
    name: str
    value: float
    limit: float
    at_least: bool  # else at most

    @property
    def ok(self) -> bool:
        return self.value >= self.limit if self.at_least else self.value <= self.limit

    def __str__(self) -> str:
        return f"{self.name}: {self.value:.6g}, {'at least' if self.at_least else 'at most'} {self.limit:.6g}"


def total(phases: list[Phase], name: str) -> float:
    return sum(getattr(p, name) for p in phases)


def checks(phases: list[Phase]) -> list[Check]:
    off = [p for p in phases if not p.lidar]
    on = [p for p in phases if p.lidar]
    rate_off, rate_on = (total(of, "overruns") / total(of, "ticks") for of in (off, on))
    noise = math.sqrt(sum(total(of, "overruns") / total(of, "ticks") ** 2 for of in (off, on)))
    return [
        Check("bytes of internal RAM free with scans", min(p.free_internal for p in on), MIN_FREE_INTERNAL, True),
        Check("bytes in the largest DMA block with scans", min(p.dma_block for p in on), MIN_DMA_BLOCK, True),
        # Over 1 per 1000, a rise that chance alone can make is allowed too.
        Check("overruns more per 1000 ticks with scans", 1000 * (rate_on - rate_off),
              1000 * max(MAX_EXTRA_OVERRUN_RATE, 3 * noise), False),
        Check("revolutions a second", (total(on, "revolutions") + total(on, "missed_scans")) / total(on, "seconds"),
              MIN_SCAN_HZ, True),
        Check("% of the lidar's packets damaged (the data wire's length and ground)",
              100 * total(on, "bad_packets") / max(total(on, "packets"), 1), 100 * MAX_BAD_PACKET_SHARE, False),
    ]


def judge(phases: list[Phase], with_camera: bool = True) -> tuple[str, list[str], list[Check]]:
    """PASS, FAIL or INVALID, the reasons, and for a valid run every figure beside its limit."""
    on = [p for p in phases if p.lidar]
    invalid = []
    modes = {mode for p in phases for mode in p.modes}
    servo_modes = {pb.ModesEnum.Name(mode) for mode in SERVO_MODES}
    if len(modes) != 1 or not modes <= servo_modes:
        invalid.append(f"the robot was in {', '.join(sorted(modes)) or 'an unknown mode'}: put it in STAND and leave it "
                       "there, or the control loop does not do its full work")
    if any(p.ticks == 0 for p in phases):
        invalid.append("the robot counts no control ticks: its firmware is older than this test")
    if with_camera and any(p.camera_frames == 0 for p in phases):
        invalid.append("the camera sent no frames in every phase")
    if any(p.scans == 0 for p in on):
        invalid.append("no scans came: check the lidar's 5 V, ground and data wire (GPIO14), and that it spins")
    elif total(on, "missed_scans") > MAX_MISSED_SHARE * (total(on, "scans") + total(on, "missed_scans")):
        invalid.append("the link dropped too many scans: move the robot closer to the access point")
    if invalid:
        return "INVALID", invalid, []

    checked = checks(phases)
    failed = [str(check) for check in checked if not check.ok]
    return "FAIL" if failed else "PASS", failed, checked


def report(phases: list[Phase]) -> str:
    lines = [f"{'lidar':>6} {'ticks':>7} {'overruns':>9} {'/1000':>7} {'work/tick':>10} {'free RAM':>9} {'DMA block':>9} "
             f"{'camera':>8} {'scans':>8} {'points':>7} {'damaged':>8} {'missed':>7}"]
    for p in phases:
        ticks = max(p.ticks, 1)
        lines.append(f"{'on' if p.lidar else 'off':>6} {p.ticks:>7} {p.overruns:>9} {1000 * p.overruns / ticks:>7.2f} "
                     f"{p.busy_us / ticks:>7.0f} us {p.free_internal:>9} {p.dma_block:>9} "
                     f"{p.camera_frames / p.seconds:>4.1f} fps {p.revolutions / p.seconds:>5.1f} Hz "
                     f"{p.points_per_revolution:>7.0f} {p.bad_packets:>8} {p.missed_scans:>7}")
    return "\n".join(lines)


async def run(host: str, seconds: float, rounds: int, with_camera: bool = True) -> list[Phase]:
    camera = Camera(host)
    phases = []
    async with websockets.connect(f"ws://{host}/api/ws", open_timeout=10, close_timeout=1, max_size=None) as socket:
        robot = Robot(socket)
        tasks = [asyncio.create_task(robot.listen())]
        if with_camera:
            tasks.append(asyncio.create_task(camera.watch()))

        async def script() -> None:
            await robot.send(subscribe("mode"))
            await robot.send(subscribe("analytics"))
            for number in range(2 * rounds):
                lidar = number % 2 == 1
                print(f"phase {number + 1} of {2 * rounds}: lidar {'on' if lidar else 'off'}, {seconds:g} s", file=sys.stderr)
                phases.append(await measure(robot, camera, lidar, seconds))

        work = asyncio.create_task(script())
        try:
            # The listener ends only with an error, a silent or closed link.
            done, _ = await asyncio.wait([work, tasks[0]], return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                task.result()
        finally:
            for task in (*tasks, work):
                task.cancel()
            await asyncio.gather(*tasks, work, return_exceptions=True)
    return phases


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--robot", required=True, help="host name or address, e.g. 192.168.1.39")
    parser.add_argument("--seconds", type=float, default=30, help="length of each phase")
    parser.add_argument("--rounds", type=int, default=2, help="how often to measure without and with the lidar")
    parser.add_argument("--no-camera", action="store_true", help="leave the camera stream closed")
    parser.add_argument("--out", help="JSON file (default: lidar-load-<time>.json)")
    args = parser.parse_args()
    try:
        phases = asyncio.run(run(args.robot, args.seconds, args.rounds, not args.no_camera))
    except (OSError, TimeoutError, websockets.WebSocketException) as error:
        print(f"INVALID: the link to the robot failed: {error or type(error).__name__}")
        return 2
    verdict, reasons, checked = judge(phases, not args.no_camera)
    out = Path(args.out or f"lidar-load-{datetime.now():%Y%m%d-%H%M%S}.json")
    out.write_text(json.dumps({"verdict": verdict, "reasons": reasons, "checks": [asdict(c) for c in checked],
                               "phases": [asdict(p) for p in phases]}, indent=1))
    print(report(phases))
    if checked:
        print("\nagainst the limits:" + "".join(f"\n  {'ok  ' if c.ok else 'FAIL'} {c}" for c in checked))
    print(f"\n{verdict}" + "".join(f"\n  - {reason}" for reason in reasons))
    print(f"figures in {out}")
    return {"PASS": 0, "FAIL": 1, "INVALID": 2}[verdict]


if __name__ == "__main__":
    sys.exit(main())
