"""The receiver's half of the lidar: the scans the firmware makes of a stream (platform_shared/lidar_vectors.json, the
frames test_lidar.cpp holds the firmware to) decode to the points lidar_slam.py's own serial driver reads from the
same stream, in the body frame, and the load test tells a good robot from a bad one and from a run that proves nothing."""
import asyncio
import io
import json
import threading
from collections import deque
from pathlib import Path

import numpy as np
import pytest
import websockets

import gen_lidar_vectors
import lidar_load_test
from lidar_slam import LD500Driver, PACKET_LEN, body_angle
from src.hexapod.backends.messages import pb
from src.robot.lidar import RevolutionJoiner, points, returns, robot_scans

STORED = json.loads(gen_lidar_vectors.OUT.read_text())
VECTORS = {v["name"]: v for v in STORED["vectors"]}


def scans_of(name):
    return [pb.Message.FromString(bytes.fromhex(frame)).lidar_scan for frame in VECTORS[name]["scans"]]


def test_the_stored_vectors_are_the_generators():
    assert STORED["vectors"] == gen_lidar_vectors.vectors()
    assert STORED["directions"] == gen_lidar_vectors.DIRECTIONS


@pytest.mark.parametrize("row", STORED["directions"], ids=lambda row: row["side"])
def test_the_lidars_angles_become_the_bodys(row):
    assert body_angle(row["lidar"] / 100, row["mounting"] / 100) == row["body"] / 100


class SerialLidar(LD500Driver):
    """The serial driver on a stored stream."""

    def __init__(self, vector):
        self._stream = bytes.fromhex(vector["stream"])
        super().__init__("stored", mounting=vector["mounting"] / 100)

    def _open(self):
        return io.BytesIO(self._stream)


def xy(revolution):
    angles, distances, _ = revolution
    return np.column_stack((distances * np.cos(angles), distances * np.sin(angles)))


def test_the_robot_and_the_serial_port_give_the_same_points():
    [scan] = scans_of("one scan a revolution")
    # The second of three turns; the robot cannot know that the first is whole.
    _, serial, _ = SerialLidar(VECTORS["one scan a revolution"]).scans()
    robot = returns(points(scan))
    np.testing.assert_allclose(xy(robot), xy(serial), atol=1e-9)
    np.testing.assert_array_equal(robot[2], serial[2])


# The lidar's arrow points forward and it turns clockwise, so a quarter turn after its zero it looks to the right.
def test_a_scan_shows_the_right_at_the_right_and_the_left_at_the_left():
    [scan] = scans_of("one scan a revolution")
    points_xy = xy(returns(points(scan)))
    quarter = len(points_xy) // 4
    for i, (x, y) in enumerate([(0, 1), (1, 0), (0, -1), (-1, 0)]):
        towards = points_xy[i * quarter] / np.linalg.norm(points_xy[i * quarter])
        np.testing.assert_allclose(towards, (x, y), atol=0.02)


def test_the_points_of_a_packet_across_0_degrees_lie_on_both_sides_of_it():
    angles, _, _ = points(scans_of("a packet across 0 degrees opens its scan")[0])
    # The first packet crosses the lidar's zero, which points to 210.5 degrees; the 24th crosses the body's.
    np.testing.assert_allclose(angles[:12], 214.5 - 0.75 * np.arange(12))
    np.testing.assert_allclose(angles[23 * 12:24 * 12], (7.5 - 0.75 * np.arange(12)) % 360, atol=1e-9)


def test_points_without_a_return_are_left_out():
    [scan] = scans_of("one scan a revolution")
    angles, distances, intensities = returns(points(scan))
    assert len(angles) == len(distances) == len(intensities) == 40 * 11
    assert angles.max() < 2 * np.pi and distances.min() == pytest.approx(0.4)


def test_the_parts_of_a_slow_revolution_are_joined():
    first, second, _ = scans_of("a slow revolution goes out in two parts")
    joiner = RevolutionJoiner()
    assert joiner.add(first) is None
    angles, _, _ = joiner.add(second)
    assert len(angles) == 60 * 12
    assert np.all(np.diff(np.unwrap(angles, period=360)) < 0)
    assert joiner.missed == 0


def test_a_lost_part_never_joins_two_revolutions():
    first, second, _ = scans_of("a slow revolution goes out in two parts")

    def part(scan, seq):
        copy = pb.LidarScan.FromString(scan.SerializeToString())
        copy.seq = seq
        return copy

    joiner = RevolutionJoiner()
    assert joiner.add(part(first, 1)) is None
    # Scan 2, the rest of that revolution, and scan 3, the first part of the next, never arrive.
    assert joiner.add(part(second, 4)) is None
    assert joiner.missed == 2
    assert joiner.add(part(first, 5)) is None
    assert len(joiner.add(part(second, 6))[0]) == 60 * 12


class FakeRobot:
    """Answers the topics the lidar's clients follow, and the camera's MJPEG stream, on one port as the robot does."""

    TICK_S = 0.02

    def __init__(self, scans_with_lidar=True, overruns_with_lidar=0, dma_with_lidar=30_000, mode=pb.STAND, camera=True):
        self.scans_with_lidar = scans_with_lidar
        self.overruns_with_lidar = overruns_with_lidar
        self.dma_with_lidar = dma_with_lidar
        self.mode = mode
        self.camera = camera
        self.subscribed = set()
        self.received = []

    async def _camera(self, connection, request):
        if request.path != "/api/camera/stream":
            return None
        if not self.camera:
            return connection.respond(503, "no camera")
        connection.transport.write(b"HTTP/1.1 200 OK\r\n\r\n")
        while not connection.transport.is_closing():
            connection.transport.write(b"\r\n--hexapodframe\r\n")
            await asyncio.sleep(self.TICK_S)
        return connection.respond(503, "stream over")

    async def _serve(self, socket):
        sender = asyncio.create_task(self._send(socket))
        try:
            async for frame in socket:
                message = pb.Message.FromString(frame)
                kind = message.WhichOneof("message")
                self.received.append(kind)
                if kind == "sub_notif":
                    self.subscribed.add(message.sub_notif.tag)
                    if message.sub_notif.tag == pb.Message.MODE_FIELD_NUMBER:
                        await socket.send(pb.Message(mode=pb.ModeData(mode=self.mode)).SerializeToString())
                elif kind == "unsub_notif":
                    self.subscribed.discard(message.unsub_notif.tag)
        finally:
            sender.cancel()

    async def _send(self, socket):
        template = scans_of("one scan a revolution")[0]
        ticks = overruns = seq = uptime = 0
        while True:
            await asyncio.sleep(self.TICK_S)
            lidar = pb.Message.LIDAR_SCAN_FIELD_NUMBER in self.subscribed
            ticks, uptime = ticks + 1000, uptime + 1
            overruns += self.overruns_with_lidar if lidar else 0
            if lidar and self.scans_with_lidar:
                seq += 1
                template.seq = seq
                await socket.send(pb.Message(lidar_scan=template).SerializeToString())
            if pb.Message.ANALYTICS_FIELD_NUMBER in self.subscribed:
                await socket.send(pb.Message(analytics=pb.AnalyticsData(
                    uptime=uptime, free_heap=60_000, max_alloc_dma=self.dma_with_lidar if lidar else 40_000,
                    control_ticks=ticks, control_overruns=overruns, control_busy_us=ticks * 900)).SerializeToString())

    def serve(self):
        return websockets.serve(self._serve, "127.0.0.1", 0, process_request=self._camera)


def load_test(robot):
    async def run():
        async with robot.serve() as server:
            port = server.sockets[0].getsockname()[1]
            return await lidar_load_test.run(f"127.0.0.1:{port}", seconds=0.5, rounds=2)

    phases = asyncio.run(run())
    lidar_load_test.report(phases)
    return phases, *lidar_load_test.judge(phases)


def test_the_load_test_passes_a_robot_the_lidar_costs_nothing_and_leaves_the_robot_alone():
    robot = FakeRobot()
    phases, verdict, reasons, checked = load_test(robot)
    assert (verdict, reasons) == ("PASS", [])
    assert [(c.value, c.limit) for c in checked[:3]] == [(60_000, 20_480), (30_000, 8_192), (0, 1)]
    assert [p.lidar for p in phases] == [False, True, False, True]
    assert [p.scans > 0 for p in phases] == [False, True, False, True]
    assert all(p.busy_us == 900 * p.ticks for p in phases)
    assert set(robot.received) == {"sub_notif", "unsub_notif"}


@pytest.mark.parametrize("robot, verdict, reason", [
    (dict(overruns_with_lidar=20), "FAIL", "overruns more"),
    (dict(dma_with_lidar=4_000), "FAIL", "largest DMA block"),
    (dict(scans_with_lidar=False), "INVALID", "no scans came"),
    (dict(mode=pb.DEACTIVATED), "INVALID", "STAND"),
    (dict(camera=False), "INVALID", "camera"),
])
def test_the_load_test_names_what_is_wrong(robot, verdict, reason):
    _, given, reasons, _ = load_test(FakeRobot(**robot))
    assert given == verdict
    assert len(reasons) == 1 and reason in reasons[0]


def test_robot_scans_yields_revolutions_and_ends_when_the_robot_falls_silent(monkeypatch):
    monkeypatch.setattr("src.robot.lidar.SILENCE_S", 0.3)
    robot = FakeRobot()
    address = deque()
    ready, stop = threading.Event(), threading.Event()

    async def serve():
        async with robot.serve() as server:
            address.append(server.sockets[0].getsockname()[1])
            ready.set()
            await asyncio.to_thread(stop.wait)

    thread = threading.Thread(target=lambda: asyncio.run(serve()))
    thread.start()
    try:
        assert ready.wait(5)
        source = robot_scans(f"127.0.0.1:{address[0]}")
        angles, distances, _ = next(source)
        assert len(angles) == len(distances) == 40 * 11
        robot.scans_with_lidar = False
        with pytest.raises(ConnectionError, match="no scan"):
            for _ in range(3):
                next(source)
    finally:
        stop.set()
        thread.join()
