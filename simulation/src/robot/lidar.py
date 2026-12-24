"""The robot's lidar scans (LidarScan in platform_shared/message.proto) as the arrays lidar_slam.py works on."""
import queue
import threading

import numpy as np

from src.hexapod.backends.messages import pb

POINTS_PER_PACKET = 12
MIN_RANGE_M = 0.02
SILENCE_S = 3.0

Points = tuple[np.ndarray, np.ndarray, np.ndarray]


def subscribe(topic: str) -> bytes:
    tag = pb.Message.DESCRIPTOR.fields_by_name[topic].number
    return pb.Message(sub_notif=pb.SubscribeNotification(tag=tag)).SerializeToString()


def unsubscribe(topic: str) -> bytes:
    tag = pb.Message.DESCRIPTOR.fields_by_name[topic].number
    return pb.Message(unsub_notif=pb.UnsubscribeNotification(tag=tag)).SerializeToString()


def points(scan: pb.LidarScan) -> Points:
    """Every point's angle in degrees in the body frame, falling from point to point, distance in metres (0 for no return) and intensity."""
    ends = np.array(scan.packet_angles, dtype=np.float64).reshape(-1, 2) / 100.0
    steps = ((ends[:, 0] - ends[:, 1]) % 360.0) / (POINTS_PER_PACKET - 1)
    angles = (ends[:, :1] - steps[:, None] * np.arange(POINTS_PER_PACKET)) % 360.0
    distances = np.array(scan.distances, dtype=np.float64) / 1000.0
    return angles.ravel(), distances, np.frombuffer(scan.intensities, dtype=np.uint8).astype(np.float64)


class RevolutionJoiner:
    """Whole revolutions from the scans: the parts of a slow one are joined. After a scan that never arrived the
    revolution under way is dropped, since the missing one may have been its first part."""

    def __init__(self):
        self._parts: list[Points] = []
        self._next_seq = None
        self._broken = False
        self.missed = 0  # scans the robot numbered that never arrived

    def add(self, scan: pb.LidarScan) -> Points | None:
        if self._next_seq is not None and scan.seq != self._next_seq:
            # A lower number is a robot that restarted.
            self.missed += max(scan.seq - self._next_seq, 0)
            self._broken = True
            self._parts.clear()
        self._next_seq = scan.seq + 1
        self._parts.append(points(scan))
        if scan.continued:
            return None
        whole = tuple(np.concatenate(columns) for columns in zip(*self._parts))
        self._parts.clear()
        broken, self._broken = self._broken, False
        return None if broken else whole


def returns(revolution: Points) -> Points:
    """The points that hit something, their angles in radians."""
    angles, distances, intensities = revolution
    hit = distances > MIN_RANGE_M
    return np.deg2rad(angles[hit]), distances[hit], intensities[hit]


def robot_scans(host: str):
    """Yields the newest revolution each time one is asked for, so a slow map skips scans instead of lagging. Ends
    with a ConnectionError when the robot falls silent."""
    from websockets.exceptions import WebSocketException
    from websockets.sync.client import connect

    newest: queue.Queue = queue.Queue(maxsize=1)

    def replace(item) -> None:
        try:
            newest.get_nowait()
        except queue.Empty:
            pass
        newest.put(item)

    def read(socket) -> None:
        joiner = RevolutionJoiner()
        try:
            while True:
                message = pb.Message.FromString(socket.recv(timeout=SILENCE_S))
                if message.WhichOneof("message") == "lidar_scan":
                    revolution = joiner.add(message.lidar_scan)
                    if revolution is not None:
                        replace(returns(revolution))
        except TimeoutError:
            replace(ConnectionError(f"no scan for {SILENCE_S:g} s: check the lidar's wires and that it spins"))
        except WebSocketException as error:
            replace(ConnectionError(f"the robot closed the connection: {error}"))

    with connect(f"ws://{host}/api/ws", max_size=None) as socket:
        socket.send(subscribe("lidar_scan"))
        threading.Thread(target=read, args=(socket,), daemon=True).start()
        while True:
            item = newest.get()
            if isinstance(item, ConnectionError):
                raise item
            yield item
