"""Peer-bound WiFi UDP transport; one or more complete protocol lines per datagram.

The vehicle keeps talking to a fixed (ip, port) on this PC, so the station only
has to listen on that port to learn where the vehicle is. When ``wifi_host`` is
set to ``auto`` the socket is bound but not connected: the first well-formed
datagram decides the peer, and every later datagram from anywhere else is
dropped exactly as a connected socket would drop it.
"""
import socket
import threading
from dataclasses import asdict

AUTO_HOSTS = ("", "auto", "自动")


def is_auto_host(value):
    return str(value).strip().lower() in AUTO_HOSTS


class WifiTransport:
    MAX_DATAGRAM = 2048

    def __init__(self, config):
        self.config = config
        self.device = None
        self.peer = None
        self.auto = is_auto_host(config.wifi_host)
        self.write_lock = threading.Lock()
        self.dropped_datagrams = 0

    def open(self):
        self.config.validate()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            # Exclusive bind: two stations must never silently share vehicle replies.
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            sock.bind((self.config.wifi_bind, self.config.wifi_local_port))
            if not self.auto:
                sock.connect((self.config.wifi_host, self.config.wifi_port))
                self.peer = (self.config.wifi_host, int(self.config.wifi_port))
            sock.settimeout(self.config.timeout)
        except Exception:
            sock.close()
            raise
        self.device = sock

    def close(self):
        sock, self.device = self.device, None
        if sock:
            sock.close()

    def read(self):
        if self.device is None:
            raise OSError("WiFi 未连接")
        try:
            # Extra byte detects truncation; never feed a partial datagram to the parser.
            data, source = self.device.recvfrom(self.MAX_DATAGRAM + 1)
        except socket.timeout:
            return b""
        except OSError as exc:
            if getattr(exc, "winerror", None) == 10040:
                self.dropped_datagrams += 1
                return b""
            raise
        if not data or len(data) > self.MAX_DATAGRAM or not data.endswith(b"\n"):
            self.dropped_datagrams += 1
            return b""
        if self.auto:
            if self.peer is None:
                self.peer = source
            elif source != self.peer:
                self.dropped_datagrams += 1
                return b""
        return data

    def write(self, data):
        if not data or len(data) > self.MAX_DATAGRAM or not data.endswith(b"\n"):
            raise ValueError("WiFi 命令必须是完整换行文本，且不超过 2048 字节")
        with self.write_lock:
            if self.device is None:
                raise OSError("WiFi 未连接")
            if self.peer is None:
                raise OSError("尚未发现车辆地址，请确认车辆已上电并在发送数据")
            count = self.device.sendto(data, self.peer) if self.auto else self.device.send(data)
            if count != len(data):
                raise OSError("WiFi 发送不完整")
            return count

    def emergency_stop(self):
        # Stop is idempotent; sets and Flash writes are NEVER repeated here.
        return sum(self.write(b"\r\nstop\r\n") for _ in range(3))

    def status(self):
        peer = None if self.peer is None else f"{self.peer[0]}:{self.peer[1]}"
        return {"connected": self.device is not None, "config": asdict(self.config),
                "auto": self.auto, "peer": peer,
                "dropped_datagrams": self.dropped_datagrams}
