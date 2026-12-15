"""Thread-safe request client with bounded waits and timeout recovery."""

from __future__ import annotations

import socket
import threading

import zmq

from .protocol import INFO_REQUEST, MAX_MESSAGE_BYTES, VERSION, decode_reply, unpack_buffers


class TcpRemote:
    ident = socket.gethostname().encode()

    def __init__(self, remote, timeout=0, keys_dir=None):
        if keys_dir:
            raise NotImplementedError("legacy CURVE keys are not supported; use Tailscale ACLs")
        self.remote = remote
        self.timeout = int(timeout or 0)
        if self.timeout < 0:
            raise ValueError("timeout must be non-negative milliseconds")
        self.keys_dir = keys_dir
        self.context = zmq.Context.instance()
        self.sockets = {}
        self._lock = threading.Lock()
        self._closed = False

    def new_socket(self, id=0):
        # Thread identifiers may be reused by a later pool. Keep the thread
        # object in the key so a socket never migrates to a different owner.
        key = (threading.current_thread(), id)
        with self._lock:
            if self._closed:
                raise RuntimeError("remote is closed")
            sock = self.sockets.get(key)
            if sock is None:
                sock = self.context.socket(zmq.REQ)
                sock.setsockopt(zmq.LINGER, 0)
                sock.setsockopt(zmq.MAXMSGSIZE, MAX_MESSAGE_BYTES)
                sock.connect(self.remote)
                self.sockets[key] = sock
            return sock

    def _discard_socket(self, id=0):
        with self._lock:
            sock = self.sockets.pop((threading.current_thread(), id), None)
        if sock is not None:
            sock.close(linger=0)

    def run(self, blob, id=0):
        if not isinstance(blob, (bytes, bytearray, memoryview)):
            if hasattr(blob, "tobytes"):
                blob = blob.tobytes()
            else:
                raise TypeError("inference input must be bytes or an ndarray")
        if len(blob) > MAX_MESSAGE_BYTES:
            raise ValueError("inference input exceeds the message limit")
        sock = self.new_socket(id)
        try:
            sock.send_multipart([self.ident, VERSION, bytes(blob)])
            if self.timeout and not sock.poll(self.timeout, zmq.POLLIN):
                raise TimeoutError(f"AIRemote request timed out after {self.timeout} ms: {self.remote}")
            return decode_reply(sock.recv_multipart())
        except BaseException:
            # REQ sockets awaiting a lost reply cannot be reused for a new send.
            self._discard_socket(id)
            raise

    def run_wait(self, blob):
        return self.run(blob)

    def run_with_timeout(self, blob, id=0):
        return self.run(blob, id)

    def run_with_poller(self, blob, id=0):
        return self.run(blob, id)

    def get_info(self):
        values = unpack_buffers(self.run(INFO_REQUEST))
        return values[0].decode("utf-8", errors="replace") if values else ""

    def close(self):
        # Call only after the owning request threads have joined.
        with self._lock:
            self._closed = True
            sockets, self.sockets = list(self.sockets.values()), {}
        for sock in sockets:
            sock.close(linger=0)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
