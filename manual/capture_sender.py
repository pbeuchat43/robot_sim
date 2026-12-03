# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Deliver complete manual-simulator exposures in acquisition order."""
from collections import deque
from contextlib import suppress
import socket
import threading


class CaptureSender:
    # A short receiver stall can overlap three further captures at the target 30 Hz.
    MAX_PENDING = 3

    def __init__(self, peer):
        self.peer = peer
        self.pending = deque()
        self.changed = threading.Condition()
        self.closing = False
        self.error = None
        self.worker = threading.Thread(target=self._send, name="manual-capture-sender")

    def __enter__(self):
        self.worker.start()
        return self

    def submit(self, packet: bytes):
        """Wait for a slot when full. The renderer owns all camera access and encoding."""
        with self.changed:
            self.changed.wait_for(lambda: self.closing or self.error is not None or len(self.pending) < self.MAX_PENDING)
            if self.error is not None:
                raise self.error
            if self.closing:
                raise RuntimeError("Capture sender is closed")
            self.pending.append(packet)
            self.changed.notify_all()

    def _send(self):
        try:
            while True:
                with self.changed:
                    self.changed.wait_for(lambda: self.pending or self.closing)
                    if not self.pending:
                        return
                    packet = self.pending.popleft()
                    self.changed.notify_all()
                self.peer.sendall(packet)
        except Exception as error:
            with self.changed:
                self.error = error
                self.pending.clear()
                self.changed.notify_all()

    def abort(self):
        """Discard outstanding work and interrupt an in-flight socket write."""
        with self.changed:
            self.closing = True
            self.pending.clear()
            self.changed.notify_all()
        with suppress(OSError):
            self.peer.shutdown(socket.SHUT_RDWR)
        self.worker.join()

    def __exit__(self, exc_type, *_):
        if exc_type is not None:
            self.abort()
            return
        with self.changed:
            if self.closing:  # An explicit abort already joined the writer.
                return
            self.closing = True
            self.changed.notify_all()
        try:
            self.worker.join()
        except BaseException:
            self.abort()
            raise
        if self.error is not None:
            raise self.error
