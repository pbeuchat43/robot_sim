# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from concurrent.futures import ThreadPoolExecutor, TimeoutError
import json
import socket
import struct
import threading
import unittest

from render import encode_capture
from capture_sender import CaptureSender


class PausedPeer:
    """Pause the first socket write until the receiver reads or disconnects."""

    def __init__(self):
        self.writing = threading.Event()
        self.ready = threading.Event()
        self.disconnected = False
        self.received = []

    def sendall(self, packet):
        self.writing.set()
        if not self.ready.wait(3):
            raise TimeoutError("test receiver stalled")
        if self.disconnected:
            raise BrokenPipeError("receiver closed")
        self.received.append(packet)

    def shutdown(self, how):
        self.disconnected = True
        self.ready.set()


class CaptureDelivery(unittest.TestCase):
    def test_wire_format_owns_all_grids_and_exposure_metadata(self):
        for n_eyes in (0, 1, 2):
            with self.subTest(n_eyes=n_eyes):
                header = dict(sequence=42, acquisition_ns=9876, manual_reset_epoch=3,
                              policy_reset_id=4, imu_samples=[[11, 2]])
                grids = [bytearray([i]) for i in range(2 + n_eyes)]
                encoded = encode_capture(header, *grids[:2], grids[2:])
                for grid in grids:
                    grid[0] = 255
                header["imu_samples"].clear()
                size, = struct.unpack_from("!I", encoded)
                metadata = json.loads(encoded[4:4 + size])
                self.assertEqual(metadata, dict(sequence=42, acquisition_ns=9876, manual_reset_epoch=3,
                                                policy_reset_id=4, imu_samples=[[11, 2]]))
                self.assertEqual(encoded[4 + size:], bytes(range(2 + n_eyes)))

    def test_three_wait_behind_socket_then_producer_waits_and_drain_preserves_order(self):
        peer = PausedPeer()
        with ThreadPoolExecutor(1) as pool, CaptureSender(peer) as sender:
            sender.submit(b"0")
            self.assertTrue(peer.writing.wait(1))
            for packet in (b"1", b"2", b"3"):
                sender.submit(packet)
            fifth = pool.submit(sender.submit, b"4")
            try:
                with self.assertRaises(TimeoutError):
                    fifth.result(timeout=.05)
            finally:
                peer.ready.set()
            fifth.result(timeout=1)
        self.assertEqual(peer.received, [b"0", b"1", b"2", b"3", b"4"])

    def test_disconnect_wakes_saturated_producer_and_surfaces_at_close(self):
        peer = PausedPeer()
        with ThreadPoolExecutor(1) as pool, self.assertRaises(BrokenPipeError):
            with CaptureSender(peer) as sender:
                sender.submit(b"0")
                self.assertTrue(peer.writing.wait(1))
                for packet in (b"1", b"2", b"3"):
                    sender.submit(packet)
                fifth = pool.submit(sender.submit, b"4")
                peer.shutdown(socket.SHUT_RDWR)
                with self.assertRaises(BrokenPipeError):
                    fifth.result(timeout=1)

    def test_last_socket_failure_reaches_producer_during_normal_drain(self):
        peer, receiver = socket.socketpair()
        receiver.close()
        with peer:
            with self.assertRaises(BrokenPipeError):
                with CaptureSender(peer) as sender:
                    sender.submit(b"last")

    def test_cancel_or_render_exception_interrupts_socket_and_discards_queue(self):
        for cancel in (True, False):
            with self.subTest(cancel=cancel):
                peer = PausedPeer()
                def render():
                    with CaptureSender(peer) as sender:
                        sender.submit(b"writing")
                        self.assertTrue(peer.writing.wait(1))
                        sender.submit(b"waiting")
                        if cancel:
                            sender.abort()
                        else:
                            raise ValueError("render failed")
                if cancel:
                    render()
                else:
                    with self.assertRaisesRegex(ValueError, "render failed"):
                        render()
                self.assertTrue(peer.disconnected)
                self.assertEqual(peer.received, [])
