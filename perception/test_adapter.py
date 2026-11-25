import io
import json
from pathlib import Path
import struct
import tempfile
import time
import unittest
from types import SimpleNamespace
import uuid
import zlib

import numpy as np

import adapter


class AdapterContract(unittest.TestCase):
    def test_both_depths_only_pass_on_a_consecutive_matched_transition(self):
        def match(seq, z):
            return dict(capture=dict(source_id="camera", generation="session", stream_id="rgbd", sequence=seq),
                        expected_z_m=z, detector_z_m=z, rendered_roi_median_m=z)

        for near, far in ((2.0, 2.5), (2.5, 2.0)):
            report = dict(matches=[], depth_transition=None)
            for seq, z in ((3, near), (6, far), (7, far)):
                adapter.record_match(report, match(seq, z))
            self.assertIsNone(report["depth_transition"])
            adapter.record_match(report, match(8, near))
            transition = report["depth_transition"]
            self.assertEqual([row["sequence"] for row in transition], [7, 8])
            self.assertEqual([row["expected_z_m"] for row in transition], [far, near])
            self.assertEqual([row["detector_z_m"] for row in transition], [far, near])

    def test_saved_png_preserves_rgb_bytes_and_row_order(self):
        bgr = np.array([[[3, 2, 1], [6, 5, 4]], [[9, 8, 7], [12, 11, 10]]], dtype=np.uint8)
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "sample.png"
            adapter.save_rgb_png(output, bgr)
            png = io.BytesIO(output.read_bytes())
        self.assertEqual(png.read(8), b"\x89PNG\r\n\x1a\n")
        chunks = {}
        while size := png.read(4):
            kind = png.read(4)
            content = png.read(struct.unpack(">I", size)[0])
            self.assertEqual(png.read(4), struct.pack(">I", zlib.crc32(kind + content)))
            chunks[kind] = content
        self.assertEqual(chunks[b"IHDR"], struct.pack(">IIBBBBB", 2, 2, 8, 2, 0, 0, 0))
        self.assertEqual(zlib.decompress(chunks[b"IDAT"]), b"\0" + bytes(range(1, 7)) + b"\0" + bytes(range(7, 13)))

    def test_jazzy_frame_round_trip(self):
        try:
            from rclpy.serialization import deserialize_message, serialize_message
            from rgbd_camera_interfaces.msg import Frame
        except ImportError:
            self.skipTest("requires the Jazzy detector workspace")
        boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        now = time.monotonic_ns()
        m = dict(width=3, height=2, fx=2.5, fy=2.5, cx=1.5, cy=1.0, sequence=7,
                 acquisition_ns=now, boot_id=boot, generation=str(uuid.uuid4()), expected_z_m=2.0)
        z = np.full((2, 3), 2.0, dtype="<f4")
        capture = adapter.Capture(m, np.zeros((2, 3, 3), np.uint8), z, adapter.quantize_depth(z))
        offset = time.time_ns() - time.monotonic_ns()
        output = deserialize_message(serialize_message(adapter.make_frame(capture, boot, offset)), Frame)
        self.assertEqual(output.capture.sequence, 7)
        self.assertEqual(output.capture.generation, m["generation"])
        self.assertEqual(output.capture.clock_domain, "linux_monotonic:" + boot)
        self.assertEqual(output.rgb.header.stamp.sec * 10**9 + output.rgb.header.stamp.nanosec, now + offset)
        self.assertEqual(output.rgb.header, output.depth_info.header)
        self.assertEqual(list(output.rgb_info.p), [2.5, 0, 1.5, 0, 0, 2.5, 1.0, 0, 0, 0, 1, 0])
        self.assertEqual(output.depth.data.tobytes(), struct.pack("<6H", *([2000] * 6)))

    def test_two_wire_frames_keep_color_order_and_rendered_depth(self):
        header = dict(width=3, height=1, fx=4, fy=4, cx=1, cy=0, sequence=1,
                      acquisition_ns=100, boot_id="host", generation="generation", expected_z_m=2.0)
        rgb = bytes(range(9))
        z = struct.pack("<3f", 2.0, float("inf"), 0.0001)
        def packet(metadata):
            payload = json.dumps(metadata).encode()
            return struct.pack(">I", len(payload)) + payload + rgb + z
        stream = io.BytesIO(packet(header) + packet(dict(header, sequence=2, expected_z_m=2.5)))
        first = adapter.read_capture(stream)
        self.assertEqual(first.bgr.tobytes(), bytes([2, 1, 0, 5, 4, 3, 8, 7, 6]))
        self.assertEqual(first.depth_mm.tobytes(), struct.pack("<3H", 2000, 0, 0))
        self.assertEqual(first.rendered_z.tobytes(), z)
        self.assertEqual(adapter.read_capture(stream).meta["sequence"], 2)
        self.assertIsNone(adapter.read_capture(stream))
        with self.assertRaisesRegex(ValueError, "truncated"):
            adapter.read_capture(io.BytesIO(packet(header)[:-1]))

    def test_depth_evidence_uses_clipped_central_roi_and_surface_majority(self):
        z = np.full((8, 8), 4.0, dtype="<f4")
        z[2:6, 2:6] = 2.0004
        z[2, 2] = np.inf
        captured = SimpleNamespace(rendered_z=z, depth_mm=adapter.quantize_depth(z),
                                   meta=dict(expected_z_m=2.0))
        center = SimpleNamespace(position=SimpleNamespace(x=4.0, y=4.0))
        box = SimpleNamespace(center=center, size_x=8.0, size_y=8.0)
        message = SimpleNamespace(roi_fraction=0.5, min_depth_m=0.1, max_depth_m=5.0)
        spatial = SimpleNamespace(valid=True, roi_pixels=16, valid_pixels=15,
                                  position=SimpleNamespace(z=2.0))
        report = adapter.check_depth(captured, box, message, spatial)
        self.assertEqual(report["roi"], [2, 2, 6, 6])
        self.assertEqual(report["surface_pixels"], 15)
        self.assertAlmostEqual(report["rendered_roi_median_m"], 2.0004, places=6)
        spatial.position.z = 2.5
        with self.assertRaises(ValueError):
            adapter.check_depth(captured, box, message, spatial)
        spatial.position.z = 2.0
        captured.meta["expected_z_m"] = 2.5
        with self.assertRaises(ValueError):
            adapter.check_depth(captured, box, message, spatial)


if __name__ == "__main__":
    unittest.main()
