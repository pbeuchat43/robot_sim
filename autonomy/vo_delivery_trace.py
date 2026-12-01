# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Observers for the D455 delivery experiment. Enabled only with --delivery-trace."""
import hashlib
import json
import threading
from time import monotonic_ns


def stamp_ns(header):
    return header.stamp.sec*1_000_000_000+header.stamp.nanosec


def health(msg):
    if msg is None:
        return None
    return dict(state=msg.state, reason=msg.reason, epoch=msg.association_epoch,
                observed_ns=msg.observed_ns, last_input_ns=msg.last_input_ns,
                last_output_ns=msg.last_output_ns, estimates=msg.estimates,
                rejected=msg.rejected, unmatched=msg.unmatched, pending=msg.pending)


class ImageWriter:
    """Record the exact stamp and payload handed to the ordinary ROS publisher."""
    def __init__(self, publisher, rows):
        self.publisher, self.rows = publisher, rows

    def get_subscription_count(self):
        return self.publisher.get_subscription_count()

    def publish(self, image):
        stamp = stamp_ns(image.header)
        self.publisher.publish(image)
        self.pending = stamp, monotonic_ns(), image

    def finish_pair(self):
        stamp, sent, image = self.pending
        self.rows[stamp] = [sent, len(image.data), hashlib.sha256(image.data).hexdigest()]
        self.pending = None


class DeliveryTrace:
    def __init__(self, namespace, sensor):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from nav_msgs.msg import Odometry
        from rgbd_camera_interfaces.msg import StereoCapture
        from visual_odometry_interfaces.msg import Estimate, Status

        self.events = {name: {} for name in ("left", "right", "capture", "native_pose", "estimate", "decision")}
        self.events["adapter_health"], self.events["public_health"] = [], []
        for side, (publisher, info) in sensor.stereo.items():
            sensor.stereo[side] = (ImageWriter(publisher, self.events[side]), info)
        self.image_writers = [publisher for publisher, _ in sensor.stereo.values()]
        self.node = rclpy.create_node("delivery_observer",namespace=namespace)
        qos = QoSProfile(depth=256,reliability=ReliabilityPolicy.BEST_EFFORT)
        def subscribe(msg_type, topic, callback):
            self.node.create_subscription(msg_type, namespace+topic, callback, qos)

        def reference(msg):
            self.events["capture"][stamp_ns(msg.header)] = [monotonic_ns(),msg.left.sequence,msg.right.sequence]
        def pose(msg):
            self.events["native_pose"][stamp_ns(msg.header)] = monotonic_ns()
        def estimate(msg):
            self.events["estimate"][stamp_ns(msg.odometry.header)] = [
                monotonic_ns(),msg.published_ns,msg.association_epoch,msg.capture.left.sequence]
        subscribe(StereoCapture,"/camera/stereo/capture",reference)
        subscribe(Odometry,"/vslam/upstream_odometry",pose)
        subscribe(Estimate,"/odometry/estimate",estimate)
        subscribe(Status,"/odometry/internal_status",lambda s:self.events["adapter_health"].append(health(s)))
        subscribe(Status,"/odometry/status",lambda s:self.events["public_health"].append(health(s)))
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.worker = threading.Thread(target=self.executor.spin)
        self.worker.start()

    def finish_pair(self):
        # Hash only after both normal writes. Hashing between eyes changes the
        # publisher burst enough to hide drops when using the DDS default.
        for writer in self.image_writers:
            writer.finish_pair()

    def decision(self, cap, consumer, reason, entered_ns, deadline_ns):
        candidate = next((e for e in consumer.estimates if e.capture == cap), None)
        self.events["decision"][stamp_ns(cap.header)] = dict(
            sequence=cap.left.sequence, entered_ns=entered_ns, returned_ns=monotonic_ns(),
            deadline_ns=deadline_ns, reason=reason, candidate_published_ns=candidate.published_ns if candidate else None,
            candidate_epoch=candidate.association_epoch if candidate else None, health=health(consumer.status))

    def close(self, path):
        self.executor.shutdown()
        self.worker.join()
        self.node.destroy_node()
        path.write_text(json.dumps(self.events, sort_keys=True)+"\n")
