"""Run the standalone red-object detector on calibrated ROS RGB frames."""
from time import perf_counter_ns

import numpy as np
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection2D, Detection2DArray

from mushr_projects.navigation.perception import detect

from .transport import Component, spin


class RgbPerception(Component):
    def __init__(self):
        super().__init__("rgb_perception", .10)
        self.optical = self.param("frame_prefix") + "camera_optical_frame"
        self.latest = None
        self.watermark_streams = ("image", "info")
        self.subscribe("image", Image, "/camera/image_raw")
        self.subscribe("info", CameraInfo, "/camera/camera_info")
        self.pub = self.create_publisher(Detection2DArray, "/perception/camera/detections", 10)

    def on_epoch(self):
        self.latest = None

    def process(self, ns, bucket):
        if "image" not in bucket or "info" not in bucket:
            self.count("missing_camera_pair")
            return
        image, info = bucket["image"], bucket["info"]
        if (image.header.frame_id != self.optical or image.header != info.header or
                image.width != info.width or image.height != info.height or
                image.encoding != "rgb8" or not image.width or not image.height or
                image.step < image.width * 3 or len(image.data) != image.step * image.height or
                not np.isfinite(info.k).all() or min(info.k[0], info.k[4]) <= 0.):
            self.count("dropped_invalid_camera")
            return
        if self.latest is not None:
            self.count("missing_camera_slots", max(0, round((ns - self.latest) / 200_000_000) - 1))
        self.latest = ns
        rows = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)
        rgb = np.ascontiguousarray(rows[:, :image.width*3].reshape(image.height, image.width, 3))
        start = perf_counter_ns()
        boxes, _, _ = detect(rgb)
        self.metric("detection_ms", (perf_counter_ns() - start) / 1e6)
        output = Detection2DArray(header=image.header)
        for x, y, width, height in boxes:
            result = Detection2D(header=image.header)
            result.bbox.center.position.x = x + width / 2.
            result.bbox.center.position.y = y + height / 2.
            result.bbox.size_x = float(width)
            result.bbox.size_y = float(height)
            output.detections.append(result)
        self.count("processed_image")
        self.count("detected_boxes", len(boxes))
        self.pub.publish(output)


def main(args=None):
    spin(RgbPerception, args)
