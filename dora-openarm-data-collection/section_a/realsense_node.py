"""Dora node: send one RealSense color frame as a JPEG each time the timer ticks."""

import cv2
import dora
import numpy as np
import pyarrow as pa
import pyrealsense2 as rs

WIDTH, HEIGHT, FPS = 640, 480, 30


def main():
    node = dora.Node()
    # Color stream only
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS)
    pipeline.start(config)
    for event in node:
        if event["type"] != "INPUT":
            continue
        # Wait up to 5 s for the next frame
        frame = pipeline.wait_for_frames(5000).get_color_frame()
        # RealSense timestamps are in milliseconds; the recorder expects nanoseconds
        timestamp = int(frame.get_timestamp() * 1e6)
        # Compress to JPEG, the format the recorder stores
        _, jpeg = cv2.imencode(".jpg", np.asanyarray(frame.get_data()),
                               [cv2.IMWRITE_JPEG_QUALITY, 90])
        node.send_output("image", pa.array(jpeg.ravel()),
                         {"encoding": "jpeg", "timestamp": timestamp,
                          "width": WIDTH, "height": HEIGHT})
    pipeline.stop()


if __name__ == "__main__":
    main()
