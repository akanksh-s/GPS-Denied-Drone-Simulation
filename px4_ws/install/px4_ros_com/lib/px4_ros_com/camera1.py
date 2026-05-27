#!/usr/bin/env python3
"""
ros2_mjpeg_stream.py

Run: python3 ros2_mjpeg_stream.py
Open in browser: http://localhost:8080

Requires:
  - ROS2 sourced (rclpy & sensor_msgs)
  - Flask (pip3 install flask)
  - OpenCV (pip3 install opencv-python)
  - (optional) cv_bridge for efficient conversion
"""

import io
import threading
import time
from typing import Optional

from flask import Flask, Response, stream_with_context
import numpy as np
import cv2

# ROS2 imports
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image as RosImage

# Try cv_bridge if available
try:
    from cv_bridge import CvBridge
    _HAS_BRIDGE = True
    _BRIDGE = CvBridge()
except Exception:
    _HAS_BRIDGE = False

app = Flask(__name__)

class FrameBuffer:
    def __init__(self):
        self._cond = threading.Condition()
        self._frame_jpeg = None  # bytes

    def set(self, jpeg_bytes: bytes):
        with self._cond:
            self._frame_jpeg = jpeg_bytes
            self._cond.notify_all()

    def get(self, timeout: Optional[float] = None) -> Optional[bytes]:
        with self._cond:
            if self._frame_jpeg is None:
                got = self._cond.wait_for(lambda: self._frame_jpeg is not None, timeout=timeout)
                if not got:
                    return None
            return self._frame_jpeg

frame_buffer = FrameBuffer()

class RosCamNode(Node):
    def __init__(self, topic="/camera"):
        super().__init__("ros2_mjpeg_cam_node")
        self.subscription = self.create_subscription(
            RosImage, topic, self._callback, 10)
        self.get_logger().info(f"Subscribed to ROS2 topic: {topic}")

    def _callback(self, msg: RosImage):
        try:
            # Convert msg to BGR numpy image
            if _HAS_BRIDGE:
                cv_img = _BRIDGE.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            else:
                h = msg.height; w = msg.width; enc = msg.encoding.lower()
                arr = np.frombuffer(msg.data, dtype=np.uint8)
                if 'bgr8' in enc and arr.size == h*w*3:
                    cv_img = arr.reshape((h,w,3))
                elif 'rgb8' in enc and arr.size == h*w*3:
                    cv_img = arr.reshape((h,w,3))
                    cv_img = cv2.cvtColor(cv_img, cv2.COLOR_RGB2BGR)
                elif 'rgba8' in enc and arr.size == h*w*4:
                    cv_img = arr.reshape((h,w,4))
                    cv_img = cv2.cvtColor(cv_img, cv2.COLOR_RGBA2BGR)
                elif 'mono8' in enc and arr.size == h*w:
                    gray = arr.reshape((h,w))
                    cv_img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                else:
                    # fallback attempt
                    if arr.size == h*w*3:
                        cv_img = arr.reshape((h,w,3))
                        cv_img = cv2.cvtColor(cv_img, cv2.COLOR_RGB2BGR)
                    else:
                        self.get_logger().warn(f"Unsupported encoding {msg.encoding} or data size mismatch.")
                        return

            # Encode to JPEG
            ret, jpeg = cv2.imencode('.jpg', cv_img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if not ret:
                return
            frame_buffer.set(jpeg.tobytes())

        except Exception as e:
            self.get_logger().error(f"Exception in callback: {e}")

def mjpeg_generator():
    boundary = "--frame"
    while True:
        frame = frame_buffer.get(timeout=5.0)
        if frame is None:
            # If no frames, send a small placeholder or wait
            time.sleep(0.1)
            continue
        # multipart response
        yield (b"%s\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % (boundary.encode(), len(frame))) + frame + b"\r\n"

@app.route('/')
def index():
    return "<html><body><h3>MJPEG stream</h3><img src='/stream' /></body></html>"

@app.route('/stream')
def stream():
    return Response(stream_with_context(mjpeg_generator()),
                    mimetype='multipart/x-mixed-replace; boundary=--frame')

def ros_thread_fn():
    rclpy.init()
    node = RosCamNode(topic="/camera")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    # Start ROS in a background thread (no GUI, safe on Wayland)
    t = threading.Thread(target=ros_thread_fn, daemon=True)
    t.start()

    # Run Flask (single-threaded is fine for single client)
    # Bind to 0.0.0.0 to allow remote connections: change to '127.0.0.1' if only local
    print("Starting MJPEG server at http://0.0.0.0:8080")
    app.run(host='0.0.0.0', port=8080, threaded=True)
