#!/usr/bin/env python3
"""
ros2_gzcam_dual_rclpy.py

Dual-camera viewer using rclpy. Subscribes to two image topics and displays each in its own window.
Usage:
  python3 ros2_gzcam_dual_rclpy.py --left-topic /camera --right-topic /cameraright --fps 30
"""
from __future__ import annotations
import argparse
import os
import signal
import sys
import threading
import time
from typing import Optional, Dict

import cv2
import numpy as np

# ROS2 imports
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image as RosImage
except Exception as e:
    print("Error importing rclpy or ROS2 message types. Make sure you sourced your ROS2 workspace.")
    raise

# try cv_bridge
try:
    from cv_bridge import CvBridge
    _HAS_BRIDGE = True
    _BRIDGE = CvBridge()
except Exception:
    _HAS_BRIDGE = False
    _BRIDGE = None


class LatestFrameBuffer:
    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._frame: Optional[np.ndarray] = None
        self._stamp: Optional[float] = None

    def set(self, frame: np.ndarray) -> None:
        with self._cond:
            self._frame = frame.copy()
            self._stamp = time.time()
            self._cond.notify_all()

    def get(self, timeout: Optional[float] = None) -> Optional[np.ndarray]:
        with self._cond:
            if self._frame is None:
                got = self._cond.wait_for(lambda: self._frame is not None, timeout=timeout)
                if not got:
                    return None
            return None if self._frame is None else self._frame.copy()

    def last_age(self) -> float:
        with self._cond:
            if self._stamp is None:
                return float('inf')
            return time.time() - self._stamp

    def clear(self) -> None:
        with self._cond:
            self._frame = None
            self._stamp = None


class DualCamNode(Node):
    def __init__(self, topics: Dict[str, str], buffers: Dict[str, LatestFrameBuffer]):
        super().__init__('ros2_gzcam_dual_node_rclpy')
        self._topics = topics
        self._buffers = buffers
        self._last_msg_time: Dict[str, float] = {k: 0.0 for k in topics.keys()}
        self._warned = False

        # create subscriptions
        for name, topic in topics.items():
            self.get_logger().info(f"Subscribing to {name} -> {topic}")
            self.create_subscription(
                RosImage,
                topic,
                lambda msg, n=name: self._image_cb(msg, n),
                qos_profile_sensor_data
            )

    def _image_cb(self, msg: RosImage, which: str):
        try:
            if _HAS_BRIDGE:
                cv_img = _BRIDGE.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            else:
                h = msg.height
                w = msg.width
                enc = (msg.encoding or '').lower()
                arr = np.frombuffer(msg.data, dtype=np.uint8)
                if 'bgr8' in enc and arr.size == h * w * 3:
                    cv_img = arr.reshape((h, w, 3))
                elif 'rgb8' in enc and arr.size == h * w * 3:
                    cv_img = arr.reshape((h, w, 3))
                    cv_img = cv2.cvtColor(cv_img, cv2.COLOR_RGB2BGR)
                elif 'rgba8' in enc and arr.size == h * w * 4:
                    cv_img = arr.reshape((h, w, 4))
                    cv_img = cv2.cvtColor(cv_img, cv2.COLOR_RGBA2BGR)
                elif 'mono8' in enc and arr.size == h * w:
                    gray = arr.reshape((h, w))
                    cv_img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                else:
                    # fallback: try to interpret as 3-channel
                    if arr.size == h * w * 3:
                        cv_img = arr.reshape((h, w, 3))
                        try:
                            cv_img = cv2.cvtColor(cv_img, cv2.COLOR_RGB2BGR)
                        except Exception:
                            pass
                    else:
                        self.get_logger().warning(f"[{which}] Unsupported encoding {msg.encoding} or size mismatch ({arr.size} != {h*w*3})")
                        return

            self._buffers[which].set(cv_img)
            self._last_msg_time[which] = time.time()
        except Exception as e:
            self.get_logger().error(f"Exception in callback [{which}]: {e}")

    def last_msg_age(self, which: str) -> float:
        return time.time() - self._last_msg_time.get(which, 0.0)


def check_gui_available() -> bool:
    disp = os.environ.get('DISPLAY')
    if not disp:
        print("No DISPLAY set; GUI unlikely available.")
        return False
    build_info = cv2.getBuildInformation().lower()
    if 'headless' in build_info:
        print("OpenCV appears headless.")
        return False
    try:
        cv2.namedWindow('test_window', cv2.WINDOW_NORMAL)
        cv2.destroyWindow('test_window')
    except Exception as e:
        print("OpenCV cannot create window:", e)
        return False
    return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--left-topic', default='/camera', help='Left image topic')
    parser.add_argument('--right-topic', default='/cameraright', help='Right image topic')
    parser.add_argument('--left-win', default='Left Camera', help='Left window title')
    parser.add_argument('--right-win', default='Right Camera', help='Right window title')
    parser.add_argument('--width', type=int, default=800, help='Window width')
    parser.add_argument('--height', type=int, default=600, help='Window height')
    parser.add_argument('--fps', type=float, default=30.0, help='Max display FPS (0 unlimited)')
    args = parser.parse_args()

    gui_ok = check_gui_available()
    if gui_ok:
        cv2.namedWindow(args.left_win, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(args.left_win, args.width, args.height)
        cv2.namedWindow(args.right_win, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(args.right_win, args.width, args.height)
    else:
        print("GUI not available. Running headless (no display).")

    # prepare frame buffers
    buffers = {'left': LatestFrameBuffer(), 'right': LatestFrameBuffer()}
    topics = {'left': args.left_topic, 'right': args.right_topic}

    # init rclpy and node
    rclpy.init()
    node = DualCamNode(topics=topics, buffers=buffers)

    # spin rclpy in background thread
    spin_thread = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    spin_thread.start()

    stop_event = threading.Event()

    def _handle_sig(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    frame_counts = {'left': 0, 'right': 0}
    last_time = time.time()
    fps_meas = {'left': 0.0, 'right': 0.0}

    try:
        while not stop_event.is_set():
            if args.fps and args.fps > 0:
                wait_ms = max(1, int(1000.0 / args.fps))
            else:
                wait_ms = 1

            left_img = buffers['left'].get(timeout=0.5)
            right_img = buffers['right'].get(timeout=0.5)

            now = time.time()
            if left_img is not None:
                frame_counts['left'] += 1
            if right_img is not None:
                frame_counts['right'] += 1

            if now - last_time >= 1.0:
                fps_meas['left'] = frame_counts['left'] / (now - last_time)
                fps_meas['right'] = frame_counts['right'] / (now - last_time)
                frame_counts['left'] = 0
                frame_counts['right'] = 0
                last_time = now

            if left_img is not None:
                cv2.putText(left_img, f"LEFT FPS: {fps_meas['left']:.1f}", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
                if gui_ok:
                    cv2.imshow(args.left_win, left_img)

            if right_img is not None:
                cv2.putText(right_img, f"RIGHT FPS: {fps_meas['right']:.1f}", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
                if gui_ok:
                    cv2.imshow(args.right_win, right_img)

            if gui_ok:
                key = cv2.waitKey(wait_ms) & 0xFF
                if key in (ord('q'), 27):
                    print("Quit key pressed")
                    break
            else:
                time.sleep(0.01)

            # liveness check
            for k in ('left', 'right'):
                if node.last_msg_age(k) > 8.0 and not node._warned:
                    node.get_logger().warn(f"No messages on {topics[k]} for >8s. Check mapping.")
                    node._warned = True

    except KeyboardInterrupt:
        pass
    finally:
        print("Shutting down...")
        stop_event.set()
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        if gui_ok:
            cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
