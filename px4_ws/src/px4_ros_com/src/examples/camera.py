#!/usr/bin/env python3
"""
ros2_gzcam_safe.py

Improved version of ros2_gzcam.py:
 - Creates window before rclpy init (Qt warning avoidance)
 - Verifies GUI is available (DISPLAY, OpenCV GUI build)
 - Runs rclpy executor in a background thread
 - Thread-safe latest-frame buffer + condition
 - Adaptive waitKey timing (avoids blocking UI when no frames)
 - Clean shutdown handling

Usage:
  python3 ros2_gzcam_safe.py --topic /camera --width 800 --height 600 --fps 30
"""
from __future__ import annotations
import argparse
import os
import signal
import sys
import threading
import time
from typing import Optional

import cv2
import numpy as np

# ROS2 imports (must be run in a sourced ROS2 environment)
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from sensor_msgs.msg import Image as RosImage
except Exception as e:
    print("Error importing rclpy/sensor_msgs. Make sure you ran 'source /opt/ros/<distro>/setup.bash'.")
    raise

# Try cv_bridge if available
try:
    from cv_bridge import CvBridge
    _HAS_BRIDGE = True
    _BRIDGE = CvBridge()
except Exception:
    _HAS_BRIDGE = False
    _BRIDGE = None


class LatestFrameBuffer:
    """Holds the latest frame and notifies waiters when a new frame arrives."""
    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._frame: Optional[np.ndarray] = None

    def set(self, frame: np.ndarray) -> None:
        with self._cond:
            # store a copy to avoid mutation by caller
            self._frame = frame.copy()
            self._cond.notify_all()

    def get(self, timeout: Optional[float] = None) -> Optional[np.ndarray]:
        with self._cond:
            if self._frame is None:
                got = self._cond.wait_for(lambda: self._frame is not None, timeout=timeout)
                if not got:
                    return None
            # return a copy so caller is free to modify/display
            return None if self._frame is None else self._frame.copy()

    def clear(self) -> None:
        with self._cond:
            self._frame = None


frame_buffer = LatestFrameBuffer()


class RosCamNode(Node):
    def __init__(self, topic: str = "/camera"):
        super().__init__("ros2_gzcam_node_safe")
        self._topic = topic
        self.subscription = self.create_subscription(RosImage, self._topic, self._cb, 10)
        self.get_logger().info(f"Subscribed to ROS2 topic: {self._topic}")

    def _cb(self, msg: RosImage):
        try:
            # Prefer cv_bridge
            if _HAS_BRIDGE:
                cv_img = _BRIDGE.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            else:
                h = msg.height
                w = msg.width
                enc = msg.encoding.lower()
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
                    # fallback if sizes match
                    if arr.size == h * w * 3:
                        cv_img = arr.reshape((h, w, 3))
                        cv_img = cv2.cvtColor(cv_img, cv2.COLOR_RGB2BGR)
                    else:
                        self.get_logger().warn(
                            f"Unsupported encoding {msg.encoding} or size mismatch ({arr.size} vs {h*w*3})."
                        )
                        return
            frame_buffer.set(cv_img)
        except Exception as e:
            self.get_logger().error(f"Exception in image callback: {e}")


def check_gui_available() -> bool:
    """Return True if we appear to have an X/Wayland display and OpenCV GUI is available."""
    # 1) DISPLAY present
    disp = os.environ.get("DISPLAY")
    if not disp:
        print("No DISPLAY environment variable set. GUI probably not available.")
        return False

    # 2) OpenCV built with GUI (not headless)
    build_info = cv2.getBuildInformation().lower()
    if "headless" in build_info:
        print("OpenCV appears headless (no GUI backends). Install a GUI-enabled OpenCV (e.g. opencv-python).")
        return False

    # 3) Try to create a window (catch exceptions)
    try:
        cv2.namedWindow("ros2_gzcam_test", cv2.WINDOW_NORMAL)
        cv2.destroyWindow("ros2_gzcam_test")
    except Exception as e:
        print("OpenCV could not create a window:", e)
        return False

    return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/camera", help="ROS2 image topic")
    parser.add_argument("--width", type=int, default=800, help="Initial window width")
    parser.add_argument("--height", type=int, default=600, help="Initial window height")
    parser.add_argument("--fps", type=float, default=30.0, help="Max display FPS (0 for unlimited)")
    parser.add_argument("--window-name", default="ros2-gzcam", help="Window title")
    args = parser.parse_args()

    gui_ok = check_gui_available()
    if not gui_ok:
        print(
            "GUI not available. Run a desktop session, ensure DISPLAY/XAUTHORITY are correct, "
            "or use the MJPEG fallback (see earlier script) to view frames in a browser."
        )
        # still proceed to start ROS node so frames can be streamed elsewhere if user wants
        # but we will not call imshow()
    else:
        # create window now (before rclpy.init) to avoid Qt warnings
        cv2.namedWindow(args.window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(args.window_name, args.width, args.height)

    # Initialize rclpy and node
    rclpy.init()
    node = RosCamNode(topic=args.topic)

    # Executor in background thread to let main thread handle UI loop
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    exec_thread = threading.Thread(target=executor.spin, daemon=True)
    exec_thread.start()

    stop_event = threading.Event()

    def _handle_sig(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    frame_count = 0
    last_time = time.time()
    measured_fps = 0.0

    try:
        while not stop_event.is_set():
            # block until a new frame arrives (or timeout 1 second)
            # the timeout lets us handle shutdown signals even if no frames arrive
            img = frame_buffer.get(timeout=1.0)
            if img is None:
                # no frames yet; continue loop (or you could display a placeholder)
                continue

            frame_count += 1
            now = time.time()
            if now - last_time >= 1.0:
                measured_fps = frame_count / (now - last_time)
                frame_count = 0
                last_time = now

            # overlay FPS
            cv2.putText(img, f"FPS: {measured_fps:.1f}", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)

            if gui_ok:
                cv2.imshow(args.window_name, img)
                # compute wait time based on requested fps (if fps==0 -> minimal wait 1ms)
                if args.fps and args.fps > 0:
                    wait_ms = max(1, int(1000.0 / args.fps))
                else:
                    wait_ms = 1
                key = cv2.waitKey(wait_ms) & 0xFF
                if key in (ord('q'), 27):
                    print("Quit key pressed, exiting.")
                    break
            else:
                # no GUI — optionally write to disk, publish to a frame server, or simply continue
                # For now we continue; user can hook a MJPEG streamer that reads frame_buffer
                pass

    except KeyboardInterrupt:
        pass
    finally:
        print("Shutting down...")
        # clean up ROS
        try:
            executor.shutdown()
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        if gui_ok:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass


if __name__ == "__main__":
    main()
