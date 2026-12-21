#!/usr/bin/env python3
"""
Finds the URC targets in the camera images and works out where they are on the map.
Runs on the robot.

Every frame it can keep up with goes through the YOLO model (go2_vision.yolo) and the
ArUco detector. Each find gets a position in the map frame:

    ArUco markers   from the marker's corners and its known size (solvePnP), any range
    objects         from the depth image where it has a value (D435: up to 4 m), else
                    where the ray through the bottom of the box meets the ground

    vision/detections            std_msgs/String, JSON, every processed frame:
        {"stamp": s, "frame": "map", "detections": [{"kind": "aruco" | "object",
         "label": "3" | "water bottle", "conf", "x", "y", "z", "range", "source":
         "pnp" | "depth" | "ground" | null}]}   (x, y, z null when it can't be placed)
    vision/info                  latched std_msgs/String, JSON: classes, backend, fps, ...
    vision/annotated/compressed  sensor_msgs/CompressedImage, small JPEG with the finds drawn
"""
import json
import math
import threading
import time

import cv2
import numpy as np
import rclpy
import tf2_ros
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String

from go2_vision.aruco import Aruco
from go2_vision.yolo import Yolo

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
CHANNELS = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}


def to_bgr(msg):
    """sensor_msgs/Image → BGR uint8 array, without cv_bridge."""
    n = CHANNELS.get(msg.encoding)
    if n is None:
        raise ValueError(f'image encoding {msg.encoding} not supported')
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * n]
    a = a.reshape(msg.height, msg.width, n)
    return {'rgb8': lambda: cv2.cvtColor(a, cv2.COLOR_RGB2BGR), 'bgr8': lambda: a,
            'rgba8': lambda: cv2.cvtColor(a, cv2.COLOR_RGBA2BGR),
            'bgra8': lambda: cv2.cvtColor(a, cv2.COLOR_BGRA2BGR),
            'mono8': lambda: cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)}[msg.encoding]()


def to_metres(msg):
    """Depth image → float32 metres, 0 where unknown."""
    if msg.encoding in ('16UC1', 'mono16'):
        a = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        return a.astype(np.float32) / 1000.0
    if msg.encoding == '32FC1':
        a = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
        return np.nan_to_num(a, nan=0.0, posinf=0.0)
    raise ValueError(f'depth encoding {msg.encoding} not supported')


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision')
        p = self.declare_parameter
        p('model', '~/yolo/best.engine')     # .engine, .onnx or .pt
        p('backend', 'auto')                 # auto, tensorrt, onnxruntime, ultralytics
        p('class_names', 'water bottle, orange mallet, rock hammer')   # when the model has none
        p('confidence', 0.45)
        p('detect_objects', True)
        p('detect_aruco', True)
        p('aruco_dictionary', 'DICT_4X4_50')
        p('marker_size', 0.20)               # m, black square; check the year's rules
        p('image_topic', '/camera/d435/color/image_raw')
        p('camera_info_topic', '/camera/d435/color/camera_info')
        p('depth_topic', '/camera/d435/aligned_depth_to_color/image_raw')   # '' = none
        p('max_depth', 4.0)                  # m; matches the D435 threshold filter
        p('max_ground_range', 15.0)          # m; further guesses along the ground are dropped
        p('map_frame', 'map')
        p('ground_frame', 'base_footprint')  # its z = 0 plane is taken as the ground
        p('rate', 10.0)                      # Hz, at most
        p('annotated_rate', 2.0)             # Hz, 0 = off
        p('annotated_width', 480)            # px

        self._buf = tf2_ros.Buffer()
        self._tl = tf2_ros.TransformListener(self._buf, self)
        self._lock = threading.Lock()
        self._frame = None       # latest color image message, not yet processed
        self._depth = None       # latest depth message
        self._K = self._dist = None
        self._stats = {'frames': 0, 'failed': 0, 'ms': 0.0, 'model_ms': 0.0, 'since': time.monotonic()}
        self._annotated_at = 0.0

        self._yolo = None
        if self.param('detect_objects'):
            try:
                self._yolo = Yolo(self.param('model'), self.param('backend'), self.param('class_names'),
                                  self.param('confidence'))
                self.get_logger().info(f'Model {self.param("model")}: {self._yolo.backend}, '
                                       f'{self._yolo.size} px, classes {list(self._yolo.names.values())}')
            except Exception as e:       # noqa: BLE001 - any backend problem: run without objects
                self.get_logger().error(f'No object detection: {e}')
        self._aruco = Aruco(self.param('aruco_dictionary'), self.param('marker_size')) \
            if self.param('detect_aruco') else None

        self._det_pub = self.create_publisher(String, 'vision/detections', 10)
        self._info_pub = self.create_publisher(String, 'vision/info', LATCHED)
        self._img_pub = self.create_publisher(CompressedImage, 'vision/annotated/compressed', 1)
        # Reliable, newest only: a 848x480 image is ~1.2 MB, sent in many fragments. Best effort
        # drops the whole image when one fragment is lost, which on the robot was nearly all of them.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, self.param('image_topic'), self._image_cb, qos)
        self.create_subscription(CameraInfo, self.param('camera_info_topic'), self._info_cb, qos)
        if self.param('depth_topic'):
            self.create_subscription(Image, self.param('depth_topic'), self._depth_cb, qos)
        self._publish_info(0.0, 0.0)
        self.create_timer(5.0, self._report)
        self._running = True
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()

    def param(self, name):
        return self.get_parameter(name).value

    # ---------------------------------------------------------------- input
    def _image_cb(self, msg):
        with self._lock:
            self._frame = msg

    def _depth_cb(self, msg):
        with self._lock:
            self._depth = msg

    def _info_cb(self, msg):
        self._K = np.array(msg.k, np.float64).reshape(3, 3)
        self._dist = np.array(msg.d, np.float64) if len(msg.d) else np.zeros(5)

    # ---------------------------------------------------------------- work
    def _loop(self):
        while self._running and rclpy.ok():
            start = time.monotonic()
            with self._lock:
                msg, depth, self._frame = self._frame, self._depth, None
            if msg is None:
                time.sleep(0.01)
                continue
            try:
                self._process(msg, depth)
            except Exception as e:       # noqa: BLE001 - keep going with the next frame
                self.get_logger().error(f'Frame failed: {e}', throttle_duration_sec=5.0)
                self._stats['failed'] += 1
                spent = time.monotonic() - start
            else:
                spent = time.monotonic() - start
                self._stats['frames'] += 1
                self._stats['ms'] += spent * 1000
            time.sleep(max(0.0, 1.0 / max(self.param('rate'), 0.1) - spent))

    def _process(self, msg, depth_msg):
        bgr = to_bgr(msg)
        K, dist = self._K, self._dist
        stamp = Time.from_msg(msg.header.stamp)
        depth = None
        if depth_msg is not None and abs((Time.from_msg(depth_msg.header.stamp) - stamp).nanoseconds) < 2e8:
            depth = to_metres(depth_msg)
        cam = self._camera_in_map(msg.header.frame_id, stamp)
        found = []
        if self._aruco is not None:
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            for marker, corners, pos in self._aruco.detect(gray, K, dist):
                x1, y1 = corners.min(0)
                x2, y2 = corners.max(0)
                found.append({'kind': 'aruco', 'label': str(marker), 'conf': 1.0,
                              'box': [x1, y1, x2, y2], 'cam': pos, 'source': 'pnp' if pos is not None else None})
        if self._yolo is not None:
            t = time.monotonic()
            detections = self._yolo.detect(bgr)
            self._stats['model_ms'] += (time.monotonic() - t) * 1000
            for d in detections:
                pos, source = self._object_position(d.box, depth, K, bgr.shape, cam)
                found.append({'kind': 'object', 'label': d.name, 'conf': d.conf, 'box': list(d.box),
                              'cam': pos, 'source': source, 'in_map': source == 'ground'})
        out = []
        for f in found:
            xyz = None
            if f['cam'] is not None and cam is not None:
                xyz = f['cam'] if f.get('in_map') else cam[0] @ np.asarray(f['cam']) + cam[1]
            rng = None if xyz is None else math.hypot(xyz[0] - cam[1][0], xyz[1] - cam[1][1])
            out.append({'kind': f['kind'], 'label': f['label'], 'conf': round(f['conf'], 3),
                        'x': None if xyz is None else round(float(xyz[0]), 3),
                        'y': None if xyz is None else round(float(xyz[1]), 3),
                        'z': None if xyz is None else round(float(xyz[2]), 3),
                        'range': None if rng is None else round(rng, 2),
                        'source': f['source'] if xyz is not None else None,
                        'box': [round(float(v)) for v in f['box']]})
        self._det_pub.publish(String(data=json.dumps({
            'stamp': stamp.nanoseconds * 1e-9, 'frame': self.param('map_frame'), 'detections': out})))
        self._annotate(bgr, out)

    def _camera_in_map(self, frame, stamp):
        """(rotation, position) of the camera's optical frame in the map, or None."""
        mf = self.param('map_frame')
        try:
            t = self._buf.lookup_transform(mf, frame, stamp, timeout=Duration(seconds=0.05))
        except tf2_ros.TransformException:
            try:      # an older image than TF has, or a camera without timestamps that match
                t = self._buf.lookup_transform(mf, frame, Time())
            except tf2_ros.TransformException:
                return None
        tr = t.transform.translation
        return quat_matrix(t.transform.rotation), np.array([tr.x, tr.y, tr.z])

    def _object_position(self, box, depth, K, shape, cam):
        """Position of an object (camera frame, or map for 'ground'), and how it was found."""
        if K is None:
            return None, None
        x1, y1, x2, y2 = box
        if depth is not None:
            sy, sx = depth.shape[0] / shape[0], depth.shape[1] / shape[1]
            # Middle of the box: mostly the object, less of what is behind it
            mx, my = (x2 - x1) * 0.3, (y2 - y1) * 0.3
            patch = depth[int((y1 + my) * sy):int((y2 - my) * sy) + 1, int((x1 + mx) * sx):int((x2 - mx) * sx) + 1]
            vals = patch[(patch > 0.2) & (patch < self.param('max_depth'))]
            if vals.size >= 5:
                z = float(np.percentile(vals, 25))     # the near side: the object, not the ground behind
                u, v = (x1 + x2) / 2, (y1 + y2) / 2
                return np.array([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z]), 'depth'
        # Beyond the depth range: where the ray through the bottom middle of the box meets the ground
        if cam is None:
            return None, None
        try:
            g = self._buf.lookup_transform(self.param('map_frame'), self.param('ground_frame'), Time())
        except tf2_ros.TransformException:
            return None, None
        R, o = cam
        ray = R @ np.array([((x1 + x2) / 2 - K[0, 2]) / K[0, 0], (y2 - K[1, 2]) / K[1, 1], 1.0])
        if ray[2] > -1e-3:
            return None, None      # at or above the horizon
        s = (g.transform.translation.z - o[2]) / ray[2]
        p = o + s * ray
        if math.hypot(p[0] - o[0], p[1] - o[1]) > self.param('max_ground_range'):
            return None, None
        return p, 'ground'

    def _annotate(self, bgr, found):
        rate = self.param('annotated_rate')
        now = time.monotonic()
        if rate <= 0 or now - self._annotated_at < 1.0 / rate or not self._img_pub.get_subscription_count():
            return
        self._annotated_at = now
        k = self.param('annotated_width') / bgr.shape[1]
        img = cv2.resize(bgr, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
        for f in found:
            x1, y1, x2, y2 = (int(v * k) for v in f['box'])
            color = (255, 160, 0) if f['kind'] == 'aruco' else (0, 140, 255)
            text = (f'ArUco {f["label"]}' if f['kind'] == 'aruco' else f'{f["label"]} {f["conf"]:.2f}') + \
                (f' {f["range"]:.1f} m' if f['range'] is not None else '')
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
            cv2.putText(img, text, (x1, max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, text, (x1, max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            msg = CompressedImage(format='jpeg', data=jpg.tobytes())
            msg.header.stamp = self.get_clock().now().to_msg()
            self._img_pub.publish(msg)

    # ---------------------------------------------------------------- status
    def _report(self):
        s, now = self._stats, time.monotonic()
        fps = s['frames'] / (now - s['since'])
        ms = s['ms'] / s['frames'] if s['frames'] else 0.0
        model_ms = s['model_ms'] / s['frames'] if s['frames'] else 0.0
        if s['frames'] + s['failed'] == 0:
            self.get_logger().warn(f'No images on {self.param("image_topic")}', throttle_duration_sec=30.0)
        self._stats = {'frames': 0, 'failed': 0, 'ms': 0.0, 'model_ms': 0.0, 'since': now}
        self._publish_info(fps, ms, model_ms, s['failed'])

    def _publish_info(self, fps, ms, model_ms=0.0, failed=0):
        self._info_pub.publish(String(data=json.dumps({
            'objects': self._yolo is not None, 'aruco': self._aruco is not None,
            'classes': list(self._yolo.names.values()) if self._yolo else [],
            'backend': self._yolo.backend if self._yolo else None,
            'model': self.param('model'), 'aruco_dictionary': self.param('aruco_dictionary'),
            'marker_size': self.param('marker_size'), 'fps': round(fps, 1), 'ms': round(ms, 1),
            'model_ms': round(model_ms, 1), 'failed': failed,
            'camera': self._K is not None})))

    def destroy_node(self):
        self._running = False
        self._worker.join(timeout=2.0)
        super().destroy_node()


def main():
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
