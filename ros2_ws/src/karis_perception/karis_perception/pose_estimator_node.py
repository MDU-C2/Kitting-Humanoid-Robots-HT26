"""KARIS pose estimator: G1 RGB-D topics -> detector -> FoundationPose (Isaac helper) -> part poses.

    ros2 launch karis_bringup perception.launch.py model:=best8s.pt

Publishes:
    /karis/object_poses               ObjectPoseArray in the camera frame
    /karis/object_poses_base          ObjectPoseArray in target_frame (needs TF from the robot model)
    /tf                               <camera frame> -> karis/<object_id>
    /karis/markers                    MarkerArray
    /karis/viz/annotated/compressed   CompressedImage
    /karis/viz/masks/compressed       CompressedImage: the detector's masks (detection frames only)
Services:
    /karis/get_objects   GetObjects
    /karis/reset, /karis/detect_now, /karis/reregister   std_srvs/Trigger
    /karis/save_tray_layout   std_srvs/Trigger: saves the slots of the tray in view (whole tray in
                              view) as the layout the tray pose is fitted to (tray_pose.py)

Parts are published with the mean of their last pose_average tracked poses (less jitter on a still
part); the average restarts when a part moves or is registered again (pose_average.py). Parts
symmetric around a CAD axis (symmetric_axes, e.g. "Rund mutter:z") get that axis averaged and a
steady angle around it. annotate_averaged (also the toggle in the browser view) draws the averaged
poses instead of the raw ones.

Tray (parameter tray_class, e.g. bricka): pose from its plane, outline and slots, not FoundationPose.
Published as <tray>_1 (mode "slots", or "outline" before a layout is saved), and every slot on it
as <type>_hole_<n> (e.g. ratblock_chamfer_hole_1; n per type, fixed by the layout) with the tray's
orientation, class_name its HOLE class, mode "empty" / "filled" (a part lies in it) / "not_seen".
"""
from __future__ import annotations

import os
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
try:
    from rclpy.qos import ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
except ImportError:
    from rclpy.qos import (QoSReliabilityPolicy as ReliabilityPolicy,
                           QoSHistoryPolicy as HistoryPolicy, QoSDurabilityPolicy as DurabilityPolicy)
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener, TransformBroadcaster

from karis_interfaces.msg import ObjectPose, ObjectPoseArray
from karis_interfaces.srv import GetObjects

from karis_perception import ros_convert as rc
from karis_perception.pose_average import PoseAverager

IMAGE_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST, depth=2)
# volatile matches both volatile and transient-local publishers
INFO_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                      depth=1, durability=DurabilityPolicy.VOLATILE)
POSE_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                      history=HistoryPolicy.KEEP_LAST, depth=5)
WINDOW = "KARIS pose estimator (ROS 2)"
KARIS_DIR_GUESSES = [str(Path(os.environ["KARIS_WS"]).parent / "local_data")] if os.environ.get("KARIS_WS") else []
KARIS_DIR_GUESSES.append(str(Path.home() / "Kitting-Humanoid-Robots-HT26" / "local_data"))


def find_karis_dir(param_value):
    """Local data folder: the karis_dir parameter, $KARIS_DIR, or local_data/ next to ros2_ws."""
    for d in [param_value, os.environ.get("KARIS_DIR", "")] + KARIS_DIR_GUESSES:
        if d and (Path(d) / "models").is_dir():
            return Path(d).resolve()
    raise FileNotFoundError(
        "Cannot find the KARIS data folder (with models/). Set KARIS_DIR or the parameter "
        "karis_dir, e.g. -p karis_dir:=$KARIS_REPO/local_data")


class PoseEstimatorNode(Node):
    def __init__(self):
        super().__init__("karis_pose_estimator")
        p = lambda n, v: self.declare_parameter(n, v).value   # noqa: E731
        self.karis_dir = find_karis_dir(p("karis_dir", ""))
        self.model_choice = str(p("model", "") or "")
        self.color_topic = p("color_topic", "/g1/head_camera/color/image_raw/compressed")
        self.depth_topic = p("depth_topic",
                             "/g1/head_camera/aligned_depth_to_color/image_raw/compressedDepth")
        self.info_topic = p("info_topic", "/g1/head_camera/color/camera_info")
        self.depth_scale = float(p("depth_scale", 0.001))     # 16UC1 units -> m
        self.max_dt = float(p("max_stamp_diff", 0.04))        # [s]
        self.camera_frame = p("camera_frame", "")
        self.target_frame = p("target_frame", "pelvis")
        self.tf_prefix = p("tf_prefix", "karis/")
        self.publish_tf = bool(p("publish_tf", True))
        # "now" = local clock, "camera" = image stamps (needs synced clocks)
        self.stamp_source = p("stamp_source", "now")
        self.publish_annotated = bool(p("publish_annotated", True))
        self.annotated_quality = int(p("annotated_jpeg_quality", 80))
        self.show = bool(p("show", False))
        self.show_scale = float(p("show_scale", 2.0))
        self.models_dir = str(p("models_dir", "") or "")
        self.classes_file = str(p("classes_file", "") or "")
        self.confidence = float(p("confidence", 0.5))
        self.iou = float(p("iou", 0.6))
        self.device = int(p("device", 0))
        self.min_mask_area = int(p("min_mask_area_px", 300))
        self.min_valid_depth = int(p("min_valid_depth_px", 50))
        self.min_depth = float(p("min_depth_m", 0.1))
        self.max_depth = float(p("max_depth_m", 3.0))
        self.redetect_every = int(p("redetect_every", 5))
        self.reregister_iou = float(p("reregister_iou", 0.2))
        self.image_size = int(p("image_size", 0))
        self.max_register = int(p("max_register", 1))
        self.parallel_classes = bool(p("parallel_classes", False))
        self.backend = p("backend", "isaac")
        self.isaac_service = p("isaac_service", "/karis/fp/estimate_pose")
        self.isaac_timeout = float(p("isaac_timeout_s", 25.0))
        self.tray_class = str(p("tray_class", "") or "")
        self.tray_layout = str(p("tray_layout", "") or "")
        # pose averaging of tracked parts (pose_average.py): 0 or 1 = off
        self.avg_n = int(p("pose_average", 10))
        self.averager = (PoseAverager(self.avg_n, float(p("pose_average_reset_m", 0.005)),
                                      float(p("pose_average_reset_deg", 6.0)))
                         if self.avg_n > 1 else None)
        self.sym_axes = {}                    # class name -> CAD axis index (0 x, 1 y, 2 z)
        for item in str(p("symmetric_axes", "Rund mutter:z") or "").split(","):
            if ":" in item:
                name, axis = item.rsplit(":", 1)
                self.sym_axes[name.strip()] = "xyz".index(axis.strip().lower())
        self.annotate_averaged = bool(p("annotate_averaged", False))
        self.avg_poses = {}                   # track id -> averaged 4x4 (this frame)
        self.add_on_set_parameters_callback(self._on_params)
        self.info_msg = None

        self._load_vision()

        self.cam_K = None
        self.info_frame = ""
        self.colors, self.depths = {}, {}     # stamp_ns -> msg
        self.pending = None                   # newest unprocessed (colour, depth) pair
        self.tracker = None
        self.reset_req = self.detect_req = self.rereg_req = False
        self.n, self.t0 = 0, time.perf_counter()
        self.seen = {}                        # object_id -> time last detected
        self.last_cam = None
        self.stats = {"frames": 0, "dropped": 0, "t": time.perf_counter(), "ms": []}
        self.tf_warned = 0.0

        ctype, dtype = rc.image_msg_type(self.color_topic), rc.image_msg_type(self.depth_topic)
        self.create_subscription(ctype, self.color_topic, self._on_color, IMAGE_QOS)
        self.create_subscription(dtype, self.depth_topic, self._on_depth, IMAGE_QOS)
        self.create_subscription(CameraInfo, self.info_topic, self._on_info, INFO_QOS)

        self.pub_cam = self.create_publisher(ObjectPoseArray, "/karis/object_poses", POSE_QOS)
        self.pub_base = self.create_publisher(ObjectPoseArray, "/karis/object_poses_base", POSE_QOS)
        self.pub_markers = self.create_publisher(MarkerArray, "/karis/markers", POSE_QOS)
        self.pub_annot = self.create_publisher(CompressedImage, "/karis/viz/annotated/compressed",
                                               IMAGE_QOS)
        self.pub_masks = self.create_publisher(CompressedImage, "/karis/viz/masks/compressed", IMAGE_QOS)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_pub = TransformBroadcaster(self)

        self.create_service(GetObjects, "/karis/get_objects", self._srv_get_objects)
        self.create_service(Trigger, "/karis/reset", self._srv_reset)
        self.create_service(Trigger, "/karis/detect_now", self._srv_detect)
        self.create_service(Trigger, "/karis/reregister", self._srv_reregister)
        self.create_service(Trigger, "/karis/save_tray_layout", self._srv_save_tray)

        self.get_logger().info(
            f"Waiting for the camera: {self.color_topic} ({ctype.__name__}), "
            f"{self.depth_topic} ({dtype.__name__}), {self.info_topic}")

    # ------------------------------------------------------------ vision setup
    def _load_vision(self):
        from karis_perception import detectors, isaac_backend, tracker, vision
        self.vision, self.trk = vision, tracker
        for k, v in {"CONFIDENCE": self.confidence, "IOU": self.iou, "DEVICE": self.device,
                     "MIN_MASK_AREA_PX": self.min_mask_area, "MIN_VALID_DEPTH_PX": self.min_valid_depth,
                     "MIN_DEPTH_M": self.min_depth, "MAX_DEPTH_M": self.max_depth}.items():
            setattr(vision, k, v)
        tracker.REDETECT_EVERY = max(1, self.redetect_every)
        tracker.REREGISTER_IOU = self.reregister_iou
        tracker.PARALLEL_CLASSES = self.parallel_classes
        self.get_logger().info(f"KARIS data folder: {self.karis_dir}")
        if self.backend != "isaac":
            raise ValueError(f"backend '{self.backend}' is not available: FoundationPose runs only in "
                             "the Isaac helper (backend isaac)")

        models_dir = Path(self.models_dir) if self.models_dir else self.karis_dir / "models"
        path = detectors.choose_model(models_dir, self.model_choice or None)
        self.model = detectors.load_detector(path, self.image_size, self.device, self.iou,
                                             fallback_size=640, log=self.get_logger().info)
        classes = vision.load_classes(self.classes_file or None)
        self.tray = None
        if self.tray_class:
            if self.tray_class not in set(self.model.names.values()):
                self.get_logger().warn(f"tray_class '{self.tray_class}' is not a class of this model: "
                                       "no tray pose")
            else:
                from karis_perception.tray_pose import TrayEstimator
                classes.pop(self.tray_class, None)          # not through FoundationPose
                layout = Path(self.tray_layout) if self.tray_layout else self.karis_dir / "tray_layout.yaml"
                self.tray = TrayEstimator(self.tray_class, layout, log=self.get_logger().info)
        # slot type ("Rund mutter") -> its HOLE class and id, for the slot messages
        self.hole_class = {}
        for cid, name in self.model.names.items():
            if " HOLE" in name:
                self.hole_class.setdefault(name[:name.find(" HOLE")], (name, int(cid)))
        self.isaac = isaac_backend.IsaacClient(self, self.isaac_service, self.isaac_timeout)
        self.ests, self.fpu, self.glctx = isaac_backend.build_isaac_estimators(
            classes, set(self.model.names.values()), self.isaac, self.get_logger())
        if not self.ests and self.tray is None:
            raise RuntimeError("No class in classes.yaml matches the model's classes; nothing to track.")
        self.model.warmup()
        if not self.isaac.wait_for_helper(5.0):
            self.get_logger().warn(f"{self.isaac_service} not available yet: start the Isaac helper "
                                   "(ros2 launch karis_isaac_fp isaac_fp.launch.py)")
        self.class_ids = {v: k for k, v in self.model.names.items()}
        self.get_logger().info(
            f"Model {self.model.model_file} ({self.model.kind}), FoundationPose: {self.backend}, "
            f"meshes for: {sorted(self.ests)}"
            + (f", tray '{self.tray_class}' from its slots" if self.tray else "") + "; confidence {vision.CONFIDENCE}, "
            f"detector every {tracker.REDETECT_EVERY} frames, classes tracked "
            f"{'in parallel' if tracker.PARALLEL_CLASSES else 'one after another'}")

    # ------------------------------------------------------------ inputs
    def _on_info(self, msg):
        self.info_msg = msg
        K = rc.camera_info_K(msg)
        if self.cam_K is None or not np.allclose(K, self.cam_K):
            self.cam_K = K
            self.info_frame = msg.header.frame_id
            self.tracker = self.trk.PoseTracker(self.model, self.ests, self.fpu, self.glctx, K,
                                                max_register=self.max_register or None, tray=self.tray)
            self.get_logger().info(f"Camera {msg.width}x{msg.height}: fx={K[0, 0]:.1f} "
                                   f"cx={K[0, 2]:.1f} cy={K[1, 2]:.1f}, frame '{msg.header.frame_id}'")

    @staticmethod
    def _ns(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def _on_color(self, msg):
        self._add(self.colors, self.depths, msg, color_first=True)

    def _on_depth(self, msg):
        self._add(self.depths, self.colors, msg, color_first=False)

    def _add(self, mine, other, msg, color_first):
        t = self._ns(msg)
        mine[t] = msg
        while len(mine) > 6:
            del mine[min(mine)]
        if not other:
            return
        best = min(other, key=lambda s: abs(s - t))
        if abs(best - t) <= self.max_dt * 1e9:
            pair = (msg, other[best]) if color_first else (other[best], msg)
            if self.pending is not None:
                self.stats["dropped"] += 1
            self.pending = pair
            mine.pop(t, None)
            other.pop(best, None)

    # ------------------------------------------------------------ main step
    def process_pending(self):
        if self.pending is None or self.tracker is None:
            return False
        cmsg, dmsg = self.pending
        self.pending = None
        try:
            bgr = rc.color_to_bgr(cmsg)
            depth, _ = rc.depth_to_metres(dmsg, self.depth_scale)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return False
        if depth.shape != bgr.shape[:2]:
            self.get_logger().error(f"depth {depth.shape} and colour {bgr.shape[:2]} differ: "
                                    "use the depth ALIGNED to colour", throttle_duration_sec=5.0)
            return False
        depth[(depth < self.min_depth) | (depth > self.max_depth)] = 0.0

        if self.reset_req:
            self.tracker.reset()
            self.seen.clear()
            if self.averager is not None:
                self.averager.keep(set())
            self.reset_req = False
            self.get_logger().info("Reset: detecting and registering every part again")
        if self.rereg_req:
            self.tracker.request_reregister()
            self.rereg_req = False
            self.get_logger().info("Registering every tracked part again")
        if self.isaac is not None:
            self.isaac.set_frame(*self._compressed(cmsg, dmsg, bgr, depth))
        t_rel = time.perf_counter() - self.t0
        try:
            tm = self.tracker.step(bgr, depth, self.n, t_rel, force_detect=self.detect_req)
        except RuntimeError as e:
            self.get_logger().error(f"frame skipped: {e}", throttle_duration_sec=5.0)
            return False
        self.detect_req = False
        now = time.perf_counter()
        if tm["mode"] != "track":
            for trk in self.tracker.tracks.values():
                if trk["missed"] == 0:
                    self.seen[trk["id"]] = now

        self._average_poses()
        frame = self.camera_frame or cmsg.header.frame_id or self.info_frame or "camera"
        stamp = cmsg.header.stamp if self.stamp_source == "camera" else self.get_clock().now().to_msg()
        arr = self._make_array(stamp, frame, tm, now)
        self.last_cam = arr
        self.pub_cam.publish(arr)
        if self.publish_tf:
            self._publish_tf(arr)
        # markers and the overlay are drawn only while something subscribes to them
        if self.pub_markers.get_subscription_count() > 0:
            self._publish_markers(arr)
        if self.target_frame:
            base = self._transform_array(arr, self.target_frame)
            if base is not None:
                self.pub_base.publish(base)
        publish_annot = self.publish_annotated and self.pub_annot.get_subscription_count() > 0
        if publish_annot or self.show:
            self._annotate(bgr, tm, stamp, frame, publish_annot)
        if tm["mode"] != "track" and self.pub_masks.get_subscription_count() > 0:
            note = f" (detector every {self.trk.REDETECT_EVERY} frames, {tm['det_ms']:.0f} ms)"
            vis = self.vision.draw_masks(bgr, self.tracker.last_dets, note)
            self.pub_masks.publish(rc.bgr_to_compressed(vis, stamp, frame, self.annotated_quality))

        self.n += 1
        self._report(tm)
        return True

    def _average_poses(self):
        """Averaged pose of every tracked part (self.avg_poses); raw poses when averaging is off."""
        if self.averager is None:
            self.avg_poses = {}
            return
        tracks = self.tracker.tracks
        self.averager.keep(set(tracks))
        self.avg_poses = {tid: self.averager.update(tid, trk["pose"], trk["mode"],
                                                    sym_axis=self.sym_axes.get(trk["cls_name"]))
                          for tid, trk in tracks.items()}

    def _on_params(self, params):
        for prm in params:
            if prm.name == "annotate_averaged":
                self.annotate_averaged = bool(prm.value)
                self.get_logger().info("browser / window image: "
                                       + ("averaged poses" if self.annotate_averaged else "raw poses"))
        return SetParametersResult(successful=True)

    def _compressed(self, cmsg, dmsg, bgr, depth_m):
        """Colour, depth (16-bit PNG in mm) and camera_info for the Isaac helper."""
        info = self.info_msg
        c = cmsg if isinstance(cmsg, CompressedImage) else \
            rc.bgr_to_compressed(bgr, cmsg.header.stamp, cmsg.header.frame_id, 95)
        if isinstance(dmsg, CompressedImage) and abs(self.depth_scale - 0.001) < 1e-9:
            d = dmsg
        else:
            mm = np.clip(depth_m * 1000.0 + 0.5, 0, 65535).astype(np.uint16)
            d = rc.depth_to_compressed(mm, dmsg.header.stamp, dmsg.header.frame_id)
        if d.header.stamp != c.header.stamp:
            d = CompressedImage(header=c.header, format=d.format, data=d.data)
        return c, d, info

    def _make_array(self, stamp, frame, tm, now):
        arr = ObjectPoseArray()
        arr.header.stamp, arr.header.frame_id = stamp, frame
        arr.pipeline_mode = tm["mode"]
        arr.processing_ms = float(tm["frame_ms"])
        for trk in self.tracker.tracks.values():
            e = self.ests[trk["cls_name"]]
            P = self.avg_poses.get(trk["id"], trk["pose"])
            o = ObjectPose()
            o.object_id = rc.slug(trk["id"])
            o.class_name = trk["cls_name"]
            o.class_id = int(trk["cls_id"])
            o.confidence = float(trk.get("conf", 0.0) or 0.0)
            o.mode = trk["mode"]
            o.has_orientation = True
            o.pose = rc.matrix_to_pose(P)
            o.box_pose = rc.matrix_to_pose(P @ e["from_origin"])
            o.box_size = rc.vec3(e["bbox"][1] * 2)
            iou = trk.get("iou")
            o.fit_iou = float(iou) if iou is not None else -1.0
            o.age_s = float(now - self.seen.get(trk["id"], now))
            arr.objects.append(o)
        tray = self.tray
        if tray is not None and tray.pose is not None:
            age = float(now - tray.t_seen) if tray.t_seen else 0.0
            o = ObjectPose()
            o.object_id = rc.slug(f"{tray.cls_name}_1")
            o.class_name = tray.cls_name
            o.class_id = int(tray.cls_id or 0)
            o.confidence = float(tray.conf)
            o.mode = tray.method                       # "slots", or "outline" (no layout saved)
            o.has_orientation = True
            o.pose = o.box_pose = rc.matrix_to_pose(tray.pose)
            o.box_size = rc.vec3([tray.size[0], tray.size[1], 0.003])
            o.fit_iou = -1.0
            o.age_s = age
            arr.objects.append(o)
            for sl in tray.slots:                      # slots with the tray's orientation
                cname, cid = self.hole_class.get(sl["type"], (sl["type"], -1))
                o = ObjectPose()
                o.object_id = rc.slug(sl["id"])          # "Ratblock Chamfer hole 1" -> ratblock_chamfer_hole_1
                o.class_name = cname
                o.class_id = cid
                o.confidence = float(sl["conf"])
                o.mode = sl["state"]                   # empty / filled / not_seen
                o.has_orientation = True
                o.pose = o.box_pose = rc.matrix_to_pose(sl["pose"])
                o.fit_iou = -1.0
                o.age_s = age
                arr.objects.append(o)
        counters = {}
        for s in self.tracker.slots:
            if s["centre"] is None:
                continue
            counters[s["cls_name"]] = counters.get(s["cls_name"], 0) + 1
            T = np.eye(4)
            T[:3, 3] = s["centre"]
            o = ObjectPose()
            o.object_id = rc.slug(f"{s['cls_name']}_{counters[s['cls_name']]}")
            o.class_name = s["cls_name"]
            o.class_id = int(s["cls_id"])
            o.confidence = float(s.get("conf", 0.0) or 0.0)
            o.mode = "centre"
            o.has_orientation = False
            o.pose = o.box_pose = rc.matrix_to_pose(T)
            o.fit_iou = -1.0
            arr.objects.append(o)
        return arr

    # ------------------------------------------------------------ outputs
    def _publish_tf(self, arr):
        tfs = []
        for o in arr.objects:
            t = TransformStamped()
            t.header = arr.header
            t.child_frame_id = self.tf_prefix + o.object_id
            t.transform = rc.matrix_to_transform(rc.pose_to_matrix(o.pose))
            tfs.append(t)
        if tfs:
            self.tf_pub.sendTransform(tfs)

    def _publish_markers(self, arr):
        ma = MarkerArray()
        clear = Marker()
        clear.header = arr.header
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        for i, o in enumerate(arr.objects):
            b, g, r = self.vision.class_color(o.class_id)
            box = Marker()
            box.header, box.ns, box.id = arr.header, "karis_parts", i
            sized = o.has_orientation and o.box_size.x > 0      # slots: orientation but no size
            box.type = Marker.CUBE if sized else Marker.SPHERE
            box.action = Marker.ADD
            box.pose = o.box_pose
            if sized:
                box.scale = o.box_size
            else:
                box.scale.x = box.scale.y = box.scale.z = 0.015
            box.color.r, box.color.g, box.color.b, box.color.a = r / 255, g / 255, b / 255, 0.6
            txt = Marker()
            txt.header, txt.ns, txt.id = arr.header, "karis_labels", i
            txt.type, txt.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            txt.pose = rc.matrix_to_pose(rc.pose_to_matrix(o.box_pose))
            txt.pose.position.y -= 0.03              # camera frame: -y is up
            txt.scale.z = 0.012
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            txt.text = o.object_id
            ma.markers += [box, txt]
        self.pub_markers.publish(ma)

    def _lookup(self, target, source):
        """Latest 4x4 target <- source from TF (not at the image stamp: clocks may differ)."""
        try:
            t = self.tf_buffer.lookup_transform(target, source, Time())
            return rc.transform_to_matrix(t.transform), None
        except Exception as e:
            return None, str(e)

    def _transform_array(self, arr, target):
        if target == arr.header.frame_id:
            return arr
        T, err = self._lookup(target, arr.header.frame_id)
        if T is None:
            if time.time() - self.tf_warned > 30:
                self.tf_warned = time.time()
                self.get_logger().warn(
                    f"No TF {target} <- {arr.header.frame_id} yet ({err.splitlines()[0]}). "
                    "/karis/object_poses_base starts when the robot's TF arrives: start_cam_both.sh "
                    "on the robot (start_head_camera.sh --tf), or the MoveIt stack (run_g1.sh).")
            return None
        out = ObjectPoseArray()
        out.header.stamp, out.header.frame_id = arr.header.stamp, target
        out.pipeline_mode, out.processing_ms = arr.pipeline_mode, arr.processing_ms
        for o in arr.objects:
            n = ObjectPose()
            for f in ("object_id", "class_name", "class_id", "confidence", "mode",
                      "has_orientation", "box_size", "fit_iou", "age_s"):
                setattr(n, f, getattr(o, f))
            n.pose = rc.matrix_to_pose(T @ rc.pose_to_matrix(o.pose))
            n.box_pose = rc.matrix_to_pose(T @ rc.pose_to_matrix(o.box_pose))
            out.objects.append(n)
        return out

    def _annotate(self, bgr, tm, stamp, frame, publish):
        T_base = self._lookup(self.target_frame, frame)[0] if self.target_frame else None
                # Temporary manually defined pelvis-to-camera transformation
        # Used only for visualization and comparison
        T_cal = np.array([
            [1.0, 0.0, 0.0, 0.10],
            [0.0, 1.0, 0.0, 0.00],
            [0.0, 0.0, 1.0, 0.00],
            [0.0, 0.0, 0.0, 1.00]
        ], dtype=np.float64)
        averaged = self.annotate_averaged and self.averager is not None
        note = (f"poses: averaged (last {self.avg_n}, published)" if averaged else
                f"poses: raw (published: averaged over {self.avg_n})" if self.averager is not None
                else "poses: raw (no averaging)")
        vis = self.tracker.draw(bgr, {"frame": self.n, "t": time.perf_counter() - self.t0,
                                      "mode": tm["mode"], "ms": tm["frame_ms"],
                                      "T_base": T_base, "base_frame": self.target_frame, "T_cal": T_cal,
                                        "cal_name": "newcal",
                                      "pose_note": note},
                                poses=self.avg_poses if averaged else None)
        fps = self._fps()
        import cv2
        cv2.putText(vis, f"ROS {fps:4.1f} fps", (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 255, 255), 2, cv2.LINE_AA)
        if publish:
            self.pub_annot.publish(rc.bgr_to_compressed(vis, stamp, frame, self.annotated_quality))
        if self.show:
            try:
                if not getattr(self, "_window_open", False):
                    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
                show = vis
                if abs(self.show_scale - 1.0) > 1e-3:
                    show = cv2.resize(vis, None, fx=self.show_scale, fy=self.show_scale,
                                      interpolation=cv2.INTER_LINEAR)
                cv2.imshow(WINDOW, show)
                self._window_open = True
                key = cv2.waitKey(1) & 0xFF
            except cv2.error:
                self.show = False
                self.get_logger().warn("Cannot open a window here; use rqt_image_view instead")
                return
            self._on_key(key)

    def _on_key(self, key):
        if key in (ord("r"), ord("R")):
            self.reset_req = True
        elif key in (ord("d"), ord("D")):
            self.detect_req = True
        elif key in (ord("q"), ord("Q"), 27):
            raise KeyboardInterrupt

    def pump_window(self):
        """Keep the OpenCV window responsive between processed frames."""
        if self.show and getattr(self, "_window_open", False):
            import cv2
            try:
                self._on_key(cv2.waitKey(1) & 0xFF)
            except cv2.error:
                pass

    def _fps(self):
        ms = self.stats["ms"][-20:]
        return 1000.0 / np.mean(ms) if ms else 0.0

    def _report(self, tm):
        st = self.stats
        st["frames"] += 1
        st["ms"].append(tm["frame_ms"])
        el = time.perf_counter() - st["t"]
        if el >= 10.0:
            self.get_logger().info(
                f"{st['frames'] / el:.1f} frames/s processed, {st['dropped']} older frames skipped, "
                f"{len(self.tracker.tracks)} parts tracked, last: {tm['mode']} {tm['frame_ms']:.0f} ms")
            st.update(frames=0, dropped=0, t=time.perf_counter(), ms=st["ms"][-50:])

    # ------------------------------------------------------------ services
    def _srv_reset(self, req, res):
        self.reset_req = True
        res.success, res.message = True, "all parts will be detected and registered again"
        return res

    def _srv_detect(self, req, res):
        self.detect_req = True
        res.success, res.message = True, "detector runs on the next frame"
        return res

    def _srv_reregister(self, req, res):
        self.rereg_req = True
        res.success, res.message = True, "every tracked part is registered again on the next frame"
        return res

    def _srv_save_tray(self, req, res):
        if self.tray is None:
            res.success, res.message = False, "no tray class (parameter tray_class)"
            return res
        res.success, res.message = self.tray.save_layout()
        (self.get_logger().info if res.success else self.get_logger().warn)(f"tray layout: {res.message}")
        return res

    def _srv_get_objects(self, req, res):
        if req.fresh:
            self.process_pending()
        arr = self.last_cam
        if arr is None:
            res.success, res.message = False, "no camera frame processed yet"
            return res
        if req.target_frame and req.target_frame != arr.header.frame_id:
            arr = self._transform_array(arr, req.target_frame)
            if arr is None:
                res.success = False
                res.message = f"no TF from {self.last_cam.header.frame_id} to {req.target_frame}"
                return res
        out = ObjectPoseArray()
        out.header, out.pipeline_mode, out.processing_ms = arr.header, arr.pipeline_mode, arr.processing_ms
        want_id = rc.slug(req.object_id) if req.object_id else ""
        out.objects = [o for o in arr.objects
                       if (not req.class_name or o.class_name == req.class_name)
                       and (not want_id or o.object_id == want_id)]
        res.objects = out
        res.success = bool(out.objects)
        res.message = f"{len(out.objects)} part(s)" if out.objects else "no matching part in view"
        return res

    def shutdown(self):
        if self.tracker is not None and self.tracker.time_rows:
            self.tracker.print_summary()
        if self.isaac is not None:
            from karis_perception.isaac_backend import timing_summary
            print(timing_summary(self.isaac))
            self.isaac.shutdown()
        if self.show:
            import cv2
            cv2.destroyAllWindows()


def main(args=None):
    from rclpy.executors import SingleThreadedExecutor
    rclpy.init(args=args)
    node = PoseEstimatorNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    try:
        while rclpy.ok():
            # take all waiting messages, then process the newest pair
            ex.spin_once(timeout_sec=0.0 if node.pending is not None else 0.05)
            for _ in range(30):
                ex.spin_once(timeout_sec=0.0)
            # (single thread: GPU work stays on the thread that created it)
            node.process_pending()
            node.pump_window()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
