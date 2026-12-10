#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plume_sensor.py

Samples the GADEN plume at the robot's true world position and republishes it as
the three topics a source-term-estimation stack normally needs.

WHY THIS NODE EXISTS
    GADEN ships `simulated_gas_sensor` (FakeGasSensor), which models a real MOX /
    PID element: it returns a *resistance* or a *lumped ppm* figure and applies a
    first-order lag.  That is the right thing for sensor-realism studies, but the
    wrong thing for source-term estimation, where you want the raw per-species
    ground truth without a lag you did not ask for.

    GADEN's player already serves exactly that.  /odor_value returns
        string[]    gas_type        (one entry per gas present in the scene)
        GasInCell[] positions       (one per requested point, each carrying a
                                     float64[] concentration in ppm)
    This node turns that service into ordinary stamped ROS topics.

TOPICS PUBLISHED  (ground truth -- NEVER changed by the sensor model)
    These are built as /plume/<robot>/... on purpose.  create_publisher("gas_ppm")
    resolves against the node NAMESPACE, not the node name, so with no namespace
    the topic would silently become /gas_ppm and every consumer of the documented
    name would receive nothing:
    /plume/<robot>/gas_ppm    std_msgs/Float32MultiArray  layout.dim[i].label = species
                                                          data[i]             = ppm
    /plume/<robot>/wind       geometry_msgs/Vector3Stamped x=u y=v z=w  [m/s]
    /plume/<robot>/pose       geometry_msgs/PoseStamped     sample point queried
    /plume/<robot>/detection  std_msgs/Bool                 any species above threshold_ppm

TOPICS PUBLISHED  (only when sensor_model:=true)
    /plume/<robot>/gas_meas           Float32MultiArray  measured ppm, label = species
    /plume/<robot>/status             UInt8MultiArray    0=OK 1=BELOW_LOD 2=SATURATED 3=INVALID
    /plume/<robot>/detection_species  UInt8MultiArray    per-species 0/1, threshold = max(lod, 3 sigma)
    /plume/<robot>/pose_eff           PoseStamped        lag-compensated sample point, channel 0
    /plume/<robot>/pose_eff_<sp>      PoseStamped        per-channel compensated point
    /plume/<robot>/wind_meas          Vector3Stamped      noisy wind (u/v/w kept)
    /plume/<robot>/sensor_diag        Float32MultiArray   per channel: y, drift, n_sat, n_lod

    The measured topics use species_order (default H2S,NH3,SO2), NOT the order
    /odor_value returns, so that three STE instances can index them stably.

WHY THE MEASURED PATH IS INSIDE THIS NODE
    tick() already captures (x, y, z) in the done-callback lambda.  Float32MultiArray
    has no Header, so a separate node could only pair the reading with "the latest
    pose", which is wrong by 0.24 m at 1.2 m/s and 1.0 m at 5 m/s.  The lag
    compensation depends on a strict (sample time, sample position, raw reading)
    triple, so it has to happen where that triple already exists.

SERVICES CALLED
    /odor_value   gaden_msgs/srv/GasPosition    (served by gaden_player)
    /wind_value   gaden_msgs/srv/WindPosition   (served by gaden_player)

WHY nav_msgs/Odometry AND NOT PoseStamped
    The gz side publishes /model/b2_simple/pose as gz.msgs.Pose_V, which
    ros_gz_bridge maps to tf2_msgs/TFMessage -- NOT to geometry_msgs/PoseStamped.
    Bridging it as PoseStamped yields a subscription that is created, connects,
    and never receives anything.  OdometryPublisher's output does map cleanly to
    nav_msgs/Odometry, so the pose is taken from there.

CONCURRENCY NOTE
    Everything is asynchronous.  Blocking on a service future from inside a timer
    callback (client.call(), or rclpy.spin_until_future_complete while the node is
    already owned by an executor) deadlocks or raises, so each tick fires the two
    requests and hands the result to a done-callback instead.  All sensor-model
    state is touched only inside on_gas / on_wind (single producer per channel),
    and the pose travels through the lambda, so no lock is needed.
"""
import copy

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import (Bool, Float32MultiArray, MultiArrayDimension,
                          MultiArrayLayout, UInt8MultiArray)

from gaden_msgs.srv import GasPosition, WindPosition

from plume_bringup.sensor_model import (MultiSpeciesSensorBank, WindConfig,
                                        WindSensorModel, make_species_config)


class PlumeSensor(Node):
    def __init__(self):
        super().__init__("plume_sensor")

        # ---- parameters ------------------------------------------------
        self.robot = self.declare_parameter("robot", "b2").value
        self.odom_topic = self.declare_parameter("odom_topic", "/b2/odom").value
        self.odor_service = self.declare_parameter(
            "odor_service", "/odor_value").value
        self.wind_service = self.declare_parameter(
            "wind_service", "/wind_value").value
        self.rate = float(self.declare_parameter("rate", 5.0).value)
        # base_link sits 0.35 m up; the trunk sampling port is another 0.35 m
        # above that -> 0.70 m, i.e. the 1 m CFD sampling layer's lower half.
        self.z_offset = float(self.declare_parameter("z_offset", 0.35).value)
        self.threshold_ppm = float(
            self.declare_parameter("threshold_ppm", 1.0).value)
        # v8 three-source scene: GADEN enum name -> real species.  Keep this in
        # sync with docs/scene_meta.json (sources[].gaden_gastype_name).
        # (v5 used "chlorine:POCl3,ethanol:toluene" -- two sources, obsolete.)
        self.label_map = self.declare_parameter(
            "label_map", "propanol:H2S,methane:NH3,chlorine:SO2").value

        self._rename = {}
        for pair in self.label_map.split(","):
            if ":" in pair:
                k, v = pair.split(":", 1)
                self._rename[k.strip()] = v.strip()

        # ---- sensor realism model (optional, default OFF) --------------
        self.use_model = bool(self.declare_parameter(
            "sensor_model", False).value)
        self.profile = str(self.declare_parameter(
            "sensor_profile", "ec").value)
        self.species_order = [s.strip() for s in self.declare_parameter(
            "sensor_species", "H2S,NH3,SO2").value.split(",")]
        self.seed = int(self.declare_parameter("sensor_seed", 0).value)
        self.cross_raw = str(self.declare_parameter(
            "cross_matrix", "1,0,0;0,1,0;0,0,1").value)

        # ---- state -----------------------------------------------------
        self.pose = None
        self.n_samples = 0
        self.n_misses = 0
        self._gas_busy = False
        self._wind_busy = False

        self.cb_group = ReentrantCallbackGroup()

        # ---- io --------------------------------------------------------
        self.create_subscription(
            Odometry, self.odom_topic, self.on_odom, 10,
            callback_group=self.cb_group)

        self.pub_gas = self.create_publisher(
            Float32MultiArray, self._topic("gas_ppm"), 10)
        self.pub_wind = self.create_publisher(
            Vector3Stamped, self._topic("wind"), 10)
        self.pub_pose = self.create_publisher(
            PoseStamped, self._topic("pose"), 10)
        self.pub_det = self.create_publisher(
            Bool, self._topic("detection"), 10)

        self.bank = None
        self.wind_model = None
        if self.use_model:
            self._setup_model()

        self.gas_cli = self.create_client(
            GasPosition, self.odor_service, callback_group=self.cb_group)
        self.wind_cli = self.create_client(
            WindPosition, self.wind_service, callback_group=self.cb_group)

        for cli, name in ((self.gas_cli, self.odor_service),
                          (self.wind_cli, self.wind_service)):
            if not cli.wait_for_service(timeout_sec=20.0):
                self.get_logger().error(
                    "service %s never appeared. Is gaden_player running, and "
                    "did gaden_filament_simulator already write a result/ "
                    "folder for every simulation in scene1.yaml?" % name)

        self.create_timer(1.0 / self.rate, self.tick,
                          callback_group=self.cb_group)

        self.get_logger().info(
            "plume_sensor up: robot=%s odom=%s odor=%s wind=%s rate=%.1f Hz z+=%.2f m"
            % (self.robot, self.odom_topic, self.odor_service,
               self.wind_service, self.rate, self.z_offset))

        if self.bank is not None:
            self.get_logger().info(
                "sensor_model ON: profile=%s species=%s seed=%d  "
                "tau_rise=%s  range_max=%s"
                % (self.profile, ",".join(self.species_order), self.seed,
                   [round(c.tau_rise, 2) for c in self.bank.configs],
                   [c.range_max for c in self.bank.configs]))
        else:
            self.get_logger().info(
                "sensor_model OFF: measured topics are not published")

    # ------------------------------------------------------------------
    def _topic(self, leaf):
        """Absolute topic name, so two robots in one graph cannot collide."""
        return "/plume/%s/%s" % (self.robot, leaf)

    # ------------------------------------------------------------------
    def _setup_model(self):
        try:
            cfgs = [make_species_config(s, self.profile)
                    for s in self.species_order]
        except Exception as exc:                     # noqa: BLE001
            self.get_logger().error(
                "bad sensor_profile %r (%s); falling back to 'ec'"
                % (self.profile, exc))
            self.profile = "ec"
            cfgs = [make_species_config(s, "ec") for s in self.species_order]

        self.bank = MultiSpeciesSensorBank(
            cfgs, cross=self._parse_cross(self.cross_raw), seed=self.seed)

        self.wind_model = WindSensorModel(
            WindConfig(
                sigma_speed=float(self.declare_parameter(
                    "wind_sigma_speed", 0.10).value),
                sigma_dir=float(self.declare_parameter(
                    "wind_sigma_dir", 0.05).value),
                sigma_w=float(self.declare_parameter(
                    "wind_sigma_w", 0.05).value),
                tau_noise=float(self.declare_parameter(
                    "wind_tau_noise", 2.0).value)),
            seed=self.seed + 101)

        self.pub_gas_meas = self.create_publisher(
            Float32MultiArray, self._topic("gas_meas"), 10)
        self.pub_status = self.create_publisher(
            UInt8MultiArray, self._topic("status"), 10)
        self.pub_det_sp = self.create_publisher(
            UInt8MultiArray, self._topic("detection_species"), 10)
        self.pub_wind_meas = self.create_publisher(
            Vector3Stamped, self._topic("wind_meas"), 10)
        self.pub_diag = self.create_publisher(
            Float32MultiArray, self._topic("sensor_diag"), 10)
        self.pub_pose_eff = {}
        for s in self.species_order:
            self.pub_pose_eff[s] = self.create_publisher(
                PoseStamped, self._topic("pose_eff_%s" % s.lower()), 10)
        self.pub_pose_eff_main = self.create_publisher(
            PoseStamped, self._topic("pose_eff"), 10)

    @staticmethod
    def _parse_cross(raw):
        rows = []
        for chunk in raw.split(";"):
            chunk = chunk.strip()
            if chunk:
                rows.append([float(x) for x in chunk.split(",")])
        return rows

    def _layout(self):
        lay = MultiArrayLayout()
        lay.dim = [MultiArrayDimension(label=s, size=1, stride=1)
                   for s in self.species_order]
        lay.data_offset = 0
        return lay

    # ------------------------------------------------------------------
    def on_odom(self, msg):
        self.pose = msg.pose.pose
        self.frame_id = msg.header.frame_id or "map"

    def tick(self):
        if self.pose is None:
            return

        px = self.pose.position.x
        py = self.pose.position.y
        pz = self.pose.position.z + self.z_offset
        stamp = self.get_clock().now().to_msg()

        if not self._gas_busy:
            greq = GasPosition.Request()
            greq.x, greq.y, greq.z = [px], [py], [pz]
            self._gas_busy = True
            fut = self.gas_cli.call_async(greq)
            fut.add_done_callback(
                lambda f, x=px, y=py, z=pz, s=stamp:
                self.on_gas(f, x, y, z, s))

        if not self._wind_busy:
            wreq = WindPosition.Request()
            wreq.x, wreq.y, wreq.z = [px], [py], [pz]
            self._wind_busy = True
            fut = self.wind_cli.call_async(wreq)
            fut.add_done_callback(lambda f, s=stamp: self.on_wind(f, s))

        p = PoseStamped()
        p.header.stamp = stamp
        p.header.frame_id = getattr(self, "frame_id", "map")
        # 必须深拷贝：直接赋 p.pose = self.pose 只是引用，下一行改 z 会就地
        # 修改上一帧 odom 的 Pose，z 每 tick 累加 z_offset（实测 0.35 m/tick，
        # 0.3 -> 9.1 -> 17.8 与采样序号严格成正比）。
        p.pose = copy.deepcopy(self.pose)
        p.pose.position.z = pz
        self.pub_pose.publish(p)

    # ------------------------------------------------------------------
    def on_gas(self, fut, x, y, z, stamp):
        self._gas_busy = False
        try:
            resp = fut.result()
        except Exception as exc:               # noqa: BLE001
            self._count_miss("/odor_value failed: %s" % exc)
            return
        if resp is None or len(resp.positions) == 0:
            self._count_miss("/odor_value returned no positions")
            return

        conc = resp.positions[0].concentration
        names = resp.gas_type

        # ---- ground truth: byte-for-byte identical to the pre-model version
        out = Float32MultiArray()
        out.layout = MultiArrayLayout()
        out.layout.dim = [
            MultiArrayDimension(label=self._rename.get(n, n), size=1, stride=1)
            for n in names
        ]
        out.layout.data_offset = 0
        out.data = [float(c) for c in conc]
        self.pub_gas.publish(out)

        det = Bool()
        det.data = bool(any(c > self.threshold_ppm for c in conc))
        self.pub_det.publish(det)

        # ---- measured: only when the sensor model is enabled
        if self.bank is not None:
            self._publish_measured(stamp, names, conc, (x, y, z))

        self.n_samples += 1
        if self.n_samples % 25 == 1:
            self.get_logger().info(
                "sample #%d at (%.1f, %.1f, %.1f)  %s"
                % (self.n_samples, x, y, z,
                   ", ".join("%s=%.2f ppm" % (self._rename.get(n, n), c)
                             for n, c in zip(names, conc))))

    # ------------------------------------------------------------------
    def _publish_measured(self, stamp, names, conc, xyz):
        t = stamp.sec + stamp.nanosec * 1e-9

        by_species = {}
        for n, c in zip(names, conc):
            by_species[self._rename.get(n, n)] = float(c)

        missing = [s for s in self.species_order if s not in by_species]
        if missing and self.n_samples % 250 == 1:
            self.get_logger().warn(
                "species %s absent from /odor_value (gas_type=%s); treated as 0"
                % (missing, list(names)))

        vals = [by_species.get(s, 0.0) for s in self.species_order]
        readings = self.bank.update(t, vals, xyz)

        meas = Float32MultiArray()
        meas.layout = self._layout()
        meas.data = [float(r.ppm) for r in readings]
        self.pub_gas_meas.publish(meas)

        st = UInt8MultiArray()
        st.layout = self._layout()
        st.data = [int(r.status) for r in readings]
        self.pub_status.publish(st)

        ds = UInt8MultiArray()
        ds.layout = self._layout()
        ds.data = [1 if r.clean_ppm >= cfg.det_ppm else 0
                   for r, cfg in zip(readings, self.bank.configs)]
        self.pub_det_sp.publish(ds)

        frame = getattr(self, "frame_id", "map")
        for i, s in enumerate(self.species_order):
            p = PoseStamped()
            p.header.stamp = stamp
            p.header.frame_id = frame
            p.pose.position.x = float(readings[i].pose[0])
            p.pose.position.y = float(readings[i].pose[1])
            p.pose.position.z = float(readings[i].pose[2])
            p.pose.orientation.w = 1.0
            self.pub_pose_eff[s].publish(p)
            if i == 0:
                self.pub_pose_eff_main.publish(p)

        dg = Float32MultiArray()
        dg.layout = MultiArrayLayout()
        dg.layout.data_offset = 0
        data = []
        for d in self.bank.diag():
            data += [float(d["y"]), float(d["drift"]),
                     float(d["n_sat"]), float(d["n_lod"])]
        dg.data = data
        self.pub_diag.publish(dg)

    # ------------------------------------------------------------------
    def on_wind(self, fut, stamp):
        self._wind_busy = False
        try:
            resp = fut.result()
        except Exception as exc:               # noqa: BLE001
            self._count_miss("/wind_value failed: %s" % exc)
            return
        if resp is None or len(resp.u) == 0:
            return

        u = float(resp.u[0])
        v = float(resp.v[0])
        w = float(resp.w[0])
        frame = getattr(self, "frame_id", "map")

        msg = Vector3Stamped()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        msg.vector.x = u
        msg.vector.y = v
        msg.vector.z = w
        self.pub_wind.publish(msg)

        if self.wind_model is not None:
            t = stamp.sec + stamp.nanosec * 1e-9
            wr = self.wind_model.update(t, u, v, w)
            m2 = Vector3Stamped()
            m2.header.stamp = stamp
            m2.header.frame_id = frame
            m2.vector.x = wr.u
            m2.vector.y = wr.v
            m2.vector.z = wr.w
            self.pub_wind_meas.publish(m2)

    def _count_miss(self, why):
        self.n_misses += 1
        if self.n_misses % 50 == 1:
            self.get_logger().warn("%s (%d misses so far)"
                                   % (why, self.n_misses))


def main(args=None):
    rclpy.init(args=args)
    node = PlumeSensor()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
