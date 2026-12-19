#!/usr/bin/env python3
"""Manage Gazebo gripper/suction detach/attach commands for Vaquita ROV."""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, Float64
from tf2_msgs.msg import TFMessage


def _rotate_vec_by_quat(v, q):
    """Rotate 3D vector v=(vx,vy,vz) by unit quaternion q=(qx,qy,qz,qw)."""
    vx, vy, vz = v
    qx, qy, qz, qw = q
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def _rotate_vec_by_quat_inv(v, q):
    """Rotate 3D vector v by the inverse (conjugate) of unit quaternion q."""
    qx, qy, qz, qw = q
    return _rotate_vec_by_quat(v, (-qx, -qy, -qz, qw))


class SimSuctionManager(Node):
    """Bridge high-level gripper/suction commands to Gazebo DetachableJoint topics."""

    # Hitbox 3D realistis di ruang celah antara kedua rahang capit (frame lokal gripper):
    #   - Rahang capit berada pada x = 0.083..0.139 m (pusat celah di GRIPPER_POCKET_X = 0.115 m)
    #   - Bukaan rahang ~+-4.5 cm (lebar payload 5 cm)  -> toleransi |dy| <= 0.050 m
    #   - Kedalaman rahang ~5.6 cm                      -> dx dalam [-0.045, +0.055] m
    #   - Tinggi pelat payload 10 cm (+-5 cm)           -> toleransi |dz| <= 0.065 m
    DEFAULT_HITBOX_X_MIN = -0.045
    DEFAULT_HITBOX_X_MAX = 0.055
    DEFAULT_HITBOX_Y_HALF = 0.050
    DEFAULT_HITBOX_Z_HALF = 0.065

    INITIAL_DETACH_RETRIES = 20
    INITIAL_DETACH_PERIOD_S = 0.2

    # Kinematika lengan manipulator dari manipulator.xacro & joy_controller.yaml
    SHOULDER_OFFSET = (0.180, -0.006, -0.153)
    LINK1_LEN = 0.135
    LINK2_LEN = 0.100
    GRIPPER_POCKET_X = 0.115
    GRIPPER_POCKET_Z = -0.003
    ARM_FOLD_ANGLE_1 = 1.25
    ARM_FOLD_ANGLE_2 = 2.05

    def __init__(self):
        super().__init__('sim_suction_manager')
        self.declare_parameter('hitbox_x_min', self.DEFAULT_HITBOX_X_MIN)
        self.declare_parameter('hitbox_x_max', self.DEFAULT_HITBOX_X_MAX)
        self.declare_parameter('hitbox_y_half', self.DEFAULT_HITBOX_Y_HALF)
        self.declare_parameter('hitbox_z_half', self.DEFAULT_HITBOX_Z_HALF)

        self._hx_min = float(self.get_parameter('hitbox_x_min').value)
        self._hx_max = float(self.get_parameter('hitbox_x_max').value)
        self._hy_half = float(self.get_parameter('hitbox_y_half').value)
        self._hz_half = float(self.get_parameter('hitbox_z_half').value)

        self._vaquita_pose = None  # ((x, y, z), (qx, qy, qz, qw))
        self._payload_pos = None   # (x, y, z)
        self._arm_extension = 1.0
        self._detach_retries_left = self.INITIAL_DETACH_RETRIES

        self._attach_internal_pub = self.create_publisher(
            Empty, '/model/vaquita/suction_attach_internal', 10
        )
        self._detach_internal_pub = self.create_publisher(
            Empty, '/model/vaquita/suction_detach_internal', 10
        )

        self.create_subscription(
            TFMessage, '/model/vaquita/pose', self._on_vaquita_pose, 10
        )
        self.create_subscription(
            TFMessage, '/model/payload/pose', self._on_payload_pose, 10
        )
        self.create_subscription(
            Empty, '/model/vaquita/suction_attach', self._on_attach_cmd, 10
        )
        self.create_subscription(
            Empty, '/model/vaquita/suction_detach', self._on_detach_cmd, 10
        )

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Float64, '/arm_extension', self._on_arm_extension, latched_qos
        )

        self._init_timer = self.create_timer(
            self.INITIAL_DETACH_PERIOD_S, self._on_init_detach_timer
        )

    @staticmethod
    def _extract_pose(msg: TFMessage, target_frame: str):
        """Return ((x,y,z), (qx,qy,qz,qw)) for target_frame, or first transform."""
        if not msg.transforms:
            return None
        chosen = msg.transforms[0]
        for tf in msg.transforms:
            if tf.child_frame_id == target_frame:
                chosen = tf
                break
        t = chosen.transform.translation
        r = chosen.transform.rotation
        return ((t.x, t.y, t.z), (r.x, r.y, r.z, r.w))

    def _compute_gripper_pocket_world(self):
        """Compute world-frame (x, y, z) of the center between the gripper jaws."""
        pos, quat = self._vaquita_pose
        fold = 1.0 - max(0.0, min(1.0, self._arm_extension))
        q1 = -self.ARM_FOLD_ANGLE_1 * fold
        q2 = self.ARM_FOLD_ANGLE_2 * fold
        # Wrist selalu menjaga gripper horizontal: q1 + q2 + q3 = 0
        local_x = (
            self.SHOULDER_OFFSET[0]
            + self.LINK1_LEN * math.cos(q1)
            + self.LINK2_LEN * math.cos(q1 + q2)
            + self.GRIPPER_POCKET_X
        )
        local_y = self.SHOULDER_OFFSET[1]
        local_z = (
            self.SHOULDER_OFFSET[2]
            - self.LINK1_LEN * math.sin(q1)
            - self.LINK2_LEN * math.sin(q1 + q2)
            + self.GRIPPER_POCKET_Z
        )
        off_w = _rotate_vec_by_quat((local_x, local_y, local_z), quat)
        return (pos[0] + off_w[0], pos[1] + off_w[1], pos[2] + off_w[2])

    def _payload_in_gripper_frame(self):
        """Return payload offset (dx, dy, dz) in gripper local frame."""
        pocket_w = self._compute_gripper_pocket_world()
        _, quat = self._vaquita_pose
        diff_w = (
            self._payload_pos[0] - pocket_w[0],
            self._payload_pos[1] - pocket_w[1],
            self._payload_pos[2] - pocket_w[2],
        )
        return _rotate_vec_by_quat_inv(diff_w, quat)

    def _is_inside_hitbox(self, dx: float, dy: float, dz: float) -> bool:
        return (
            self._hx_min <= dx <= self._hx_max
            and abs(dy) <= self._hy_half
            and abs(dz) <= self._hz_half
        )

    def _on_vaquita_pose(self, msg: TFMessage):
        pose = self._extract_pose(msg, 'vaquita')
        if pose is not None:
            self._vaquita_pose = pose

    def _on_payload_pose(self, msg: TFMessage):
        pose = self._extract_pose(msg, 'payload')
        if pose is not None:
            self._payload_pos = pose[0]

    def _on_arm_extension(self, msg: Float64):
        if math.isfinite(msg.data):
            self._arm_extension = max(0.0, min(1.0, float(msg.data)))

    def _on_init_detach_timer(self):
        if self._detach_retries_left <= 0:
            self._init_timer.cancel()
            return
        self._detach_internal_pub.publish(Empty())
        self._detach_retries_left -= 1

    def _on_attach_cmd(self, _msg: Empty):
        if self._vaquita_pose is None or self._payload_pos is None:
            self.get_logger().warn(
                'Ignoring suction_attach: waiting for vaquita/payload pose'
            )
            return
        dx, dy, dz = self._payload_in_gripper_frame()
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if self._is_inside_hitbox(dx, dy, dz):
            self._attach_internal_pub.publish(Empty())
            self.get_logger().info(
                f'Gripper mencapit payload (offset lokal dx={dx:+.3f}, dy={dy:+.3f}, dz={dz:+.3f} m | d={dist:.3f} m)'
            )
        else:
            self.get_logger().info(
                f'Payload di luar hitbox capit '
                f'(dx={dx:+.3f} [{self._hx_min:+.3f}..{self._hx_max:+.3f}], '
                f'dy={dy:+.3f} [+-{self._hy_half:.3f}], '
                f'dz={dz:+.3f} [+-{self._hz_half:.3f}])'
            )

    def _on_detach_cmd(self, _msg: Empty):
        self._detach_internal_pub.publish(Empty())
        self.get_logger().info('Gripper melepas payload')


def main(args=None):
    rclpy.init(args=args)
    node = SimSuctionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
