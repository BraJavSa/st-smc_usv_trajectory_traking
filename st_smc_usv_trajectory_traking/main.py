"""Main node: reference, super-twisting SMC, thruster allocation and the ROS 2 interface."""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32MultiArray, Float64MultiArray, MultiArrayDimension

from .allocation import ThrusterAllocation
from .controller import SuperTwistingController
from .model_parameters import ModelParameters
from .reference_filter import ThirdOrderReferenceFilter
from .topics import TopicNames
from .trajectories import make_trajectory
from .utils import load_yaml, quaternion_from_yaw, rotation, yaw_from_quaternion

STATE_FIELDS = ['t', 'ex', 'ey', 'epsi', 'su', 'sv', 'sr', 'wu', 'wv', 'wr', 'tau_u', 'tau_v', 'tau_r']


class StSmcNode(Node):
    """Runs one experiment of config/experiments.yaml.

    reference_source = trajectory: eta_d(t) of the experiment, t = 0 at the first odometry message.
    reference_source = leader:     eta_d from the third-order filter of the leader pose (topic topics.leader).
    The thrusters stop after `duration` s (<= 0: until Ctrl+C) and the node exits.
    """

    def __init__(self):
        super().__init__('st_smc_controller')
        self.topics = TopicNames(self)
        p = lambda name, default: self.declare_parameter(name, default).value
        self.exp_name = p('experiment', 'T1')
        model = ModelParameters(load_yaml(p('model_file', ''), 'model_parameters.yaml'))
        ctrl = load_yaml(p('controller_file', ''), 'controller.yaml')
        exp = load_yaml(p('experiments_file', ''), 'experiments.yaml')['experiments'][self.exp_name]
        self.source = p('reference_source', exp.get('reference_source', 'trajectory'))
        self.duration = float(p('duration', float(exp.get('duration', 0.0))))
        self.rate = float(ctrl.get('rate', 30.0))
        self.n_thr = len(model.names)
        self.controller = SuperTwistingController(model, ctrl)
        self.allocation = ThrusterAllocation(model, ctrl.get('thrust_filter_alpha', 0.0))
        if self.source == 'trajectory':
            self.trajectory = make_trajectory(exp['trajectory'])
        else:
            lf = ctrl.get('leader_reference', {})
            self.filter = ThirdOrderReferenceFilter(lf.get('zeta', 1.0), lf.get('wn', 2.0))
            self.leader = None
            self.create_subscription(Odometry, self.topics.leader, self._leader, 10)
        self.odom = None
        self.t0 = None
        self.t_prev = None
        self.done = False
        self.err = []
        self.thr_pub = self.create_publisher(Float32MultiArray, self.topics.thrusters, 10)
        self.auto_pub = self.create_publisher(Bool, self.topics.autonomous, 10) if self.topics.autonomous else None
        self.ref_pub = self.create_publisher(Odometry, self.topics.reference, 10)
        self.wrench_pub = self.create_publisher(WrenchStamped, self.topics.wrench, 10)
        self.state_pub = self.create_publisher(Float64MultiArray, self.topics.state, 10)
        self.path_pub = self.create_publisher(Path, self.topics.path,
                                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, self.topics.odometry, self._odometry, 10)
        self.create_timer(1.0 / self.rate, self._step)
        if self.source == 'trajectory':
            self._publish_path()
        self.get_logger().info(f'experiment {self.exp_name} ({self.source}), {self.rate:.0f} Hz, odometry on '
                               f'{self.topics.odometry}, thrusters on {self.topics.thrusters}')

    # ------------------------------------------------------------------ inputs
    def _odometry(self, msg):
        q, tw = msg.pose.pose.orientation, msg.twist.twist
        self.odom = (np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_from_quaternion(q)]),
                     np.array([tw.linear.x, tw.linear.y, tw.angular.z]))

    def _leader(self, msg):
        self.leader = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y,
                                yaw_from_quaternion(msg.pose.pose.orientation)])

    # ------------------------------------------------------------------ control loop
    def _step(self):
        if self.done:
            return
        if self.odom is None:
            self.get_logger().info(f'waiting for odometry on {self.topics.odometry}', throttle_duration_sec=2.0)
            return
        eta, nu = self.odom
        now = time.monotonic()
        if self.t0 is None:
            if self.source == 'leader':
                if self.leader is None:
                    self.get_logger().info(f'waiting for the leader on {self.topics.leader}', throttle_duration_sec=2.0)
                    return
                self.filter.reset(eta)
            self.t0, self.t_prev = now, now
        t = now - self.t0
        dt = min(max(now - self.t_prev, 1e-3), 0.2)
        self.t_prev = now
        if self.duration > 0.0 and t > self.duration:
            self._finish()
            return
        if self.source == 'trajectory':
            eta_d, deta_d, ddeta_d = self.trajectory(t)
        else:
            eta_d, deta_d, ddeta_d = self.filter.step(self.leader, dt)
        tau, sig = self.controller.compute(eta, nu, eta_d, deta_d, ddeta_d)
        mu, _, tau_applied, saturated = self.allocation.allocate(tau)
        self.controller.integrate(1.0 / self.rate, saturated)
        self._publish(t, mu, tau_applied, eta_d, deta_d, sig)
        self.err.append((t, *sig['e']))

    def _finish(self):
        self.done = True
        for _ in range(3):
            self.thr_pub.publish(Float32MultiArray(data=[0.0] * self.n_thr))
        if self.auto_pub:
            self.auto_pub.publish(Bool(data=False))
        e = np.array(self.err)
        if len(e):
            m = e[:, 0] > min(20.0, 0.5 * e[-1, 0])              # after the initial offset (20 s, as in the paper)
            ep = np.hypot(e[m, 1], e[m, 2])
            self.get_logger().info(f'{self.exp_name} finished: after {e[m, 0][0]:.0f} s, position RMSE '
                                   f'{100 * np.sqrt(np.mean(ep ** 2)):.2f} cm (max {100 * ep.max():.2f} cm), heading '
                                   f'RMSE {np.sqrt(np.mean(e[m, 3] ** 2)):.4f} rad')
        raise SystemExit

    # ------------------------------------------------------------------ outputs
    def _publish(self, t, mu, tau, eta_d, deta_d, sig):
        self.thr_pub.publish(Float32MultiArray(data=[float(m) for m in mu]))
        if self.auto_pub:
            self.auto_pub.publish(Bool(data=True))
        stamp = self.get_clock().now().to_msg()
        ref = Odometry()
        ref.header.stamp, ref.header.frame_id = stamp, self.topics.frame_id
        ref.pose.pose.position.x, ref.pose.pose.position.y = float(eta_d[0]), float(eta_d[1])
        o = ref.pose.pose.orientation
        o.x, o.y, o.z, o.w = quaternion_from_yaw(float(eta_d[2]))
        nu_ref = rotation(eta_d[2]).T @ deta_d
        ref.twist.twist.linear.x, ref.twist.twist.linear.y = float(nu_ref[0]), float(nu_ref[1])
        ref.twist.twist.angular.z = float(nu_ref[2])
        self.ref_pub.publish(ref)
        wr = WrenchStamped()
        wr.header.stamp, wr.header.frame_id = stamp, self.topics.child_frame_id
        wr.wrench.force.x, wr.wrench.force.y, wr.wrench.torque.z = float(tau[0]), float(tau[1]), float(tau[2])
        self.wrench_pub.publish(wr)
        st = Float64MultiArray(data=[float(t), *map(float, sig['e']), *map(float, sig['s']), *map(float, sig['w']),
                                     *map(float, tau)])
        st.layout.dim = [MultiArrayDimension(label=','.join(STATE_FIELDS), size=len(STATE_FIELDS), stride=1)]
        self.state_pub.publish(st)

    def _publish_path(self):
        path = Path()
        path.header.frame_id = self.topics.frame_id
        T = self.trajectory.T
        for tk in np.linspace(0.0, T, 400):
            eta_d = self.trajectory(tk)[0]
            ps = PoseStamped()
            ps.header.frame_id = self.topics.frame_id
            ps.pose.position.x, ps.pose.position.y = float(eta_d[0]), float(eta_d[1])
            o = ps.pose.orientation
            o.x, o.y, o.z, o.w = quaternion_from_yaw(float(eta_d[2]))
            path.poses.append(ps)
        self.path_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = StSmcNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.thr_pub.publish(Float32MultiArray(data=[0.0] * node.n_thr))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
