"""Simulated omnidirectional USV: identified model (with optional damping mismatch), thrusters and external force."""
import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from .disturbances import make_disturbance
from .model_parameters import ModelParameters
from .topics import TopicNames
from .trajectories import make_trajectory
from .utils import load_yaml, quaternion_from_yaw, rotation


class USVPlant:
    """State x = (x, y, psi, u, v, r), RK4 integration with the thrusts and the external force held over a step."""

    def __init__(self, model, eta0, disturbance):
        self.model = model
        self.x = np.concatenate([np.asarray(eta0, float), np.zeros(3)])
        self.disturbance = disturbance

    def rhs(self, x, f, Fw):
        eta, nu = x[:3], x[3:]
        tau = self.model.B @ f + rotation(eta[2]).T @ np.array([Fw[0], Fw[1], 0.0])
        return np.concatenate([rotation(eta[2]) @ nu, self.model.acceleration(nu, tau)])

    def step(self, mu, t, dt, substeps=1):
        f = self.model.thrust(mu)
        Fw = self.disturbance.force(t)
        h = dt / substeps
        for _ in range(substeps):
            k1 = self.rhs(self.x, f, Fw)
            k2 = self.rhs(self.x + 0.5 * h * k1, f, Fw)
            k3 = self.rhs(self.x + 0.5 * h * k2, f, Fw)
            k4 = self.rhs(self.x + h * k3, f, Fw)
            self.x = self.x + h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        return Fw


class SimulatorNode(Node):
    """Publishes the odometry of the simulated USV and applies the thruster commands it receives.

    The simulation clock (and the external force) starts with the first thruster command, so it is aligned with
    the clock of the controller. The initial pose is eta_d(0) + initial_offset of the experiment.
    """

    def __init__(self):
        super().__init__('usv_simulator')
        self.topics = TopicNames(self)
        p = lambda name, default: self.declare_parameter(name, default).value
        exp_name = p('experiment', 'T1')
        model_cfg = load_yaml(p('model_file', ''), 'model_parameters.yaml')
        exps = load_yaml(p('experiments_file', ''), 'experiments.yaml')['experiments']
        exp = exps[exp_name]
        self.rate = float(p('rate', 100.0))
        self.substeps = int(p('substeps', 3))
        df = float(exp.get('damping_factor', 1.0))
        model = ModelParameters(model_cfg).scaled(df)
        if 'trajectory' in exp:
            eta0 = make_trajectory(exp['trajectory'])(0.0)[0]
        else:
            eta0 = np.asarray(p('initial_pose', [0.0, 0.0, 0.0]), float)
        eta0 = eta0 + np.asarray(exp.get('initial_offset', [0.0, 0.0, 0.0]), float)
        self.plant = USVPlant(model, eta0, make_disturbance(exp.get('disturbance')))
        self.mu = np.zeros(len(model.names))
        self.t = None                                   # simulation clock, starts with the first command
        self.odom_pub = self.create_publisher(Odometry, self.topics.odometry, 10)
        self.dist_pub = self.create_publisher(WrenchStamped, self.topics.disturbance, 10)
        self.create_subscription(Float32MultiArray, self.topics.thrusters, self._thrusters, 10)
        self.create_timer(1.0 / self.rate, self._step)
        self.get_logger().info(f'simulating {exp_name}: start pose {np.round(eta0, 3).tolist()}, '
                               f'damping of the plant x{df:.2f}')

    def _thrusters(self, msg):
        if len(msg.data) == len(self.mu):
            self.mu = np.clip(np.asarray(msg.data, float), -1.0, 1.0)
            if self.t is None:
                self.t = 0.0

    def _step(self):
        dt = 1.0 / self.rate
        Fw = np.zeros(2)
        if self.t is not None:
            Fw = self.plant.step(self.mu, self.t, dt, self.substeps)
            self.t += dt
        x = self.plant.x
        now = self.get_clock().now().to_msg()
        od = Odometry()
        od.header.stamp, od.header.frame_id, od.child_frame_id = now, self.topics.frame_id, self.topics.child_frame_id
        od.pose.pose.position.x, od.pose.pose.position.y = float(x[0]), float(x[1])
        q = quaternion_from_yaw(float(x[2]))
        o = od.pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.angular.z = float(x[3]), float(x[4]), float(x[5])
        self.odom_pub.publish(od)
        wr = WrenchStamped()
        wr.header.stamp, wr.header.frame_id = now, self.topics.frame_id
        wr.wrench.force.x, wr.wrench.force.y = float(Fw[0]), float(Fw[1])
        self.dist_pub.publish(wr)


def main(args=None):
    rclpy.init(args=args)
    node = SimulatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
