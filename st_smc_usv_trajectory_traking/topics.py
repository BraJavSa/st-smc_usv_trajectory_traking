"""Names of the topics, as ROS parameters loaded from config/topics.yaml (edit that file to run on another boat)."""

DEFAULTS = {
    'odometry': '/usv/odometry',                 # nav_msgs/Odometry: pose in the world frame, twist in the body frame
    'thrusters': '/usv/thrusters',               # std_msgs/Float32MultiArray: commands mu in [-1, 1] (thruster order)
    'autonomous': '',                            # std_msgs/Bool published as true while the controller runs ('' = off)
    'leader': '/leader/odometry',                # nav_msgs/Odometry of the leader (reference_source: leader)
    'reference': '/usv/st_smc/reference',        # nav_msgs/Odometry: reference pose and velocity
    'path': '/usv/st_smc/path',                  # nav_msgs/Path: reference path (trajectory experiments)
    'wrench': '/usv/st_smc/wrench',              # geometry_msgs/WrenchStamped: applied generalized forces tau
    'state': '/usv/st_smc/state',                # std_msgs/Float64MultiArray: t, e, s, w, tau (see README)
    'disturbance': '/usv/sim/disturbance',       # geometry_msgs/WrenchStamped: external force of the simulator
}


class TopicNames:
    """Declares the parameters topics.<name> on a node and exposes them as attributes."""

    def __init__(self, node):
        for key, default in DEFAULTS.items():
            node.declare_parameter(f'topics.{key}', default)
            setattr(self, key, node.get_parameter(f'topics.{key}').get_parameter_value().string_value)
        self.frame_id = node.declare_parameter('frame_id', 'world').get_parameter_value().string_value
        self.child_frame_id = node.declare_parameter('child_frame_id', 'base_link').get_parameter_value().string_value
