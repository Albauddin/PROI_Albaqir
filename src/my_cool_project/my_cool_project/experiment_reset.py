"""Restore Gazebo model poses without rewinding the ROS clock."""
from math import hypot
from time import monotonic

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import SetInitialPose
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Empty

from .initial_pose_publisher import initial_pose


class ExperimentReset:
    def __init__(self, node):
        self.world = node.create_client(Empty, '/reset_world')
        self.localize = node.create_client(SetInitialPose, '/set_initial_pose')
        self.odom = self.amcl = None
        node.create_subscription(Odometry, '/odom', self.on_odom, 1)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.on_amcl, qos_profile_sensor_data)
        self.target = initial_pose()

    def on_odom(self, msg):
        self.odom = msg

    def on_amcl(self, msg):
        self.amcl = msg

    def at_start(self, msg, tolerance):
        if msg is None:
            return False
        pose = msg.pose.pose
        start = self.target.pose.pose.position
        return (hypot(pose.position.x - start.x, pose.position.y - start.y) < tolerance
                and abs(pose.orientation.w) > 0.995)

    def begin(self):
        self.deadline = monotonic() + 20
        self.phase = 'waiting for Gazebo and AMCL'
        self.future = None

    def step(self):
        if monotonic() > self.deadline:
            raise TimeoutError(f'Reset timed out while {self.phase}. Check Gazebo and Nav2, then retry.')
        if self.future is None:
            if self.world.service_is_ready() and self.localize.service_is_ready():
                self.future = self.world.call_async(Empty.Request())
                self.phase = 'resetting Gazebo'
        elif self.future.done():
            self.future.result()
            if self.phase == 'resetting Gazebo':
                self.odom = None
                self.settle = monotonic() + 0.5
                self.phase = 'checking robot position'
            elif self.phase == 'checking robot position':
                if monotonic() >= self.settle and self.at_start(self.odom, 0.05):
                    self.amcl = None
                    self.future = self.localize.call_async(SetInitialPose.Request(pose=self.target))
                    self.phase = 'checking AMCL localization'
            elif self.at_start(self.amcl, 0.25) and self.at_start(self.odom, 0.05):
                return True
        return False
