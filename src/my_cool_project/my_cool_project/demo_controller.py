"""Single-threaded mission state machine. Advance with tick() after spinning ROS."""
import signal
import subprocess
from time import monotonic

from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose

from .experiment_reset import ExperimentReset
from .run_demo import make_goal


class Filters:
    def __init__(self):
        self.process = None
        self.stopping = False

    def start(self, selection):
        if self.process is not None:
            raise RuntimeError("Previous filters still running")
        self.process = subprocess.Popen(
            ['ros2', 'launch', 'filters', 'filters.launch.py', 'filter:=' + selection])
        self.stopping = False
        names = ['kf', 'ekf', 'pf'] if selection == 'all' else [selection]
        self.expected = {name + '_node' for name in names}
        self.deadline = monotonic() + 15

    def stop(self):
        if self.process and not self.stopping:
            self.process.send_signal(signal.SIGINT)
            self.stopping = True

    def poll(self):
        if self.process and self.process.poll() is not None:
            self.process = None
            if not self.stopping:
                raise RuntimeError("Filter launch exited unexpectedly")
            self.stopping = False


class Controller:
    def __init__(self, node):
        self.node = node
        self.client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.filters = Filters()
        self.mission = []
        self.pending = self.result = self.cancel = self.handle = None
        self.failure = None
        self.restore = ExperimentReset(node)
        self.reset()

    @property
    def busy(self):
        return self.state in ('RUNNING', 'PAUSING', 'PAUSED')

    def reset(self):
        self.filters.stop()
        self.index = 0
        self.state = 'READY'
        self.message = 'Ready to start.'
        self.feedback = ''
        self.started = None
        self.elapsed = 0

    def new_experiment(self):
        if self.busy or self.filters.process or self.state == 'RESETTING':
            return
        self.reset()
        self.state = 'RESETTING'
        self.restore.begin()
        self.message = 'Restoring the starting pose…'

    def start(self, mission, selection):
        if self.state != 'READY' or self.filters.process:
            return
        self.mission = mission
        self.use_filters = selection is not None
        if not self.client.server_is_ready():
            self.finish('FAILED', 'Nav2 unavailable. Check navigation and retry.')
            return
        try:
            if self.use_filters:
                self.filters.start(selection)
        except OSError as exc:
            self.finish('FAILED', str(exc))
            return
        self.started = self.next_goal = monotonic()
        self.state = 'RUNNING'
        self.message = 'Waiting for selected filter nodes' if self.use_filters else 'Starting mission'

    def send(self):
        goal = make_goal(self.mission[self.index], self.node.get_clock().now().to_msg())
        self.feedback = ''
        self.message = 'Sending navigation goal'
        self.pending = self.client.send_goal_async(goal, feedback_callback=self.update)

    def update(self, msg):
        if self.handle and msg.goal_id == self.handle.goal_id:
            self.feedback = f'{msg.feedback.distance_remaining:.2f} m remaining'

    def interrupt(self, stop=False):
        if not self.busy or (not stop and self.state != 'RUNNING'):
            return
        self.target = 'STOPPED' if stop else 'PAUSED'
        self.state = 'PAUSING'
        self.message = 'Stopping navigation' if stop else 'Pausing navigation'
        if not self.pending and not self.handle:
            self.interrupted()

    def interrupted(self):
        if self.failure:
            self.finish('FAILED', self.failure)
        elif self.target == 'STOPPED':
            self.finish('STOPPED', 'Experiment stopped')
        else:
            self.state = 'PAUSED'
            self.message = 'Paused. Resume to continue.'

    def resume(self):
        if self.state == 'PAUSED':
            self.state = 'RUNNING'
            self.next_goal = monotonic()
            self.message = 'Resuming navigation'

    def finish(self, state, message):
        self.state, self.message = state, message
        self.handle = self.result = self.cancel = self.pending = None
        self.failure = None
        self.filters.stop()

    def tick(self):
        try:
            self.filters.poll()
            if self.state == 'RESETTING':
                if self.restore.step():
                    self.state = 'READY'
                    self.message = 'Starting pose restored. Select a filter and mission.'
                else:
                    self.message = self.restore.phase.capitalize() + '…'
                return
            if not self.busy:
                return
            self.elapsed = monotonic() - self.started
            self.advance()
        except Exception as exc:
            if self.handle or self.pending:
                self.failure = str(exc)
                self.interrupt(stop=True)
                self.message = f'{exc}. Waiting for navigation to stop.'
            else:
                self.finish('FAILED', str(exc))

    def advance(self):
        if self.pending:
            if not self.pending.done():
                return
            future, self.pending = self.pending, None
            handle = future.result()
            if not handle.accepted:
                self.finish('FAILED', 'Nav2 rejected the goal')
                return
            self.handle = handle
            self.message = 'Navigating'

        if self.handle:
            if self.result is None:
                self.result = self.handle.get_result_async()
            # A cancel response only acknowledges the request. Wait for terminal status.
            if self.result.done():
                result, self.result = self.result, None
                self.resolve(result.result().status)
            elif self.state == 'PAUSING':
                if self.cancel is None:
                    self.cancel = self.handle.cancel_goal_async()
                elif self.cancel.done() and not self.cancel.result().goals_canceling:
                    self.message = 'Cancellation declined. Waiting for goal result.'
            return

        if self.state == 'RUNNING' and monotonic() >= self.next_goal:
            if not self.use_filters or self.filters.expected <= set(self.node.get_node_names()):
                self.send()
            elif monotonic() > self.filters.deadline:
                self.finish('FAILED', 'Selected filters unavailable. Check the GUI log.')

    def resolve(self, status):
        self.handle = self.cancel = self.result = None
        if self.failure:
            self.finish('FAILED', self.failure)
        elif status == GoalStatus.STATUS_CANCELED and self.state == 'PAUSING':
            self.interrupted()
        elif status != GoalStatus.STATUS_SUCCEEDED:
            self.finish('FAILED', f'Navigation ended with status {status}')
        else:
            # Success may race cancellation. Never repeat a completed waypoint.
            self.index += 1
            if self.index == len(self.mission):
                self.finish('COMPLETED', 'Success! All waypoints reached.')
            elif self.state == 'PAUSING':
                self.interrupted()
            else:
                self.next_goal = monotonic() + 2
                self.message = 'Waypoint reached. Waiting 2 seconds.'
                self.feedback = ''
