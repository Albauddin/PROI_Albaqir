"""Deterministic Nav2 action tests without a running simulator."""
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
from action_msgs.msg import GoalStatus as Status

from my_cool_project.demo_controller import Controller
from my_cool_project.run_demo import POSES


@pytest.fixture
def controller():
    with patch('my_cool_project.demo_controller.ActionClient'), \
            patch('my_cool_project.demo_controller.Filters'), \
            patch('my_cool_project.demo_controller.make_goal'):
        c = Controller(Mock())
        c.filters.process = None
        c.filters.expected = set()
        c.node.get_node_names.return_value = []
        c.client.send_goal_async.side_effect = lambda *a, **kw: Future()
        yield c


def accept(c):
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    handle.cancel_goal_async.return_value = Future()
    c.pending.set_result(handle)
    c.tick()
    return handle


def resolve(c, status):
    c.result.set_result(SimpleNamespace(status=status))
    c.tick()


def test_pause_resume_complete_restart(controller):
    c = controller
    c.start(POSES, 'kf')
    c.tick()
    c.interrupt()
    old = accept(c)
    old.cancel_goal_async.assert_called_once()
    c.cancel.set_result(SimpleNamespace(goals_canceling=[old]))
    c.tick()
    assert c.state == 'PAUSING'
    resolve(c, Status.STATUS_CANCELED)
    assert c.state == 'PAUSED' and c.index == 0
    c.resume()
    for i in range(4):
        c.next_goal = 0
        c.tick()
        accept(c)
        c.update(SimpleNamespace(goal_id=old.goal_id))
        assert c.index == i and c.feedback == ''
        resolve(c, Status.STATUS_SUCCEEDED)
    assert c.state == 'COMPLETED'
    c.reset()
    c.start(POSES, 'pf')
    c.filters.start.assert_called_with('pf')
    c.tick()
    accept(c)
    c.interrupt(stop=True)
    c.tick()
    resolve(c, Status.STATUS_CANCELED)
    assert c.state == 'STOPPED' and c.index == 0


@pytest.mark.parametrize('status', [None, Status.STATUS_ABORTED, Status.STATUS_CANCELED])
def test_failure(controller, status):
    c = controller
    c.start(POSES, 'all')
    c.tick()
    if status is None:
        c.pending.set_result(Mock(accepted=False))
        c.tick()
    else:
        accept(c)
        resolve(c, status)
    assert c.state == 'FAILED'
    c.filters.stop.assert_called()


def test_success_during_pause(controller):
    c = controller
    c.start(POSES, 'ekf')
    c.tick()
    accept(c)
    c.interrupt()
    resolve(c, Status.STATUS_SUCCEEDED)
    assert c.state == 'PAUSED' and c.index == 1


def test_unavailable(controller):
    c = controller
    c.client.server_is_ready.return_value = False
    c.start(POSES, 'all')
    assert c.state == 'FAILED'
    c.filters.start.assert_not_called()


def test_new_experiment_waits_for_pose(controller):
    c = controller
    c.state = 'COMPLETED'
    c.index = 4
    c.new_experiment()
    assert c.index == 0 and c.state == 'RESETTING'
    c.start(POSES, 'kf')
    c.filters.start.assert_not_called()
    c.restore.step = Mock(side_effect=[False, True])
    c.tick()
    assert c.state == 'RESETTING'
    c.tick()
    assert c.state == 'READY'
    c.start(POSES, 'ekf')
    c.filters.start.assert_called_once_with('ekf')


def test_reset_timeout_allows_retry(controller):
    c = controller
    c.new_experiment()
    c.restore.deadline = 0
    c.tick()
    assert c.state == 'FAILED' and 'timed out' in c.message
    c.new_experiment()
    assert c.state == 'RESETTING'
