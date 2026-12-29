"""Qt front end for the Nav2 experiment controller."""
import os
import signal
import subprocess
import sys

import rclpy
from rclpy.signals import SignalHandlerOptions
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (QApplication, QComboBox, QFormLayout, QGridLayout,
                             QLabel, QPushButton, QVBoxLayout, QWidget)

from .demo_controller import Controller
from .run_demo import MISSIONS


class Window(QWidget):
    def __init__(self, node):
        super().__init__()
        self.controller = Controller(node)
        self.closing = False
        self.rviz = None
        self.restarting = False
        self.start_rviz()
        self.setWindowTitle('PROI — Experiment Controller')
        self.setMinimumWidth(500)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(14)
        form = QFormLayout()
        layout.addLayout(form)
        self.filters = QComboBox()
        for key, label in [('all', 'Compare all three filters'), ('kf', 'Kalman Filter'),
                           ('ekf', 'Extended Kalman Filter'), ('pf', 'Particle Filter')]:
            self.filters.addItem(label, key)
        self.missions = QComboBox()
        self.missions.addItems(list(MISSIONS))
        form.addRow('Filters', self.filters)
        form.addRow('Mission', self.missions)
        self.status = QLabel()
        self.status.setStyleSheet('font-size: 16px; font-weight: bold;')
        layout.addWidget(self.status)
        self.feedback = QLabel()
        layout.addWidget(self.feedback)
        self.message = QLabel()
        self.message.setWordWrap(True)
        self.message.setMinimumHeight(52)
        layout.addWidget(self.message)
        grid = QGridLayout()
        layout.addLayout(grid)
        c = self.controller
        self.buttons = []
        for i, (name, callback) in enumerate([
                ('Start Demo', self.start), ('Pause', lambda: c.interrupt()),
                ('Resume', c.resume), ('Stop', lambda: c.interrupt(stop=True)),
                ('New Experiment', self.new_experiment), ('Quit', self.close)]):
            button = QPushButton(name)
            button.setMinimumHeight(38)
            button.clicked.connect(callback)
            grid.addWidget(button, i // 3, i % 3)
            self.buttons.append(button)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(20)
        self.refresh()

    def start_rviz(self):
        config = os.environ.get('PROI_RVIZ_CONFIG')
        if config:
            with open(os.environ['PROI_RVIZ_LOG'], 'a') as log:
                self.rviz = subprocess.Popen(
                    ['rviz2', '-d', config, '--ros-args', '-p', 'use_sim_time:=true'],
                    stdout=log, stderr=subprocess.STDOUT)

    def new_experiment(self):
        c = self.controller
        if c.busy or c.filters.process or c.state == 'RESETTING' or self.restarting:
            return
        c.new_experiment()
        # PoseWithCovariance has no delete message. Recreate only our RViz
        # after the old filter publishers have exited to discard cached poses.
        if self.rviz:
            self.restarting = True
            self.stop_rviz()
        self.refresh()

    def stop_rviz(self):
        if self.rviz and self.rviz.poll() is None:
            self.rviz.send_signal(signal.SIGINT)
            QTimer.singleShot(3000, self.rviz.terminate)
            QTimer.singleShot(5000, self.rviz.kill)

    def start(self):
        self.controller.start(MISSIONS[self.missions.currentText()], self.filters.currentData())
        self.refresh()

    def refresh(self):
        c = self.controller
        rclpy.spin_once(c.node, timeout_sec=0)
        c.tick()
        idle = not c.busy and not c.filters.process
        if self.rviz and self.rviz.poll() is not None:
            if self.restarting and not self.closing:
                self.start_rviz()
            self.restarting = False
        if self.closing and idle and (not self.rviz or self.rviz.poll() is not None):
            self.close()
            return
        idle = idle and not self.restarting
        ready = idle and c.state == 'READY'
        self.filters.setEnabled(ready)
        self.missions.setEnabled(ready)
        enabled = (ready, c.state == 'RUNNING', c.state == 'PAUSED',
                   c.busy, idle and c.state != 'RESETTING', True)
        for button, active in zip(self.buttons, enabled):
            button.setEnabled(active and not self.closing)
        total = len(MISSIONS[self.missions.currentText()])
        number = min(c.index + 1, total) if c.started is not None else 0
        minutes, seconds = divmod(int(c.elapsed), 60)
        self.status.setText(f'{c.state}     Waypoint {number}/{total}     {minutes:02}:{seconds:02}')
        self.feedback.setText('Nav2   ' + (c.feedback or '—'))
        self.message.setText(c.message + ('  Cleaning up filters…' if c.filters.stopping else ''))

    def closeEvent(self, event):
        c = self.controller
        if c.busy or c.filters.process or (self.rviz and self.rviz.poll() is None):
            event.ignore()
            if not self.closing:
                self.stop_rviz()
            self.closing = True
            c.interrupt(stop=True)
        else:
            event.accept()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication(sys.argv[:1])
    node = rclpy.create_node('experiment_controller')
    try:
        window = Window(node)
        # Keep the ROS context valid while Qt handles process shutdown.
        def shutdown(signum, frame):
            window.close()

        signal.signal(signal.SIGINT, shutdown)
        signal.signal(signal.SIGTERM, shutdown)
        window.show()
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
