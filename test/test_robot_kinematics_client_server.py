# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_robot_kinematics.
#
#    sas_robot_kinematics is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    sas_robot_kinematics is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_robot_kinematics.  If not, see <https://www.gnu.org/licenses/>.
"""Round-trip tests for the RobotKinematicsClient and RobotKinematicsServer bindings."""

import time
from math import cos, sin

import numpy as np
import pytest
from dqrobotics import E_, i_, j_, k_, vec8

from sas_common import rclcpp_init, rclcpp_Node, rclcpp_shutdown, rclcpp_spin_some
from sas_robot_kinematics import RobotKinematicsClient, RobotKinematicsServer

TIMEOUT = 15.0


def pose(angle, axis, translation):
    r = cos(angle / 2) + sin(angle / 2) * axis
    return r + 0.5 * E_ * translation * r


POSE = pose(0.7, k_, 0.1 * i_ + 0.2 * j_ + 0.3 * k_)
REFERENCE_FRAME = pose(-1.2, i_, 1.0 * i_ - 2.0 * j_)


@pytest.fixture(scope="module")
def ros():
    rclcpp_init()
    yield
    rclcpp_shutdown()


class Peers:
    """A client and a server that only talk to each other."""

    def __init__(self, name):
        self.nodes = [rclcpp_Node(f"{name}_client"), rclcpp_Node(f"{name}_server")]
        self.client = RobotKinematicsClient(self.nodes[0], name)
        self.server = RobotKinematicsServer(self.nodes[1], name)

    def spin_until(self, predicate, send, timeout=TIMEOUT):
        """Send until the predicate holds, because the first messages can precede the discovery."""
        end = time.monotonic() + timeout
        while time.monotonic() < end and not predicate():
            send()
            time.sleep(0.01)
            for node in self.nodes:
                rclcpp_spin_some(node)
        return predicate()


@pytest.fixture
def peers(ros, request):
    return Peers(request.node.name)


def assert_dq(actual, expected):
    np.testing.assert_allclose(vec8(actual), vec8(expected), atol=1e-12)


def test_client_receives_pose_and_reference_frame(peers):
    client, server = peers.client, peers.server
    assert not client.is_enabled()
    with pytest.raises(RuntimeError):
        client.get_pose()
    with pytest.raises(RuntimeError):
        client.get_reference_frame()

    # It takes both: a pose means nothing without its reference frame
    assert not peers.spin_until(client.is_enabled, lambda: server.send_pose(POSE), timeout=1.0)

    def send_both():
        server.send_pose(POSE)
        server.send_reference_frame(REFERENCE_FRAME)

    assert peers.spin_until(client.is_enabled, send_both)
    assert_dq(client.get_pose(), POSE)
    assert_dq(client.get_reference_frame(), REFERENCE_FRAME)


def test_server_receives_desired_pose(peers):
    client, server = peers.client, peers.server
    assert not server.is_enabled()
    with pytest.raises(RuntimeError):
        server.get_desired_pose()

    assert peers.spin_until(server.is_enabled, lambda: client.send_desired_pose(POSE))
    assert_dq(server.get_desired_pose(), POSE)


def test_server_receives_desired_interpolator_speed(peers):
    client, server = peers.client, peers.server
    assert server.get_desired_interpolator_speed() == 0.0  # Stands still until told otherwise

    assert peers.spin_until(lambda: server.get_desired_interpolator_speed() == 0.25,
                            lambda: client.send_desired_interpolator_speed(0.25))
