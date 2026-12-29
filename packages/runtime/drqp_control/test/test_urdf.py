# Copyright (c) 2017-2025 Anton Matosov
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

import math
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest


@pytest.fixture
def urdf_file():
    """Make URDF file path."""
    package_path = get_package_share_directory('drqp_control')
    return os.path.join(package_path, 'urdf', 'drqp.urdf.xacro')


def test_urdf_file_exists(urdf_file):
    """Check if URDF file exists."""
    assert os.path.exists(urdf_file)


def test_urdf_file_is_valid(urdf_file):
    """Check if URDF file is valid."""
    with tempfile.NamedTemporaryFile(suffix='.urdf') as temp_file:
        try:
            proc = subprocess.run(
                ['xacro', urdf_file, '-o', temp_file.name],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            assert proc.returncode == 0, 'xacro failed:\n' + proc.stdout.decode()
            assert os.path.exists(temp_file.name)

            proc = subprocess.run(
                ['check_urdf', temp_file.name],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            assert proc.returncode == 0, 'check_urdf failed:\n' + proc.stdout.decode()
        finally:
            if os.path.exists(temp_file.name):
                os.remove(temp_file.name)


@pytest.fixture
def robot(urdf_file):
    """Expand the robot model."""
    result = subprocess.run(['xacro', urdf_file], capture_output=True, check=True, text=True)
    return ET.fromstring(result.stdout)


def test_robot_mass_matches_scale(robot):
    """Compare the sum of all links with the weight of the robot, batteries included."""
    masses = [float(mass.get('value')) for mass in robot.iterfind('link/inertial/mass')]

    assert min(masses) > 0
    assert sum(masses) == pytest.approx(2.550, abs=0.001)


def leg_links(robot, suffix):
    """Find the same link in each of the legs."""
    links = [link for link in robot.iter('link') if link.get('name').endswith(suffix)]
    assert len(links) == 6
    return links


@pytest.mark.parametrize('suffix', ['_coxa_servo', '_femur_servo', '_tibia_servo'])
def test_servo_mass_matches_scale(robot, suffix):
    """Compare the mass of each servo with the weight of a real one."""
    for link in leg_links(robot, suffix):
        assert float(link.find('inertial/mass').get('value')) == pytest.approx(0.0545)


@pytest.mark.parametrize(
    ('suffix', 'center_of_mass'),
    # The center of mass of the mesh, turned by its rotation in the link.
    [
        ('_coxa_servo', (-0.012579, 0, 0.000525)),
        ('_coxa_f2_link_1', (0.015587, 0, 0)),
        ('_coxa_f2_link_2', (-0.015587, 0, 0)),
        ('_femur_servo', (0.012579, 0.000525, 0)),
        ('_femur_link_f3', (-0.002266, 0, 0)),
        ('_femur_link_f1', (-0.01247, 0, 0.011018)),
        ('_tibia_servo', (0.012579, 0.000525, 0)),
        ('_tibia_leg', (0.028411, 0.000118, -0.034901)),
    ],
)
def test_leg_inertial_matches_mesh(robot, suffix, center_of_mass):
    """Check that the center of mass and the inertia of each leg part are where its mesh is."""
    for link in leg_links(robot, suffix):
        origin = link.find('inertial/origin')
        xyz = [float(value) for value in origin.get('xyz').split()]
        assert xyz == pytest.approx(center_of_mass, abs=1e-6)
        assert origin.get('rpy') == link.find('visual/origin').get('rpy')


def test_servo_limits_match_the_joints(robot):
    """Compare the limits of each servo in ros2_control with those of its joint."""
    servos = robot.findall('ros2_control/joint')
    assert len(servos) == 18
    for servo in servos:
        limit = robot.find(f"joint[@name='{servo.get('name')}']/limit")
        position = servo.find("command_interface[@name='position']")
        assert float(position.find("param[@name='min']").text) == float(limit.get('lower'))
        assert float(position.find("param[@name='max']").text) == float(limit.get('upper'))


@pytest.mark.parametrize(
    ('leg', 'lower', 'upper'),
    # A positive angle turns a left back leg towards the tail, and a right one away from it.
    [('left_middle', -85, 85), ('left_back', -85, 75), ('right_back', -75, 85)],
)
def test_coxa_limits_keep_the_brackets_clear(robot, leg, lower, upper):
    """Check that the back legs stop before the battery mount."""
    limit = robot.find(f"joint[@name='drqp/{leg}_coxa']/limit")
    assert float(limit.get('lower')) == pytest.approx(math.radians(lower))
    assert float(limit.get('upper')) == pytest.approx(math.radians(upper))
