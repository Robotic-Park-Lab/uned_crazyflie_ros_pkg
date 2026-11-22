# Copyright 2015 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


"""load_formation_params() y parse_relationship() con un driver simulado (sin Webots)."""

from unittest.mock import MagicMock

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose
from multi_agent_pkg.lagrange_multipliers import Cone, Sphere
import pytest
from uned_crazyflie_driver.driver_config import resolve_driver_config, resolve_variable_config
from uned_crazyflie_driver.multi_agent_config import load_formation_params, parse_relationship


class FakeDriver:
    """Lo mínimo de CrazyflieWebotsDriver que usan load_formation_params() y Agent."""

    def __init__(self, task):
        self.id = 'dron01'
        self.config = {'name': 'dron01', 'type': 'virtual', 'task': task}
        self.node = MagicMock()
        self.node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        self.driver_cfg = resolve_driver_config(self.config)
        self.variables = resolve_variable_config()
        self.publisher = {}
        self.subscriber = {'goal_pose': object()}

    def current_pose(self):
        return self.variables['pose']

    def is_physical(self):
        return False

    def distance_gradient_controller(self):
        pass

    def pose_gradient_controller(self):
        pass


def task(law, relationship, protocol='Continuous'):
    return {'enable': True, 'type': 'distance', 'role': 'consensus', 'Onboard': False,
            'relationship': relationship,
            'controller': {'type': law, 'protocol': protocol, 'period': 0.2, 'gain': 0.25,
                           'upperLimit': 0.3, 'lowerLimit': -0.3,
                           'threshold': {'co': 0.02, 'ai': 0.01}}}


def test_parse_relationship_formats():
    assert parse_relationship('dron02_0.75') == ('dron02', {'d': 0.75}, None)
    id, kw, g = parse_relationship('sphere_1.00-0.00-0.00-0.60')
    assert id == 'sphere' and isinstance(g, Sphere) and g.R == 1.0 and g.origin.z == 0.6
    id, kw, g = parse_relationship(' origin_1.36')  # formato antiguo
    assert isinstance(g, Sphere) and g.R == 1.36 and (g.origin.x, g.origin.y, g.origin.z) == (0, 0, 0)
    id, kw, g = parse_relationship('cone_1.2-1.5-0.0-0.0-0.3')
    assert isinstance(g, Cone) and (g.a, g.c, g.origin.z) == (1.2, 1.5, 0.3)
    id, kw, g = parse_relationship('ellipsoid_0-0-0.6_1.2-0.8-0.8')
    assert id == 'ellipsoid' and (kw['a'], kw['b'], kw['c']) == (1.2, 0.8, 0.8)
    id, kw, g = parse_relationship('line_0_0_1_1_0_0')
    assert id == 'line' and kw['vector'].x == 1.0 and g is None


def test_load_formation_params_fills_driver_state():
    drv = FakeDriver(task('ML2_v', 'dron02_0.75, dron03_0.75, sphere_1.00-0.00-0.00-0.60', 'EventBased'))
    load_formation_params(drv)
    v = drv.variables
    assert v['controller_type'] == 'ML2_v'
    assert v['N'] == 4.0
    assert (v['trigger_ai'], v['trigger_co']) == (0.01, 0.02)
    assert isinstance(drv.geometry, Sphere)
    assert [a.id for a in drv.agent_list] == ['dron02', 'dron03', 'sphere']
    for key in ('goal_pose', 'global_error', 'event_fx'):
        assert key in drv.publisher
    drv.node.create_timer.assert_called_once_with(0.2, drv.distance_gradient_controller)
    assert drv.driver_cfg['task_contr_protocol'] is False


def test_laws_without_a_valid_surface_are_rejected():
    with pytest.raises(ValueError):
        load_formation_params(FakeDriver(task('ML1_v', 'dron02_0.75')))
    with pytest.raises(ValueError):
        load_formation_params(FakeDriver(task('ML3', 'dron02_0.75, cone_1.2-1.5-0-0-0.3')))
    with pytest.raises(ValueError):
        load_formation_params(FakeDriver(task('ML2_p', 'dron02_0.75, ellipsoid_0-0-0.6_1.2-0.8-0.8')))


def test_driver_config_defaults_without_task():
    cfg = resolve_driver_config({'name': 'dron09', 'type': 'virtual'})
    assert cfg['task_enable'] is False and cfg['task_contr_type'] == 'gradient'
    assert cfg['controller_PID'] is True and cfg['controller_IPC'] is False


def test_agent_draws_marker_from_current_pose():
    drv = FakeDriver(task('gradient_v', 'dron02_1.0'))
    load_formation_params(drv)
    drv.variables['pose'].position.x = 1.0
    msg = MagicMock()
    msg.pose = Pose()
    drv.agent_list[0].gtpose_callback(msg)  # no debe lanzar AttributeError (parent.pose)
    marker = drv.agent_list[0].publisher_marker_.publish.call_args[0][0]
    assert marker.points[1].x == 1.0 and marker.color.r == 0.0 and marker.color.g == 1.0
