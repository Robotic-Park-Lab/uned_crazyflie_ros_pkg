# Copyright 2026 Robotic Park Lab
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Robotic Park Lab nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

from std_msgs.msg import Bool, Float64
from geometry_msgs.msg import Point, PoseStamped, Vector3
from uned_crazyflie_driver.pid_controller import PIDController
from uned_crazyflie_driver.agent import Agent
from multi_agent_pkg.lagrange_multipliers import Sphere, Cone, Ellipsoid

from math import sqrt


def _point(x, y, z):
    p = Point()
    p.x, p.y, p.z = float(x), float(y), float(z)
    return p


def parse_relationship(rel, logger=None):
    """Interpreta una entrada de task.relationship.

    Devuelve (id, kwargs para Agent, geometría o None). Formatos:
      dronXX_d                      vecino a distancia d
      line_px_py_pz_ux_uy_uz        recta (punto + dirección)
      sphere_R-x-y-z / origin_R-x-y-z  esfera de radio R y centro (x, y, z)
      origin_R                      formato antiguo: centro en (0, 0, 0)
      cone_a-c-x-y-z                cono de radio a, altura c y base en (x, y, z)
      ellipsoid_x-y-z_a-b-c         elipsoide de semiejes a, b, c y centro (x, y, z)
    """
    aux = rel.strip().split('_')
    id = aux[0]
    if 'line' in id:
        return id, {'point': _point(*aux[1:4]),
                    'vector': Vector3(x=float(aux[4]), y=float(aux[5]), z=float(aux[6]))}, None
    if id in ('origin', 'sphere'):
        v = aux[1].split('-')
        if len(v) == 1:
            if logger is not None:
                logger.warning('Relación "%s": formato antiguo, centro en (0, 0, 0). '
                               'Usa %s_R-x-y-z.' % (rel, id))
            v = v + ['0', '0', '0']
        origin = _point(*v[1:4])
        R = float(v[0])
        return id, {'d': R, 'point': origin}, Sphere(R, origin)
    if id == 'cone':
        v = aux[1].split('-')
        origin = _point(*v[2:5])
        return id, {'d': float(v[0]), 'point': origin}, Cone(float(v[0]), float(v[1]), origin)
    if id == 'ellipsoid':
        origin = _point(*aux[1].split('-')[:3])
        a, b, c = (float(x) for x in aux[2].split('-')[:3])
        return id, {'a': a, 'b': b, 'c': c, 'point': origin, 'd': 0.0}, \
            Ellipsoid(a=a, b=b, c=c, origin=origin)
    return id, {'d': float(aux[1])}, None


LAWS = ('gradient', 'ML1', 'ML2', 'ML3')


def load_formation_params(parent):
    """Prepara la tarea de formación del CrazyflieWebotsDriver.

    Todo el estado va a parent.variables / parent.driver_cfg / parent.publisher,
    que es lo que leen distance_gradient_controller(), pose_gradient_controller()
    y step().
    """
    cfg = parent.driver_cfg
    var = parent.variables
    log = parent.node.get_logger()

    parent.k = cfg['task_contr_gain']
    parent.ul = sqrt(3 * pow(cfg['task_contr_ul'], 2))
    parent.ll = -sqrt(3 * pow(cfg['task_contr_ll'], 2))
    var['controller_type'] = cfg['task_contr_type']
    var['trigger_ai'] = cfg['task_contr_th_ai']
    var['trigger_co'] = cfg['task_contr_th_co']
    var['trigger_last_signal'] = 0.0

    parent.node.destroy_subscription(parent.subscriber['goal_pose'])
    parent.publisher['goal_pose'] = parent.node.create_publisher(PoseStamped, parent.id + '/goal_pose', 10)
    parent.publisher['global_error'] = parent.node.create_publisher(Float64, parent.id + '/global_error', 10)
    log.info('Task %s by %s, law %s' % (cfg['task_type'], cfg['task_role'], var['controller_type']))

    parent.publisher['event_fx'] = parent.node.create_publisher(Bool, parent.id + '/formation/event_x', 10)
    parent.publisher['event_fy'] = parent.node.create_publisher(Bool, parent.id + '/formation/event_y', 10)
    parent.publisher['event_fz'] = parent.node.create_publisher(Bool, parent.id + '/formation/event_z', 10)

    if cfg['task_contr_type'] == 'pid':
        ai, co = cfg['task_contr_th_ai'], cfg['task_contr_th_co']
        parent.formation_x_controller = PIDController(parent.k, 0.0, 0.0, 0.0, 100, parent.ul, parent.ll, ai, co)
        parent.formation_y_controller = PIDController(parent.k, 0.0, 0.0, 0.0, 100, parent.ul, parent.ll, ai, co)
        parent.formation_z_controller = PIDController(parent.k, 0.0, 0.0, 0.0, 100, parent.ul, parent.ll, ai, co)

    parent.agent_list = list()
    parent.relationship = [r for r in parent.config['task']['relationship'].split(',') if r.strip()]
    uses_law = any(t in cfg['task_contr_type'] for t in LAWS)
    if cfg['task_type'] == 'distance':
        for rel in parent.relationship:
            var['N'] = var['N'] + 1.0
            id, kwargs, geometry = parse_relationship(rel, log)
            if geometry is not None:
                parent.geometry = geometry
            robot = Agent(parent, parent.node, id, **kwargs)
            log.debug('Agent: %s: Neighbour: %s %s' % (parent.id, id, rel))
            parent.agent_list.append(robot)
        needs = [t for t in ('ML1', 'ML2', 'ML3') if t in cfg['task_contr_type']]
        if needs and not hasattr(parent, 'geometry'):
            raise ValueError('%s: la ley %s necesita una superficie (sphere/cone) en relationship'
                             % (parent.id, needs[0]))
        if 'ML3' in cfg['task_contr_type'] and not isinstance(parent.geometry, Sphere):
            raise ValueError('%s: ML3 solo admite esfera' % parent.id)
        if 'ML2' in cfg['task_contr_type'] and not isinstance(parent.geometry, (Sphere, Cone)):
            raise ValueError('%s: ML2 necesita esfera o cono' % parent.id)
        if uses_law:
            parent.node.create_timer(cfg['task_contr_period'], parent.distance_gradient_controller)
    elif cfg['task_type'] == 'pose':
        for rel in parent.relationship:
            aux = rel.strip().split('_')
            robot = Agent(parent, parent.node, aux[0], x=float(aux[1]), y=float(aux[2]), z=float(aux[3]))
            log.debug('Agent: %s. Neighbour %s :::x: %s \ty: %s \tz: %s' %
                      (parent.id, aux[0], aux[1], aux[2], aux[3]))
            parent.agent_list.append(robot)
        if uses_law:
            parent.node.create_timer(cfg['task_contr_period'], parent.pose_gradient_controller)
