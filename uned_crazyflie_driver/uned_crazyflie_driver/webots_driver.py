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


import rclpy
from rclpy.time import Time
from threading import Timer
import copy
import yaml

from std_msgs.msg import String, Bool, Float64, Float64MultiArray, MultiArrayDimension, UInt16MultiArray
from geometry_msgs.msg import Twist, Pose, Point, PoseStamped, Vector3
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, Path

from math import atan2, cos, sin, degrees, pi, sqrt
import numpy as np
import tf_transformations
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

from uned_crazyflie_driver.agent import Agent
from multi_agent_pkg.lagrange_multipliers import Sphere, Cone, Ellipsoid
from uned_crazyflie_driver.webots_bootstrap import init_webots_devices, init_webots_cascade_controllers
from uned_crazyflie_driver.driver_config import resolve_driver_config, resolve_ros2_config, resolve_variable_config
from uned_crazyflie_driver.sensors import build_laserscan, agent_removal_marker
from uned_crazyflie_driver.multi_agent_config import load_formation_params

# Change this path to your crazyflie-firmware folder
# sys.path.append('/home/kiko/Code/crazyflie-firmware')
# import cffirmware

#####################################
# Virtual Crazyflie Logging Class ##
#####################################
class CrazyflieWebotsDriver:
    LAND_HEIGHT = 0.03  # m sobre la altura inicial para dar el aterrizaje por terminado
    LAND_SPEED = 0.10   # m/s de velocidad vertical máxima al tocar el suelo
    LAND_DESCENT_SPEED = 0.3  # m/s de bajada máxima durante el aterrizaje
    TAKEOFF_SPEED = 0.5       # m/s de subida máxima durante el despegue
    XY_SPEED_MAX = 0.5        # m/s: módulo máximo de la velocidad horizontal de referencia
    XY_ACCEL_MAX = 1.0        # m/s²: variación máxima de esa referencia (evita saltos de consigna)

    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        timestep = int(self.robot.getBasicTimeStep())

        # Read config_file
        self.config_file = properties.get("config_file")
        with open(self.config_file, 'r') as file:
            documents = yaml.safe_load(file)
        for robot in documents['Robots']:
            if documents['Robots'][robot]['name'] == properties.get("name_id"):
                self.config = documents['Robots'][robot]
        # Init ROS2 Node
        self.id = self.config['name']
        rclpy.init(args=None)
        self.node = rclpy.create_node(self.id + '_driver')

        # Intialize Variables
        self.variables = resolve_variable_config()
        self.past_time = self.robot.getTime()
    
        # Lectura de parámetros de configuración
        self.driver_cfg = resolve_driver_config(self.config, self.node.get_logger())
        
        # Intialize Crazyflie configuration
        # Motores, sensores y los 12 PID en cascada: compartidos con
        self.__dict__.update(init_webots_devices(self.robot, timestep))
        controllers = init_webots_cascade_controllers()
        self.__dict__.update(controllers)
        self.pid_names = list(controllers)
        
        self.led_ring.set(1)

        self.initialize()

    def initialize(self):
        self.node.get_logger().info('Connected to Webots -> Crazyflie %s' % self.id)

        # Configuración de los topics comunes a crazyflies reales y virtuales
        self.publisher, self.subscriber = resolve_ros2_config(self)
        self.tfbr = TransformBroadcaster(self.node)
        self.node.create_timer(0.2, self.publish_laserscan_data)

        if self.driver_cfg['task_enable'] or self.driver_cfg['task_onboard']:
            load_formation_params(self)

        self.node.get_logger().info('Webots_Node::inicialize() ok. %s' % (str(self.id)))
        msg = String()
        msg.data = 'init'
        self.publisher['swarm_status'].publish(msg)

    def publish_laserscan_data(self):
        # Compartido con Crazyflie_ROS2.publish_laserscan() vía
        # uned_crazyflie_driver.sensors.build_laserscan (ver AUDIT.md rama doc).
        front_range = self.range_front.getValue() / 1000.0
        back_range = self.range_back.getValue() / 1000.0
        left_range = self.range_left.getValue() / 1000.0
        right_range = self.range_right.getValue() / 1000.0
        self.msg_laser = build_laserscan(front_range, back_range, left_range, right_range, Time(seconds=self.robot.getTime()).to_msg(), self.id)
        self.publisher['laser'].publish(self.msg_laser)

    def dt_pose_callback(self, pose):
        self.node.get_logger().debug('TO-DO: DT Pose: X:%f Y:%f' %(pose.pose.position.x, pose.pose.position.y))
        # self.robot.getSelf().getField("translation").setSFVec3f([pose.position.x,
        # pose.position.y, pose.position.z])
        # self.robot.getSelf().getField("rotation").setSFVec3f([0.0, 0.0, 0.0])

    def cmd_vel_callback(self, twist):
        self.variables['target_twist'] = twist

    # ------------------------------------------------------------------------------------------
    # NAVEGACION: punto de entrada de los objetivos de posición de este robot (Crazyflie en Webots).
    # El driver NO planifica: el controlador de posición persigue en línea recta el último
    # target_pose recibido. La navegación con obstáculos (A*, RRT, campos de potencial, híbrida)
    # está fuera del driver, en el nodo navegacion/navegacion.py que genera el configurador web
    # (https://robotic-park-lab.github.io/configurador/, fuente en configurador/navegacion.py):
    #   supervisor --<robot>/nav_goal--> navegacion.py --<robot>/target_pose--> este callback
    # Para cambiar cómo navega un robot, edita navegacion.py (funciones marcadas con NAVEGACION:);
    # para integrarla aquí, sustituye este callback por la llamada a tu planificador.
    # ------------------------------------------------------------------------------------------
    def goal_pose_callback(self, pose):
        self.variables['target_pose'] = pose
        if self.variables['target_pose'].pose.position.z < 0.6:
            self.variables['target_pose'].pose.position.z = 0.6
        elif self.variables['target_pose'].pose.position.z > 3.0:
            self.variables['target_pose'].pose.position.z = 3.0

    def order_callback(self, msg):
        self.node.get_logger().info('Order: "%s"' % msg.data)
        if msg.data == 'take_off':
            if self.variables['_is_flying']:
                self.node.get_logger().warning('Already flying')
            else:
                self.take_off()
        elif msg.data == 'land':
            if self.variables['_is_flying']:
                self.descent()
                self.variables['formation'] = False
            else:
                self.node.get_logger().warning('In land')
        elif not msg.data.find("led") == -1:
            auxb = msg.data.split('-')
            self.led_ring.set(int(auxb[1]))
        elif msg.data == 'formation_run':
            if self.driver_cfg['task_enable']:
                self.variables['formation'] = True
        elif msg.data == 'formation_stop':
            self.variables['formation'] = False
        elif msg.data == 'disconnect':
            self._disconnected()
        elif not msg.data.find("ellipsoid_") == -1:
            aux = msg.data.split('_')
            auxa = aux[1]
            auxb = auxa.split('-')
            self.geometry.a = float(auxb[0])
            self.geometry.b = float(auxb[1])
            self.geometry.c = float(auxb[2])
        elif msg.data == 'reconfiguration':
            self.variables['update_gain'] = True
            self.variables['state'] = [10.0, 10.0, 10.0, 10.0, 10.0]
            for agent in self.agent_list:
                if agent.id == 'origin':
                    agent.k = 4.0
        elif not msg.data.find("remove") == -1 and self.driver_cfg['task_enable']:
            self.remove_agent(msg.data)
        elif not msg.data.find("add") == -1 and self.driver_cfg['task_enable']:
            self.add_agent(msg.data)
        else:
            self.node.get_logger().error('"%s": Unknown order' % (msg.data))

    def swarm_goalpose_callback(self, msg):
        if not self.variables['centroid_leader']:
            self.node.get_logger().info('Formation Control::Leader-> Centroid.')
        self.variables['centroid_leader'] = True
        self.variables['leader_cmd'] = msg

    def take_off(self):
        if self.variables.get('landed', False):
            # Tras un aterrizaje: PIDs limpios y motores de nuevo bajo control
            self.reset_controllers()
            self.variables['landed'] = False
        self.variables['landing'] = False
        self.variables['taking_off'] = True
        self.variables['target_pose'].pose.position.z = 1.1
        self.node.get_logger().info('Take Off...x:%.2f; y:%.2f; z:%.2f' % (self.variables['target_pose'].pose.position.x, self.variables['target_pose'].pose.position.y, self.variables['target_pose'].pose.position.z))
        self.variables['_is_flying'] = True
        self.t_ready = Timer(4, self._ready)
        self.t_ready.start()

    def _ready(self):
        self.node.get_logger().info('Ready!!.')
        self.variables['ready'] = True
        if self.id == 'dron01':
            msg = String()
            msg.data = 'ready'
            self.publisher['swarm_status'].publish(msg)

    def descent(self):
        self.variables['target_pose'].pose.position.z = 0.6
        self.variables['taking_off'] = False
        self.variables['landing'] = True
        self.node.get_logger().info('Descent...')
        self.t_desc = Timer(2, self.take_land)
        self.variables['_is_flying'] = False
        self.variables['ready'] = False
        self.t_desc.start()

    def take_land(self):
        # Antes se ponía init_pose = False, lo que en el siguiente step() volvía a
        # llamar a take_off() con el dron casi en el suelo y los integradores cargados
        # (el dron volcaba y la simulación divergía). Ahora step() detecta el suelo
        # (on_ground) y para los motores.
        if not self.variables.get('landing', False):
            return
        self.node.get_logger().info('Take Land.')
        # Objetivo algo por debajo del suelo para asegurar el contacto; on_ground() corta motores
        self.variables['target_pose'].pose.position.z = self.variables.get('ground_z', 0.0) - 0.02

    def stop(self):
        self.variables['target_pose'].pose.position.z = 0.0

    def reset_controllers(self):
        for name in self.pid_names:
            getattr(self, name).reset()
        self.variables['vref_xy'] = [0.0, 0.0]

    def shape_xy_velocity(self, vx, vy, dt):
        """Referencia de velocidad horizontal suavizada: módulo <= XY_SPEED_MAX y
        aceleración <= XY_ACCEL_MAX. Un salto grande de consigna (punto de paso lejano,
        orden de formación) ya no llega de golpe a los lazos de actitud."""
        mod = sqrt(vx * vx + vy * vy)
        if mod > self.XY_SPEED_MAX:
            vx, vy = vx * self.XY_SPEED_MAX / mod, vy * self.XY_SPEED_MAX / mod
        ref = self.variables.setdefault('vref_xy', [0.0, 0.0])
        ax, ay = vx - ref[0], vy - ref[1]
        step = sqrt(ax * ax + ay * ay)
        max_step = self.XY_ACCEL_MAX * dt
        if step > max_step:
            ax, ay = ax * max_step / step, ay * max_step / step
        ref[0] += ax
        ref[1] += ay
        return ref[0], ref[1]

    def on_ground(self, z_global, vz_global):
        """Fin del aterrizaje: el dron ha llegado al suelo (a menos de LAND_HEIGHT
        de la altura inicial y casi sin velocidad vertical)."""
        return (self.variables.get('landing', False) and
                z_global - self.variables.get('ground_z', 0.0) < self.LAND_HEIGHT and
                abs(vz_global) < self.LAND_SPEED)

    def add_agent(self, data):
        aux = data.split('_')
        robot = Agent(self, self.node, aux[1], d=float(aux[2]))
        self.agent_list.append(robot)

    def remove_agent(self, data):
        aux = data.split('_')
        j = 0
        for agent in self.agent_list:
            if agent.id == aux[1]:
                agent.disconnect = True
                line = agent_removal_marker(self.node.get_clock().now().to_msg())
                agent.publisher_marker_.publish(line)
                agent.parent.node.destroy_publisher(agent.publisher_marker_)
                self.agent_list.pop(j)
            else:
                j += 1

    def _disconnected(self):
        self.node.get_logger().info('TO-DO Disconnect.')
        # self.descent()
        self.variables['target_pose'].pose.position.x = self.variables['target_pose'].pose.position.x * 1.2
        self.variables['target_pose'].pose.position.y = self.variables['target_pose'].pose.position.y * 1.2
        self.variables['target_pose'].pose.position.z = self.variables['target_pose'].pose.position.z * 0.8
        self.variables['disconnect'] = True
        self.node.destroy_publisher(self.publisher['pose_publisher'])
        for agent in self.agent_list:
            agent.disconnect = True
            line = agent_removal_marker(self.node.get_clock().now().to_msg())
            agent.publisher_marker_.publish(line)
            agent.parent.node.destroy_publisher(agent.publisher_marker_)
            msg = String()
            msg.data = 'remove_' + self.id
            agent.publisher_order_.publish(msg)

    ###############
    #    Tasks    #
    ###############
    # Estado de la tarea de formación (lo rellena multi_agent_config.load_formation_params):
    #   variables['formation']        -> activada con la orden formation_run
    #   variables['controller_type']  -> ley de la tarea (gradient, ML1/ML2/ML3 + _v/_p)
    #   variables['N']                -> 1 + número de vecinos
    #   driver_cfg['task_contr_*']    -> ganancia, límites, periodo, protocolo y umbrales
    #   publisher['goal_pose'], publisher['global_error'], publisher['event_fx']
    def current_pose(self):
        """Pose actual del dron (la usa Agent, común con Crazyflie_ROS2)."""
        return self.variables['pose']

    def is_physical(self):
        return self.driver_cfg['physical']

    def velocity_mode(self):
        """True si la ley de formación entrega velocidades (sufijo _v); en otro caso
        entrega posiciones (_p, o sin sufijo) y actúan los lazos de posición."""
        return self.variables['formation'] and '_v' in self.variables['controller_type']

    def tangent_projector(self, projection):
        """Matriz P (simétrica 3x3) que proyecta sobre el plano tangente a la superficie
        en el punto proyectado, para la ley ML2 (PRF). Devuelve (pxx, pxy, pxz, pyy, pyz, pzz)."""
        pose = self.variables['pose']
        g = self.geometry
        if isinstance(g, Sphere):
            # P = R/|p-o| (I - p p^T / R^2), igual que la versión original
            m_gain = g.R / sqrt(pow(pose.position.x - g.origin.x, 2) +
                                pow(pose.position.y - g.origin.y, 2) +
                                pow(pose.position.z - g.origin.z, 2))
            R2 = pow(g.R, 2)
            ez = pose.position.z - g.origin.z
            return (m_gain * (1 - pow(projection.x, 2) / R2),
                    m_gain * (-projection.x * projection.y / R2),
                    m_gain * (-projection.x * ez / R2),
                    m_gain * (1 - pow(projection.y, 2) / R2),
                    m_gain * (-projection.y * ez / R2),
                    m_gain * (1 - pow(ez, 2) / R2))
        if isinstance(g, Cone):
            # Normal = gradiente de la ecuación del cono en el punto proyectado; P = I - n n^T
            n = np.array([2 * (projection.x - g.origin.x) / pow(g.a, 2),
                          2 * (projection.y - g.origin.y) / pow(g.a, 2),
                          -2 * (projection.z - (g.origin.z + g.c)) / pow(g.c, 2)])
            norm = np.linalg.norm(n)
            if norm < 1e-9:  # vértice del cono: sin plano tangente definido
                return (1.0, 0.0, 0.0, 1.0, 0.0, 1.0)
            n = n / norm
            return (1 - n[0] * n[0], -n[0] * n[1], -n[0] * n[2],
                    1 - n[1] * n[1], -n[1] * n[2], 1 - n[2] * n[2])
        raise ValueError('ML2 necesita una esfera o un cono (geometría: %s)' % type(g).__name__)

    def publish_formation_target(self, dx, dy, dz, roll, pitch, yaw, z_max):
        """Escribe la acción de la ley en las consignas que lee step() y publica goal_pose."""
        pose = self.variables['pose']
        target = self.variables['target_pose']
        if self.velocity_mode():
            target.pose.position.x = pose.position.x
            target.pose.position.y = pose.position.y
            target.pose.position.z = pose.position.z
            self.variables['target_twist'].linear.x = dx
            self.variables['target_twist'].linear.y = dy
            self.variables['target_twist'].linear.z = dz
        else:
            target.pose.position.x = pose.position.x + dx
            target.pose.position.y = pose.position.y + dy
            target.pose.position.z = pose.position.z + dz
        target.pose.position.z = min(max(target.pose.position.z, 0.6), z_max)

        q = tf_transformations.quaternion_from_euler(roll, pitch, yaw)
        target.pose.orientation.x = q[0]
        target.pose.orientation.y = q[1]
        target.pose.orientation.z = q[2]
        target.pose.orientation.w = q[3]
        target.header.stamp = self.node.get_clock().now().to_msg()
        self.publisher['goal_pose'].publish(target)

        self.node.get_logger().debug(
            'Formation: X: %.2f->%.2f Y: %.2f->%.2f Z: %.2f->%.2f' %
            (pose.position.x, target.pose.position.x,
             pose.position.y, target.pose.position.y,
             pose.position.z, target.pose.position.z))

    def publish_mrs_data(self, key, dx, dy, dz):
        if key not in self.publisher:  # mars_data deshabilitado en el YAML
            return
        mod = sqrt(pow(dx, 2) + pow(dy, 2) + pow(dz, 2))
        msg = Float64MultiArray()
        msg.data = [round(dx, 3), round(dy, 3), round(dz, 3), self.variables['N'], mod]
        msg.layout.data_offset = 0
        msg.layout.dim.append(MultiArrayDimension())
        msg.layout.dim[0].label = 'data'
        msg.layout.dim[0].size = 5
        msg.layout.dim[0].stride = 1
        self.publisher[key].publish(msg)
        msg_mod = Float64()
        msg_mod.data = mod
        self.publisher[key + '_mod'].publish(msg_mod)

    def distance_gradient_controller(self):
        if not self.variables['formation'] or self.variables['disconnect']:
            return
        ctype = self.variables['controller_type']
        pose = self.variables['pose']
        k_task = self.driver_cfg['task_contr_gain']
        msg_error = Float64()
        msg_error.data = 0.0
        dx = dy = dz = 0.0
        if 'ML2' in ctype:
            projection = self.geometry.projection(pose.position)
            pxx, pxy, pxz, pyy, pyz, pzz = self.tangent_projector(projection)

        for agent in self.agent_list:
            if not agent.id.find("line") == -1:
                nearest = PoseStamped()
                nearest.header.frame_id = "map"
                gamma = -np.dot([agent.point.x - pose.position.x,
                                 agent.point.y - pose.position.y,
                                 agent.point.z - pose.position.z],
                                [agent.vector.x,
                                 agent.vector.y,
                                 agent.vector.z]) / agent.mod
                nearest.pose.position.x = agent.point.x + gamma * agent.vector.x
                nearest.pose.position.y = agent.point.y + gamma * agent.vector.y
                nearest.pose.position.z = agent.point.z + gamma * agent.vector.z
                agent.gtpose_callback(nearest)

            error_x = pose.position.x - agent.pose.position.x
            error_y = pose.position.y - agent.pose.position.y
            error_z = pose.position.z - agent.pose.position.z
            distance = pow(error_x, 2) + pow(error_y, 2) + pow(error_z, 2)
            if agent.id == 'origin' or agent.id == 'sphere':
                # Gradiente & ML para proyectar el resultado de la ley de control
                if 'gradient' in ctype or 'ML3' in ctype:
                    dx += - k_task * agent.k * (distance - pow(agent.d, 2)) * error_x
                    dy += - k_task * agent.k * (distance - pow(agent.d, 2)) * error_y
                    dz += - k_task * agent.k * (distance - pow(agent.d, 2)) * error_z
                # ML como término adicional & ML en consenso + Proyección
                if 'ML1' in ctype or 'ML2' in ctype:
                    projection = self.geometry.projection(pose.position)
                    dx += - k_task * agent.k * (pose.position.x - projection.x)
                    dy += - k_task * agent.k * (pose.position.y - projection.y)
                    dz += - k_task * agent.k * (pose.position.z - projection.z)
            elif agent.id == 'cone':
                if 'gradient' in ctype:
                    fpi = self.geometry.value(pose.position)
                    k = 0.25
                    dx += - k * k_task * agent.k * fpi * (error_x / pow(self.geometry.a, 2))
                    dy += - k * k_task * agent.k * fpi * (error_y / pow(self.geometry.a, 2))
                    dz += k * k_task * agent.k * fpi * ((error_z - self.geometry.c) / pow(self.geometry.c, 2))
                # ML como término adicional & ML en consenso + Proyección
                if 'ML1' in ctype or 'ML2' in ctype:
                    projection = self.geometry.projection(pose.position)
                    dx += - k_task * agent.k * (pose.position.x - projection.x)
                    dy += - k_task * agent.k * (pose.position.y - projection.y)
                    dz += - k_task * agent.k * (pose.position.z - projection.z)
            elif agent.id == 'ellipsoid':
                fpi = self.geometry.value(pose.position)
                dx += - k_task * agent.k * fpi * (error_x / pow(self.geometry.a, 2))
                dy += - k_task * agent.k * fpi * (error_y / pow(self.geometry.b, 2))
                dz += - k_task * agent.k * fpi * (error_z / pow(self.geometry.c, 2))
            elif 'ML2' in ctype:
                # ML en consenso + Proyección
                error_x = projection.x - agent.pose.position.x
                error_y = projection.y - agent.pose.position.y
                error_z = projection.z - agent.pose.position.z
                distance = pow(error_x, 2) + pow(error_y, 2) + pow(error_z, 2)
                x = - k_task * agent.k * (distance - pow(agent.d, 2)) * error_x
                y = - k_task * agent.k * (distance - pow(agent.d, 2)) * error_y
                z = - k_task * agent.k * (distance - pow(agent.d, 2)) * error_z
                dx += pxx * x + pxy * y + pxz * z
                dy += pxy * x + pyy * y + pyz * z
                dz += pxz * x + pyz * y + pzz * z
            else:
                # COMUN
                dx += - k_task * agent.k * (distance - pow(agent.d, 2)) * error_x
                dy += - k_task * agent.k * (distance - pow(agent.d, 2)) * error_y
                dz += - k_task * agent.k * (distance - pow(agent.d, 2)) * error_z

            if not self.driver_cfg['digital_twin']:
                msg_data = Float64()
                msg_data.data = sqrt(distance)
                agent.publisher_data_.publish(msg_data)
                msg_data.data = distance - pow(agent.d, 2)
                agent.publisher_error_.publish(msg_data)
                msg_error.data += msg_data.data

        if not self.driver_cfg['task_contr_protocol']:
            delta = sqrt(pow(dx, 2) + pow(dy, 2) + pow(dz, 2))
            if not self.eval_threshold(0.0, delta):
                return

        msg = Bool()
        msg.data = True
        self.publisher['event_fx'].publish(msg)

        # ML en la salida: el punto pose+d se lleva a la esfera
        if 'ML3' in ctype:
            o = self.geometry.origin
            px = pose.position.x + dx - o.x
            py = pose.position.y + dy - o.y
            pz = pose.position.z + dz - o.z
            mod_p = sqrt(pow(px, 2) + pow(py, 2) + pow(pz, 2))
            px = (px / mod_p) * self.geometry.R + o.x
            py = (py / mod_p) * self.geometry.R + o.y
            pz = (pz / mod_p) * self.geometry.R + o.z
            d1 = sqrt(pow(pose.position.x - px, 2) + pow(pose.position.y - py, 2) + pow(pose.position.z - pz, 2))
            d2 = sqrt(pow(pose.position.x + px, 2) + pow(pose.position.y + py, 2) + pow(pose.position.z + pz, 2))
            c = 1.0 if d1 < d2 else -1.0
            # Incremento hasta el punto de la esfera (vale para _p y como velocidad para _v;
            # la versión original restaba la posición una segunda vez en _v)
            dx = c * px - pose.position.x
            dy = c * py - pose.position.y
            dz = c * pz - pose.position.z

        self.publish_mrs_data('mrs_data', dx, dy, dz)

        mod = sqrt(pow(dx, 2) + pow(dy, 2) + pow(dz, 2))
        if mod > self.ul:
            dx = (dx / mod) * self.ul
            dy = (dy / mod) * self.ul
            dz = (dz / mod) * self.ul

        if self.velocity_mode():
            if pose.position.z < 0.6 and dz < 0.0:
                dz = 0.0
            if pose.position.z > 3.0 and dz > 0.0:
                dz = 0.0

        self.publish_mrs_data('mrs_data_gt', dx, dy, dz)

        delta = sqrt(pow(dx, 2) + pow(dy, 2) + pow(dz, 2))
        angles = tf_transformations.euler_from_quaternion(
            (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w))
        if delta < 0.01:
            roll, pitch = angles[0], angles[1]
        else:
            roll = 0.0
            pitch = -atan2(dz, sqrt(pow(dx, 2) + pow(dy, 2)))
        # Guiñada fija a 0 (igual que la versión original): en formación por distancias
        # el dron no gira hacia la dirección de avance.
        self.publish_formation_target(dx, dy, dz, roll, pitch, 0.0, 3.0)
        self.publisher['global_error'].publish(msg_error)

    def pose_gradient_controller(self):
        if not self.variables['formation'] or self.variables['disconnect']:
            return
        pose = self.variables['pose']
        k_task = self.driver_cfg['task_contr_gain']
        dx = dy = dz = 0.0
        for agent in self.agent_list:
            error_x = pose.position.x - agent.pose.position.x
            error_y = pose.position.y - agent.pose.position.y
            error_z = pose.position.z - agent.pose.position.z
            d = sqrt(pow(error_x, 2) + pow(error_y, 2) + pow(error_z, 2))
            if d < 1e-6:
                continue
            dx += k_task * agent.k * (pow(agent.x, 2) - pow(error_x, 2)) * error_x / d
            dy += k_task * agent.k * (pow(agent.y, 2) - pow(error_y, 2)) * error_y / d
            dz += k_task * agent.k * (pow(agent.z, 2) - pow(error_z, 2)) * error_z / d

        if not self.driver_cfg['task_contr_protocol']:
            delta = sqrt(pow(dx, 2) + pow(dy, 2) + pow(dz, 2))
            if not self.eval_threshold(0.0, delta):
                return

        msg = Bool()
        msg.data = True
        self.publisher['event_fx'].publish(msg)

        dx = min(max(dx, self.ll), self.ul)
        dy = min(max(dy, self.ll), self.ul)
        dz = min(max(dz, self.ll), self.ul)

        delta = sqrt(pow(dx, 2) + pow(dy, 2) + pow(dz, 2))
        angles = tf_transformations.euler_from_quaternion(
            (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w))
        if delta < 0.05:
            roll, pitch, yaw = angles
        else:
            roll = 0.0
            pitch = -atan2(dz, sqrt(pow(dx, 2) + pow(dy, 2)))
            yaw = atan2(dy, dx)
        self.publish_formation_target(dx, dy, dz, roll, pitch, yaw, 2.5)

    def eval_threshold(self, signal, ref):
        """Disparo por eventos de la ley de formación (umbrales task.controller.threshold)."""
        v = self.variables
        a = min(v['trigger_ai'] * abs(signal - ref), v['trigger_ai'])
        th = v['trigger_co'] + a
        inc = abs(abs(ref - signal) - v['trigger_last_signal'])
        if inc >= abs(th):
            v['trigger_last_signal'] = abs(ref - signal)
            return True
        return False

    def update_position_relay(self, error):
        if not self.relay_level:
            if error > self.relay_p_threshold:
                self.relay_level = True
                return self.relay_p_cmd + self.rele_cmd_eq
            else:
                return -self.relay_p_cmd + self.rele_cmd_eq
        else:
            if error < -self.relay_p_threshold:
                self.relay_level = False
                return -self.relay_p_cmd + self.rele_cmd_eq
            else:
                return self.relay_p_cmd + self.rele_cmd_eq

    def update_speed_relay(self, error):
        if not self.relay_level:
            if error > self.relay_s_threshold:
                self.relay_level = True
                return self.relay_s_cmd + self.rele_cmd_eq
            else:
                return -self.relay_s_cmd + self.rele_cmd_eq
        else:
            if error < -self.relay_s_threshold:
                self.relay_level = False
                return -self.relay_s_cmd + self.rele_cmd_eq
            else:
                return self.relay_s_cmd + self.rele_cmd_eq

    def update_attitude_relay(self, error):
        if not self.relay_level:
            if error > self.relay_a_threshold:
                self.relay_level = True
                return self.relay_a_cmd + self.rele_cmd_eq
            else:
                return -self.relay_a_cmd + self.rele_cmd_eq
        else:
            if error < -self.relay_a_threshold:
                self.relay_level = False
                return -self.relay_a_cmd + self.rele_cmd_eq
            else:
                return self.relay_a_cmd + self.rele_cmd_eq

    def update_rate_relay(self, error):
        if not self.relay_level:
            if error > self.relay_r_threshold:
                self.relay_level = True
                return self.relay_r_cmd + self.rele_cmd_eq
            else:
                return -self.relay_r_cmd + self.rele_cmd_eq
        else:
            if error < -self.relay_r_threshold:
                self.relay_level = False
                return -self.relay_r_cmd + self.rele_cmd_eq
            else:
                return self.relay_r_cmd + self.rele_cmd_eq

    ###################
    #    Iteration    #
    ###################
    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        # Get measurements
        dt = self.robot.getTime() - self.past_time
        roll = self.imu.getRollPitchYaw()[0]
        pitch = self.imu.getRollPitchYaw()[1]
        yaw = self.imu.getRollPitchYaw()[2]
        self.global_yaw = yaw
        roll_rate = self.gyro.getValues()[0]
        pitch_rate = self.gyro.getValues()[1]
        yaw_rate = self.gyro.getValues()[2]
        x_global = self.gps.getValues()[0]  # - self.first_x_global
        y_global = self.gps.getValues()[1]  # - self.first_y_global
        z_global = self.gps.getValues()[2]
        q = tf_transformations.quaternion_from_euler(roll, pitch, yaw)
        self.variables['pose'].position.x = x_global
        self.variables['pose'].position.y = y_global
        self.variables['pose'].position.z = z_global
        self.variables['pose'].orientation.x = q[0]
        self.variables['pose'].orientation.y = q[1]
        self.variables['pose'].orientation.z = q[2]
        self.variables['pose'].orientation.w = q[3]
        
        if not self.variables['init_pose']:
            self.variables.setdefault('ground_z', z_global)
            self.variables['past_x_global'] = x_global
            self.variables['target_pose'].pose.position.x = x_global
            self.variables['past_y_global'] = y_global
            self.variables['target_pose'].pose.position.y = y_global
            self.variables['init_pose'] = True
            self.variables['last_pose'] = copy.deepcopy(self.variables['pose'])
            init_pose = PoseStamped()
            init_pose.header.frame_id = "map"
            init_pose.pose = self.variables['last_pose']
            init_pose.header.stamp = self.node.get_clock().now().to_msg()
            if not self.variables['disconnect']:
                self.publisher['pose_publisher'].publish(init_pose)
            self.z_controller.past_time = self.past_time
            self.w_controller.past_time = self.past_time
            self.take_off()

        vx_global = (x_global - self.variables['past_x_global']) / dt
        vy_global = (y_global - self.variables['past_y_global']) / dt
        vz_global = (z_global - self.variables['past_z_global']) / dt

        if self.on_ground(z_global, vz_global):
            self.variables['landing'] = False
            self.variables['landed'] = True
            self.variables['target_pose'].pose.position.x = x_global
            self.variables['target_pose'].pose.position.y = y_global
            self.variables['target_pose'].pose.position.z = 0.0
            self.reset_controllers()
            self.node.get_logger().info('Landed: motors stopped.')

        t_base = TransformStamped()
        t_base.header.stamp = Time(seconds=self.robot.getTime()).to_msg()
        t_base.header.frame_id = 'map'
        if self.driver_cfg['digital_twin']:
            base_name = self.id + '_dt/base_link'
        else:
            base_name = self.id + '/base_link'
        t_base.child_frame_id = base_name
        t_base.transform.translation.x = x_global
        t_base.transform.translation.y = y_global
        t_base.transform.translation.z = z_global
        t_base.transform.rotation.x = q[0]
        t_base.transform.rotation.y = q[1]
        t_base.transform.rotation.z = q[2]
        t_base.transform.rotation.w = q[3]
        self.tfbr.sendTransform(t_base)

        delta = np.array([x_global-self.variables['last_pose'].position.x, 
                          y_global-self.variables['last_pose'].position.y, 
                          z_global-self.variables['last_pose'].position.z])

        if (self.driver_cfg['communication'] or np.linalg.norm(delta) > 0.01) and not self.variables['disconnect']:
            PoseStamp = PoseStamped()
            PoseStamp.header.frame_id = "map"
            PoseStamp.pose = copy.deepcopy(self.variables['pose'])
            PoseStamp.header.stamp = self.node.get_clock().now().to_msg()
            if self.driver_cfg['path_enable']:
                self.variables['path'].header.stamp = self.node.get_clock().now().to_msg()
                self.variables['path'].poses.append(PoseStamp)
                self.publisher['path'].publish(self.variables['path'])
            self.publisher['pose_publisher_gt'].publish(PoseStamp)
            if 'ML2' in self.variables['controller_type'] and hasattr(self, 'geometry'):
                # PRF: los vecinos ven la posición proyectada sobre la superficie
                PoseStamp.pose.position = self.geometry.projection(self.variables['pose'].position)
            self.publisher['pose_publisher'].publish(PoseStamp)
            self.variables['last_pose'] = copy.deepcopy(self.variables['pose'])

        # Position Controller
        # Z Controller
        if not self.velocity_mode() and self.driver_cfg['control_mode'] == 'HighLevel':
            if self.z_controller.eval_threshold(z_global, self.variables['target_pose'].pose.position.z) or self.driver_cfg['controller_protocol']:
                self.z_controller.error[0] = (self.variables['target_pose'].pose.position.z - z_global)
                dtz = self.robot.getTime() - self.z_controller.past_time
                self.variables['target_twist'].linear.z = self.z_controller.update(dtz)
                self.z_controller.past_time = self.robot.getTime()
                msg = Bool()
                msg.data = True
                self.publisher['event_z'].publish(msg)
                self.node.get_logger().debug('Z Controller Event. Th: %.4f; Inc: %.4f; dT: %.4f' %(self.z_controller.th, self.z_controller.inc, dtz))
            else:
                self.variables['target_twist'].linear.z = self.z_controller.last_value

        if self.variables.get('taking_off', False):
            # Despegue suave: subir como mucho a TAKEOFF_SPEED hasta acercarse a la altura objetivo
            self.variables['target_twist'].linear.z = min(self.variables['target_twist'].linear.z, self.TAKEOFF_SPEED)
            if z_global > self.variables['target_pose'].pose.position.z - 0.05:
                self.variables['taking_off'] = False
        if self.variables.get('landing', False):
            # Descenso suave: no bajar a más de LAND_DESCENT_SPEED (evita el golpe contra el suelo)
            self.variables['target_twist'].linear.z = max(self.variables['target_twist'].linear.z, -self.LAND_DESCENT_SPEED)

        if self.w_controller.eval_threshold(vz_global, self.variables['target_twist'].linear.z) or self.driver_cfg['controller_protocol']:
            self.w_controller.error[0] = (self.variables['target_twist'].linear.z - vz_global)
            dtw = self.robot.getTime() - self.w_controller.past_time
            cmd_thrust = self.w_controller.update(dtw) * 1000 + 38000
            self.w_controller.past_time = self.robot.getTime()
            self.node.get_logger().debug('W Controller Event.V: %.2f; dT: %.3f' % (cmd_thrust, dtw))
        else:
            cmd_thrust = self.w_controller.last_value * 1000 + 38000

        # X-Y Controller
        if not self.velocity_mode() and self.driver_cfg['control_mode'] == 'HighLevel':
            # X Controller
            if self.x_controller.eval_threshold(x_global, self.variables['target_pose'].pose.position.x) or self.driver_cfg['controller_protocol']:
                self.x_controller.error[0] = self.variables['target_pose'].pose.position.x - x_global
                dtx = self.robot.getTime() - self.x_controller.past_time
                self.variables['target_twist'].linear.x = self.x_controller.update(dtx)
                self.x_controller.past_time = self.robot.getTime()
                msg = Bool()
                msg.data = True
                self.publisher['event_x'].publish(msg)
            else:
                self.variables['target_twist'].linear.x = self.x_controller.last_value
            # Y Controller
            if self.y_controller.eval_threshold(y_global, self.variables['target_pose'].pose.position.y) or self.driver_cfg['controller_protocol']:
                self.y_controller.error[0] = self.variables['target_pose'].pose.position.y - y_global
                dty = self.robot.getTime() - self.y_controller.past_time
                self.variables['target_twist'].linear.y = self.y_controller.update(dty)
                self.y_controller.past_time = self.robot.getTime()
                msg = Bool()
                msg.data = True
                self.publisher['event_y'].publish(msg)
            else:
                self.variables['target_twist'].linear.y = self.y_controller.last_value

        # dX-dY Controller (sobre la referencia suavizada)
        vx_ref, vy_ref = self.shape_xy_velocity(self.variables['target_twist'].linear.x, self.variables['target_twist'].linear.y, dt)
        if self.u_controller.eval_threshold(vx_global, vx_ref) or self.driver_cfg['controller_protocol']:
            self.u_controller.error[0] = (vx_ref - vx_global) * cos(yaw) + (vy_ref - vy_global) * sin(yaw)
            dtu = self.robot.getTime() - self.u_controller.past_time
            pitch_ref = self.u_controller.update(dtu)
            self.u_controller.past_time = self.robot.getTime()
        else:
            pitch_ref = self.u_controller.last_value

        if self.v_controller.eval_threshold(vy_global, vy_ref) or self.driver_cfg['controller_protocol']:
            self.v_controller.error[0] = -(vx_ref - vx_global) * sin(yaw) + (vy_ref - vy_global) * cos(yaw)
            dtv = self.robot.getTime() - self.v_controller.past_time
            roll_ref = -self.v_controller.update(dtv)   # ver webots_bootstrap: v con ganancias positivas
            self.v_controller.past_time = self.robot.getTime()
        else:
            roll_ref = -self.v_controller.last_value

        if self.driver_cfg['local_twist_enable']:
            msg = Twist()
            msg = self.variables['target_twist']
            self.publisher['twist'].publish(msg)

        # Attitude Controller
        # Pitch Controller
        self.pitch_controller.error[0] = pitch_ref - degrees(pitch)
        dpitch_ref = self.pitch_controller.update(dt)
        # Roll Controller
        self.roll_controller.error[0] = roll_ref - degrees(roll)
        droll_ref = self.roll_controller.update(dt)
        # Yaw Controller
        angles = tf_transformations.euler_from_quaternion((self.variables['target_pose'].pose.orientation.x, self.variables['target_pose'].pose.orientation.y, self.variables['target_pose'].pose.orientation.z, self.variables['target_pose'].pose.orientation.w))
        self.yaw_controller.error[0] = angles[2] - yaw
        if self.yaw_controller.error[0] > pi:
            self.yaw_controller.error[0] = self.yaw_controller.error[0] - 2 * pi
        if self.yaw_controller.error[0] < -pi:
            self.yaw_controller.error[0] = self.yaw_controller.error[0] + 2 * pi

        dyaw_ref = self.yaw_controller.update(dt)

        if self.driver_cfg['data_attitude_enable']:
            msg = Float64MultiArray()
            msg.data = {roll_ref, pitch_ref, angles[2], degrees(roll), degrees(pitch), yaw}
            msg.layout.data_offset = 0
            msg.layout.dim.append(MultiArrayDimension())
            msg.layout.dim[0].label = 'data'
            msg.layout.dim[0].size = 6
            msg.layout.dim[0].stride = 1
            self.publisher['attitude'].publish(msg)

        # Rate Controller
        self.dpitch_controller.error[0] = dpitch_ref - degrees(pitch_rate)
        # Derivada sobre la medida: sin pico cuando cambia la referencia de velocidad angular
        delta_pitch = self.dpitch_controller.update(dt, measurement=degrees(pitch_rate))
        self.droll_controller.error[0] = droll_ref - degrees(roll_rate)
        delta_roll = self.droll_controller.update(dt, measurement=degrees(roll_rate))
        self.dyaw_controller.error[0] = dyaw_ref - degrees(yaw_rate)
        delta_yaw = self.dyaw_controller.update(dt, measurement=degrees(yaw_rate))

        if self.driver_cfg['data_rate_enable']:
            msg = Float64MultiArray()
            msg.data = {droll_ref, dpitch_ref, dyaw_ref, degrees(roll_rate), degrees(pitch_rate), degrees(yaw_rate)}
            msg.layout.data_offset = 0
            msg.layout.dim.append(MultiArrayDimension())
            msg.layout.dim[0].label = 'data'
            msg.layout.dim[0].size = 6
            msg.layout.dim[0].stride = 1
            self.publisher['rate'].publish(msg)

        self.node.get_logger().debug('IPC:: V: %.4f W: %.4f' % (self.variables['target_twist'].linear.x, dyaw_ref))
        if self.driver_cfg['data_enable']:
            msg = Float64MultiArray()
            msg.data = {delta_roll, delta_pitch, delta_yaw}
            msg.layout.data_offset = 0
            msg.layout.dim.append(MultiArrayDimension())
            msg.layout.dim[0].label = 'data'
            msg.layout.dim[0].size = 3
            msg.layout.dim[0].stride = 1
            self.publisher['data'].publish(msg)

        # Motor mixing Controller
        motorPower_m1 = (cmd_thrust - 0.5 * delta_roll - 0.5 * delta_pitch + delta_yaw)
        motorPower_m2 = (cmd_thrust - 0.5 * delta_roll + 0.5 * delta_pitch - delta_yaw)
        motorPower_m3 = (cmd_thrust + 0.5 * delta_roll + 0.5 * delta_pitch + delta_yaw)
        motorPower_m4 = (cmd_thrust + 0.5 * delta_roll - 0.5 * delta_pitch - delta_yaw)

        if self.driver_cfg['data_motor_enable']:
            msg = Float64MultiArray()
            msg.data = {cmd_thrust, motorPower_m1, motorPower_m2, motorPower_m3, motorPower_m4}
            msg.layout.data_offset = 0
            msg.layout.dim.append(MultiArrayDimension())
            msg.layout.dim[0].label = 'data'
            msg.layout.dim[0].size = 5
            msg.layout.dim[0].stride = 1
            self.publisher['motors'].publish(msg)

        self.node.get_logger().debug('Thrust(C): %.2f CRoll(C): %.2f CPitch(C): %.2f CYaw(C): %.2f' % (cmd_thrust, delta_roll, delta_pitch, delta_yaw))

        scaling = 1000  # TO-DO, remove necessity of this scaling (SI units in firmware)
        if self.variables.get('landed', False):
            # En el suelo: motores parados y PIDs sin acumular error hasta el próximo take_off
            motorPower_m1 = motorPower_m2 = motorPower_m3 = motorPower_m4 = 0.0
            self.reset_controllers()
        self.m1_motor.setVelocity(-motorPower_m1 / scaling)
        self.m2_motor.setVelocity(motorPower_m2 / scaling)
        self.m3_motor.setVelocity(-motorPower_m3 / scaling)
        self.m4_motor.setVelocity(motorPower_m4 / scaling)

        self.past_time = self.robot.getTime()
        self.variables['past_x_global'] = x_global
        self.variables['past_y_global'] = y_global
        self.variables['past_z_global'] = z_global

    def IPC_controller(self):
        Vmax = 0.5
        K1 = 0.005
        Kp = 1.0
        Ki = 0.008

        d = sqrt(pow(self.target_pose.pose.position.x - self.pose.position.x, 2) +
                 pow(self.target_pose.pose.position.y - self.pose.position.y, 2)) * 100
        alpha = atan2(
            self.target_pose.pose.position.y -
            self.pose.position.y,
            self.target_pose.pose.position.x -
            self.pose.position.x)
        oc = alpha - self.global_yaw
        eo = atan2(sin(oc), cos(oc))
        p = (3.14 - abs(eo)) / 3.14
        V = min(K1 * d * p, Vmax)

        self.eomas = eo + self.eomas
        w = Kp * sin(eo) + Ki * self.eomas * 0.003

        # Cmd_Vel
        out = Twist()
        out.linear.x = V * cos(self.global_yaw)
        out.linear.y = V * sin(self.global_yaw)
        out.angular.z = w

        return out
