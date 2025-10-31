#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import actionlib
import math
import numpy as np
from tf.transformations import euler_from_quaternion

from pioneer_actions.msg import NavegarParaAction, NavegarParaFeedback, NavegarParaResult
from geometry_msgs.msg import Twist, Pose2D
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
    
class NavigationServer:
    def __init__(self):
        rospy.init_node('navigation_action_server')
        rospy.on_shutdown(self.shutdown_hook)
        rospy.loginfo("Servidor de Navegação iniciado.")

        # --- Constantes de Controle (Fase 2) ---
        self.KP_ANGULAR = 0.7
        self.KP_LINEAR = 0.2
        self.MAX_LINEAR_SPEED = 0.3
        self.MAX_ANGULAR_SPEED = 0.8
        self.GOAL_TOLERANCE_DIST = 0.15 
        self.ALIGNMENT_TOLERANCE = 0.2
        self.rate = rospy.Rate(20)

        # --- Parametros de Comportamento (Importados do Trabalho 1) ---
        self.rotation_speed = 0.5
        self.mapping_rotation_speed = 0.3
        self.backward_speed = 0.15 
        self.escape_speed = 0.2 # <-- NOVO: Velocidade para avancar na fuga

        self.alert_distance = 0.5
        self.critical_distance = 0.4
        self.recovery_distance = 0.2
        self.escape_distance = 1.0 # <-- NOVO: Distancia para avancar na fuga (1.0m)
        
        self.frontal_cone_angle_deg = 30.0
        self.rotation_tolerance = math.radians(5.0)

        # --- Variaveis da Maquina de Estados ---
        self.states = ['AGUARDANDO_META', 'NAVEGANDO', 'RECUPERANDO', 
                       'MAPEANDO_AMBIENTE', 'ALINHANDO_ROTA', 'AVANCANDO_FUGA'] # <-- NOVO ESTADO
        self.state = 'AGUARDANDO_META'
        
        # Variaveis de Odometria
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_ready = False
        
        # Variaveis de Estado (Trab 1)
        self.latest_scan = None
        self.latest_odom = None
        self.target_yaw = 0.0
        self.map_start_yaw = None
        self.has_completed_half_turn = False
        self.best_yaw_so_far = 0.0
        self.best_dist_so_far = 0.0
        self.recovery_start_position = None
        self.escape_start_position = None # <-- NOVO
        
        # Variavel de controle da Action
        self.goal_reached = False

        # --- Subscribers & Publishers ---
        self.cmd_vel_pub = rospy.Publisher('/RosAria/cmd_vel', Twist, queue_size=1)
        self.odom_sub = rospy.Subscriber('/RosAria/pose', Odometry, self.odom_callback)
        self.scan_sub = rospy.Subscriber('/scan', LaserScan, self.scan_callback)
        
        # --- Action Server ---
        self.feedback = NavegarParaFeedback()
        self.result = NavegarParaResult()
        self.server = actionlib.SimpleActionServer(
            'navegar_para', 
            NavegarParaAction, 
            execute_cb=self.execute_cb, 
            auto_start=False
        )
        
        rospy.loginfo("Aguardando odometria de /RosAria/pose...")
        while not self.odom_ready and not rospy.is_shutdown():
            self.rate.sleep()

        self.server.start()
        rospy.loginfo("Servidor pronto para receber metas.")

    def odom_callback(self, msg):
        self.latest_odom = msg
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        
        orientation_q = msg.pose.pose.orientation
        orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        (roll, pitch, yaw) = euler_from_quaternion(orientation_list)
        self.current_yaw = yaw
        
        if not self.odom_ready:
            self.odom_ready = True
            rospy.loginfo("Odometria recebida.")

    def scan_callback(self, msg):
        self.latest_scan = msg
    
    def change_state(self, new_state):
        if new_state in self.states and self.state != new_state:
            rospy.loginfo("==========================================================")
            rospy.loginfo("Mudando de estado: {} -> {}".format(self.state, new_state))
            rospy.loginfo("==========================================================")
            self.state = new_state
            
            # Reseta variaveis de estado especificas
            if new_state == 'MAPEANDO_AMBIENTE':
                self.map_start_yaw = None
                self.has_completed_half_turn = False
                self.best_dist_so_far = 0.0
            
            if new_state == 'RECUPERANDO':
                self.recovery_start_position = None
            
            if new_state == 'AVANCANDO_FUGA': # <-- NOVO
                self.escape_start_position = None
            
    # --- O CORAÇÃO DO SERVIDOR DE AÇÃO ---
    def execute_cb(self, goal):
        meta_x = goal.meta.x
        meta_y = goal.meta.y
        
        rospy.loginfo("==============================================")
        rospy.loginfo("NOVA META RECEBIDA: (x=%.2f, y=%.2f)", meta_x, meta_y)
        rospy.loginfo("==============================================")
        
        sucesso = False
        self.goal_reached = False
        self.change_state('NAVEGANDO') # Começa a navegar

        # Loop principal de controle
        while not rospy.is_shutdown() and not self.goal_reached:
            
            if self.server.is_preempt_requested():
                rospy.loginfo("Meta cancelada pelo cliente.")
                self.stop_robot()
                self.server.set_preempted()
                self.change_state('AGUARDANDO_META')
                return

            if self.latest_scan is None or self.latest_odom is None:
                rospy.logwarn("Aguardando /scan e /odom...")
                self.rate.sleep()
                continue
                
            # --- EXECUCAO DA MAQUINA DE ESTADOS ---
            
            if self.state == 'NAVEGANDO':
                self.handle_navegando(meta_x, meta_y)
            
            elif self.state == 'RECUPERANDO':
                self.handle_recuperando()
            
            elif self.state == 'MAPEANDO_AMBIENTE':
                self.handle_mapeando_ambiente()
            
            elif self.state == 'ALINHANDO_ROTA':
                self.handle_alinhando_rota()
            
            elif self.state == 'AVANCANDO_FUGA': # <-- NOVO
                self.handle_avancando_fuga()
            
            # Publica feedback
            self.feedback.pose_atual.x = self.current_x
            self.feedback.pose_atual.y = self.current_y
            self.feedback.pose_atual.theta = self.current_yaw
            self.server.publish_feedback(self.feedback)
                
            self.rate.sleep()
        
        # --- Finalizacao ---
        self.stop_robot()
        
        if self.goal_reached:
            self.result.sucesso = True
            self.server.set_succeeded(self.result)
        
        self.change_state('AGUARDANDO_META')
        rospy.loginfo("Aguardando novas metas.")

    # --- ESTADO 1: NAVEGANDO (FUSÃO FASE 2 + TRAB 1) ---
    def handle_navegando(self, meta_x, meta_y):
        min_dist_frontal = self.check_frontal_obstacle()
        
        if min_dist_frontal <= self.critical_distance:
            rospy.logwarn("OBSTACULO CRITICO! Dist: %.2f", min_dist_frontal)
            self.stop_robot()
            self.change_state('RECUPERANDO')
            return
        elif min_dist_frontal <= self.alert_distance:
            rospy.logwarn("OBSTACULO PROXIMO! Dist: %.2f", min_dist_frontal)
            self.stop_robot()
            self.change_state('MAPEANDO_AMBIENTE')
            return
        
        # Se tudo estiver livre, executa o P-Control
        dx = meta_x - self.current_x
        dy = meta_y - self.current_y
        distancia_para_meta = math.sqrt(dx*dx + dy*dy)
        
        if distancia_para_meta < self.GOAL_TOLERANCE_DIST:
            rospy.loginfo("Meta atingida com sucesso!")
            self.goal_reached = True
            return

        angulo_para_meta = math.atan2(dy, dx)
        erro_angular = self.normalize_angle(angulo_para_meta - self.current_yaw)
        
        twist_msg = Twist()
        twist_msg.angular.z = self.KP_ANGULAR * erro_angular
        twist_msg.angular.z = max(min(twist_msg.angular.z, self.MAX_ANGULAR_SPEED), -self.MAX_ANGULAR_SPEED)

        if abs(erro_angular) < self.ALIGNMENT_TOLERANCE:
            twist_msg.linear.x = self.KP_LINEAR * distancia_para_meta
            twist_msg.linear.x = max(min(twist_msg.linear.x, self.MAX_LINEAR_SPEED), 0)
        else:
            twist_msg.linear.x = 0.0
            
        self.cmd_vel_pub.publish(twist_msg)
        
    # --- ESTADO 2: RECUPERANDO (CÓDIGO DO TRABALHO 1) ---
    def handle_recuperando(self):
        if self.recovery_start_position is None:
            self.recovery_start_position = self.latest_odom.pose.pose.position
            rospy.loginfo("Iniciando recuperação (marcha a ré)...")

        current_pos = self.latest_odom.pose.pose.position
        dist_traveled = math.sqrt(
            (current_pos.x - self.recovery_start_position.x)**2 +
            (current_pos.y - self.recovery_start_position.y)**2
        )

        if dist_traveled < self.recovery_distance:
            twist_msg = Twist()
            twist_msg.linear.x = -self.backward_speed
            self.cmd_vel_pub.publish(twist_msg)
        else:
            rospy.loginfo("Recuperação concluída.")
            self.stop_robot()
            self.change_state('MAPEANDO_AMBIENTE')

    # --- ESTADO 3: MAPEANDO (CÓDIGO DO TRABALHO 1) ---
    def handle_mapeando_ambiente(self):
        if self.map_start_yaw is None:
            self.map_start_yaw = self.current_yaw
            self.best_yaw_so_far = self.current_yaw
            rospy.loginfo("Iniciando mapeamento do ambiente (giro 360)...")

        twist_msg = Twist()
        twist_msg.angular.z = self.mapping_rotation_speed
        self.cmd_vel_pub.publish(twist_msg)
        
        relative_angle, current_best_dist = self.find_best_escape_route(self.latest_scan)

        if current_best_dist > self.best_dist_so_far:
            self.best_dist_so_far = current_best_dist
            self.best_yaw_so_far = self.normalize_angle(self.current_yaw + relative_angle)
            
        angle_diff = self.normalize_angle(self.current_yaw - self.map_start_yaw)
        
        if not self.has_completed_half_turn and abs(angle_diff) > (math.pi * 0.9):
            self.has_completed_half_turn = True
            rospy.loginfo("--- Mapeamento passou da metade do giro ---")

        if self.has_completed_half_turn and abs(angle_diff) < self.rotation_tolerance:
            self.stop_robot()
            self.target_yaw = self.best_yaw_so_far
            rospy.loginfo("Mapeamento completo. Rota final escolhida: Angulo {:.0f} com {:.2f}m".format(
                math.degrees(self.target_yaw), self.best_dist_so_far))
            self.change_state('ALINHANDO_ROTA')

    # --- ESTADO 4: ALINHANDO (CÓDIGO DO TRABALHO 1) ---
    def handle_alinhando_rota(self):
        angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)

        if abs(angle_diff) < self.rotation_tolerance:
            rospy.loginfo("Alinhamento concluído.")
            self.stop_robot()
            self.change_state('AVANCANDO_FUGA') # <-- MUDANÇA IMPORTANTE
        else:
            twist_msg = Twist()
            twist_msg.angular.z = self.rotation_speed if angle_diff > 0 else -self.rotation_speed
            self.cmd_vel_pub.publish(twist_msg)

    # --- ESTADO 5: AVANCANDO FUGA (NOVO ESTADO) ---
    def handle_avancando_fuga(self):
        """
        NOVO ESTADO: Anda para frente na direcao da fuga por uma
        distancia fixa para limpar a area do obstaculo.
        """
        # Na primeira vez que entra no estado, guarda a posicao inicial
        if self.escape_start_position is None:
            self.escape_start_position = self.latest_odom.pose.pose.position
            rospy.loginfo("Iniciando avanço de fuga (%.2f m)...", self.escape_distance)

        current_pos = self.latest_odom.pose.pose.position
        dist_traveled = math.sqrt(
            (current_pos.x - self.escape_start_position.x)**2 +
            (current_pos.y - self.escape_start_position.y)**2
        )

        # Se ainda nao andou o suficiente
        if dist_traveled < self.escape_distance:
            # Checagem de segurança: se um NOVO obstaculo critico aparecer
            min_dist_frontal = self.check_frontal_obstacle()
            if min_dist_frontal <= self.critical_distance:
                rospy.logwarn("Obstaculo critico encontrado DURANTE a fuga. Mapeando novamente.")
                self.stop_robot()
                self.change_state('MAPEANDO_AMBIENTE') # Volta a mapear
                return

            # Se estiver livre, anda para frente
            twist_msg = Twist()
            twist_msg.linear.x = self.escape_speed
            self.cmd_vel_pub.publish(twist_msg)
        
        # Se ja andou o suficiente
        else:
            rospy.loginfo("Avanço de fuga concluído.")
            self.stop_robot()
            self.change_state('NAVEGANDO') # Agora sim, volta ao P-controller

    # --- FUNÇÕES AUXILIARES (do Trab 1 e Fase 2) ---

    def find_best_escape_route(self, scan_data):
        if scan_data is None: return 0.0, 0.0
        ranges = np.array(scan_data.ranges)
        
        max_range_finite = 10.0
        ranges[np.isinf(ranges)] = max_range_finite
        ranges[np.isnan(ranges)] = 0.0
        
        window_size = 5
        smoothed_ranges = np.convolve(ranges, np.ones(window_size)/window_size, 'same')
        
        best_index = np.argmax(smoothed_ranges)
        best_angle = scan_data.angle_min + best_index * scan_data.angle_increment
        best_distance = smoothed_ranges[best_index]
        
        return best_angle, best_distance

    def check_frontal_obstacle(self):
        if self.latest_scan is None: return float('inf')
        msg = self.latest_scan
        cone_angle_rad = math.radians(self.frontal_cone_angle_deg)
        
        try:
            angle_min_rad = 0.0 - (cone_angle_rad / 2.0)
            angle_max_rad = 0.0 + (cone_angle_rad / 2.0)
            
            idx_min = int(round((angle_min_rad - msg.angle_min) / msg.angle_increment))
            idx_max = int(round((angle_max_rad - msg.angle_min) / msg.angle_increment))
            
            idx_min = max(0, idx_min)
            idx_max = min(len(msg.ranges) - 1, idx_max)
            
            frontal_ranges = [r for r in msg.ranges[idx_min:idx_max] if not math.isinf(r) and not math.isnan(r) and r > 0.0]
            
            return min(frontal_ranges) if frontal_ranges else float('inf')
            
        except Exception as e:
            rospy.logwarn("Erro em check_frontal_obstacle: %s", str(e))
            return float('inf')

    def stop_robot(self):
        self.cmd_vel_pub.publish(Twist())

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))
        
    def shutdown_hook(self):
        rospy.loginfo("Recebido sinal de desligamento. Parando o robo...")
        self.stop_robot()


if __name__ == '__main__':
    try:
        NavigationServer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
