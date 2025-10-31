#!/usr/bin/env python
# -*- coding: utf-8 -*-
import rospy
import actionlib
import math
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

# Importa a definição da Action (gerada pelo catkin_make)
from pioneer_actions.msg import MoveRelativeAction, MoveRelativeFeedback, MoveRelativeResult

class MoveRelativeServer:
    def __init__(self):
        rospy.init_node('move_relative_action_server')

        # --- Constantes de Controle ---
        # Velocidades que o robô usará. Ajuste conforme necessário.
        self.LINEAR_SPEED = 0.2  # m/s
        self.ANGULAR_SPEED = 0.5 # rad/s
        
        # Tolerâncias: quão perto precisamos chegar do objetivo
        self.LINEAR_TOLERANCE = 0.01  # 1 cm
        self.ANGULAR_TOLERANCE = 0.01 # radianos (~0.5 graus)
        
        # Frequência de controle (Hz)
        self.rate = rospy.Rate(50)

        # --- Variáveis de Estado da Odometria ---
        self.current_pose = None
        self.initial_pose = None
        self.initial_yaw = 0.0
        self.current_yaw = 0.0

        # --- ROS Publishers & Subscribers ---
        # Publicador para enviar comandos de velocidade ao robô
        self.cmd_vel_pub = rospy.Publisher('/RosAria/cmd_vel', Twist, queue_size=1)
        # Assinante para receber dados de odometria
        self.odom_sub = rospy.Subscriber('/RosAria/pose', Odometry, self.odom_callback)

        # --- Action Server ---
        # Mensagens de feedback e resultado
        self.feedback = MoveRelativeFeedback()
        self.result = MoveRelativeResult()

        # Inicializa o SimpleActionServer
        # O nome 'move_relative' é como o cliente encontrará este servidor
        self.server = actionlib.SimpleActionServer(
            'move_relative', 
            MoveRelativeAction, 
            execute_cb=self.execute_cb, 
            auto_start=False
        )
        
        # Espera a odometria estar disponível
        rospy.loginfo("Aguardando primeira mensagem de odometria...")
        while self.current_pose is None:
            self.rate.sleep()

        # Inicia o servidor
        self.server.start()
        rospy.loginfo("Servidor de Ação 'move_relative' iniciado.")

    def odom_callback(self, msg):
        """Callback para atualizar a posição e orientação (yaw) atual do robô."""
        self.current_pose = msg.pose.pose
        
        # Extrai o 'yaw' (rotação em Z) do quaternion
        orientation_q = self.current_pose.orientation
        orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        (roll, pitch, yaw) = euler_from_quaternion(orientation_list)
        self.current_yaw = yaw

    def execute_cb(self, goal):
        """Função principal executada quando um novo goal é recebido."""
        
        rospy.loginfo("Novo Goal Recebido: Linear=%.2f m, Angular=%.2f rad", 
                      goal.linear_distance_x, goal.angular_distance_z)

        # Armazena a pose inicial no momento em que o goal foi recebido
        self.initial_pose = self.current_pose
        self.initial_yaw = self.current_yaw

        twist_msg = Twist()
        success = True
        
        # --- 1. Execução do Movimento Linear ---
        if goal.linear_distance_x != 0:
            target_distance = goal.linear_distance_x
            
            # Define a velocidade linear (positiva ou negativa)
            twist_msg.linear.x = self.LINEAR_SPEED if target_distance > 0 else -self.LINEAR_SPEED
            
            distancia_percorrida = 0.0
            
            # Loop de controle linear
            while abs(distancia_percorrida - target_distance) > self.LINEAR_TOLERANCE:
                # Verifica se o goal foi cancelado pelo cliente
                if self.server.is_preempt_requested():
                    rospy.loginfo("Goal cancelado (preempted) pelo cliente.")
                    self.server.set_preempted()
                    success = False
                    break # Sai do loop 'while'
                
                # Publica a velocidade
                self.cmd_vel_pub.publish(twist_msg)
                
                # Calcula a distância percorrida desde o início
                distancia_percorrida = self.calculate_distance(self.initial_pose, self.current_pose)
                
                # Publica o feedback
                self.feedback.linear_traveled_x = distancia_percorrida
                self.feedback.angular_traveled_z = 0.0
                self.server.publish_feedback(self.feedback)
                
                self.rate.sleep()
            
            # Para o robô
            twist_msg.linear.x = 0.0
            self.cmd_vel_pub.publish(twist_msg)
            
            # Atualiza o resultado
            self.result.final_linear_x = distancia_percorrida

        # --- 2. Execução do Movimento Angular ---
        if success and goal.angular_distance_z != 0:
            target_angle = goal.angular_distance_z
            
            # Define a velocidade angular (positiva ou negativa)
            twist_msg.angular.z = self.ANGULAR_SPEED if target_angle > 0 else -self.ANGULAR_SPEED
            
            angulo_percorrido = 0.0
            
            # Loop de controle angular
            while abs(angulo_percorrido - target_angle) > self.ANGULAR_TOLERANCE:
                # Verifica se o goal foi cancelado
                if self.server.is_preempt_requested():
                    rospy.loginfo("Goal cancelado (preempted) pelo cliente.")
                    self.server.set_preempted()
                    success = False
                    break # Sai do loop 'while'
                
                # Publica a velocidade
                self.cmd_vel_pub.publish(twist_msg)
                
                # Calcula o ângulo percorrido desde o início
                angulo_percorrido = self.normalize_angle(self.current_yaw - self.initial_yaw)
                
                # Publica o feedback
                self.feedback.linear_traveled_x = self.result.final_linear_x # Mantém o linear
                self.feedback.angular_traveled_z = angulo_percorrido
                self.server.publish_feedback(self.feedback)
                
                self.rate.sleep()

            # Para o robô
            twist_msg.angular.z = 0.0
            self.cmd_vel_pub.publish(twist_msg)
            
            # Atualiza o resultado
            self.result.final_angular_z = angulo_percorrido

        # --- 3. Finalização ---
        if success:
            self.result.success = True
            rospy.loginfo("Goal executado com sucesso.")
            self.server.set_succeeded(self.result)
        else:
            # Se foi cancelado, o resultado já foi enviado (set_preempted)
            # Se falhasse por outro motivo (ex: timeout), usaríamos self.server.set_aborted()
            pass
            
    # --- Funções Auxiliares ---

    def calculate_distance(self, pose1, pose2):
        """Calcula a distância euclidiana 2D entre duas poses."""
        dx = pose2.position.x - pose1.position.x
        dy = pose2.position.y - pose1.position.y
        return math.sqrt(dx*dx + dy*dy)

    def normalize_angle(self, angle):
        """Normaliza um ângulo para o intervalo [-pi, pi]."""
        return math.atan2(math.sin(angle), math.cos(angle))


if __name__ == '__main__':
    try:
        MoveRelativeServer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
