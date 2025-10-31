#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import actionlib
import math
import sys # NOVO: Importado para sair em caso de erro

from pioneer_actions.msg import MoveRelativeAction, MoveRelativeGoal

def feedback_callback(feedback):
    """Callback opcional para imprimir o feedback do servidor."""
    # Vamos manter o feedback mais limpo, ou ele vai poluir o log
    # rospy.loginfo("Feedback recebido: Linear=%.2f m, Angular=%.2f rad",
    #               feedback.linear_traveled_x,
    #               feedback.angular_traveled_z)
    pass

def run_client():
    rospy.init_node('move_pioneer_client')

    client = actionlib.SimpleActionClient('move_relative', MoveRelativeAction)

    rospy.loginfo("Aguardando pelo servidor 'move_relative'...")
    client.wait_for_server()
    rospy.loginfo("Servidor encontrado.")

    # --- NOVO: Lendo a sequência do Parameter Server ---

    # O nome do parâmetro. O '~' significa que é um parâmetro privado
    # do nó, que será carregado pelo nosso arquivo .launch.
    param_name = '~sequencia_movimentos'

    try:
        # Pega o parâmetro do ROS Parameter Server
        sequencia = rospy.get_param(param_name)
    except KeyError:
        # Se o parâmetro não foi carregado, encerra o programa
        rospy.logerr("Parâmetro '%s' não encontrado no servidor!", param_name)
        rospy.logerr("Execute usando o arquivo .launch para carregar a sequencia.")
        sys.exit(1) # Sai com código de erro

    if not sequencia:
        rospy.logwarn("A sequência de movimentos está vazia. Nada a fazer.")
        return

    rospy.loginfo("Carregada sequência com %d movimentos.", len(sequencia))

    # --- MODIFICADO: Loop que executa a sequência ---

    # Itera sobre cada movimento lido do arquivo .yaml
    for i, movimento in enumerate(sequencia):
        # Verifica se o nó foi desligado (Ctrl+C)
        if rospy.is_shutdown():
            rospy.loginfo("Cliente desligado. Cancelando goals.")
            break

        # Pega os valores do dicionário YAML
        nome = movimento.get('nome', 'Movimento #%d' % (i+1))
        linear = movimento.get('linear', 0.0)
        angular = movimento.get('angular', 0.0)

        # Cria o Goal
        goal = MoveRelativeGoal()
        goal.linear_distance_x = linear
        goal.angular_distance_z = angular

        rospy.loginfo("--- Enviando Goal %d: %s (Linear: %.2f, Angular: %.2f) ---", 
                      i+1, nome, linear, angular)

        client.send_goal(goal, feedback_cb=feedback_callback)

        # Espera o resultado
        client.wait_for_result()

        resultado = client.get_result()
        rospy.loginfo("Resultado: %s", resultado)

        # Pausa rápida entre os movimentos
        rospy.sleep(0.5)

    rospy.loginfo("Sequência ponto a ponto concluída.")

if __name__ == '__main__':
    try:
        run_client()
    except rospy.ROSInterruptException:
        pass
