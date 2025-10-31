#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import actionlib
import sys # <-- NOVO: Para sair em caso de erro
from geometry_msgs.msg import Pose2D

# Importa a Action e o Goal
from pioneer_actions.msg import NavegarParaAction, NavegarParaGoal

def run_goal_sender():
    rospy.init_node('goal_sender_client')

    # Conecta ao servidor 'navegar_para'
    client = actionlib.SimpleActionClient('navegar_para', NavegarParaAction)

    rospy.loginfo("Aguardando pelo servidor 'navegar_para'...")
    client.wait_for_server()
    rospy.loginfo("Servidor encontrado.")

    # --- NOVO: Lendo as metas do Parameter Server ---

    # O nome do parâmetro. O '~' significa que é um parâmetro privado
    # do nó, que será carregado pelo nosso arquivo .launch.
    param_name = '~metas_a_enviar'

    try:
        # Pega o parâmetro do ROS Parameter Server
        lista_de_metas = rospy.get_param(param_name)
    except KeyError:
        # Se o parâmetro não foi carregado, encerra o programa
        rospy.logerr("Parâmetro de metas '%s' não encontrado!", param_name)
        rospy.logerr("Execute usando o arquivo .launch para carregar as metas.")
        sys.exit(1) # Sai com código de erro

    if not lista_de_metas:
        rospy.logwarn("A lista de metas está vazia. Nada a fazer.")
        return

    rospy.loginfo("Carregada sequência de %d metas.", len(lista_de_metas))

    # --- NOVO: Loop que executa a sequência ---

    # Itera sobre cada meta lida do arquivo .yaml
    for i, meta in enumerate(lista_de_metas):
        # Verifica se o nó foi desligado (Ctrl+C)
        if rospy.is_shutdown():
            rospy.loginfo("Cliente desligado. Cancelando goals.")
            break

        # Pega os valores do dicionário YAML
        nome = meta.get('nome', 'Meta #%d' % (i+1))
        meta_x = meta.get('x', 0.0)
        meta_y = meta.get('y', 0.0)

        # Cria o Goal
        goal_pose = Pose2D()
        goal_pose.x = meta_x
        goal_pose.y = meta_y
        goal = NavegarParaGoal(meta=goal_pose)

        rospy.loginfo("==============================================")
        rospy.loginfo("Enviando %s: (x=%.2f, y=%.2f)", nome, meta_x, meta_y)
        rospy.loginfo("==============================================")

        # Envia a meta e define um callback de feedback (opcional)
        client.send_goal(goal)

        # Espera o resultado ANTES de enviar a proxima meta
        client.wait_for_result()

        resultado = client.get_result()
        rospy.loginfo("Resultado para %s: %s", nome, resultado)

        # Se uma meta falhar (ex: robô ficou preso), paramos a sequência
        if not resultado.sucesso:
            rospy.logerr("Meta '%s' falhou. Abortando sequência de metas.", nome)
            break 

        rospy.sleep(1.0) # Pausa de 1 segundo entre as metas

    rospy.loginfo("Sequência de metas concluída.")

if __name__ == '__main__':
    try:
        run_goal_sender()
    except rospy.ROSInterruptException:
        pass
