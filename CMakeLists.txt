cmake_minimum_required(VERSION 2.8.3)
project(pioneer_actions)

## --- 1. Encontrar Pacotes (find_package) ---
# Encontra o catkin e os componentes ROS necessários (Python, actionlib)
find_package(catkin REQUIRED COMPONENTS
  rospy
  actionlib
  actionlib_msgs
  geometry_msgs
)

## --- 2. Gerar as Actions (add_action_files / generate_messages) ---
# Esta seção DEVE VIR ANTES de catkin_package()

# Declara quais arquivos .action precisam ser processados
add_action_files(
  FILES
  MoveRelative.action
  NavegarPara.action   # A NOVA ACTION
)

# Gera o código-fonte (Python/C++) a partir dos arquivos .action
generate_messages(
  DEPENDENCIES
  actionlib_msgs
  geometry_msgs
)

## --- 3. Configuração do Pacote (catkin_package) ---
# Este é o comando principal que configura seu pacote.
# Ele informa ao ROS quais dependências são necessárias para
# compilar (CATKIN_DEPENDS) e rodar (depende do package.xml).
#
# ESTE COMANDO DEVE VIR DEPOIS de generate_messages()
catkin_package(
  CATKIN_DEPENDS rospy actionlib actionlib_msgs geometry_msgs
  # Não é um pacote C++, então não precisamos de LIBRARIES ou INCLUDE_DIRS
)

## --- 4. Instalar Scripts Python (catkin_install_python) ---
# Este comando é essencial para pacotes Python.
# Ele pega seus scripts da pasta 'scripts/' e os torna
# "executáveis" para o ROS, permitindo que você use 'rosrun'.
catkin_install_python(PROGRAMS
  scripts/move_relative_server.py
  scripts/move_pioneer_client.py
  scripts/navigation_server.py   # ADICIONE ESTA LINHA
  scripts/goal_sender.py         # ADICIONE ESTA LINHA
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
