# 🤖 Pacote de Navegação para Pioneer 3-DX (`pioneer_actions`)

Este pacote é um projeto de estudo para a disciplina de Robótica da Universidade Federal de Itajubá (UNIFEI). O objetivo é implementar um sistema de navegação autônoma por metas, também conhecido como "mini `move_base`", para um robô Pioneer 3-DX operando com ROS Hydro.

O sistema utiliza **ActionLib** para gerenciamento de metas, **Odometria** para controle de posição em malha fechada e **Fusão de Comportamentos** para combinar a navegação por metas com a evasão reativa de obstáculos.

**Plataforma de Teste:**
* **Robô:** Pioneer 3-DX
* **SO:** ROS Hydro
* **Drivers:** `rosaria` (para o robô) e `sicktoolbox_wrapper` (para o laser SICK).

---

## 🎯 Principais Funcionalidades

* **Servidor de Ação (Action Server):** Fornece uma Ação ROS (`NavegarPara.action`) que aceita metas de coordenadas absolutas `(x, y)`.
* **Navegação por Odometria:** Utiliza um **Controlador Proporcional (P-Control)** para calcular as velocidades linear e angular necessárias para levar o robô da sua pose atual até a meta desejada.
* **Fusão de Comportamentos:** O "cérebro" do robô é uma Máquina de Estados que arbitra entre dois comportamentos:
    1.  **Seguir a Meta (Baixa Prioridade):** O comportamento padrão, ativo quando o caminho está livre.
    2.  **Evasão de Obstáculos (Alta Prioridade):** Um conjunto de estados reativos (baseados no "Trabalho 1") que assume o controle quando um obstáculo é detectado.
* **Missão Configurável:** A sequência de metas `(x, y)` não é fixada no código, mas sim carregada de um arquivo `.yaml` no momento da inicialização.

---

## 🏗️ Arquitetura do Sistema

O sistema é orquestrado por um arquivo de lançamento (`.launch`) que inicia todos os nós necessários:

1.  **Drivers de Hardware:**
    * `rosaria`: Publica a odometria (`/RosAria/pose`) e escuta os comandos de velocidade (`/RosAria/cmd_vel`).
    * `sicktoolbox_wrapper`: Publica os dados do laser (`/scan`).
    * `tf`: Publica a transformação estática entre o robô e o laser.

2.  **Nó Servidor (`navigation_server.py`):**
    * O **"Cérebro"** do robô.
    * Hospeda o `SimpleActionServer` da ação `/navegar_para`.
    * Assina os tópicos `/RosAria/pose` e `/scan`.
    * Executa a Máquina de Estados que decide o que fazer.
    * Publica no tópico `/RosAria/cmd_vel`.

3.  **Nó Cliente (`goal_sender.py`):**
    * O **"Gerente da Missão"**.
    * Lê o arquivo `metas_navegacao.yaml` do Servidor de Parâmetros.
    * Envia as metas, uma por uma, para o `navigation_server` (como um `SimpleActionClient`).
    * Aguarda o resultado de cada meta antes de enviar a próxima.

## 🧠 Como Funciona: A Máquina de Estados de Fusão

A parte mais importante do projeto é a Máquina de Estados no `navigation_server.py`, que funde os comportamentos. O estado padrão é `NAVEGANDO`, que é interrompido por qualquer detecção de obstáculo.

O fluxo de evasão é o seguinte:

1.  **`NAVEGANDO`**
    * **O que faz?** Controla o robô em direção à meta `(x, y)` usando o P-Control.
    * **Monitora:** O laser frontal (`check_frontal_obstacle()`).
    * **Transição:**
        * Se `distância < 0.7m`: Muda para `MAPEANDO_AMBIENTE`.
        * Se `distância < 0.4m`: Muda para `RECUPERANDO`.
        * Se `distância_meta < 0.15m`: **Meta Atingida!**

2.  **`RECUPERANDO`**
    * **O que faz?** Dá marcha a ré (velocidade linear negativa) por uma distância fixa (`0.2m`) para se afastar de um obstáculo crítico.
    * **Transição:** Ao concluir, muda para `MAPEANDO_AMBIENTE`.

3.  **`MAPEANDO_AMBIENTE`**
    * **O que faz?** Gira 360° no local, analisando o laser para encontrar a direção com a maior distância livre (a melhor rota de fuga).
    * **Transição:** Ao concluir o giro, muda para `ALINHANDO_ROTA`.

4.  **`ALINHANDO_ROTA`**
    * **O que faz?** Gira o robô para que ele fique perfeitamente alinhado com a melhor rota de fuga encontrada no estado anterior.
    * **Transição:** Ao concluir o alinhamento, muda para `AVANCANDO_FUGA`.

5.  **`AVANCANDO_FUGA`** (O "Pulo do Gato")
    * **O que faz?** Força o robô a "se comprometer" com a fuga, andando para frente (ex: `1.0m`) na direção da rota de fuga. Isso o tira da zona de perigo imediata.
    * **Transição:** Ao concluir a distância, muda de volta para `NAVEGANDO`.

Quando o estado retorna para `NAVEGANDO`, o P-Controller recalcula a rota para a **meta final original**, mas agora a partir de uma nova posição segura.

---

## 🚀 Como Usar

### Pré-requisitos

* ROS Hydro (ou compatível, com atenção às dependências).
* Pacote `rosaria` (para o Pioneer).
* Pacote `sicktoolbox_wrapper` (para o laser SICK).
* Python com a biblioteca `numpy`.

### Instalação

1.  Clone este repositório para dentro da pasta `src/` do seu Catkin Workspace:
```bash
cd ~/catkin_ws/src
git clone https://github.com/seu-usuario/seu-repositorio.git pioneer_actions
```

2.  Compile o workspace:
```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### Execução

O pacote é projetado para ser executado com um único arquivo de lançamento que inicia todos os drivers e nós de navegação.

```bash
roslaunch pioneer_actions iniciar_navegacao.launch
```

---

## ⚙️ Configurando a Missão

Para alterar a sequência de metas que o robô deve seguir, você **não precisa editar o código Python**. Basta editar o arquivo de configuração:

`config/metas_navegacao.yaml`

Adicione ou remova quantas metas quiser, seguindo o formato YAML:

```yaml
# Lista de metas (coordenadas absolutas em 'x' e 'y') 
# que o goal_sender vai enviar para o navigation_server.
metas_a_enviar:
  - {nome: 'Meta 1 (Leste)',  x: 2.0, y: 0.0}
  - {nome: 'Meta 2 (Nordeste)', x: 2.0, y: 2.0}
  - {nome: 'Meta 3 (Noroeste)', x: 0.0, y: 2.0}
  - {nome: 'Meta 4 (Origem)',  x: 0.0, y: 0.0}
  # Adicione novas metas aqui
  - {nome: 'Nova Meta', x: -1.0, y: 1.5}
```

Aprensentação
--------------
Existe um documento de apresentação desse trabalho que está na pasta docs, para acesso rápido [clique aqui](./docs/Apresentacao_Robótica_Avançada.pdf).

Videos
--------------
No link a seguir do drive tem os videos de funcionamento do projeto
[https://drive.google.com/drive/folders/1qHKAQpzJPDvD7S-i59aWfuAFcNK8DGtT?usp=sharing](https://drive.google.com/drive/folders/1qHKAQpzJPDvD7S-i59aWfuAFcNK8DGtT?usp=sharing)


Contribuidores
--------------
- Henrique Xavier Vincetini
- João Vitor Barbosa Pinheiro
- Julia Da Cruz Viana

Professor responsável
---------------------
- Guilherme de Souza Bastos
