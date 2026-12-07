#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import rospkg
import cv2
import numpy as np
import yaml
import os

from geometry_msgs.msg import PointStamped


# Inicializacao
rospy.init_node('calibra_homografia')

# Variaveis para armazenar as ultimas mensagens
pixel_camera1 = None
pixel_camera2 = None
posicao_real = None

# Listas dos pontos coletados
pontos_camera1 = []
pontos_camera2 = []
pontos_mundo = []


# Callback da camera 1
def callback_camera1(msg):
    global pixel_camera1
    pixel_camera1 = msg


# Callback da camera 2
def callback_camera2(msg):
    global pixel_camera2
    pixel_camera2 = msg


# Callback da posicao real
def callback_posicao(msg):
    global posicao_real
    posicao_real = msg


# Assinantes
rospy.Subscriber(
    '/camera1/centro_esfera_pixel',
    PointStamped,
    callback_camera1
)

rospy.Subscriber(
    '/camera2/centro_esfera_pixel',
    PointStamped,
    callback_camera2
)

rospy.Subscriber(
    '/posicao_esfera',
    PointStamped,
    callback_posicao
)


def mensagem_atual(msg):
    if msg is None:
        return False

    idade = (rospy.Time.now() - msg.header.stamp).to_sec()

    return 0 <= idade <= 1.5


def calcular_homografia(pixels, mundo, nome_camera):

    origem = np.array(pixels, dtype=np.float32)
    destino = np.array(mundo, dtype=np.float32)

    H, mascara = cv2.findHomography(
        origem,
        destino,
        0
    )

    if H is None:
        raise ValueError(
            'Nao foi possivel calcular H da ' + nome_camera
        )

    # Calcula o erro de reprojecao
    pontos_estimados = cv2.perspectiveTransform(
        origem.reshape(-1, 1, 2),
        H
    )

    pontos_estimados = pontos_estimados.reshape(-1, 2)

    erros = np.linalg.norm(
        pontos_estimados - destino,
        axis=1
    )

    erro_medio = np.mean(erros)
    erro_rms = np.sqrt(np.mean(erros ** 2))

    print('\n' + nome_camera)
    print('Matriz H:')
    print(H)
    print('Erro medio: %.4f m' % erro_medio)
    print('Erro RMS: %.4f m' % erro_rms)

    return H.tolist()


# Caminho do arquivo YAML
rospack = rospkg.RosPack()
caminho_pacote = rospack.get_path('lar_gazebo')

caminho_config = os.path.join(
    caminho_pacote,
    'config',
    'homografia.yaml'
)


print('\n======================================')
print('       CALIBRACAO DE HOMOGRAFIA')
print('======================================')
print('Mova o Husky para um ponto da area.')
print('Espere o robo parar.')
print('Pressione ENTER para coletar o ponto.')
print('Digite q para finalizar a calibracao.')
print('======================================\n')


while not rospy.is_shutdown():

    comando = input('ENTER = coletar ponto | q = finalizar: ')

    if comando.lower() == 'q':
        break

    # Verifica se as tres mensagens estao atualizadas
    if not mensagem_atual(pixel_camera1):
        print('ERRO: imagem da camera 1 indisponivel ou desatualizada.')
        continue

    if not mensagem_atual(pixel_camera2):
        print('ERRO: imagem da camera 2 indisponivel ou desatualizada.')
        continue

    if not mensagem_atual(posicao_real):
        print('ERRO: posicao real indisponivel ou desatualizada.')
        continue

    # Captura os pontos
    p1 = [
        pixel_camera1.point.x,
        pixel_camera1.point.y
    ]

    p2 = [
        pixel_camera2.point.x,
        pixel_camera2.point.y
    ]

    mundo = [
        posicao_real.point.x,
        posicao_real.point.y
    ]

    # Evita coletar pontos praticamente iguais
    repetido = False

    for ponto in pontos_mundo:
        distancia = np.linalg.norm(
            np.array(mundo) - np.array(ponto)
        )

        if distancia < 0.10:
            repetido = True
            break

    if repetido:
        print('Ponto muito proximo de um ponto ja coletado.')
        continue

    pontos_camera1.append(p1)
    pontos_camera2.append(p2)
    pontos_mundo.append(mundo)

    print('\nPonto %d coletado:' % len(pontos_mundo))
    print('Camera 1: u=%.2f, v=%.2f' % tuple(p1))
    print('Camera 2: u=%.2f, v=%.2f' % tuple(p2))
    print('Mundo: X=%.3f, Y=%.3f' % tuple(mundo))
    print('')


# Verifica a quantidade de pontos
if len(pontos_mundo) < 4:

    print('\nCalibracao cancelada.')
    print('Sao necessarios pelo menos 4 pontos.')

else:

    try:

        # Calcula as duas homografias
        H1 = calcular_homografia(
            pontos_camera1,
            pontos_mundo,
            'CAMERA 1'
        )

        H2 = calcular_homografia(
            pontos_camera2,
            pontos_mundo,
            'CAMERA 2'
        )

        # Monta os dados para salvar
        dados = {
            'camera1': {
                'H': H1
            },
            'camera2': {
                'H': H2
            },
            'quantidade_pontos': len(pontos_mundo)
        }

        # Salva no YAML
        with open(caminho_config, 'w') as arquivo:
            yaml.safe_dump(
                dados,
                arquivo,
                default_flow_style=None,
                sort_keys=False
            )

        print('\n======================================')
        print('CALIBRACAO CONCLUIDA!')
        print('Arquivo salvo em:')
        print(caminho_config)
        print('======================================')

    except Exception as erro:

        print('\nERRO NA CALIBRACAO:')
        print(str(erro))


rospy.signal_shutdown('Calibracao finalizada')
