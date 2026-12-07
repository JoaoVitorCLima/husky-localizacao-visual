#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import rospkg
import yaml
import os
import cv2
import numpy as np

import message_filters

from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float32


# Inicializacao do no
rospy.init_node('estima_posicao_homografia')


# ==================================================
# 1. CARREGAMENTO DAS MATRIZES DE HOMOGRAFIA
# ==================================================

rospack = rospkg.RosPack()
caminho_pacote = rospack.get_path('lar_gazebo')

caminho_yaml = os.path.join(
    caminho_pacote,
    'config',
    'homografia.yaml'
)

with open(caminho_yaml, 'r') as arquivo:
    dados = yaml.safe_load(arquivo)

H1 = np.array(
    dados['camera1']['H'],
    dtype=np.float64
)

H2 = np.array(
    dados['camera2']['H'],
    dtype=np.float64
)

if H1.shape != (3, 3) or H2.shape != (3, 3):
    raise ValueError('As matrizes H1 e H2 devem ter dimensao 3x3.')

rospy.loginfo('Matrizes de homografia carregadas.')


# ==================================================
# 2. PUBLICADORES
# ==================================================

pub_posicao_camera1 = rospy.Publisher(
    '/camera1/posicao_estimada',
    PointStamped,
    queue_size=10
)

pub_posicao_camera2 = rospy.Publisher(
    '/camera2/posicao_estimada',
    PointStamped,
    queue_size=10
)

pub_erro_camera1 = rospy.Publisher(
    '/camera1/erro_posicao',
    Float32,
    queue_size=10
)

pub_erro_camera2 = rospy.Publisher(
    '/camera2/erro_posicao',
    Float32,
    queue_size=10
)


# ==================================================
# 3. FUNCAO DE APLICACAO DA HOMOGRAFIA
# ==================================================

def estimar_posicao(u, v, H):

    ponto_pixel = np.array(
        [[[u, v]]],
        dtype=np.float64
    )

    ponto_mundo = cv2.perspectiveTransform(
        ponto_pixel,
        H
    )

    X = float(ponto_mundo[0][0][0])
    Y = float(ponto_mundo[0][0][1])

    return X, Y


# ==================================================
# 4. CALLBACK PRINCIPAL
# ==================================================

def processar_dados(msg_camera1, msg_camera2, msg_real):

    try:

        # Coordenadas em pixels da camera 1
        u1 = msg_camera1.point.x
        v1 = msg_camera1.point.y

        # Coordenadas em pixels da camera 2
        u2 = msg_camera2.point.x
        v2 = msg_camera2.point.y

        # Posicao real do centro da esfera
        X_real = msg_real.point.x
        Y_real = msg_real.point.y

        # ------------------------------------------
        # Estimativa da camera 1
        # ------------------------------------------

        X1, Y1 = estimar_posicao(u1, v1, H1)

        erro1 = np.sqrt(
            (X1 - X_real) ** 2 +
            (Y1 - Y_real) ** 2
        )

        # ------------------------------------------
        # Estimativa da camera 2
        # ------------------------------------------

        X2, Y2 = estimar_posicao(u2, v2, H2)

        erro2 = np.sqrt(
            (X2 - X_real) ** 2 +
            (Y2 - Y_real) ** 2
        )

        # ------------------------------------------
        # Publicacao das posicoes estimadas
        # ------------------------------------------

        pos1 = PointStamped()
        pos1.header.stamp = msg_real.header.stamp
        pos1.header.frame_id = 'world'

        pos1.point.x = X1
        pos1.point.y = Y1
        pos1.point.z = 0.0

        pub_posicao_camera1.publish(pos1)

        pos2 = PointStamped()
        pos2.header.stamp = msg_real.header.stamp
        pos2.header.frame_id = 'world'

        pos2.point.x = X2
        pos2.point.y = Y2
        pos2.point.z = 0.0

        pub_posicao_camera2.publish(pos2)

        # ------------------------------------------
        # Publicacao dos erros
        # ------------------------------------------

        pub_erro_camera1.publish(
            Float32(data=erro1)
        )

        pub_erro_camera2.publish(
            Float32(data=erro2)
        )


        rospy.loginfo(
            '\n'
            '========== ESTIMACAO DE POSICAO ==========\n'
            'POSICAO REAL (GAZEBO):\n'
            'X = %.4f m | Y = %.4f m\n'
            '\n'
            'CAMERA 1:\n'
            'Pixels: u = %.2f | v = %.2f\n'
            'Estimativa: X = %.4f m | Y = %.4f m\n'
            'Erro: %.4f m (%.2f mm)\n'
            '\n'
            'CAMERA 2:\n'
            'Pixels: u = %.2f | v = %.2f\n'
            'Estimativa: X = %.4f m | Y = %.4f m\n'
            'Erro: %.4f m (%.2f mm)\n'
            '=========================================='
            %
            (
                X_real, Y_real,
                u1, v1, X1, Y1, erro1, erro1 * 1000,
                u2, v2, X2, Y2, erro2, erro2 * 1000
            )
        )

    except Exception as erro:

        rospy.logerr(
            'Erro no processamento da homografia: %s' % erro
        )


# ==================================================
# 5. SINCRONIZACAO DAS MENSAGENS
# ==================================================

sub_camera1 = message_filters.Subscriber(
    '/camera1/centro_esfera_pixel',
    PointStamped
)

sub_camera2 = message_filters.Subscriber(
    '/camera2/centro_esfera_pixel',
    PointStamped
)

sub_posicao_real = message_filters.Subscriber(
    '/posicao_esfera',
    PointStamped
)

sincronizador = message_filters.ApproximateTimeSynchronizer(
    [
        sub_camera1,
        sub_camera2,
        sub_posicao_real
    ],
    queue_size=30,
    slop=0.5
)

sincronizador.registerCallback(processar_dados)


rospy.loginfo('No de estimacao por homografia iniciado.')
rospy.loginfo('Aguardando dados sincronizados das duas cameras.')

rospy.spin()
