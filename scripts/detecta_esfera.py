#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped


rospy.init_node('detecta_esfera')

bridge = CvBridge()


# Publicadores das coordenadas em pixels
pub_camera1 = rospy.Publisher(
    '/camera1/centro_esfera_pixel',
    PointStamped,
    queue_size=10
)

pub_camera2 = rospy.Publisher(
    '/camera2/centro_esfera_pixel',
    PointStamped,
    queue_size=10
)


def detectar_centro(msg, publicador, nome_camera):

    try:
        imagem = bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='mono8'
        )

        # Encontra os contornos da regiao branca
        resultado = cv2.findContours(
            imagem,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        contornos = resultado[-2]

        # Diagnostico: quantidade de pixels brancos
       # pixels_brancos = cv2.countNonZero(imagem)

        #rospy.loginfo_throttle(
         #   2,
          #  '%s: pixels brancos = %d, contornos = %d' %
           # (nome_camera, pixels_brancos, len(contornos))
        #)

        if not contornos:
            return

        # Seleciona o maior contorno
        maior_contorno = max(
            contornos,
            key=cv2.contourArea
        )

        area = cv2.contourArea(maior_contorno)

        # Diagnostico: area do maior contorno
        #rospy.loginfo_throttle(
         #   2,
          #  '%s: area do maior contorno = %.1f pixels' %
           # (nome_camera, area)
        #)

        # Ignora regioes muito pequenas
        if area < 5:
            return

        # Calcula o centroide
        momentos = cv2.moments(maior_contorno)

        if momentos['m00'] == 0:
            return

        u = momentos['m10'] / momentos['m00']
        v = momentos['m01'] / momentos['m00']

        # Monta a mensagem
        ponto = PointStamped()

        ponto.header.stamp = msg.header.stamp
        ponto.header.frame_id = nome_camera

        ponto.point.x = u
        ponto.point.y = v
        ponto.point.z = 0.0

        publicador.publish(ponto)

    except Exception as erro:
        rospy.logerr_throttle(
            2,
            'Erro na %s: %s' % (nome_camera, erro)
        )


# Assinantes das imagens binarizadas
rospy.Subscriber(
    '/camera1/imagem_binaria',
    Image,
    lambda msg: detectar_centro(
        msg, pub_camera1, 'camera1_pixels'
    ),
    queue_size=1
)

rospy.Subscriber(
    '/camera2/imagem_binaria',
    Image,
    lambda msg: detectar_centro(
        msg, pub_camera2, 'camera2_pixels'
    ),
    queue_size=1
)


rospy.loginfo('Deteccao da esfera iniciada.')

rospy.spin()
