#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

rospy.init_node('threshold_camera2')

bridge = CvBridge()

# Assinatura da imagem original
topico_entrada = '/camera2/image_raw'

# Publicador da imagem binarizada
pub = rospy.Publisher(
    '/camera2/imagem_binaria',
    Image,
    queue_size=1
)

# Limites iniciais para a cor verde no HSV
limite_inferior = (100, 100, 50)
limite_superior = (130, 255, 255)


def processar_imagem(msg):

    try:
        # Recebe a imagem RGB
        imagem = bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='bgr8'
        )

        # Converte BGR para HSV
        hsv = cv2.cvtColor(
            imagem,
            cv2.COLOR_BGR2HSV
        )

        # Aplica o threshold para detectar verde
        mascara = cv2.inRange(
            hsv,
            limite_inferior,
            limite_superior
        )

        # Publica a imagem binarizada
        imagem_saida = bridge.cv2_to_imgmsg(
            mascara,
            encoding='mono8'
        )

        imagem_saida.header = msg.header

        pub.publish(imagem_saida)

    except Exception as erro:
        rospy.logerr('Erro no processamento: %s', erro)


rospy.Subscriber(
    topico_entrada,
    Image,
    processar_imagem,
    queue_size=1
)

rospy.loginfo('Processamento HSV da camera 2 iniciado.')

rospy.spin()
