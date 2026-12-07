#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import tf

from geometry_msgs.msg import PointStamped
from gazebo_msgs.srv import GetLinkState


rospy.init_node('publicador_posicao_esfera')

pub = rospy.Publisher(
    '/posicao_esfera',
    PointStamped,
    queue_size=10
)

listener = tf.TransformListener()

rospy.wait_for_service('/gazebo/get_link_state')

get_link_state = rospy.ServiceProxy(
    '/gazebo/get_link_state',
    GetLinkState
)

rate = rospy.Rate(10)

while not rospy.is_shutdown():

    try:
        resposta = get_link_state(
            'husky::base_link',
            'world'
        )

        if not resposta.success:
            rate.sleep()
            continue

        pose = resposta.link_state.pose

        trans, rot = listener.lookupTransform(
            'base_link',
            'marker_sphere_link',
            rospy.Time(0)
        )


        quaternion = [
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w
        ]

        matriz = tf.transformations.quaternion_matrix(quaternion)

        # Transforma a posição relativa da esfera para o mundo
        ponto = matriz.dot([trans[0], trans[1], trans[2], 1.0])

        # Soma a posição global do Husky
        msg = PointStamped()

        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = 'world'

        msg.point.x = pose.position.x + ponto[0]
        msg.point.y = pose.position.y + ponto[1]
        msg.point.z = pose.position.z + ponto[2]

        pub.publish(msg)

    except (rospy.ServiceException,
            tf.LookupException,
            tf.ConnectivityException,
            tf.ExtrapolationException) as erro:

        rospy.logwarn_throttle(2, str(erro))

    rate.sleep()
