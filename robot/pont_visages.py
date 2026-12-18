"""Relais Thor -> Orin : positions des visages vus par la caméra du nez.

Le service g1_visage (Thor) publie déjà les visages au format ROS4HRI :
  /humans/faces/tracked (hri_msgs/IdsList), /humans/faces/<id>/roi (NormalizedRegionOfInterest2D, 0 à 1).
Le ROS 2 de la Thor reste sur la machine (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST) et l'Orin n'a pas
hri_msgs : ce relais lit ces topics et envoie 20 fois par seconde, en UDP vers l'Orin, la liste
[{"cx": centre x, "l": largeur}, ...] (valeurs normalisées 0 à 1, image non retournée).
Lecture seule : il ne touche ni à la caméra, ni au visage, ni au service g1_visage.

Lancement sur la Thor (même image que g1_visage) :
  docker run --rm --name borne2life_pont --network host --ipc host --user 1000:1000 \
    -v ~/borne2life_pont:/pont g1_ros_cameras python3 -u /pont/pont_visages.py
Arrêt : docker stop borne2life_pont
"""
import json
import os
import socket
import time

import rclpy
from hri_msgs.msg import NormalizedRegionOfInterest2D
from rclpy.node import Node
from rclpy.qos import QoSProfile

ORIN = (os.environ.get('PONT_ORIN', '192.168.123.164'), int(os.environ.get('PONT_PORT', '8771')))
PERIODE = 0.05
OUBLI = 0.5          # s sans nouvelle position = visage parti


def main():
    rclpy.init()
    node = Node('borne2life_pont')
    qos = QoSProfile(depth=1)
    visages, abonnements = {}, {}
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def recu(ident):
        def f(m):
            visages[ident] = (time.time(), (m.xmin + m.xmax) / 2, m.xmax - m.xmin)
        return f

    def chercher():
        for nom, _ in node.get_topic_names_and_types():
            if nom.startswith('/humans/faces/') and nom.endswith('/roi') and nom not in abonnements:
                ident = nom.split('/')[3]
                abonnements[nom] = node.create_subscription(NormalizedRegionOfInterest2D, nom, recu(ident), qos)

    node.create_timer(0.5, chercher)

    def envoyer():
        now = time.time()
        for i in [i for i, (t, _, _) in visages.items() if now - t > OUBLI]:
            visages.pop(i)
        msg = {'t': now, 'visages': [{'cx': cx, 'l': l} for _, cx, l in visages.values()]}
        sock.sendto(json.dumps(msg).encode(), ORIN)

    node.create_timer(PERIODE, envoyer)
    print('relais prêt : visages -> UDP', ORIN, flush=True)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
