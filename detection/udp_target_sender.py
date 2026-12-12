"""Envoi du résultat de chaque image en UDP (un petit message JSON par image).

L'interface web utilise ce canal pour afficher la télémétrie. Un autre programme peut
aussi l'écouter : il reçoit en continu la position de la cible détectée.

Exemple de message :
  {"seq":1042,"pts_ns":34733000000,"t":1795217894.5,"w":1280,"h":720,"n":1,
   "target":{"id":null,"conf":0.87,"cx":640.0,"cy":360.0,"w":120.0,"h":80.0,"ex":0.0,"ey":0.0}}
"""

import json
import socket
import time
from typing import Optional

from command_line_options import split_host_and_port


class UdpTargetSender:
    def __init__(self, host_and_port: str):
        self.destination = split_host_and_port(host_and_port)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(
        self,
        frame_number: int,
        timestamp_ns: int,
        image_width: int,
        image_height: int,
        detection_count: int,
        target: Optional[dict],
    ) -> None:
        message = {
            "seq": frame_number,
            "pts_ns": timestamp_ns,
            "t": round(time.time(), 4),
            "w": image_width,
            "h": image_height,
            "n": detection_count,
            "target": target,
        }
        try:
            self.socket.sendto(json.dumps(message, separators=(",", ":")).encode(), self.destination)
        except OSError:
            pass  # personne n'écoute: ce n'est pas grave, on ne ralentit pas la détection
