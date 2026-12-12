"""Analyse de chaque image juste après l'IA (une "probe" DeepStream).

DeepStream appelle `handle_metadata` pour chaque image, avec la liste des boîtes détectées
(les "métadonnées"). L'image elle-même reste dans la mémoire du GPU : Python ne reçoit que
quelques nombres, ce qui coûte moins d'1 ms par image.

Ici on : 1) lit les boîtes, 2) choisit la cible (target_selection.py),
3) envoie le résultat en UDP (udp_target_sender.py), 4) compte les stats (performance_stats.py).
"""

import argparse
import time

from performance_stats import ThroughputStats
from target_selection import Detection, TargetSelector
from udp_target_sender import UdpTargetSender


def create_frame_analyzer(options: argparse.Namespace):
    # Import ici car pyservicemaker n'existe que sur la Jetson
    from pyservicemaker import BatchMetadataOperator

    class FrameAnalyzer(BatchMetadataOperator):
        def __init__(self):
            super().__init__()
            self.selector = TargetSelector(keep_tracked_target=options.track)
            self.sender = UdpTargetSender(options.udp) if options.udp else None
            self.stats = ThroughputStats(options.stats_every)

        def handle_metadata(self, batch_meta):
            started_at = time.perf_counter()

            for frame_meta in batch_meta.frame_items:
                image_width = frame_meta.pipeline_width or options.width
                image_height = frame_meta.pipeline_height or options.height

                detections = [
                    Detection(
                        confidence=obj.confidence,
                        object_id=obj.object_id,
                        left=obj.rect_params.left,
                        top=obj.rect_params.top,
                        width=obj.rect_params.width,
                        height=obj.rect_params.height,
                    )
                    for obj in frame_meta.object_items
                ]

                target = self.selector.select(detections, image_width, image_height)

                if self.sender is not None:
                    self.sender.send(
                        frame_number=frame_meta.frame_number,
                        timestamp_ns=frame_meta.buffer_pts,
                        image_width=image_width,
                        image_height=image_height,
                        detection_count=len(detections),
                        target=target,
                    )
                self.stats.count_frame(len(detections))

            self.stats.add_processing_time((time.perf_counter() - started_at) * 1000.0)
            self.stats.print_if_window_is_complete()

    return FrameAnalyzer()
