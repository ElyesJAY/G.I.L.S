"""Construction du pipeline vidéo DeepStream, étape par étape.

Le chemin d'une image :

  caméra USB (JPEG)
    -> décodeur matériel (NVDEC)          image JPEG -> pixels, dans la mémoire du GPU
    -> conversion de format               -> NV12
    -> nvstreammux                        met l'image dans un "lot" (ici de 1 image)
    -> nvinfer  (TensorRT + YOLO11n)      l'IA: détecte les drones
    -> [nvtracker]                        optionnel: donne un identifiant stable à chaque drone
    -> analyse Python (frame_analyzer.py) choisit la cible, envoie le résultat
    -> sortie: image annotée (JPEG) pour l'interface web, OU rien (mode sans écran)

Chaque fonction `add_...` ajoute un morceau et retourne le nom du dernier élément ajouté,
pour que le morceau suivant s'y connecte.
"""

import argparse
from pathlib import Path

from command_line_options import split_host_and_port
from frame_analyzer import create_frame_analyzer
from inference_config import write_nvinfer_config
from settings import TRACKER_CONFIG, TRACKER_LIB

# Valeur de la propriété "leaky" d'une file d'attente: 2 = jeter les vieilles images au lieu de bloquer
DROP_OLD_FRAMES = 2


def add_camera_source(pipeline, options: argparse.Namespace) -> list[str]:
    """Caméra USB qui envoie des images JPEG compressées (peu de données sur le bus USB)."""
    pipeline.add("v4l2src", "camera", {"device": options.device})
    pipeline.add(
        "capsfilter",
        "camera_format",
        {"caps": f"image/jpeg,width={options.width},height={options.height},framerate={options.fps}/1"},
    )
    return ["camera", "camera_format"]


def add_jpeg_decoder(pipeline, options: argparse.Namespace) -> list[str]:
    """Décode le JPEG. Avec les décodeurs matériels, l'image ne passe jamais par le processeur."""
    if options.decoder == "nvv4l2":
        pipeline.add("nvv4l2decoder", "jpeg_decoder", {"mjpeg": True})
        chain = ["jpeg_decoder"]
    elif options.decoder == "nvjpeg":
        pipeline.add("nvjpegdec", "jpeg_decoder")
        chain = ["jpeg_decoder"]
    else:  # décodage sur le processeur (secours)
        pipeline.add("jpegdec", "jpeg_decoder")
        pipeline.add("videoconvert", "cpu_to_standard_format")
        chain = ["jpeg_decoder", "cpu_to_standard_format"]

    pipeline.add("nvvideoconvert", "to_gpu_format")
    pipeline.add("capsfilter", "gpu_format", {"caps": "video/x-raw(memory:NVMM),format=NV12"})
    return chain + ["to_gpu_format", "gpu_format"]


def size_for_file_playback(width: int, height: int, long_side: int = 960) -> tuple[int, int]:
    """Réduit une vidéo verticale pour que le dessin des boîtes tienne dans 60 images/s."""
    if max(width, height) <= long_side:
        return width, height
    scale = long_side / max(width, height)
    return max(2, int(width * scale) // 2 * 2), max(2, int(height * scale) // 2 * 2)


def add_stream_muxer(pipeline, options: argparse.Namespace, source_element: str = "gpu_format") -> None:
    """nvstreammux: regroupe les images en lots. Ici 1 seule source -> lots de 1 image."""
    from_file = bool(options.file)
    width, height = options.width, options.height
    if from_file:
        width, height = size_for_file_playback(width, height)
    pipeline.add(
        "nvstreammux",
        "batcher",
        {
            "batch-size": 1,
            "width": width,
            "height": height,
            "live-source": not from_file,
            "batched-push-timeout": 20000 if from_file else 2000,
        },
    )
    pipeline.link((source_element, "batcher"), ("", "sink_%u"))


def add_inference(pipeline, options: argparse.Namespace) -> str:
    """nvinfer: exécute le modèle YOLO11 avec TensorRT (FP16) sur le GPU."""
    config_path = write_nvinfer_config(options)
    pipeline.add("nvinfer", "detector", {"config-file-path": str(config_path)})
    pipeline.link("batcher", "detector")
    return "detector"


def add_tracker(pipeline, previous_element: str) -> str:
    """nvtracker (NvDCF): relie les détections d'une image à l'autre et leur donne un identifiant stable."""
    pipeline.add(
        "nvtracker",
        "tracker",
        {
            "ll-lib-file": str(TRACKER_LIB),
            "ll-config-file": str(TRACKER_CONFIG),
            "tracker-width": 640,
            "tracker-height": 384,
        },
    )
    pipeline.link(previous_element, "tracker")
    return "tracker"


def add_annotated_video_output(pipeline, previous_element: str, options: argparse.Namespace) -> str:
    """Dessine les boîtes sur l'image, la compresse en JPEG et l'envoie à l'interface web (ou en RTP).

    Cette branche commence par une file d'attente qui jette les vieilles images : si l'affichage
    est lent, l'IA n'est JAMAIS ralentie.
    """
    jpeg_encoder = "jpegenc" if options.sw_jpeg else "nvjpegenc"
    # Un fichier se joue à l'heure de ses images. Jeter des images puis attendre la suivante
    # fait figer l'affichage. On garde donc chaque image, et on ne jette que pour une caméra live.
    if options.file:
        pipeline.add("queue", "drop_old_frames_queue", {"max-size-buffers": 2, "max-size-bytes": 0, "max-size-time": 0})
    else:
        pipeline.add("queue", "drop_old_frames_queue", {"leaky": DROP_OLD_FRAMES, "max-size-buffers": 1})
    # nvdsosd (qui dessine les boîtes) n'accepte que du RGBA
    pipeline.add("nvvideoconvert", "to_rgba")
    pipeline.add("capsfilter", "rgba_format", {"caps": "video/x-raw(memory:NVMM),format=RGBA"})
    pipeline.add("nvdsosd", "box_drawer")
    pipeline.add("nvvideoconvert", "to_small_i420")
    pipeline.add(
        "capsfilter",
        "preview_format",
        {"caps": f"video/x-raw,format=I420,width={options.preview_width},height={options.preview_height}"},
    )
    pipeline.add(jpeg_encoder, "jpeg_encoder", {"quality": 60 if options.file else 80})

    drawing_chain = ["drop_old_frames_queue", "to_rgba", "rgba_format", "box_drawer",
                     "to_small_i420", "preview_format", "jpeg_encoder"]  # fmt: skip

    if options.preview_tcp:
        # Images JPEG envoyées en local (127.0.0.1) à l'interface web, qui les affiche dans le navigateur
        pipeline.add(
            "tcpserversink",
            "output",
            {"host": "127.0.0.1", "port": options.preview_tcp, "sync": bool(options.file), "async": False},
        )
        pipeline.link(previous_element, *drawing_chain, "output")
    else:
        host, port = split_host_and_port(options.preview)
        pipeline.add("rtpjpegpay", "rtp_packager")
        pipeline.add("udpsink", "output", {"host": host, "port": port, "sync": False, "async": False})
        pipeline.link(previous_element, *drawing_chain, "rtp_packager", "output")
    return "output"


def add_headless_output(pipeline, previous_element: str) -> str:
    """Pas d'image en sortie: on garde seulement les résultats. Le plus rapide possible."""
    pipeline.add("fakesink", "output", {"sync": False, "async": False, "enable-last-sample": False})
    pipeline.link(previous_element, "output")
    return "output"


def build_pipeline(options: argparse.Namespace):
    # Import ici car pyservicemaker n'existe que sur la Jetson
    from pyservicemaker import Pipeline, Probe

    pipeline = Pipeline("uav-detect")

    # 1) Entrée: fichier MP4 en boucle, ou caméra USB + décodage JPEG
    if options.file:
        pipeline.add(
            "nvurisrcbin",
            "file_source",
            {"uri": Path(options.file).resolve().as_uri(), "file-loop": True},
        )
        add_stream_muxer(pipeline, options, source_element="file_source")
    else:
        chain = add_camera_source(pipeline, options) + add_jpeg_decoder(pipeline, options)
        pipeline.link(*chain)
        add_stream_muxer(pipeline, options)
    last_element = add_inference(pipeline, options)
    if options.track:
        last_element = add_tracker(pipeline, last_element)

    # 3) Sortie
    if options.preview or options.preview_tcp:
        output_element = add_annotated_video_output(pipeline, last_element, options)
    else:
        output_element = add_headless_output(pipeline, last_element)

    # 4) Analyse Python de chaque image (accrochée juste après l'IA / le suivi)
    pipeline.attach(last_element, Probe("frame_analyzer", create_frame_analyzer(options)))
    if options.latency:
        pipeline.attach(output_element, "measure_latency_probe", "latency")

    return pipeline
