# Modèles

Les poids ne sont **pas** dans ce dépôt.

Déposer ici, en local, avant de lancer la détection :

| Fichier | Rôle |
|---|---|
| `best.pt` | Modèle PyTorch entraîné (YOLO11n, classe UAV). Sert uniquement à l'export. |
| `best.onnx` | Même modèle, taille d'entrée fixe 640×640, batch 1. Produit par `scripts/export_model_to_onnx.sh`. |
| `best_b1_fp16.engine` | Moteur TensorRT FP16, compilé **sur la Jetson** par `scripts/build_tensorrt_engine.sh`. |
| `person_yolo11n.onnx` | Optionnel. YOLO11n COCO, préfixe `person_`, pour tester le suivi sur une personne. |

Un fichier `.engine` ne fonctionne que sur le GPU qui l'a compilé. Après un changement de JetPack ou de TensorRT, le reconstruire.

Ces fichiers sont ignorés par git (`*.pt`, `*.onnx`, `*.engine`).
