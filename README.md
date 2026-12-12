# Anti-UAV : détection de drones en temps réel sur Jetson

*English version: [README.en.md](README.en.md)*

Un système qui regarde une caméra USB, **détecte les drones** dans l'image en temps réel avec une IA (YOLO11),
**suit** la cible et affiche le tout dans une **interface web**. Tout tourne sur une **Jetson Orin Nano**.

## Contenu de ce dépôt

La **détection**, l'**interface web** et le **firmware de la tourelle** (ESP32).

**Inclus**

- `detection/` — caméra, YOLO11, suivi, envoi de la cible
- `web_ui/` — serveur et page (démarrage, vidéo, réglages, panneau tourelle)
- `Gilles/` — firmware ESP32 de la tourelle (moteurs, suivi automatique) et protocole série
- `scripts/` — export ONNX, décodeur C++, moteur TensorRT, démarrage Jetson
- `media/`, `reports/`, `research_notes/` — vidéos, comptes rendus et notes

**Absents, volontairement**

- les **poids** (`*.pt`, `*.onnx`, `*.engine`) : à poser dans `models/` sur la machine, voir [models/README.md](models/README.md)
- les **jeux d'images** annotées (`datasets/`)
- secrets, clés et fichiers `.env`

L'ESP32 se branche en USB sur la Jetson ; l'interface le trouve seule et pilote les moteurs depuis le panneau tourelle.

---

## Sommaire

1. [Résumé en 30 secondes](#1-résumé-en-30-secondes)
2. [Performances mesurées](#2-performances-mesurées)
3. [La stack technique](#3-la-stack-technique)
4. [Architecture globale](#4-architecture-globale)
5. [Le trajet d'une image, étape par étape](#5-le-trajet-dune-image-étape-par-étape)
6. [Le modèle d'IA](#6-le-modèle-dia)
7. [Le tracking (suivi de cible)](#7-le-tracking-suivi-de-cible)
8. [L'interface web](#8-linterface-web)
9. [Organisation du code](#9-organisation-du-code)
10. [Installation et lancement](#10-installation-et-lancement)
11. [Toutes les options](#11-toutes-les-options)
12. [Problèmes rencontrés et solutions](#12-problèmes-rencontrés-et-solutions)
13. [Limites connues et pistes](#13-limites-connues-et-pistes)

---

## 1. Résumé en 30 secondes

```
Caméra USB ──> Jetson (GPU) : décodage + IA YOLO11 + suivi ──> Interface web (navigateur)
                    │
                    └──> résultat par image : "où est le drone ?" (position, confiance, identifiant)
```

- **Entrée** : une caméra USB qui envoie du JPEG (Innomaker U20CAM 1080p ou Logitech C920, au choix).
- **Traitement** : tout se fait sur le **GPU** de la Jetson, l'image ne revient presque jamais au processeur.
- **Sortie** : la vidéo avec les boîtes dessinées, et pour chaque image la position de la cible
  (en pixels et par rapport au centre de l'image).
- **Pilotage** : une page web (démarrer, arrêter, choisir la caméra, régler le seuil de confiance...).

---

## 2. Performances mesurées

Mesures faites sur la Jetson Orin Nano 8 Go avec les vraies caméras.

| Mesure | Valeur | Comment c'est mesuré |
|---|---|---|
| Temps du modèle IA seul (TensorRT FP16, 640×640) | **≈ 5,05 ms** par image (≈ 200 images/s possibles) | `trtexec`, « GPU Compute Time » |
| Cadence de bout en bout, caméra 1920×1080 | **≈ 28 – 30 images/s** | statistiques affichées par la détection |
| Cadence de bout en bout, caméra 1280×720 | **≈ 29,5 – 30 images/s** | idem |
| Cadence avec suivi (tracker) activé, 1280×720 | **≈ 30 images/s** | idem |
| Coût du code Python par image | **≈ 0,4 – 0,8 ms** | « probe » dans les statistiques |

**Pourquoi 30 et pas plus ?** Les deux caméras (Innomaker et C920) n'offrent **pas plus de 30 images/s**,
dans aucun mode (vérifié avec `v4l2-ctl --list-formats-ext`). C'est la caméra qui limite, pas la Jetson :
le modèle pourrait traiter plus de 150 images/s. Pour dépasser 30 images/s il faut une autre caméra
(par exemple 720p à 60 images/s, ou une caméra « global shutter » à 120 images/s).

> Non mesuré pour l'instant : la **latence totale** (de la lumière qui touche la caméra jusqu'au résultat).
> DeepStream sait la mesurer : lancer `detection/run_detection.py --latency`.

---

## 3. La stack technique

### Matériel

| Élément | Rôle |
|---|---|
| **NVIDIA Jetson Orin Nano 8 Go** | Calcul : décodage vidéo, IA, suivi |
| **Caméras USB** Innomaker U20CAM-1080p et Logitech C920 | Source vidéo (MJPEG, 30 images/s max) |
| **Mac** | Développement, entraînement du modèle, export vers ONNX |

### Logiciel sur la Jetson

| Brique | Version | À quoi ça sert |
|---|---|---|
| **JetPack / L4T** | 7.2 / R39.2.1 | Système + pilotes NVIDIA |
| **CUDA** | 13.2 | Calcul sur GPU |
| **TensorRT** | 10.16 | Fait tourner le modèle d'IA le plus vite possible sur le GPU |
| **DeepStream** | 9.2 | Assemble le pipeline vidéo + IA sur le GPU (basé sur GStreamer) |
| **pyservicemaker** | fourni avec DeepStream 9.2 | API Python de DeepStream (remplace l'ancien `pyds`) |
| **GStreamer** | 1.x | Moteur de pipelines multimédia sur lequel DeepStream est construit |
| **Python** | 3.12 | Langage de tout le code (sauf le décodeur en C++) |
| **C++** (g++) | C++17 | Un petit décodeur de sortie du modèle (`yolo11_decoder.cpp`) |

### Modèle d'IA

| Élément | Détail |
|---|---|
| Réseau | **YOLO11n** (Ultralytics), la plus petite version : rapide, 1 seule classe « UAV » |
| Entraînement | Sur Mac (accélération Apple MPS), sur le jeu de données DUT-Anti-UAV + des jeux Roboflow en intérieur |
| Précision obtenue (meilleurs poids « intérieur ») | mAP50 = 0,865 ; mAP50-95 = 0,513 |
| Format de déploiement | ONNX (échange) puis moteur TensorRT FP16 |

### Interface web

| Élément | Détail |
|---|---|
| Serveur | Python, **bibliothèque standard uniquement** (aucun `pip install` : la Jetson n'a pas forcément Internet) |
| Page | HTML + CSS + JavaScript (modules ES), aucune librairie externe |
| Vidéo dans le navigateur | **MJPEG** (une suite d'images JPEG) |
| État en direct | **Server-Sent Events** (le serveur pousse l'état ~10 fois par seconde) |

---

## 4. Architecture globale

Il y a **deux programmes** qui travaillent ensemble sur la Jetson :

```
┌──────────────────────────────────────────────────────────────────────────────┐
│                               JETSON ORIN NANO                               │
│                                                                              │
│  ┌─────────────────────────────────┐        ┌─────────────────────────────┐  │
│  │ detection/run_detection.py      │        │ web_ui/run_web_ui.py        │  │
│  │ (le cerveau : vidéo + IA)       │        │ (le serveur web)            │  │
│  │                                 │  UDP   │                             │  │
│  │  Caméra → décodage → IA →       │───────>│  reçoit les résultats       │  │
│  │  suivi → analyse Python         │ :5005  │  (cible, fps, nb détections)│  │
│  │                │                │        │                             │  │
│  │                ▼                │  TCP   │                             │  │
│  │      images annotées (JPEG) ────│───────>│  reçoit les images          │  │
│  │                                 │ :5600  │                             │  │
│  └──────────────▲──────────────────┘        └──────┬───────────▲──────────┘  │
│                 │ lance / arrête                    │ HTTP :8000│             │
│                 └───────────────────────────────────┘           │             │
└─────────────────────────────────────────────────────────────────┼─────────────┘
                                                                  ▼
                                                    Navigateur (Mac, téléphone...)
                                                    http://<ip-jetson>:8000
```

- **`detection/`** fait tout le travail lourd. On peut le lancer seul, sans interface, depuis un terminal.
- **`web_ui/`** est un simple pilote : il lance `detection/run_detection.py` quand on clique sur *Start*,
  affiche la vidéo et les chiffres, et l'arrête quand on clique sur *Stop*.
- Les deux se parlent **uniquement en local** (`127.0.0.1`), par de petits messages UDP (résultats)
  et un flux TCP (images). Si l'interface plante, la détection n'est pas touchée, et inversement.

---

## 5. Le trajet d'une image, étape par étape

Le pipeline est construit dans `detection/pipeline_builder.py`. Voici ce qui arrive à **chaque image** :

```
 1. v4l2src            Caméra USB : envoie une image JPEG compressée
 2. capsfilter         Impose le format : JPEG, largeur × hauteur, images/s
 3. nvv4l2decoder      Décode le JPEG avec la puce matérielle NVDEC   (pas le processeur !)
 4. nvvideoconvert     Convertit les pixels au format NV12, en mémoire GPU
 5. nvstreammux        Place l'image dans un « lot » de 1 image
 6. nvinfer            L'IA : TensorRT FP16 + YOLO11n  → liste de boîtes
 7. nvtracker          (optionnel) Associe les boîtes d'une image à l'autre → identifiants
 8. Probe Python       Choisit la cible, envoie le résultat en UDP, compte les statistiques
 9. Sortie             Au choix :
                         • images annotées : file d'attente → dessin des boîtes (nvdsosd)
                           → JPEG (nvjpegenc) → TCP vers l'interface web
                         • ou rien (mode « sans écran », le plus rapide)
```

### Pourquoi ces choix (pour la vitesse et la faible latence)

| Choix | Raison |
|---|---|
| Caméra en **JPEG** (MJPEG) | Le bus USB 2.0 ne peut pas transporter du 1080p non compressé à 30 images/s. Le JPEG est beaucoup plus léger. |
| Décodage **matériel** (NVDEC) | Le processeur de la Jetson reste libre. Le décodage logiciel (`--decoder sw`) existe en secours mais est plus lent. |
| Image **toujours en mémoire GPU** | Évite des copies GPU ↔ processeur, très coûteuses. Python ne reçoit que la liste des boîtes (quelques nombres). |
| `nvstreammux` en lots de **1** + `live-source` | Une seule caméra : on n'attend jamais d'autres sources. |
| `batched-push-timeout` = 2 ms | Limite d'attente du lot, pour ne pas ajouter de délai. |
| **TensorRT FP16** | Plus rapide que FP32 sur ce GPU, pour une précision équivalente en pratique. |
| File d'attente **« leaky »** avant l'affichage | Si l'affichage est lent, les vieilles images sont **jetées** : l'IA n'est jamais ralentie. |
| Exposition automatique **verrouillée** | Sans ça, la caméra passe de 30 à 15 images/s quand il fait sombre (voir `camera_tuning.py`). |

### Le « letterbox » (redimensionnement pour l'IA)

Le modèle attend une image **640×640**. Une image 1920×1080 n'est pas carrée : on la réduit en gardant
ses proportions et on ajoute des bandes noires symétriques (`maintain-aspect-ratio=1`, `symmetric-padding=1`).
C'est exactement ce que fait Ultralytics à l'entraînement, ce qui évite de dégrader les résultats.

---

## 6. Le modèle d'IA

### De l'entraînement à la Jetson

```
Mac :     models/best.pt  ──(export_model_to_onnx.sh)──>  models/best.onnx
                                                              │  (copie sur la Jetson)
Jetson :                    (build_tensorrt_engine.sh)  <──────┘
                                    │
                                    ▼
                        models/best_b1_fp16.engine   ← utilisé par DeepStream
```

1. **`best.pt`** : le modèle entraîné (format PyTorch, ~5 Mo).
2. **`best.onnx`** : le même modèle dans un format d'échange universel (taille d'entrée fixe 640×640, batch 1).
3. **`best_b1_fp16.engine`** : le modèle **compilé pour ce GPU précis** par TensorRT, en FP16 (8,8 Mo).
   Il est spécifique à la Jetson (ne marche pas sur un autre GPU ni après une mise à jour de TensorRT).
   La compilation prend ~4 à 8 minutes, une seule fois.

Pourquoi ne pas construire l'engine sur le Mac ? Un engine TensorRT n'est valable que sur le matériel qui l'a créé.
Pourquoi ne pas exporter avec PyTorch sur la Jetson ? Cela obligerait à installer PyTorch avec CUDA : lourd et inutile.
`trtexec` (fourni avec JetPack) suffit.

### Le décodeur C++ (`detection/yolo11_decoder.cpp`)

DeepStream sait lancer le modèle mais **ne sait pas lire sa sortie**, qui est un tableau de nombres de forme
`[1, 5, 8400]` : pour chacune des 8400 « ancres » (positions possibles), 4 nombres de boîte
(`cx, cy, w, h`) + 1 score de confiance (une seule classe : drone).

Le décodeur C++ fait trois choses simples, pour chaque ancre :
1. lit le score ; s'il est **sous le seuil de confiance**, on l'ignore ;
2. convertit `(cx, cy, w, h)` (centre + taille) en `(gauche, haut, largeur, hauteur)` ;
3. borne la boîte à l'intérieur de l'image.

Il ne fait **pas** la fusion des doublons (NMS) : c'est `nvinfer` qui s'en charge (`cluster-mode=2`).
Il est écrit en C++ car DeepStream charge ce code directement dans son pipeline (un décodeur Python serait trop lent).
Ses résultats ont été comparés à ceux d'Ultralytics sur 6 images : les boîtes sont identiques.

### Les deux seuils réglables

| Réglage | Rôle | Effet |
|---|---|---|
| **Seuil de confiance** (`--conf`, défaut 0,35) | Score minimum pour garder une détection | Plus haut = moins de fausses alertes, mais on peut rater un drone lointain ou flou |
| **NMS IoU** (`--nms-iou`, défaut 0,45) | À partir de quel chevauchement deux boîtes sont considérées comme le même objet | Plus bas = fusionne plus agressivement |

---

## 7. Le tracking (suivi de cible)

Le tracking répond à la question : **« parmi tout ce qui est détecté, quelle est LA cible, et où est-elle ? »**
Il y a deux niveaux, dans deux fichiers différents.

### Niveau 1 : le choix de la cible (`detection/target_selection.py`)

À chaque image, l'IA renvoie une liste de boîtes. Le code en choisit **une seule** :

- **Sans suivi** : la détection avec la **confiance la plus élevée**.
- **Avec suivi** : on « verrouille » l'identifiant de la cible et on la garde **tant qu'elle est visible**,
  même si une autre détection devient plus confiante. Cela évite de sauter d'un objet à l'autre.
  Si la cible disparaît, on repasse sur la meilleure détection.

C'est de la logique pure (sans DeepStream), testée séparément sur le cas « meilleure confiance »,
le centrage exact, le cas « rien dans l'image » et le verrouillage / déverrouillage.

### Niveau 2 : le tracker DeepStream NvDCF (option `--track`, menu « Tracker » dans l'interface)

`nvtracker` (algorithme **NvDCF**) relie les boîtes **d'une image à la suivante** et donne à chaque objet un
**identifiant stable** (`id`). Sans lui, l'IA détecte image par image sans mémoire : un même drone n'a pas
d'identité d'une image à l'autre. Le tracker tourne sur le GPU : la cadence reste à ≈ 30 images/s en 1280×720
(mesuré), et il démarre aussi en 1920×1080.

> Le tracker nécessite la librairie système `libmosquitto1` (`sudo apt install libmosquitto1`).
> Le message « Failed to open PVA device node » est normal sur l'Orin Nano (pas de puce PVA) et sans conséquence.

### La position de la cible

Pour la cible choisie, on calcule (`compute_normalized_offset`) :

- sa position en **pixels** : centre de la boîte (`cx`, `cy`) et taille (`w`, `h`) ;
- son **écart normalisé au centre de l'image** : `ex` et `ey`, entre **−1 et +1**.

```
              ey = -1  (haut)
                 │
 ex = -1 ────────┼──────── ex = +1
 (gauche)        │         (droite)
              ey = +1  (bas)       0,0 = pile au centre de l'image
```

Exemple : `ex = 0,5` veut dire « la cible est à mi-chemin entre le centre et le bord droit ».
Cette valeur ne dépend pas de la résolution de la caméra, c'est son intérêt.

### Le message produit pour chaque image

Envoyé en UDP (`detection/udp_target_sender.py`), lu par l'interface :

```json
{
  "seq": 1042,                  // numéro de l'image
  "pts_ns": 34733000000,        // horodatage vidéo
  "t": 1795217894.5,            // heure système
  "w": 1280, "h": 720,          // taille de l'image
  "n": 1,                       // nombre de détections dans l'image
  "target": {                   // null s'il n'y a rien
    "id": null,                 // identifiant de suivi (null si le tracker est désactivé)
    "conf": 0.87,               // confiance de l'IA, 0..1
    "cx": 640.0, "cy": 360.0,   // centre de la boîte, en pixels
    "w": 120.0,  "h": 80.0,     // taille de la boîte, en pixels
    "ex": 0.0,   "ey": 0.0      // écart normalisé au centre, -1..+1
  }
}
```

---

## 8. L'interface web

### Ce qu'on voit

- **Colonne de gauche** : choix du modèle, de la caméra, de la résolution, du décodeur, du tracker,
  des seuils ; boutons *Visualiser flux* (caméra brute, sans IA), *Start*, *Stop*.
- **Centre** : la vidéo en direct avec les boîtes dessinées et un réticule au centre.
- **Colonne de droite** : état de la pipeline (RUN), chiffres de performance (FLUX : images/s,
  intervalle, détections, nombre d'images) avec une courbe, et les logs en direct.

Les caméras branchées pendant que la page est ouverte apparaissent toutes seules dans le menu (vérification toutes les 3 s).
Les réglages sont mémorisés par le navigateur.

### Le panneau TOURELLE

Le serveur web ouvre lui-même le port série de l'ESP32 (`web_ui/turret_controller.py`, il le cherche dans
`/dev/ttyUSB*` / `/dev/ttyACM*` et réessaie toutes les 2 s). Le protocole est dans `Gilles/camera_to_esp32.py`,
le firmware dans `Gilles/src/main.cpp`. La cible arrive à la tourelle sans relais UDP.

Un port ouvert ne suffit pas : le panneau devient disponible après une ligne `P ... G1 <identifiant>`
confirmant le suivi coupé (`D`). L'identifiant change à chaque démarrage de l'ESP32 ; un changement
ramène l'interface en ARRÊT. Sans confirmation sous 2 s, ou sans positions pendant 1 s une fois connecté,
le serveur demande l'arrêt, ferme le port et réessaie. **Mettre à jour le firmware et le serveur ensemble** :
un ancien firmware sans `G1` n'est pas accepté pour piloter la tourelle.

Sans commande valide pendant 250 ms, le firmware demande l'arrêt, y compris en suivi USB,
avec freinage et maintien du couple. Les mesures de cible seules ne maintiennent pas cette autorisation.
Au démarrage et après une coupure, un ordre ARRÊT (`E0`) est requis avant de reprendre ; l'interface
attend sa confirmation et laisse l'utilisateur choisir MANUEL ou AUTO. Une perte de cible avec la liaison
toujours active conserve la prédiction, puis le retour au repos (500 ms depuis la dernière détection).

- **ARRÊT D'URGENCE** (bouton rouge ou touche `Échap`, dans tous les modes).
- **Modes** : `ARRÊT` (au démarrage et après chaque reconnexion), `MANUEL` (flèches du clavier ou boutons,
  à maintenir ; relâchés automatiquement si la page se ferme), `SUIVI AUTO` (suit la cible détectée).
  En suivi auto, la dernière cible disponible part vers l'ESP32, qui fait le suivi lui-même : direction de la cible
  avec la position de la tourelle au moment de la prise de vue (latence compensée), puis **centrage en vitesse** :
  chaque axe tourne à la vitesse de la cible (filtre de Kalman), plus une correction proportionnelle à l'écart.
  Cible perdue : il continue sur la prédiction un court instant, puis s'arrête sur place.
  Les pas des moteurs sont générés seuls sur un cœur de l'ESP32, l'USB et les calculs sur l'autre.
  Réglages dans `Gilles/src/main.cpp`, bloc 6 ter (`CENTER_…`) et `VIRTUAL_TARGET_LATENCY_MS` ;
  si la tourelle oscille autour d'une cible qui se déplace, augmenter `VIRTUAL_TARGET_LATENCY_MS`,
  ou mettre `CENTER_FEEDFORWARD` à 0 pour revenir au centrage proportionnel simple.
- **Boussole** (vue de dessus) : 0° = position au démarrage (ou après `Zéro ici`), cône = champ de la caméra, point = cible.
- **Angles** horizontal / vertical lus sur l'ESP32, angle de la cible par rapport à l'axe de la caméra, commande envoyée.
- **Inverser H / V** si un moteur tourne à l'envers en manuel (le suivi auto suit le sens réglé dans le firmware).
- **Au-dessus de la vidéo** : `VERROUILLÉ` (durée, ID si tracker), `PERDU` (depuis combien de temps), `RECHERCHE` ;
  ligne entre le centre et la cible (l'erreur que la tourelle corrige) ; en suivi auto, en ambre, la cible telle que
  l'ESP32 la voit (point) et la direction qu'il vise, prédiction comprise (anneau pointillé « visée », et trait sur la boussole).

Vitesses du mode manuel et course des moteurs : `web_ui/settings.py` (`MANUAL_SPEEDS_US`, `PAN_STEPS_PER_TURN`,
`TILT_MAX_STEPS`). Réglages du suivi auto : bloc 6 de `Gilles/src/main.cpp`.
Options : `--turret-port /dev/ttyUSB0` (port imposé), `--turret-port sim` (fausse tourelle, défaut avec `--demo`),
`--turret-port off`. L'utilisateur qui lance le serveur doit être dans le groupe `dialout`.
Sans tourelle, `Gilles/simulateur.sh` fait tourner le vrai firmware sur l'ordinateur derrière un port série virtuel
(il affiche par exemple `/dev/pts/3`, à passer à `--turret-port`).
Le mode `sim` intégré sert à tester l'interface : il ne simule ni le Kalman ni le retour au repos.

### Comment ça marche

```
Navigateur ──GET /api/events──> flux d'état en direct (Server-Sent Events, ~10×/s)
           ──GET /stream.mjpg─> vidéo (images JPEG qui défilent)
           ──POST /api/start──> lance detection/run_detection.py avec les bons réglages
           ──POST /api/stop───> arrête la détection (Ctrl-C propre, puis arrêt forcé après 6 s)
```

- **Vidéo** : la détection envoie des JPEG en TCP local ; `jpeg_stream_reader.py` les découpe
  (un JPEG commence par les octets `FF D8` et finit par `FF D9`) et les dépose dans le `FrameHub`.
  Le `FrameHub` ne garde que la **dernière** image : si le navigateur est lent, il saute des images plutôt
  que d'accumuler du retard. Plusieurs navigateurs peuvent regarder en même temps.
- **État** : à chaque message UDP de la détection, `detection_manager.py` met à jour les chiffres
  (la cadence est calculée sur les 30 derniers messages) et garde les 500 dernières lignes de log.
- **Sécurité** : le bouton *Start* lance un programme sur la Jetson. Toutes les valeurs reçues du
  navigateur sont donc vérifiées (`request_validation.py`) : le périphérique doit ressembler à `/dev/videoN`,
  le modèle doit être un fichier `.engine` ou `.onnx` du dossier `models/`, les nombres ont des bornes.
- **Mode démo** : `python3 web_ui/run_web_ui.py --demo` simule caméra et drone pour tester l'interface
  sans Jetson (nécessite `opencv` et `numpy`).

---

## 9. Organisation du code

```
HACKATON/
├── README.md                      ← ce fichier (version française)
├── README.en.md                   ← version anglaise
├── .gitignore                     poids, datasets et secrets exclus
│
├── models/
│   └── README.md                  où poser les poids (les fichiers ne sont pas versionnés)
│
├── scripts/
│   ├── export_model_to_onnx.sh    ÉTAPE 1 (Mac)    .pt  →  .onnx
│   ├── compile_yolo_decoder.sh    ÉTAPE 2 (Jetson) compile le décodeur C++
│   ├── build_tensorrt_engine.sh   ÉTAPE 3 (Jetson) .onnx → .engine
│   ├── start_jetson.sh            hotspot puis interface web
│   └── g2-system.service          unité systemd
│
├── media/                         vidéos de démonstration
├── reports/                       comptes rendus
├── research_notes/                notes (détection, suivi, loi de commande)
│
├── Gilles/                        LA TOURELLE : firmware ESP32 + protocole série
│   ├── src/main.cpp               firmware : moteurs, mixage différentiel, suivi auto (Kalman)
│   ├── include/                   differential.h (mixage), tracking.h (suivi)
│   ├── camera_to_esp32.py         protocole série, utilisé par web_ui/turret_controller.py
│   ├── platformio.ini             compilation et téléversement (pio run -t upload)
│   └── tester_hote.sh, simulateur.sh, test/host/   tests sur PC et simulateur
│
├── detection/                     LE CERVEAU : vidéo + IA + suivi (tourne sur la Jetson)
│   ├── run_detection.py           ★ point d'entrée : enchaîne les étapes ci-dessous
│   ├── command_line_options.py    lit les options (--device, --conf, --track...)
│   ├── startup_checks.py          vérifie que tout est prêt avant de démarrer
│   ├── camera_tuning.py           règle la caméra (garde les 30 images/s)
│   ├── pipeline_builder.py        construit le pipeline DeepStream (le trajet d'une image)
│   ├── inference_config.py        écrit la configuration du bloc d'IA (nvinfer)
│   ├── yolo11_decoder.cpp         décodeur C++ de la sortie de YOLO11
│   ├── frame_analyzer.py          analyse chaque image après l'IA (probe DeepStream)
│   ├── target_selection.py        choisit LA cible + calcule sa position
│   ├── udp_target_sender.py       envoie le résultat de chaque image en UDP
│   ├── performance_stats.py       calcule et affiche images/s, détections/image
│   └── settings.py                chemins et constantes
│
└── web_ui/                        L'INTERFACE WEB
    ├── run_web_ui.py              ★ point d'entrée du serveur
    ├── settings.py                ports et chemins
    ├── request_validation.py      vérifie les données reçues du navigateur
    ├── available_options.py       détecte modèles, caméras et résolutions
    ├── detection_manager.py       démarre / arrête la détection, garde l'état et les logs
    ├── process_control.py         arrêt propre des programmes lancés
    ├── frame_hub.py               garde la dernière image à afficher
    ├── jpeg_stream_reader.py      reçoit les images JPEG de GStreamer
    ├── http_handlers.py           les « pages » du serveur (API, vidéo, fichiers)
    ├── demo_simulator.py          mode démo (fausse caméra)
    ├── turret_controller.py       pilote la tourelle (port série ESP32) : modes, suivi auto, arrêt d'urgence
    ├── tracking_status.py         état du suivi : VERROUILLÉ / PERDU / RECHERCHE
    └── static/                    la page web
        ├── index.html             structure de la page
        ├── style.css              apparence
        ├── fonts/                 polices (Manrope, JetBrains Mono)
        └── js/
            ├── main.js            ★ point d'entrée de la page
            ├── dom_elements.js    éléments de la page
            ├── state.js           état partagé
            ├── api_client.js      appels au serveur
            ├── saved_settings.js  réglages mémorisés
            ├── form_options.js    formulaire (modèles, caméras, résolutions)
            ├── user_actions.js    boutons et formulaire
            ├── live_events.js     flux d'état en direct + logs
            ├── panels_render.js   mise à jour de l'affichage
            ├── canvas_drawing.js  réticule, boussole de la tourelle, courbe des FPS
            ├── turret_panel.js    panneau TOURELLE (modes, arrêt d'urgence, commande manuelle)
            └── formatting.js      heures et durées
```

**Comment lire le code quand on débute** : commencer par les fichiers marqués ★ (`run_detection.py`,
`run_web_ui.py`, `main.js`). Chacun est court et appelle les autres dans l'ordre, avec un commentaire en tête
qui explique le rôle de chaque fichier. Chaque fichier ne fait qu'**une** chose, et son nom dit laquelle.

---

## 10. Installation et lancement

### Prérequis sur la Jetson

JetPack 7.2 avec DeepStream 9.2 (déjà installés). En plus, pour le tracker :

```bash
sudo apt install libmosquitto1
```

### Étape 0 : copier le projet sur la Jetson

Depuis le Mac (adapter l'adresse IP) :

```bash
rsync -avz --progress ~/Documents/HACKATON/ flash@<ip-jetson>:~/HACKATON/
```

### Étape 1 : exporter le modèle (sur le Mac, une seule fois)

Les poids ne sont pas dans le dépôt. Déposer `models/best.pt` (voir `models/README.md`), puis :

```bash
bash scripts/export_model_to_onnx.sh      # produit models/best.onnx
```

Puis recopier `models/` sur la Jetson. Les fichiers de poids restent ignorés par git.

### Étape 2 : compiler le décodeur YOLO (sur la Jetson, une seule fois)

```bash
bash scripts/compile_yolo_decoder.sh      # produit detection/libyolo11_decoder.so
```

### Étape 3 : construire le moteur TensorRT (sur la Jetson, une seule fois, ~4-8 min)

```bash
bash scripts/build_tensorrt_engine.sh     # produit models/best_b1_fp16.engine
```

Le moteur est à reconstruire si on change de modèle ou si on met à jour JetPack / TensorRT.

### Étape 4 : téléverser le firmware de l'ESP32 (une fois, puis à chaque modification de `Gilles/src/main.cpp`)

ESP32 branché en USB, avec PlatformIO 6 (extension VS Code ou `pio`, pas le paquet `apt`), interface web fermée :

```bash
cd Gilles
./tester_hote.sh                          # tests du firmware sur l'ordinateur, sans ESP32
pio run -t upload                         # compile et téléverse
cd ..
```

Les réglages (pas par tour, vitesses, suivi, caméra) sont dans les blocs « À MODIFIER » en tête de
`Gilles/src/main.cpp`. Après un changement du bloc 1 ou de la caméra, reporter les valeurs dans `web_ui/settings.py`.

Les régressions du contrôleur (écritures partielles, arrêt, reconnexion, redémarrage, validation des entrées)
se testent depuis la racine, avec la bibliothèque standard :

```bash
python3 -B -m unittest discover -s web_ui/tests -v
```

Avant la première récupération de cette version sur une autre machine, sauvegarder hors du dépôt son éventuel
dossier `Gilles/` local : il était auparavant ignoré par Git et pourrait être écrasé lors de la mise à jour.

### Lancer avec l'interface web (recommandé)

```bash
python3 web_ui/run_web_ui.py
```

Puis ouvrir `http://<ip-de-la-jetson>:8000` dans un navigateur, choisir la caméra, cliquer sur **Start**.

### Lancer sans interface (terminal seul)

```bash
python3 detection/run_detection.py --device /dev/video0 --width 1920 --height 1080 --conf 0.5 --track
```

Il affiche toutes les 60 images une ligne de statistiques : `29.5 fps | 0.20 det/f | probe 0.70 ms`
(images/s, détections par image, temps Python par image). `Ctrl-C` pour arrêter.

> Utiliser le `python3` **système** de la Jetson (`/usr/bin/python3`), car c'est lui qui a `pyservicemaker`.
> Ne pas l'utiliser dans un environnement virtuel sans réinstaller le paquet.

---

## 11. Toutes les options

Options de `detection/run_detection.py` (toutes ont une valeur par défaut) :

| Option | Défaut | Rôle |
|---|---|---|
| `--device` | `/dev/video0` | Caméra (liste : `ls /dev/video*`). Chaque caméra expose 2 nœuds ; l'image est sur le premier (ici `video0` et `video2`). |
| `--width` / `--height` | 1920 / 1080 | Résolution demandée à la caméra |
| `--fps` | 30 | Images par seconde demandées à la caméra |
| `--decoder` | `nvv4l2` | `nvv4l2` (matériel, le plus rapide), `nvjpeg`, `sw` (processeur, secours) |
| `--auto-fps` | désactivé | Laisse la caméra baisser sa cadence quand il fait sombre |
| `--exposure N` | 0 (auto) | Exposition manuelle (unités de 100 µs). Court = moins de flou de mouvement, image plus sombre |
| `--engine` / `--onnx` | `models/best_b1_fp16.engine` / `models/best.onnx` | Modèle à utiliser |
| `--conf` | 0,35 | Seuil de confiance |
| `--nms-iou` | 0,45 | Seuil de fusion des boîtes |
| `--fp32` | désactivé | FP32 au lieu de FP16 (uniquement si l'engine est reconstruit) |
| `--track` | désactivé | Active le suivi NvDCF (identifiants stables) |
| `--udp HOTE:PORT` | aucune | Envoie le message JSON de chaque image en UDP |
| `--preview-tcp PORT` | aucune | Images annotées en JPEG sur `127.0.0.1:PORT` (utilisé par l'interface web) |
| `--preview HOTE:PORT` | aucune | Images annotées en RTP/JPEG vers une autre machine |
| `--stats-every N` | 60 | Affiche les statistiques toutes les N images (0 = jamais) |
| `--latency` | désactivé | Active la mesure de latence intégrée de DeepStream |

### Mode personne (tester la tourelle sans drone)

Un modèle dont le nom commence par `person_` (ex. `models/person_yolo11n_b1_fp16.engine`) est traité comme un
YOLO COCO générique à 80 classes : seule la classe « person » est gardée (`detection/inference_config.py`).
Il suffit de le choisir dans le menu du modèle de l'interface. Pour le recréer :

```bash
# Mac : yolo11n.pt (COCO) -> ONNX, renommé avec le préfixe person_
yolo export model=yolo11n.pt format=onnx imgsz=640 batch=1 opset=17 simplify=True && mv yolo11n.onnx models/person_yolo11n.onnx
# Jetson
trtexec --onnx=models/person_yolo11n.onnx --saveEngine=models/person_yolo11n_b1_fp16.engine --fp16
```

---

## 12. Problèmes rencontrés et solutions

| Problème | Cause | Solution |
|---|---|---|
| Seulement **15 images/s** au lieu de 30 | L'exposition automatique de la caméra allonge le temps de pose quand il fait sombre | `camera_tuning.py` désactive `exposure_dynamic_framerate` à chaque lancement |
| `Element creation failed` avec l'image annotée | `nvosdbin` n'existe plus dans DeepStream 9.x | Remplacé par `nvvideoconvert` (RGBA) → `nvdsosd` |
| `Headers DeepStream introuvables` à la compilation | Dans DeepStream 9.x les headers sont dans `includes/` et non `sources/includes/` | `compile_yolo_decoder.sh` essaie les deux emplacements |
| Le tracker ne démarre pas (`libmosquitto.so.1`) | Librairie système absente | `sudo apt install libmosquitto1` |
| `Could not read from resource` en plein fonctionnement | La caméra s'est déconnectée du bus USB (vérifiable avec `sudo dmesg`) | Vérifier le câble et le port ; éviter un hub USB non alimenté |
| Les deux caméras en même temps ne marchent pas bien | Elles partagent le même hub USB 2.0 (même bande passante) | N'utiliser qu'une caméra à la fois (l'interface n'en lance qu'une) |
| Premier lancement très long avec un `.onnx` | TensorRT construit l'engine à ce moment (2-5 min, sans message) | Lancer `build_tensorrt_engine.sh` une fois avant |

---

## 13. Limites connues et pistes

- **30 images/s maximum** : limite des caméras utilisées (voir la section 2).
- **Une seule classe** (« drone ») et un seul modèle : entraîné surtout sur des scènes d'intérieur et le jeu DUT-Anti-UAV.
  La précision sur des drones lointains ou en extérieur n'a pas été mesurée sur le matériel.
- **Latence totale non mesurée** : on connaît le temps du modèle (≈ 5 ms) et la cadence, mais pas encore le délai
  complet capteur → résultat (à mesurer avec `--latency`).
- **Tracker testé sans cible réelle** : le pipeline avec suivi tourne à la bonne cadence, mais la stabilité des
  identifiants n'a pas encore été vérifiée avec un vrai drone dans l'image.
- **Une seule cible suivie à la fois** : le code choisit une cible parmi les détections, il ne suit pas plusieurs
  drones en parallèle côté sortie (le tracker, lui, suit tous les objets).
- **Pas de reprise automatique** : si la caméra se déconnecte, la pipeline s'arrête et il faut cliquer sur *Start*.
- **Le serveur web ne redémarre pas seul** après un redémarrage de la Jetson : à relancer avec
  `python3 web_ui/run_web_ui.py` (ou à configurer comme service `systemd`).
- **Pistes d'amélioration** : caméra à 60 ou 120 images/s, entraînement avec plus de données extérieures,
  mesure de latence de bout en bout, enregistrement vidéo, lancement automatique au démarrage.
