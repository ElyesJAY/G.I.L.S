# Detection and visual tracking of small, fast drones from a moving pan-tilt turret (Jetson Orin Nano, DeepStream 9.2)

Context: Orin Nano 8GB, JetPack 7.2, DeepStream 9.2 (pyservicemaker), TensorRT 10.16 FP16, UVC MJPEG webcam (C920 / U20CAM) at 1080p/720p 30 fps (rolling shutter). Pipeline: v4l2src → nvv4l2decoder → nvstreammux (batch 1) → nvinfer (YOLO11n, 1 class, 640x640 letterbox, ~5 ms) → optional nvtracker NvDCF (perf config, 640x384) → Python probe picks one target. The GPU is mostly idle because the camera caps throughput at 30 fps.

Note on sources: most numbers below come from papers, NVIDIA docs/forums and community benchmarks. Almost none were measured on exactly our setup (Orin Nano + DS 9.2 + UVC). Anything not backed by a source is marked as an inference or listed as a gap.

## 1. ROI / crop tracking (native-resolution crop around the target or image center, alternating with full-frame acquisition) — how to do it in DeepStream

### Takeaway
DeepStream has no built-in way to change inference ROIs at runtime. NVIDIA says "DeepStream only support analytics ROI dynamic change", so dynamic inference ROIs have to be built by the developer, starting from the open-source nvdspreprocess. Because the turret keeps the target near the image center, a **static** set of nvdspreprocess ROIs works today with no custom code: a full frame plus a native-resolution 640x640 center crop, run as a batch of 2. Dynamic ROIs that follow the target can be added later through a custom nvdspreprocess lib, or by injecting object meta into a secondary-mode detector.

### Cited Findings
- NVIDIA moderator (Dec 2024, DS 6.2): dynamic updates of inference ROIs are not supported "in the latest DeepStream SDK". Quote: "DeepStream only support analytics ROI dynamic change". Dynamic inference ROIs must be implemented by the developer. The suggested base is Gst-nvdspreprocess (Alpha, DS 6.2+), which is open source so you can write your own preprocessing functions. — [NVIDIA forum: dynamically update ROI](https://forums.developer.nvidia.com/t/how-to-dynamically-update-roi-in-deepstream-without-restarting-the-application/317752)
- nvdspreprocess config: `process-on-frame=1` (PGIE mode), `[group-N]` with `src-ids`, `process-on-roi=1`, `roi-params-src-<id>` given as `left;top;width;height` (several ROIs are concatenated), `processing-width/height`, `maintain-aspect-ratio`, `symmetric-padding`, `network-input-shape`, `tensor-name`, `network-input-order`, `custom-lib-path`, `custom-tensor-preparation-function`, `custom-input-transformation-function`, `draw-roi`. Downstream nvinfer must set `input-tensor-meta=1`. The doc lists no runtime property for changing ROIs; the only Gst properties are `unique-id`, `gpu-id`, `config-file`, `enable`, `process-on-frame`, `target-unique-ids` and `operate-on-gie-id`. The doc itself is inconsistent about key names (`roi-params-src-<id>` vs `roi-params-0`), so check against the shipped sample `config_preprocess.txt`. — [Gst-nvdspreprocess docs](https://docs.nvidia.com/metropolis/deepstream/dev-guide/text/DS_plugin_gst-nvdspreprocess.html)
- nvdspreprocess also has an SGIE mode (`process-on-frame=0`, DS 6.2+) that runs on objects inside ROIs, filtered by `operate-on-class-ids` and `input-object-min/max-width/height`. The sample cascade is PGIE nvinfer → nvdspreprocess (SGIE config) → nvinfer (`input-tensor-meta=1`). — [Gst-nvdspreprocess docs](https://docs.nvidia.com/metropolis/deepstream/dev-guide/text/DS_plugin_gst-nvdspreprocess.html)
- nvdspreprocess can be used from Python like any other plugin (see the deepstream-preprocess-test sample). Per-source ROIs go in `group-*` entries. Overlapping ROIs are allowed. Object meta does **not** carry the ROI id, so you have to compare object coordinates with the ROI rectangles in the preprocess batch meta. One user had to set `input-tensor-meta=1` and rename the tensor in `config_preprocess.txt` to make it work. — [search summary of NVIDIA forum threads](https://forums.developer.nvidia.com/t/accessing-the-preprocess-rois-information-after-inferencing/256779), [forum: classify cropped ROI](https://forums.developer.nvidia.com/t/use-gst-nvinfer-to-classify-a-cropped-roi-in-the-input-stream/257114)
- Small-object experiment with nvdspreprocess (DS 6.1, TAO YOLOv3 960x544 on 1080p). A native-size 960x544 ROI removed false positives outside the ROI, but FPs inside the ROI did not drop and confidence went from >0.95 to 0.90–0.95. Resizing that ROI to 480x277 made things **worse**: more FPs, and confidence fell to 0.6–0.8. nvdspreprocess outputs only tensors (no image), so you cannot dump the crop from a pad probe. `NvDsPreProcessTensorMeta` is not in the Python bindings by default. — [NVIDIA forum: nvdspreprocess for small objects](https://forums.developer.nvidia.com/t/using-nvdspreprocess-for-improved-small-object-detection/267472)
- `nvvideoconvert src-crop` cannot reliably be changed at runtime. gst-inspect reports it as changeable only in NULL/READY state, and users report that setting it in READY had no effect. Other replies say you must rebuild the pipeline. — [NVIDIA forum: dynamic cropping by nvvideoconvert](https://forums.developer.nvidia.com/t/dynamic-cropping-by-nvvideoconvert/159448), [forum: src-crop left/top ignored](https://forums.developer.nvidia.com/t/nvvideoconvert-not-cropping-src-crop-in-the-right-place-left-and-top-are-set-to-0-each-time/250204)
- nvinfer has `crop-objects-to-roi-boundary` and ROI-clip options for object filtering. — [Gst-nvinfer docs](https://docs.nvidia.com/metropolis/deepstream/dev-guide/text/DS_plugin_gst-nvinfer.html)
- Window-based re-detection used in practice (WildLive, Jetson Orin AGX, YOLO11n + TensorRT). A full-frame SAHI scan runs only at initialization. After that, one 640x640 window per frame is probed, cycling over the frame and favoring frame edges (new arrivals) and existing tracks. Measured fps at 4K: 1 window/frame 7.53; 2 windows 6.94; 4 windows 5.87; 8 windows 4.59; 16 windows 3.28; full-frame re-detection 2.45. — [WildLive arXiv 2504.10165](https://arxiv.org/html/2504.10165)

### Inferences
- **Zero-code version (recommended first step).** Put nvdspreprocess before nvinfer with two static ROIs on source 0: ROI A is the full frame (1920x1080, letterboxed to 640, scale ≈0.33); ROI B is a native 640x640 center crop, e.g. `640;220;640;640` at 1080p (scale 1.0). Set the batch dimension of `network-input-shape` to 2 and rebuild the TensorRT engine with max batch ≥2. At ~5 ms per image the batch should cost roughly 8–10 ms, well inside the 33 ms frame budget. A 30 px drone stays 30 px in ROI B instead of shrinking to 10 px. Merge detections from both ROIs in the probe (NMS/WBF), and prefer ROI-B detections when the target is near center. This matches our setting because the turret's job is to keep the target at the center. (Not measured; verify batch-2 latency with trtexec.)
- The forum result above, where upscaling a ROI made things worse, is a warning: train and infer at the same object scale. If the training set is mostly letterboxed full frames, add training samples made of native-resolution 640x640 crops so the model has seen drones at crop scale.
- **Dynamic ROI that follows the target.** Option (a): write a custom nvdspreprocess lib or patch its source (C++, open source) so it reads ROI coordinates from shared memory, a file, or user meta written by the Python probe. Option (b): use a secondary-mode detector. In a probe before a second nvinfer (`process-mode=2`, `network-type=0`, detector as SGIE), add a synthetic NvDsObjectMeta (a dummy class such as "roi") with the rectangle you want, e.g. 640x640 around the Kalman-predicted position. nvinfer will crop and scale that object to 640x640, which is native resolution if the rect is 640x640. NVIDIA's back-to-back-detectors reference app shows the cascade-detector pattern. Synthetic object injection from Python is common practice, but I did not find an official doc confirming it; test it.
- **Alternating schedule.** Run the native crop around the target every frame while locked. Run full-frame acquisition every N frames (e.g. every 3rd–5th frame) or whenever the track is lost. With the batch-2 static approach both run every frame anyway, so alternation is only needed if you move to 3+ ROIs or larger crops.

### Gaps
- No source confirms the exact syntax and behavior of nvdspreprocess in DeepStream 9.x / pyservicemaker. The DS 9 docs I read do not mention a runtime ROI-update API.
- No published latency for batch-2 YOLO11n on Orin Nano. Measure it.

## 2. SAHI / tiling for small objects — gains, Jetson cost, DeepStream implementation

### Takeaway
SAHI gives solid AP gains on aerial small-object datasets: +5–7 AP from sliced inference alone, +12.7–14.5 AP when combined with slice-aided fine-tuning. Cost grows roughly linearly with tile count. With ~5 ms per 640 tile and a 33 ms budget, 1080p can be covered by about 3–6 tiles plus a full-frame pass. Fine for acquisition, but wasteful every frame when the turret already centers the target. A center crop (section 1) captures most of the gain for one centered target.

### Cited Findings
- SAHI paper (Akyon et al.), on VisDrone and xView. Sliced inference alone: FCOS +6.8%, VFNet +5.1%, TOOD +5.3% AP. With slicing-aided fine-tuning (cumulative): +12.7%, +13.4%, +14.5% AP. — [SAHI arXiv 2202.06934](https://arxiv.org/abs/2202.06934)
- Ultralytics SAHI guide: example parameters are `slice_height/width=256` and `overlap_height/width_ratio=0.2`; detections are merged with NMS or NMM. The guide is deprecated in favor of Ultralytics' `tile` argument (High Resolution Tiling guide). It reports no quantitative speed or accuracy figures. — [Ultralytics SAHI guide](https://docs.ultralytics.com/guides/sahi-tiled-inference/)
- Tiling "improves small-object recall at the cost of multiplied inference". — [LAF-YOLOv10 arXiv 2602.13378](https://arxiv.org/html/2602.13378v1)
- WildLive (Jetson Orin AGX, YOLO11n TensorRT): SAHI on 4K runs at 7.53 fps vs 17.81 fps at HD. Full-frame re-detection on 4K drops to 2.45 fps, which is why they use one window per frame. — [WildLive arXiv 2504.10165](https://arxiv.org/html/2504.10165)
- A maritime tiny-object paper on Orin Nano reports 12.8 fps end-to-end (>30 fps TensorRT inference alone) and treats SAHI only as an optional deployment variant. — [Glare-Aware Resi-YOLO (ResearchGate)](https://www.researchgate.net/publication/403050825_Glare-Aware_Resi-YOLO_Tiny-Vessel_Detection_with_Dual-Brain_Edge_Deployment_for_Maritime_UAVs)
- A 2026 study on when sliced inference pays off (resolution vs. tiling vs. dense fusion) exists; I did not read it in full. — [arXiv 2611.12657](https://arxiv.org/pdf/2611.12657)

### Inferences
- **DeepStream tiling:** nvdspreprocess with K ROIs (tiles) → nvinfer with `input-tensor-meta=1` and batch K. Merge across tiles in the Python probe (or a custom parser) with NMS. For 1080p with 640 tiles, 3x2 = 6 tiles with ~20% overlap. 6 × ~4–5 ms ≈ 25–30 ms, too close to the 33 ms budget with tracking and the probe. Use it only for acquisition mode (no target locked) or at 720p input (2x2 = 4 tiles).
- For a single target that the turret centers, the static center-crop ROI from section 1 is effectively "SAHI with one tile where it matters" and costs one extra inference.

### Gaps
- No published SAHI/tiling fps measurement on Orin Nano with DeepStream. Estimates above are extrapolated from our ~5 ms per-inference figure.

## 3. Larger input sizes (960/1280), P2-head models, YOLO26, INT8 on Orin Nano

### Takeaway
Input resolution is the strongest lever for small objects. On VisDrone, going from 640 to 1280 gave +25% vs +6% for adding a P2 head. Cost scales roughly with pixel count: 1280 ≈ 4x 640, around 20 ms for an n-model on Orin Nano (extrapolated), which still fits 30 fps. INT8 saves only about 1 ms per inference on Orin Nano at 640 and risks accuracy, so it is not worth it while the GPU is idle.

### Cited Findings
- YOLOv8 on VisDrone: scaling input from 640 to 1280 gave +25% detection performance, while adding a P2 layer gave +6%. — [preprints.org 202603.0990](https://www.preprints.org/manuscript/202603.0990)
- Ultralytics: compute grows with pixel count, so 1280 ≈ 4x compute of 640. Adding P2 at 640 raises YOLO26n from 6.1 to 9.5 GFLOPs (unfused). P2 ships as architecture YAML only (`yolo26-p2.yaml`), with no pretrained P2 weights; build from YAML and fine-tune, optionally transferring weights from `yolo26n.pt`. YOLO26 adds STAL (small-target-aware label assignment) to keep positive label coverage for small objects. — [Ultralytics YOLO26 docs](https://docs.ultralytics.com/models/yolo26/) (GFLOPs figures as reported in search summary of Ultralytics guide)
- YOLO26 paper: ProgLoss and STAL are training-side additions said to improve small and occluded object detection. The paper reports edge benchmarks on Jetson Nano/Orin and INT8/FP16 export. — [YOLO26 arXiv 2509.25164](https://arxiv.org/html/2509.25164v5)
- Anti-UAV 2025 Track-1 winner (thermal IR, tiny UAVs): YOLOv11x with an added P2 head. In their ablation, a P2 head at 640x512 (scale 0.7) reached 56.4 AP50 vs 49.9 for P3-P5 at scale 0.5. — [A Simple Detector with Frame Dynamics is a Strong Tracker, arXiv 2505.04917](https://arxiv.org/html/2505.04917v1)
- A P2 branch with a 1280 training resolution added only +4.1% parameters in one drone-detection paper. Stride-8 as the finest stride is "an important constraint" for very small UAV targets. — [arXiv 2603.25218](https://arxiv.org/pdf/2603.25218)
- Orin Nano 8GB (Super, MAXN SUPER, max clocks), YOLOv8n at 640, batch 1: TensorRT FP32 8.36 ms, FP16 4.43 ms, INT8 3.49 ms. — [hokwangchoi/jetson-orin-nano-benchmarks](https://github.com/hokwangchoi/jetson-orin-nano-benchmarks)
- YOLO11n on Orin Nano: TensorRT FP16 4.91 ms, INT8 3.91 ms (PyTorch 21.3 ms). The same table shows mAP50-95 dropping from 0.6096 to 0.3180 with INT8; the setup is not stated, so treat it as a sign of a calibration problem rather than a general rule. — [CamThink NG4500 Object Detection wiki](https://camthink-ai.github.io/wiki-documents/docs/NeoEdge%20NG4500%20Series/Application%20Guide/Object%20Detection)
- YOLOv8n on Orin NX: 52 fps, 65 fps with INT8. — [arXiv 2502.15737](https://arxiv.org/pdf/2502.15737)
- LAF-YOLOv10 (P2 head, small objects in drone imagery): 24.3 fps on Orin Nano and 65.4 fps on AGX Orin; the authors note this leaves limited headroom on Orin Nano. — [arXiv 2602.13378](https://arxiv.org/pdf/2602.13378)
- A drone detector using YOLOv7-W6 at 1280x1280 input reaches mAP50 0.952 (color). The smallest boxes are 44 px at 1280; tiny or blurred drones were often dropped from annotation. — [Drone Detection and Tracking with YOLO and a Rule-based Method, arXiv 2502.05292](https://arxiv.org/html/2502.05292)

### Inferences
- Our ~5 ms at 640 is consistent with the 4.4–4.9 ms benchmarks. A YOLO11n/YOLO26n at **960** (≈2.25x pixels → ~11 ms) or **1280** (~4x → ~18–20 ms) should still run at 30 fps on Orin Nano with batch 1. 1280 leaves little room for crops or tiles in the same frame. 960 at 1080p input gives scale 0.5 instead of 0.33, i.e. a 1.5x larger drone.
- A **P2 head at 640 on the center crop** probably gives the best mix: native scale + stride-4 features. Train `yolo26n-p2.yaml` or `yolo11n-p2.yaml` on DUT-Anti-UAV plus native-resolution crops.
- **Skip INT8** for now. It saves ~1 ms at 640 on Orin Nano, and the GPU is idle. If INT8 is ever needed (e.g. 1280 + P2), calibrate with ≥500 representative frames from our own camera, including sky and clutter, and re-check small-object recall.
- mAP50 ≈ 0.98 on our own val set does not reflect field recall on tiny targets. Build a val subset of objects <16 px at the inference scale and track recall on that alone.

### Gaps
- No published Orin Nano latency for YOLO11n/YOLO26n at 960/1280 or for P2 variants. Measure with `trtexec --fp16 --shapes=...`.
- I could not verify the YOLO26 paper's per-device Jetson tables directly.

## 4. Multi-object trackers: NvDCF tuning, IOU/NvSORT/NvDeepSORT, ByteTrack/BoT-SORT/OC-SORT, keeping lock through misses

### Takeaway
NvDCF's defaults (probationAge 5, maxShadowTrackingAge 38, IOU-only association, tracker 640x384) are tuned for pedestrians and vehicles. They are a poor fit for a 10–30 px drone that can move more than its own size per frame while the whole background shifts from turret motion. With IOU-based association, a target that jumps further than its own width between frames gets a new ID or is dropped. Two ways forward: (a) retune NvDCF to rely less on IOU and more on visual/size similarity, with a larger tracker resolution and `outputShadowTracks: 1`; or (b), our recommendation, skip nvtracker for the lock decision and run a small single-target Kalman filter with ego-motion compensation and gating in the Python probe.

### Cited Findings
- NvDCF / NvMultiObjectTracker parameter defaults (all values from the DeepStream docs):

  | Parameter | Default |
  |---|---|
  | probationAge | 5 |
  | maxShadowTrackingAge | 38 |
  | earlyTerminationAge | 2 |
  | minDetectorConfidence | 0.0 |
  | minTrackerConfidence | 0.6 |
  | minMatchingScore4Overall / 4SizeSimilarity / 4Iou / 4VisualSimilarity | 0.0 |
  | matchingScoreWeight4Iou | 1.0 |
  | matchingScoreWeight4SizeSimilarity | 0.0 |
  | matchingScoreWeight4VisualSimilarity | 0.0 |
  | minIouDiff4NewTarget | 0.5 |
  | stateEstimatorType | 0..3 (SIMPLE=1, REGULAR=2, SIMPLE_LOC=3) |
  | processNoiseVar4Loc / Size / Vel | 2.0 / 1.0 / 0.1 |
  | measurementNoiseVar4Detector / Tracker | 4.0 / 16.0 |
  | featureImgSizeLevel | 2 (1–5, i.e. 12x12 to 36x36) |
  | searchRegionPaddingScale | 1 (range 1–3) |
  | useColorNames | 1 |
  | useHog | 0 |
  | filterLr | 0.075 |
  | gaussianSigma | 0.75 |
  | visualTrackerType | 0/1/2 (NvDCF_VPI = 2, alpha) |
  | outputShadowTracks | 0 ("Outputs shadow-track state ... for downstream use") |

  Many of these are runtime-updatable. — [Gst-nvtracker docs](https://docs.nvidia.com/metropolis/deepstream/dev-guide/text/DS_plugin_gst-nvtracker.html)
- Shadow tracking: when no detection is associated, the target keeps being tracked in the background and `shadowTrackingAge` increments; the target is terminated once it exceeds `maxShadowTrackingAge`. Shadow-tracked targets are **not** reported as active outputs unless shadow outputs are enabled. With PGIE `interval>0`, the tracker still tracks on frames without inference. `enableReAssoc` (re-association of lost tracklets) needs the state estimator enabled. The sample configs are `max_perf` (lowest resource), `perf` (balanced) and `accuracy` (re-association etc. enabled). The docs give no camera-motion / PTZ compensation feature and no Jetson NvDCF timings. — [Gst-nvtracker docs](https://docs.nvidia.com/metropolis/deepstream/dev-guide/text/DS_plugin_gst-nvtracker.html)
- IOU tracker: bare-minimum baseline, no pixel data. NvSORT: Kalman filter + cascaded box-proximity association, no pixel processing, so it is cheap. NvDeepSORT: adds a TensorRT Re-ID network. — [Gst-nvtracker docs](https://docs.nvidia.com/metropolis/deepstream/dev-guide/text/DS_plugin_gst-nvtracker.html)
- Forum: with small objects that move more than their own size each frame, NvDCF output appeared only with `probationAge: 0`, and then a new ID was created every frame. — [NVIDIA forum: no detections of small objects by the tracker](https://forums.developer.nvidia.com/t/no-detections-of-small-objects-by-the-tracker-with-deepstream/256496)
- Forum (low-fps tuning): reducing probationAge to 0 and maxShadowTrackingAge to 4 helped, but `minIouDiff4NewTarget` also had to be adjusted. — [NVIDIA forum: tuning NvDCF for low FPS](https://forums.developer.nvidia.com/t/tuning-nvdcf-tracker-for-low-fps/212766)
- Raising maxShadowTrackingAge keeps more trackers alive and raises compute. — [NvMultiObjectTracker tuning guide 6.3](https://docs.nvidia.com/metropolis/deepstream/6.3/dev-guide/text/DS_plugin_NvMultiObjectTracker_parameter_tuning_guide.html)
- ByteTrack associates almost every detection box, not only high-score ones. It uses tracklet similarity to recover true objects among low-score boxes and filter out background. — [ByteTrack arXiv 2110.06864](https://arxiv.org/abs/2110.06864)
- Ultralytics BoT-SORT defaults: `track_high_thresh 0.25`, `track_low_thresh 0.1`, `new_track_thresh 0.25`, `track_buffer 30`, `match_thresh 0.8`, `fuse_score True`, `gmc_method sparseOptFlow` (alternatives: orb, sift, ecc, none), `with_reid False`. — [Ultralytics botsort.yaml](https://github.com/ultralytics/ultralytics/blob/main/ultralytics/cfg/trackers/botsort.yaml)
- OC-SORT: observation-centric re-update rebuilds a virtual trajectory from detections across a lost period, correcting Kalman error that built up while unobserved. Targets occlusion and non-linear motion; 700+ fps on one CPU given detections. — [OC-SORT arXiv 2203.14360](https://arxiv.org/abs/2203.14360)
- Benchmark on fast-moving tiny objects (racquetball, 10k frames). Deep OC-SORT had the lowest average displacement error (31.15 px) vs ByteTrack (114.3 px); ByteTrack was fastest (26.6 ms vs 26.8 ms). All KF trackers showed significant drift, with error rates 3–4x higher than on standard MOT benchmarks. — [arXiv 2509.18451](https://arxiv.org/abs/2509.18451)
- The 2025 Anti-UAV Track-1 winner did not use a Kalman filter for target selection. It used a constant-velocity gate (C_t ≈ 2C_{t-1} − C_{t-2}), discarded detections outside radius d_max of the prediction, and fell back to a SOT (LoRAT) when the gated detection failed. This trajectory gate added about 1.8–3.7 AOA points. — [arXiv 2505.04917](https://arxiv.org/html/2505.04917v1)
- Rule-based drone tracker using two confidence thresholds. Boxes above the high threshold are accepted; boxes between low and high are kept only if they match (IOU or cross-correlation) the previous frame's prediction. This recovered roughly 2–10% more drones. — [arXiv 2502.05292](https://arxiv.org/html/2502.05292)
- On Jetson Nano, DeepSORT was too slow, so IOU/V-IOU trackers were used. — [MDPI Energies 15/23/8816](https://www.mdpi.com/1996-1073/15/23/8816)

### Inferences
- **For one target, a custom Python single-target tracker is simpler and better than nvtracker.** Use a constant-velocity Kalman filter on the target center in **angular or ego-compensated image coordinates** (see section 6). Gate detections with a Mahalanobis or pixel radius around the prediction. Use ByteTrack-style dual thresholds: start or re-acquire at conf ≥0.5, keep the lock with conf ≥0.15–0.25 inside the gate. Coast (predict only) for up to ~0.5–1 s (15–30 frames) on misses, growing the gate, then drop to full-frame search. The cost is microseconds.
- If you keep NvDCF: set `tracker-width/height` to at least 960x544 (or native 1280x720) so a 10–30 px drone covers more than a few feature cells. Use `probationAge: 1–2` (not 0, which causes ID churn), `earlyTerminationAge: 1`, `maxShadowTrackingAge: 15–30`, `outputShadowTracks: 1`, `searchRegionPaddingScale: 2–3` (larger search area for fast motion), `stateEstimatorType: 2` (REGULAR, with velocity). Raise `processNoiseVar4Loc` and `processNoiseVar4Vel` for maneuvering targets. Lower `minMatchingScore4Iou` to 0 and add weight on size and visual similarity (e.g. `matchingScoreWeight4Iou: 0.3`, `...SizeSimilarity: 0.3`, `...VisualSimilarity: 0.4`) so a non-overlapping but nearby detection can still match. `featureImgSizeLevel: 3`. These values are starting points; none were validated on drones in a source I found.
- NvSORT (no pixel processing) would be the cheapest built-in choice, but IOU-type association suffers from the same large-displacement problem unless the predictor accounts for turret motion, which no DeepStream tracker exposes.

### Gaps
- No source documents how to read NvDCF shadow tracks from Python in DS 9.x. I believe it is via batch user meta of a shadow-track list type, but did not verify.
- No published NvDCF tuning for small aerial targets or PTZ cameras.

## 5. Lightweight single-object trackers (CSRT/KCF/MOSSE, NanoTrack, LightTrack, MixFormerV2) and detect-then-track hybrids

### Takeaway
A SOT between detections helps most when the detector misses (blur, clutter). The anti-UAV literature consistently uses **detector + local SOT + global re-detection**. On Orin Nano, the cheap options are OpenCV NanoTrack (CPU or CUDA DNN), MOSSE/KCF, and sparse Lucas-Kanade on a few corner points. Heavy transformer SOTs (OSTrack, LoRAT, MixFormerV2-B) are competition-grade but probably too heavy to add on Orin Nano at 30 fps next to the detector (not measured).

### Cited Findings
- NanoTrack V1/V2 runs at >200 fps on an Apple M1 CPU (project claim). — [SiamTrackers / NanoTrack (ecosyste.ms mirror of HonglinChu/SiamTrackers)](https://awesome.ecosyste.ms/projects/github.com%2FHonglinChu%2FSiamTrackers)
- OpenCV ships `TrackerNano` (NanoTrack) with a DNN sample that runs on CPU by default with selectable backends. KCF/CSRT live in the contrib module and were absent from some OpenCV 5 builds. — [OpenCV nanotrack sample](https://sources.debian.org/src/opencv/4.10.0%2Bdfsg-5/samples/dnn/nanotrack_tracker.cpp), [LearnOpenCV object tracking](https://www.learnopencv.com/object-tracking-using-opencv/)
- Detect-then-track on Jetson TX2 (drone, moving camera): YOLOv3 at 18 fps plus GOTURN at 28 fps; the detector re-runs periodically and the tracker fills the gaps. — [tau-adl/Detection_Tracking_JetsonTX2](https://github.com/tau-adl/Detection_Tracking_JetsonTX2)
- WildLive: sparse pyramidal Lucas-Kanade with 5 Harris corners per target, box shifted by the mean displacement. Intermittent YOLO re-detection fixes drift. About 10x faster than ByteTrack/OC-SORT/SORT baselines in their setting. — [WildLive arXiv 2504.10165](https://arxiv.org/html/2504.10165)
- Anti-UAV hybrids from the 2025 survey:

  | Method | Approach | Reported result |
  |---|---|---|
  | SiamAD | YOLOv5 detection + SiamRPN++ | 88.4% DP at 37.1 fps |
  | STFTrack | global re-detection (ID-RCNN, STG-RPN) | 91.2% precision at 12.4 fps |
  | OSTrack + MCJT | motion constraint + adaptive template update | 44 fps |
  | SiamSTA (1st Anti-UAV challenge winner) | spatio-temporal attention + motion estimation | — |
  | CDCF | change detection + three-stage re-detection | strong on fast and small UAVs |

  Hardware is mostly unspecified (desktop GPUs). — [Securing the Skies survey, arXiv 2504.11967](https://arxiv.org/html/2504.11967)
- 2025 Anti-UAV Track-1 winner: detector ensemble + trajectory gate, falling back to the LoRAT SOT when the gate rejects the detection. StrongSiamTracker (4th/3rd place) combines a Siamese tracker with dynamic global detection. Dist-Tracker (Track-3 winner, MOTA 81.32%) uses a YOLOv12-based small-object-aware detector + tracker. — [arXiv 2505.04917](https://arxiv.org/html/2505.04917v1), [StrongSiamTracker CVPRW 2025](https://openaccess.thecvf.com/content/CVPR2025W/Anti-UAV/html/Cui_StrongSiamTracker_A_Siamese_Tracker_with_Dynamic_Global_Detection_for_Robust_CVPRW_2025_paper.html), [Dist-Tracker CVPRW 2025](https://openaccess.thecvf.com/content/CVPR2025W/Anti-UAV/html/Wang_Dist-Tracker_A_Small_Object-aware_Detector_and_Tracker_for_UAV_Tracking_CVPRW_2025_paper.html)

### Inferences
- With an idle GPU and the detector at ~5 ms, the detector itself (on the center crop) can run every frame, so a SOT is a **fallback** rather than the main tracker. Initialize NanoTrack, or MOSSE/KCF for speed, on the last confirmed box. Use it only when the detector misses inside the gate, for at most ~10–15 frames, then require detector confirmation. NanoTrack's backbone is tiny, so CPU on the Orin Nano's A78AE cores is probably fine for 1 target, but it is unmeasured.
- Getting frames into Python for an OpenCV SOT inside DeepStream means mapping NvBufSurface to numpy (pyds `get_nvds_buf_surface` or the pyservicemaker equivalent), which needs RGBA format and costs a copy. Crop only a patch around the target to keep it cheap.

### Gaps
- No Jetson Orin Nano fps measurements found for NanoTrack/NanoTrackV3, LightTrack, MixFormerV2, CSRT or KCF. Commonly quoted KCF ~150+ fps / CSRT ~25 fps figures are x86 numbers whose original source I could not verify.

## 6. Camera ego-motion compensation (known turret angular velocity; global motion compensation like BoT-SORT)

### Takeaway
For a pan-tilt turret, the camera mostly **rotates**. Under pure rotation, image motion is a homography H = K·R·K⁻¹ that does not depend on scene depth, so encoder or motor angles predict the background shift almost exactly. The small-angle approximation is dx ≈ f_px·Δpan and dy ≈ f_px·Δtilt. This is cheaper and more robust against an empty sky than optical-flow GMC. Use it to (a) shift the Kalman prediction and gate, (b) shift the crop ROI, and (c) align frames for motion cues.

### Cited Findings
- Gyro-fused global motion compensation for drone camera servoing: the image displacement caused by camera rotation is estimated from angular rate and removed before tracking. At video rates, rotation causes larger target displacement than translation. — [Tracking Features With Global Motion Compensation for Drone Camera Servoing (HAL)](https://hal.archives-ouvertes.fr/hal-00137430)
- A perspective (homography) model holds when "the background is planar or the camera only rotates". Grid-based keypoints are used so that textureless regions like sky still give a usable homography. — [Global-Local MAV detection, arXiv 2312.11008](https://arxiv.org/pdf/2312.11008)
- BoT-SORT GMC follows OpenCV's video-stabilization approach: keypoints, sparse optical flow with translation-based local outlier rejection, and an affine fit with RANSAC. Sparse matching lets you exclude detected objects from the background estimate. — [BoT-SORT arXiv 2206.14651](https://arxiv.org/pdf/2206.14651)
- GMC cost in a C++ BoT-SORT port: about 4.6 ms for sparse-flow estimation and about 0.04 ms to apply it to boxes. The two tables in that report are not fully consistent. — [viplix3/BoTSORT-cpp performance report](https://github.com/viplix3/BoTSORT-cpp/blob/main/docs/PerformanceReport.md)
- Roboflow guidance: keep GMC enabled for moving cameras (drone, handheld); disable it only for static cameras. — [Roboflow trackers: BoT-SORT](https://trackers.roboflow.com/latest/trackers/botsort/)
- Systems that fuse AHRS ego-motion angles with target-angle tracking exist for pan-tilt trackers. — [KoreaScience 2014](https://koreascience.kr/article/JAKO201409150677142.pdf)

### Inferences
- **Implementation for our turret.** Calibrate K once with an OpenCV checkerboard at the working resolution, or approximate f_px = (W/2)/tan(HFOV/2). The C920's horizontal FOV is roughly 70°, giving f ≈ 1370 px at 1920 wide. Not verified; calibrate.
  - Each frame, read pan/tilt encoder angles at the frame timestamp (latency-matched: UVC + decode adds tens of ms, so log timestamps and interpolate).
  - Compute R between the previous and current frame and warp the previous target state: x' = H·x. This gives the "background-induced" displacement.
  - Run the Kalman filter on the *residual* (target's own) motion, or in angular coordinates: azimuth = pan + atan((u−cx)/f). Then target dynamics are decoupled from turret motion, and the controller can feed forward the target's angular velocity.
- Worked example: turret slewing at 60°/s at 30 fps moves 2°/frame, about 48 px/frame at 1080p. That exceeds a small drone's own size, so IOU-based association (NvDCF/NvSORT/IOU) fails without compensation. This is consistent with the forum report in section 4.
- Optical-flow GMC (cv2.calcOpticalFlowPyrLK on ~200 grid points of a downscaled grey frame, or ECC) is a fallback or cross-check when encoders are unavailable. It degrades on blue sky with no texture, and encoder-based compensation does not have that problem.
- Rolling shutter: during a fast pan, rows are exposed at different times, which skews the image. Encoder compensation per frame is still fine for prediction; the skew mostly affects box shape.

### Gaps
- I found no published turret or anti-UAV system that documents encoder-based prediction with code. The approach rests on standard rotation-homography geometry, not on an anti-UAV source.
- C920/U20CAM intrinsics and readout time were not sourced.

## 7. Motion-based detection cues (frame differencing, background subtraction) with a moving camera

### Takeaway
Motion cues help a lot for tiny drones once frames are ego-motion aligned. The 2025 Anti-UAV Track-1 winner gained AP simply by stacking frame differences as extra input channels. With a moving turret you must align first (homography from encoders or keypoints), and parallax, trees and clouds still create false motion. Treat motion as a candidate generator or a confirmation cue, not as a standalone detector.

### Cited Findings
- Input cat(x_t, x_t − x_{t−1}, x_t − x_{t−2}) (frame difference) improved YOLO AP50 on every fold, e.g. fold 4: 67.0 → 72.7. Farneback optical-flow channels were also tested. HSV augmentation had to be disabled for the stacked inputs. — [arXiv 2505.04917](https://arxiv.org/html/2505.04917v1)
- Global-Local MAV detection pipeline: motion compensation (homography with grid keypoints), then frame-difference segmentation, then classification. — [arXiv 2312.11008](https://arxiv.org/pdf/2312.11008)
- Homography-based GMC followed by dual-interval (short/long-term) temporal differencing, for UAV ego-motion and jitter. — [arXiv 2605.22605](https://arxiv.org/html/2605.22605)
- Dynamic backgrounds (trees) produce false moving-object detections, so camera motion compensation is needed for background modeling on a moving platform. — [arXiv 1712.09162](https://arxiv.org/pdf/1712.09162.pdf)
- Standard background subtraction and optical flow were not good enough for small UAVs in hard conditions; regression-based motion compensation beat Lucas-Kanade on complex backgrounds. — [Flying Objects Detection from a Single Moving Camera, arXiv 1411.7715](https://arxiv.org/pdf/1411.7715)
- YOLOMG fuses appearance with pixel-level motion for drone-to-drone detection. It notes that small-drone motion is hard to separate from background motion when the camera moves. — [YOLOMG arXiv 2503.07115](https://arxiv.org/html/2503.07115v1)

### Inferences
- A cheap first version on the center crop only: warp the previous crop with the encoder-predicted shift, take the absolute difference, threshold, then blob-detect. Use blobs to (a) confirm low-confidence detections inside the gate and (b) propose re-acquisition ROIs when the detector misses. On a 640x640 crop with cv2 (or VPI on GPU) this should cost a few ms.
- Retraining YOLO with frame-difference channels requires a temporal dataset (video sequences such as Anti-UAV410 or DUT tracking sequences) and a custom DeepStream preprocessing step (nvdspreprocess custom tensor function). This is a larger engineering effort.

### Gaps
- No Jetson timing for motion-compensated differencing in these papers.

## 8. Anti-UAV challenge approaches, false-positive reduction (birds, clutter), hard negatives, sanity filters, confidence hysteresis

### Takeaway
Winning anti-UAV systems share a pattern: a strong small-object detector (P2 head, high resolution), a temporal prior (trajectory gate, SOT fallback, global re-detection after loss), and data hygiene (label cleaning, motion cues). For our full-frame false-positive boxes, the fix is mostly data and gating: hard-negative mining on close cluttered scenes, box-size and aspect-ratio limits, and confidence hysteresis tied to the track.

### Cited Findings
- 4th Anti-UAV (CVPR 2025) Track-1 winner (AOA 73.23 vs 73.08 for 2nd), as described in the paper:
  - Detector ensemble (YOLOv11x + P2 + AFPN; Cascade R-CNN, PAA, RepPoints, DINO at 1280x1024) merged with WBF (IoU 0.5, skip 0.3).
  - Keep only the highest-confidence box, and declare "target absent" below 0.1.
  - Frame-difference input channels and a trajectory-constrained gate, with LoRAT SOT as fallback.
  - Correcting ~5% of labels gave +1.5 AP. Sampling training frames at stride 5 was slightly better than using all frames (67.1 vs 66.5 AP50).

  — [arXiv 2505.04917](https://arxiv.org/html/2505.04917v1)
- 4th Anti-UAV workshop: CVPR 2025 (Nashville). Kept the 410-sequence benchmark and added multi-UAV tracking; thermal-IR tiny UAVs. — [anti-uav.github.io](https://anti-uav.github.io), [CodaLab Track-1](https://codalab.lisn.upsaclay.fr/competitions/21688)
- 3rd Anti-UAV challenge report (methods and results). — [arXiv 2305.07290](https://arxiv.org/pdf/2305.07290)
- DUT Anti-UAV detection results reach mAP50 0.971 (YOLOv8 + ghost conv + EMA + DCNv2), 0.934 on Det-Fly. YOLOv7-tiny variant: 0.932 at 104 fps. The survey warns these numbers are not comparable across papers. Combining Drone-vs-Bird with bird datasets improves UAV vs bird discrimination; clutter, occlusion and swarms remain weak spots. — [Securing the Skies survey, arXiv 2504.11967](https://arxiv.org/html/2504.11967)
- High-confidence false positives on drone-like structures were observed. Confidence drops under contrast changes motivated a dual-threshold tracker (high threshold to start, low threshold kept only if it matches the previous track). — [arXiv 2502.05292](https://arxiv.org/html/2502.05292)
- ROI-limited inference eliminated FPs outside the ROI but not inside it. — [NVIDIA forum](https://forums.developer.nvidia.com/t/using-nvdspreprocess-for-improved-small-object-detection/267472)

### Inferences
- **Full-frame "UAV" boxes on close cluttered scenes** probably come from the indoor Roboflow sets, which contain close-up drones filling the frame, and from a lack of negatives. Fixes, in order of effort:
  1. Box-size sanity filter in the probe: reject boxes with width or height > ~40–50% of the frame, or area > ~20%. In a counter-UAV turret, targets that large mean "already overhead"; tune for your use case.
  2. Aspect-ratio filter: drones are roughly 0.5–3:1 w/h; reject extreme ratios.
  3. Hard-negative mining: record field footage without drones (clutter, people, birds, trees, sky with clouds) and add the frames where the model fires as background images (empty labels) in YOLO training. Ultralytics accepts images without label files as negatives.
  4. Add bird datasets as negatives (or a second "bird" class) per the survey's Drone-vs-Bird finding.
  5. Remove or down-weight the close-up indoor images if the operational range is mid to far.
- **Confidence hysteresis tied to the lock:**
  - Acquire only after k-of-n frames, e.g. 3 of 5 with conf ≥0.5 and consistent motion.
  - While locked, accept conf ≥0.15–0.25 inside the predicted gate (ByteTrack-style).
  - Coast up to N frames, then release.
  - Never switch targets unless the new candidate wins for several frames.
- For DeepStream: set nvinfer `pre-cluster-threshold` low (~0.1–0.15) so low-confidence candidates reach the probe, and do the thresholding and hysteresis in Python. Setting the threshold high in nvinfer throws away the low-score boxes that ByteTrack-style logic needs.

### Gaps
- No quantified FP-reduction numbers for size/aspect filters or hard-negative mining specific to drones.

## 9. Camera settings: short exposure, global vs rolling shutter, higher fps, autofocus off

### Takeaway
Motion blur from turret slewing is probably the largest single cause of detector misses that we can fix without new hardware. Fix exposure to a short value (a few ms), disable auto-exposure and autofocus (the firmware ignores manual values while auto is on), and compensate with gain and light. A global-shutter, higher-fps camera (60–120 fps) is the real hardware fix for rolling-shutter skew and per-frame displacement.

### Cited Findings
- On the C920, auto exposure must be turned off before `exposure_absolute` takes effect (`exposure_auto=1` then `exposure_absolute=...`). The same applies to focus (`focus_auto=0` then `focus_absolute=...`). The camera firmware refuses manual exposure/focus values while the corresponding auto mode is on. On newer kernels the control names may differ (`focus_automatic_continuous`, `auto_exposure`, `exposure_time_absolute`). — [mainsail-crew/crowsnest issue 96](https://www.github.com/mainsail-crew/crowsnest/issues/96), [NVIDIA forum: exposure with v4l2src](https://forums.developer.nvidia.com/t/controlling-exposure-and-white-balance-with-gstreamer-and-v4l2src/292523), [gist C920 v4l2 settings](https://gist.github.com/paolobarbolini/01bee1fe55ddfcdf690d3e8c1876229a)
- V4L2 camera control reference: `exposure_absolute` is in 100 µs units, and manual focus changes while autofocus is on are undefined. — [Linux kernel V4L2 camera controls](https://docs.kernel.org/6.3/_sources/userspace-api/media/v4l/ext-ctrls-camera.rst.txt)
- JetsonHacks USB-Camera repo: V4L2/GStreamer samples for Jetson, tested with a C920. — [jetsonhacks/USB-Camera](https://WWW.GITHUB.COM/jetsonhacks/USB-Camera)
- USB camera manual settings guide (exposure, gain, focus via v4l2-ctl). — [Univ. Melbourne ASClinic USB camera settings](https://people.eng.unimelb.edu.au/pbeuchat/asclinic/software/building_block_usb_camera_settings.html), [Kurokesu manual USB camera settings](https://kurokesu.com/main/2016/01/16/manual-usb-camera-settings-in-linux)

### Inferences
- Blur estimate, using f ≈ 1370 px at 1080p and a turret at 60°/s:
  - At 33 ms auto exposure: about 1.0° × 24 px/° ≈ 48 px of smear, many times a small drone's width.
  - At 2 ms (`exposure_absolute=20`): about 3 px.
  - Even 5 ms (`exposure_absolute=50`) cuts blur about 6x versus auto in dim light.
  - The C920 drops fps in auto-exposure low light (exposure_auto_priority), so also set `exposure_auto_priority=0` (or `exposure_dynamic_framerate=0`) to keep 30 fps. Not sourced; verify with `v4l2-ctl -l`.
- Suggested startup commands, to run from Python before starting the pipeline:

  ```
  v4l2-ctl -d /dev/video0 -c exposure_auto=1 -c exposure_absolute=30 -c gain=128 \
           -c focus_auto=0 -c focus_absolute=0 -c exposure_auto_priority=0
  ```

  `focus_absolute=0` means infinity on the C920; drones are far away. Adjust names to the `v4l2-ctl -L` output.
- **720p vs 1080p:** on the C920 both are MJPEG at 30 fps. For the center-crop strategy, 1080p gives more pixels on target, so prefer 1080p + crop over 720p full-frame. Check whether the U20CAM offers 60+ fps at 720p, which would halve per-frame displacement and blur.
- **Hardware upgrade path:** a global-shutter USB3 or MIPI CSI camera (e.g. AR0234- or IMX296-class sensors), ≥60 fps, with a narrower-FOV lens. Longer focal length puts more pixels on a distant drone and is the cheapest "resolution" boost for a turret that can point. On Jetson, MIPI CSI avoids MJPEG decode latency.

### Gaps
- No sourced readout or rolling-shutter timing for the C920/U20CAM, and no sourced C920 FOV. Neither did I verify which of our cameras offer manual exposure ranges below 1 ms.

## 10. Recommendations for OUR pipeline (ordered by impact/effort)

### Takeaway
Do these first: fix the camera exposure and focus, add a native-resolution center crop as a second ROI (batch 2), replace the "highest confidence" pick with a gated single-target Kalman filter fed by turret encoder angles, and add box sanity filters plus hard-negative data. These are cheap, fit easily in the 33 ms budget, and directly address all three known issues (full-frame FPs, small-drone shrinkage, turret motion and blur). Larger models, P2, motion channels and SOT fallback come next.

### Cited Findings
(See sections 1–9 for sources; key supports below.)
- Static nvdspreprocess ROIs + `input-tensor-meta=1` are supported; dynamic ROIs need custom work. — [nvdspreprocess docs](https://docs.nvidia.com/metropolis/deepstream/dev-guide/text/DS_plugin_gst-nvdspreprocess.html), [NVIDIA forum](https://forums.developer.nvidia.com/t/how-to-dynamically-update-roi-in-deepstream-without-restarting-the-application/317752)
- 640→1280 input beats adding P2 (+25% vs +6%). — [preprints.org 202603.0990](https://www.preprints.org/manuscript/202603.0990)
- Trajectory gating and frame-difference cues won the 2025 Anti-UAV Track-1. — [arXiv 2505.04917](https://arxiv.org/html/2505.04917v1)
- INT8 saves only ~1 ms over FP16 for nano YOLO at 640 on Orin Nano. — [jetson-orin-nano-benchmarks](https://github.com/hokwangchoi/jetson-orin-nano-benchmarks)

### Inferences
Ordered list. Each item gives impact, effort, and expected cost per frame on the Orin Nano.

1. **Camera settings** (high impact, ~1 h effort, zero runtime cost). Set manual exposure 2–5 ms, raise gain, autofocus off with focus at infinity, and `exposure_auto_priority=0` so the camera keeps 30 fps. Use 1080p. This directly reduces turret-motion blur (section 9).
2. **Single-target lock logic in the Python probe** (high impact, ~0.5–1 day, <0.5 ms):
   - Constant-velocity Kalman filter on angular coordinates, built from turret encoder angles plus the pixel offset, so turret motion is compensated by construction.
   - Gate detections by predicted position and size.
   - Acquire at conf ≥0.5 with k-of-n confirmation; keep the lock at conf ≥0.15–0.25 inside the gate.
   - Coast 15–30 frames on misses, then re-acquire on the full frame.
   - Set nvinfer `pre-cluster-threshold` to ~0.1 so low-score candidates reach the probe.
   - Leave nvtracker off, or use it only for display.
3. **False-positive filters + data** (high impact, filters 1 h, data 1–2 days, ~0 ms). Reject boxes wider or taller than ~40–50% of the frame, or with extreme aspect ratio. Mine hard negatives from our own field and indoor footage (empty-label images), add bird negatives, and reconsider the close-up indoor Roboflow images.
4. **Native-resolution center crop as a 2nd ROI** (high impact for small/distant drones, ~0.5–1 day, roughly +4–5 ms). Use nvdspreprocess with static ROIs [full frame letterboxed, 640x640 center crop at native 1080p scale]. Build the TensorRT engine with batch 2, merge in the probe, and prefer crop detections near center. Fine-tune YOLO with native-scale 640 crops from 1080p frames so train and inference scales match.
5. **Retrain at higher resolution and/or with P2** (medium-high impact, 1–2 days of training, +6–15 ms). YOLO26n or YOLO11n at 960 full frame, or a P2 variant (`yolo26n-p2.yaml`) on the 640 crop. Benchmark with trtexec FP16; stay FP16 and skip INT8 unless the budget forces it.
6. **Dynamic crop following the predicted target** (medium impact beyond item 4, 2–4 days, same cost as item 4). Either a custom nvdspreprocess lib reading ROI coordinates written by the Python probe, or a synthetic-object + secondary-mode detector (back-to-back-detectors pattern). Useful when the turret lags a fast target and it drifts off-center.
7. **Motion confirmation on the crop** (medium impact against clutter and birds, 1–2 days, ~2–5 ms CPU/VPI). Shift the previous crop by the encoder-predicted displacement, take the absolute difference, and use blobs to confirm low-confidence gated detections or to propose re-acquisition ROIs. Longer-term: retrain with frame-difference input channels, as the Anti-UAV 2025 winner did (needs video training data and a custom preprocessing step).
8. **SOT fallback during detector misses** (medium-low impact once items 1–4 are done, 1–2 days, a few ms CPU). OpenCV `TrackerNano` (NanoTrack) or MOSSE/KCF on a patch around the last box. Run it only while coasting, for at most ~15 frames, and require detector re-confirmation. Alternative: LK sparse flow on a few corners (WildLive).
9. **Tiling / SAHI for acquisition mode only** (low-medium impact, 1 day, about +15–25 ms, so use only when no target is locked). 3x2 tiles at 1080p.
10. **Hardware** (high impact, cost and time). Global-shutter camera at ≥60 fps with a narrower FOV lens (or a zoom camera) on MIPI CSI. This removes rolling-shutter skew, halves per-frame displacement and blur, and puts more pixels on target.

Too heavy for Orin Nano at 30 fps alongside detection (inference from desktop-GPU reports, not measured):
- Detector ensembles with WBF (Anti-UAV 2025 winner).
- Transformer SOTs (OSTrack, LoRAT, MixFormerV2-B).
- NvDeepSORT with a Re-ID net (pointless for one target).
- Full SAHI every frame at 1080p.
- YOLO s/m models at 1280.

### Gaps
- All Orin Nano latency estimates for batch-2, 960/1280 and P2 models are extrapolations from ~5 ms per 640 inference. Benchmark them on the device (trtexec + DeepStream `latency` measurement).
- No source validates the specific NvDCF parameter values suggested in section 4 for drones.
