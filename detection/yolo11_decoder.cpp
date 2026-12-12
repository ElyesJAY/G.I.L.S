// DÉCODEUR YOLO11 pour DeepStream (nvinfer).
//
// Le modèle YOLO11 sort un gros tableau de nombres "output0" de forme [1, 4 + nb_classes, 8400]:
// pour chacune des 8400 positions ("ancres") il donne cx, cy, w, h (en pixels du réseau 640x640)
// puis un score par classe. DeepStream ne sait pas lire ce format: ce fichier le traduit en boîtes.
//
// Ce décodeur ne fait que : lire les scores, éliminer ceux sous le seuil de confiance, convertir
// (cx, cy, w, h) en (gauche, haut, largeur, hauteur). La fusion des doublons (NMS) est faite par
// nvinfer (cluster-mode=2).
//
// Compilation :  bash scripts/compile_yolo_decoder.sh        (sur la Jetson)
// Utilisation (écrite automatiquement par detection/inference_config.py) :
//     parse-bbox-func-name=NvDsInferParseYolo11
//     custom-lib-path=<chemin du projet>/detection/libyolo11_decoder.so

#include <algorithm>
#include <cstdio>
#include <vector>

#include "nvdsinfer_custom_impl.h"

extern "C" bool NvDsInferParseYolo11(std::vector<NvDsInferLayerInfo> const &outputLayersInfo,
                                     NvDsInferNetworkInfo const &networkInfo,
                                     NvDsInferParseDetectionParams const &detectionParams,
                                     std::vector<NvDsInferParseObjectInfo> &objectList)
{
    if (outputLayersInfo.empty()) {
        fprintf(stderr, "NvDsInferParseYolo11: no output layer\n");
        return false;
    }

    const NvDsInferLayerInfo &layer = outputLayersInfo[0];
    const float *data = static_cast<const float *>(layer.buffer);
    if (!data || layer.inferDims.numDims < 2) {
        fprintf(stderr, "NvDsInferParseYolo11: bad output tensor\n");
        return false;
    }

    // Batch dim is excluded from inferDims: [C, N] (Ultralytics) or [N, C] (transposed export).
    const int d0 = layer.inferDims.d[0];
    const int d1 = layer.inferDims.d[1];
    const bool channelMajor = d0 < d1;  // [C, N]
    const int channels = channelMajor ? d0 : d1;
    const int anchors = channelMajor ? d1 : d0;
    const int numClasses = channels - 4;
    if (numClasses < 1) {
        fprintf(stderr, "NvDsInferParseYolo11: unexpected channels=%d\n", channels);
        return false;
    }

    const float netW = static_cast<float>(networkInfo.width);
    const float netH = static_cast<float>(networkInfo.height);

    auto at = [&](int c, int i) -> float {
        return channelMajor ? data[c * anchors + i] : data[i * channels + c];
    };

    objectList.reserve(128);

    for (int i = 0; i < anchors; ++i) {
        int bestCls = 0;
        float bestScore = at(4, i);
        for (int c = 1; c < numClasses; ++c) {
            const float s = at(4 + c, i);
            if (s > bestScore) {
                bestScore = s;
                bestCls = c;
            }
        }

        const float thr = (static_cast<size_t>(bestCls) < detectionParams.perClassPreclusterThreshold.size())
                              ? detectionParams.perClassPreclusterThreshold[bestCls]
                              : 0.25f;
        if (bestScore < thr)
            continue;

        const float cx = at(0, i);
        const float cy = at(1, i);
        const float w = at(2, i);
        const float h = at(3, i);

        float left = cx - 0.5f * w;
        float top = cy - 0.5f * h;
        float right = cx + 0.5f * w;
        float bottom = cy + 0.5f * h;

        left = std::max(0.f, std::min(left, netW - 1.f));
        top = std::max(0.f, std::min(top, netH - 1.f));
        right = std::max(left + 1.f, std::min(right, netW));
        bottom = std::max(top + 1.f, std::min(bottom, netH));

        // {} met tous les champs à zéro, dont rotation_angle (ajouté dans DeepStream 9.2) :
        // sans ça, l'angle contient n'importe quoi et les boîtes s'affichent penchées.
        NvDsInferParseObjectInfo obj{};
        obj.classId = static_cast<unsigned int>(bestCls);
        obj.detectionConfidence = bestScore;
        obj.left = left;
        obj.top = top;
        obj.width = right - left;
        obj.height = bottom - top;
        objectList.push_back(obj);
    }

    return true;
}

CHECK_CUSTOM_PARSE_FUNC_PROTOTYPE(NvDsInferParseYolo11);
