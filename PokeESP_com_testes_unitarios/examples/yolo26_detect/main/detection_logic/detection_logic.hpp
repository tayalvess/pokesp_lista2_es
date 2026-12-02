#pragma once

#include <cstddef>

namespace pokedex {

struct DetectionCandidate {
    float score;
    int category;
    float box[4];  // x1, y1, x2, y2 no espaço de entrada do modelo
};

struct SelectedDetection {
    float score;
    int category;
    int box[4];
};

// Seleciona a detecção válida de maior confiança.
// Retorna false quando não há detecção elegível.
bool select_best_detection(
    const DetectionCandidate* detections,
    std::size_t detection_count,
    int class_count,
    float minimum_score,
    SelectedDetection* selected);

}  // namespace pokedex
