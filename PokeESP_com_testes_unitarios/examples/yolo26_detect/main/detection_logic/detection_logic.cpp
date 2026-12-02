#include "detection_logic.hpp"

#include <cmath>

namespace pokedex {

bool select_best_detection(
    const DetectionCandidate* detections,
    std::size_t detection_count,
    int class_count,
    float minimum_score,
    SelectedDetection* selected) {

    if (detections == nullptr || selected == nullptr ||
        detection_count == 0 || class_count <= 0 ||
        !std::isfinite(minimum_score) ||
        minimum_score < 0.0f || minimum_score > 1.0f) {
        return false;
    }

    bool found = false;
    float best_score = -1.0f;
    SelectedDetection best{};

    for (std::size_t i = 0; i < detection_count; ++i) {
        const DetectionCandidate& candidate = detections[i];

        // Confiança e classe precisam estar dentro dos domínios válidos.
        if (!std::isfinite(candidate.score) ||
            candidate.score < 0.0f || candidate.score > 1.0f ||
            candidate.category < 0 || candidate.category >= class_count) {
            continue;
        }

        if (candidate.score > best_score) {
            best_score = candidate.score;
            best.score = candidate.score;
            best.category = candidate.category;
            for (int coordinate = 0; coordinate < 4; ++coordinate) {
                best.box[coordinate] = static_cast<int>(candidate.box[coordinate]);
            }
            found = true;
        }
    }

    if (!found || best_score < minimum_score) {
        return false;
    }

    *selected = best;
    return true;
}

}  // namespace pokedex
