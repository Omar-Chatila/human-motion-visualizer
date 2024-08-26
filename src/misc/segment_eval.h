#ifndef DISTANCEMEASURESHMT_SEGMENT_EVAL_H
#define DISTANCEMEASURESHMT_SEGMENT_EVAL_H

#include <vector>
#include <array>

inline void PrepareData(const std::array<int, 10> &values, int *data_reg) {
    for (int i = 0; i < 10; i++) {
        data_reg[i] = std::max(values[i], 0);
    }
    for (int i = 2; i < 10; i++) {
        data_reg[i] -= values[i - 2];
    }
}

inline void
calculateIntervals(const std::array<int, 10> &values, std::array<int, 5> &input, std::array<int, 5> &reference) {
    for (size_t i = 0; i < 5; ++i) {
        input[i] = values[i * 2];
        reference[i] = values[i * 2 + 1];
    }
}

inline std::vector<std::pair<int, int> > createIntervals(const std::array<int, 5> &values) {
    std::vector<std::pair<int, int> > pairs;
    pairs.reserve(5);
    pairs.emplace_back(0, values[0]);
    for (size_t i = 0; i < values.size() - 1; ++i) {
        pairs.emplace_back(values[i], values[i + 1]);
    }
    return pairs;
}

inline float calculate_IoU(const std::pair<int, int> &segment1, const std::pair<int, int> &segment2) {
    const int intersection_start = std::max(segment1.first, segment2.first);
    const int intersection_end = std::min(segment1.second, segment2.second);
    const int intersection = std::max(0, intersection_end - intersection_start);

    const int union_start = std::min(segment1.first, segment2.first);
    const int union_end = std::min(segment1.second, segment2.second);
    const int _union = union_end - union_start;

    const float intersectionOverUnion = _union != 0
                                            ? static_cast<float>(intersection) / static_cast<float>(_union)
                                            : 0.0f;
    return intersectionOverUnion;
}

inline float alignmentScore(const std::array<int, 5> &in_values, const std::array<int, 5> &ref_values) {
    std::vector<std::pair<int, int> > inp = createIntervals(in_values);
    std::vector<std::pair<int, int> > ref = createIntervals(ref_values);

    float totalLength = 0.0f;
    float weightedScore = 0.0f;

    for (int i = 0; i < 5; i++) {
        const auto intervalLength = static_cast<float>(inp[i].second - inp[i].first);
        const float iou = calculate_IoU(inp[i], ref[i]);
        weightedScore += intervalLength * iou;
        totalLength += intervalLength;
    }

    return totalLength != 0 ? weightedScore / totalLength : 0.0f;
}

#endif //DISTANCEMEASURESHMT_SEGMENT_EVAL_H
