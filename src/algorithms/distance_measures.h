#ifndef DISTANCEMEASURES_HMT_DISTANCE_MEASURES_H
#define DISTANCEMEASURES_HMT_DISTANCE_MEASURES_H

#include <cmath>
#include "util.h"
#include <assert.h>

inline float abs(const Vec3D &a) {
    return sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
}

inline float euclid(const Vec3D &a, const Vec3D &b) {
    return sqrtf(std::powf(a.x - b.x, 2) + std::powf(a.y - b.y, 2) + std::powf(a.z - b.z, 2));
}

inline float euclid(const Quaternion_ &a) {
    return sqrtf(std::powf(a.w, 2) + std::powf(a.x, 2) + std::powf(a.y, 2) + std::powf(a.z, 2));
}

inline float squared_euclid(const Vec3D &a, const Vec3D &b) {
    return pow(a.x - b.x, 2) + pow(a.y - b.y, 2) + pow(a.z - b.z, 2);
}

inline float manhattan(const Vec3D &a, const Vec3D &b) {
    return std::abs(a.x - b.x) + std::abs(a.y - b.y) + std::abs(a.z - b.z);
}

inline float minkowski(const Vec3D &a, const Vec3D &b, const float p = 3) {
    return std::pow(
        std::pow(std::abs(a.x - b.x), p) + std::pow(std::abs(a.y - b.y), p) + std::pow(std::abs(a.z - b.z), p),
        1 / p);
}

inline float maximum_norm(const Vec3D &a, const Vec3D &b) {
    return std::max(std::abs(a.x - b.x), std::max(std::abs(a.y - b.y), std::abs(a.z - b.z)));
}

inline float minimum_distance(const Vec3D &a, const Vec3D &b) {
    return std::min(std::abs(a.x - b.x), std::min(std::abs(a.y - b.y), std::abs(a.z - b.z)));
}

inline float canberra_distance(const Vec3D &a, const Vec3D &b) {
    return std::abs(a.x - b.x) / (std::abs(a.x) + std::abs(b.x)) +
           std::abs(a.y - b.y) / (std::abs(a.y) + std::abs(b.y)) +
           std::abs(a.z - b.z) / (std::abs(a.z) + std::abs(b.z));
}

inline float scalar_product(const Vec3D &a, const Vec3D &b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline float cosine_similarity(const Vec3D &a, const Vec3D &b) {
    return scalar_product(a, b) / (abs(a) * abs(b));
}

inline float cosine_distance1(const Vec3D &a, const Vec3D &b) {
    return 1 - cosine_similarity(a, b);
}

inline float cosine_distance2(const Vec3D &a, const Vec3D &b) {
    float cos_sim = cosine_similarity(a, b);
    if (cos_sim < -1.0f) cos_sim = -1.0f;
    else if (cos_sim > 1.0f) cos_sim = 1.0f;
    return std::acos(cos_sim);
}

inline float hamming_distance(const Vec3D &a, const Vec3D &b) {
    return static_cast<float>(((a.x - b.x) <= 0.1f) + ((a.y - b.y) <= 0.1f) + ((a.z - b.z) <= 0.1f));
}

constexpr float TWO_PI = 2.0f * PI;

// 3.2 Euclidean Distance between the Euler Angles
inline float d(const float a, const float b) {
    return std::min(std::abs(a - b), TWO_PI - std::abs(a - b));
}

inline float
ea_phi_1(const EulerAngles *first, const EulerAngles *second, const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i]) {
            float pitch_diff = d(first[i].pitch, second[i].pitch);
            float roll_diff = d(first[i].roll, second[i].roll);
            float yaw_diff = d(first[i].yaw, second[i].yaw);
            distance += pitch_diff * pitch_diff + roll_diff * roll_diff + yaw_diff * yaw_diff;
        }
    }
    return distance;
}

inline float
ea_phi_1_w(const EulerAngles *first, const EulerAngles *second, const std::array<float, JOINT_COUNT> &jointW) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        float pitch_diff = d(first[i].pitch, second[i].pitch);
        float roll_diff = d(first[i].roll, second[i].roll);
        float yaw_diff = d(first[i].yaw, second[i].yaw);
        distance += jointW[i] * (pitch_diff * pitch_diff + roll_diff * roll_diff + yaw_diff * yaw_diff);
    }
    return distance;
}


// NOT FOR BENCHMARKING!!
inline float
q_phi_1(const Quaternion_ *first, const Quaternion_ *second, const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i]) {
            EulerAngles a = ToEulerAngles(first[i]);
            EulerAngles b = ToEulerAngles(second[i]);
            distance += sqrtf(
                std::pow(d(a.pitch, b.pitch), 2) + std::pow(d(a.roll, b.roll), 2) +
                std::pow(d(a.yaw, b.yaw), 2));
        }
    }
    return distance;
}

// NOT FOR BENCHMARKING!!
inline float
q_phi_1_w(const Quaternion_ *first, const Quaternion_ *second, const std::array<float, JOINT_COUNT> &jointW) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        EulerAngles a = ToEulerAngles(first[i]);
        EulerAngles b = ToEulerAngles(second[i]);
        distance += jointW[i] * sqrtf(
            std::pow(d(a.pitch, b.pitch), 2) + std::pow(d(a.roll, b.roll), 2) +
            std::pow(d(a.yaw, b.yaw), 2));
    }
    return distance;
}

// 3.3 Norm of the Difference of Quaternion_s
inline float q_min(const Quaternion_ &q1, const Quaternion_ &q2) {
    return std::min(euclid(q1 - q2), euclid(q1 + q2));
}

inline float
q_phi_2(const Quaternion_ *first, const Quaternion_ *second, const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += q_min(first[i], second[i]);
    }
    return distance;
}

inline float
q_phi_2_weight(const Quaternion_ *first, const Quaternion_ *second,
               const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += jointWeights[i] * q_min(first[i], second[i]);
    }
    return distance;
}

// 3.4 Inner Product of Unit Quaternion_s
inline float
q_phi_3(const Quaternion_ *first, const Quaternion_ *second, const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        const float product = std::min(1.0f, std::abs(first[i] * second[i]));
        if (selectedJoints[i])
            distance += std::acosf(product);
    }
    assert(!std::isnan(distance));
    return distance;
}

inline float
q_phi_3_weight(const Quaternion_ *first, const Quaternion_ *second,
               const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        const float product = std::min(1.0f, std::abs(first[i] * second[i]));
        distance += jointWeights[i] * std::acosf(std::abs(product));
    }
    return distance;
}

// Metrics for 3D Rotations: Comparison and Analysis Du Q. Huynh: phi_4 Formel 20
inline float
q_phi_4(const Quaternion_ *first, const Quaternion_ *second, const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += 1 - std::abs(first[i] * second[i]);
    }
    return distance;
}

inline float
q_phi_4_weighted(const Quaternion_ *first, const Quaternion_ *second,
                 const std::array<float, JOINT_COUNT> joint_weights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += joint_weights[i] * (1 - std::abs(first[i] * second[i]));
    }
    return distance;
}

// Euclid distance on Vectors
inline float v_euclid(const Vec3D *first, const Vec3D *second, const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += euclid(first[i], second[i]);
    }
    return distance;
}

inline float v_euclid_weighted(const Vec3D *first, const Vec3D *second,
                               const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += jointWeights[i] * euclid(first[i], second[i]);
    }
    return distance;
}

// Manhattan distance on Vectors
inline float v_manhattan(const Vec3D *first, const Vec3D *second, const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += manhattan(first[i], second[i]);
    }
    return distance;
}

inline float v_manhattan_weighted(const Vec3D *first, const Vec3D *second,
                                  const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += jointWeights[i] * manhattan(first[i], second[i]);
    }
    return distance;
}

// Minkowski

inline float v_minkowski(const Vec3D *first, const Vec3D *second,
                         const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += minkowski(first[i], second[i]);
    }
    return distance;
}

inline float v_minkowski_weighted(const Vec3D *first, const Vec3D *second,
                                  const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += jointWeights[i] * minkowski(first[i], second[i]);
    }
    return distance;
}

// Maximum norm
inline float v_max_norm(const Vec3D *first, const Vec3D *second,
                        const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += maximum_norm(first[i], second[i]);
    }
    return distance;
}

inline float v_max_norm_weighted(const Vec3D *first, const Vec3D *second,
                                 const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += jointWeights[i] * maximum_norm(first[i], second[i]);
    }
    return distance;
}

// Minimum distance
inline float v_minimum_distance(const Vec3D *first, const Vec3D *second,
                                const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += minimum_distance(first[i], second[i]);
    }
    return distance;
}

inline float v_minimum_distance_weighted(const Vec3D *first, const Vec3D *second,
                                         const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += jointWeights[i] * minimum_distance(first[i], second[i]);
    }
    return distance;
}

// Canberra distance
inline float v_canberra_distance(const Vec3D *first, const Vec3D *second,
                                 const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += canberra_distance(first[i], second[i]);
    }
    return distance;
}

inline float v_canberra_distance_weighted(const Vec3D *first, const Vec3D *second,
                                          const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += jointWeights[i] * canberra_distance(first[i], second[i]);
    }
    return distance;
}

// Cosine similarity
inline float v_cosine_similarity(const Vec3D *first, const Vec3D *second,
                                 const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += cosine_similarity(first[i], second[i]);
    }
    return distance;
}

inline float v_cosine_similarity_weighted(const Vec3D *first, const Vec3D *second,
                                          const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += jointWeights[i] * cosine_similarity(first[i], second[i]);
    }
    return distance;
}

// Cosine distance
inline float v_cosine_distance1(const Vec3D *first, const Vec3D *second,
                                const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += cosine_distance1(first[i], second[i]);
    }
    return distance;
}

inline float v_cosine_distance1_weighted(const Vec3D *first, const Vec3D *second,
                                         const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += jointWeights[i] * cosine_distance1(first[i], second[i]);
    }
    return distance;
}

// Cosine distance 2
inline float v_cosine_distance2(const Vec3D *first, const Vec3D *second,
                                const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += cosine_distance2(first[i], second[i]);
    }
    return distance;
}

inline float v_cosine_distance2_weighted(const Vec3D *first, const Vec3D *second,
                                         const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += jointWeights[i] * cosine_distance2(first[i], second[i]);
    }
    return distance;
}

// hamming distance
inline float v_hamming_distance(const Vec3D *first, const Vec3D *second,
                                const std::array<bool, JOINT_COUNT> &selectedJoints) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (selectedJoints[i])
            distance += hamming_distance(first[i], second[i]);
    }
    return distance;
}

inline float v_hamming_distance_weighted(const Vec3D *first, const Vec3D *second,
                                         const std::array<float, JOINT_COUNT> &jointWeights) {
    float distance = 0.0f;
    for (int i = 0; i < JOINT_COUNT; ++i) {
        distance += jointWeights[i] * hamming_distance(first[i], second[i]);
    }
    return distance;
}

#endif
