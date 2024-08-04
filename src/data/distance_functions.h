#ifndef DISTANCEMEASURESHMT_DISTANCE_FUNCTIONS_H
#define DISTANCEMEASURESHMT_DISTANCE_FUNCTIONS_H

#include "distance_measures.h"
#include "error_distances.h"

static std::function<float(const Quaternion_ *, const Quaternion_ *,
                           const std::array<bool, JOINT_COUNT> &selectedJ)> selectFunctions[] = {
    q_phi_1,
    q_phi_2,
    q_phi_3,
    q_phi_4
};
static std::function<float(const Quaternion_ *, const Quaternion_ *,
                           const std::array<float, JOINT_COUNT> &selectedJ)> weightFunctions[] = {
    q_phi_1_w,
    q_phi_2_weight,
    q_phi_3_weight,
    q_phi_4_weighted
};

static std::function<float(const Vec3D *, const Vec3D *,
                           const std::array<bool, JOINT_COUNT> &selectedJ)> selectVecFunctions[] = {
    v_euclid, v_manhattan, v_minkowski, v_max_norm, v_minimum_distance,
    v_canberra_distance, v_cosine_similarity, v_cosine_distance1, v_cosine_distance2, v_hamming_distance
};

static std::function<float(const Vec3D *, const Vec3D *,
                           const std::array<float, JOINT_COUNT> &selectedJ)> weightVecFunctions[] = {
    v_euclid_weighted, v_manhattan_weighted, v_minkowski_weighted, v_max_norm_weighted, v_minimum_distance_weighted,
    v_canberra_distance_weighted, v_cosine_similarity_weighted, v_cosine_distance1_weighted,
    v_cosine_distance2_weighted, v_hamming_distance_weighted
};

#endif //DISTANCEMEASURESHMT_DISTANCE_FUNCTIONS_H
