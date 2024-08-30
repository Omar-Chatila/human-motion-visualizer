#ifndef DISTANCEMEASURESHMT_DISTANCE_FUNCTIONS_H
#define DISTANCEMEASURESHMT_DISTANCE_FUNCTIONS_H

#include "distance_measures.h"
#include "error_distances.h"

enum Distances {
    PHI_1, PHI_2, PHI_3, PHI_4, PHI_1_WEIGHTED, PHI_2_WEIGHTED, PHI_3_WEIGHTED, PHI_4_WEIGHTED,
    EUCLID, MANHATTAN, MINKOWSKI, MAX_NORM, MIN_DISTANCE, CANBERRA, COS_SIMILARITY, COS_DIST1, COS_DIST2, HAMMING,
    EUCLID_W, MANHATTAN_W, MINKOWSKI_W, MAX_NORM_W, MIN_DISTANCE_W, CANBERRA_W, COSINE_SIMILARITY_W, COS_DISTANCE1_W,
    COS_DISTANCE2_W, HAMMING_W
};

inline bool isEulerFunction(const Distances distance) {
    return distance == PHI_1 || distance == PHI_1_WEIGHTED;
}

inline bool isQuaternionFunction(const Distances distance) {
    return distance >= PHI_2 && distance <= PHI_4;
}

inline bool isQuaternionFunctionWeighted(const Distances distance) {
    return distance >= PHI_2_WEIGHTED && distance <= PHI_4_WEIGHTED;
}

inline bool isVectorFunction(const Distances distance) {
    return distance >= EUCLID && distance <= HAMMING;
}

inline bool isVectorFunctionWeighted(const Distances distance) {
    return distance >= EUCLID_W && distance <= HAMMING_W;
}

static std::function<float(const Quaternion_ *, const Quaternion_ *,
                           const std::array<bool, JOINT_COUNT> &selectedJ)> selectFunctions[] = {
    q_phi_1,
    q_phi_2,
    q_phi_3,
    q_phi_4
};

static std::function eulerFunction = ea_phi_1;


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
