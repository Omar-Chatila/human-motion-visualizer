#ifndef DISTANCEMEASURESHMT_DISTANCE_FUNCTIONS_H
#define DISTANCEMEASURESHMT_DISTANCE_FUNCTIONS_H

#include "distance_measures.h"
#include "error_distances.h"

// For Minkonwski
const float p = 3;

inline std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<bool, JOINT_COUNT> &selectedJ)> qPhi1 = q_phi_1;

inline std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<float, JOINT_COUNT> &selectedJ)> qPhi1Weighted = q_phi_1_w;

inline std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<bool, JOINT_COUNT> &selectedJ)> qPhi2 = q_phi_2;

inline std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<float, JOINT_COUNT> &selectedJ)> qPhi2Weighted = q_phi_2_weight;

inline std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<bool, JOINT_COUNT> &selectedJ)> qPhi3 = q_phi_3;

inline std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<float, JOINT_COUNT> &selectedJ)> qPhi3Weighted = q_phi_3_weight;

inline std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<bool, JOINT_COUNT> &selectedJ)> qPhi4 = q_phi_4;

inline std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<float, JOINT_COUNT> &selectedJ)> qPhi4Weighted = q_phi_4_weighted;


static std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<bool, JOINT_COUNT> &selectedJ)> selectFunctions[] = {qPhi1,
                                                                                                 qPhi2,
                                                                                                 qPhi3,
                                                                                                 qPhi4};
static std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<float, JOINT_COUNT> &selectedJ)> weightFunctions[] = {qPhi1Weighted,
                                                                                                  qPhi2Weighted,
                                                                                                  qPhi3Weighted,
                                                                                                  qPhi4Weighted};

inline std::function<float(const Vec3D *, const Vec3D *)> vector_dist = vec_dist;
#endif //DISTANCEMEASURESHMT_DISTANCE_FUNCTIONS_H
