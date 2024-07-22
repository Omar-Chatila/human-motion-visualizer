#ifndef DISTANCEMEASURESHMT_DISTANCE_FUNCTIONS_H
#define DISTANCEMEASURESHMT_DISTANCE_FUNCTIONS_H

#include "distance_measures.h"
#include "error_distances.h"

// For Minkonwski
const float p = 3;

inline std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<bool, JOINT_COUNT> &selectedJ)> quaternion_dist = q_phi_4;

inline std::function<float(const Quaternion *, const Quaternion *,
                           const std::array<float, JOINT_COUNT> &selectedJ)> quaternion_dist_weighted = q_phi_4_weighted;

inline std::function<float(const Vec3D *, const Vec3D *)> vector_dist = vec_dist;

#endif //DISTANCEMEASURESHMT_DISTANCE_FUNCTIONS_H
