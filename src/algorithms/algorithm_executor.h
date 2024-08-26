#ifndef TRAJECTOY_ANALYSIS_H
#define TRAJECTOY_ANALYSIS_H

#include <functional>
#include "trajectories.h"
#include "util.h"
#include <array>
#include "distance_functions.h"
#include "distance_measures.h"
#include "dtw.h"
#include <vector>
#include "edit_distance.h"
#include "lcss.h"
#include "frechet.h"
#include "error_distances.h"

class AlgorithmExecutor {
public:
    static std::tuple<float, std::vector<int>, float *>
    perform_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &ref_traj,
                const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref, Distances dist);

    static std::tuple<float, std::vector<int>, float *>
    perform_SSC1_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                     const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &ref_traj,
                     const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                     Distances dist);

    static std::tuple<float, std::vector<int>, float *>
    perform_SSC2_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                     const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &ref_traj,
                     const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                     Distances dist);

    static std::tuple<float, std::vector<int>, float *>
    perform_LW_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                   const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &ref_traj,
                   const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                   Distances dist, Vec3D &localWeights);

    static std::tuple<float, std::vector<int>, float *>
    perform_WDTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                 const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &q_ref,
                 const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                 float g, float w_max, Distances dist);

    static std::tuple<float, std::vector<int>, float *>
    perform_WDDTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                  const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &q_ref,
                  const std::vector<EulerAngles *> &e_inp, const std::vector<EulerAngles *> &e_ref, float g,
                  float w_max, Distances dist);

    static float perform_EDR_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                  const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &q_ref,
                                  const std::vector<EulerAngles *> &e_in,
                                  const std::vector<EulerAngles *> &e_ref,
                                  Distances type, float epsilon);

    static std::pair<float, std::vector<int> >
    perform_TWED_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                      const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &q_ref,
                      const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                      Distances type, float nu, float lambda);

    static float perform_LCSS_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                   const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &q_ref,
                                   const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                                   Distances type, float epsilon, float delta);

    static float
    perform_FRECHET_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                         const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &q_ref,
                         const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                         Distances type);

    static std::tuple<float, std::vector<int>, float *>
    perform_LCDFM(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                  const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &q_ref,
                  const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                  Distances dist);

    static std::pair<float, std::vector<int> >
    perform_MSM(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                const std::vector<Quaternion_ *> &q_in, const std::vector<Quaternion_ *> &q_ref,
                const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                Distances dist, float c);
};

#endif
