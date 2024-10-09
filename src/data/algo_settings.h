#ifndef DISTANCEMEASURESHMT_ALGO_SETTINGS_H
#define DISTANCEMEASURESHMT_ALGO_SETTINGS_H

#include "distance_functions.h"
#include <array>

class AlgoSettings {
public:
    static AlgoSettings &getInstance() {
        static AlgoSettings instance;
        return instance;
    }

    AlgoSettings(const AlgoSettings &) = delete;

    void operator=(const AlgoSettings &) = delete;

    bool standardized;
    bool is_quaternion;
    bool is_joint_selection;

    std::array<bool, JOINT_COUNT> selected_joints{};
    std::array<float, JOINT_COUNT> joint_weights{};

    // for DTW
    Distances dtw_distance;

    // for weight DTW
    float wdtw_g;
    float wdtw_w_max;
    Distances wdtw_distance;

    // for Edit Distance on Real Sequences
    float edr_epsilon;
    Distances edr_distance;

    // for Local Weights DTW
    Vec3D localWeights;

    // for Weight Derivative DTW
    float wddtw_g;
    float wddtw_w_max;
    Distances wddtw_distance;

    // for Time Warp Edit distance
    float twed_nu;
    float twed_lambda;
    Distances twed_distance;

    // for Longest Common Subsequence
    float lcss_epsilon;
    float lcss_delta;
    Distances lcss_distance;

    float msm_c;

    Distances frechet_distance;

private:
    AlgoSettings()
        : standardized(false), is_quaternion(true), is_joint_selection(true), dtw_distance(Distances::PHI_4),
          edr_epsilon(0.3f), edr_distance(Distances::PHI_4),
          wdtw_g(0.005f), wdtw_w_max(1.0f), wdtw_distance(Distances::PHI_4),
          wddtw_g(0.005f), wddtw_w_max(1.0f), wddtw_distance(Distances::PHI_4),
          twed_nu(0.692f), twed_lambda(2.378f), twed_distance(Distances::PHI_4),
          lcss_epsilon(0.7f), lcss_delta(5.0f), lcss_distance(Distances::PHI_4),
          frechet_distance(Distances::PHI_4), localWeights(Vec3D(2.0f, 1.0f, 1.0f)), msm_c(0.5f) {
        std::fill(selected_joints.begin(), selected_joints.end(), true);
        std::fill(joint_weights.begin(), joint_weights.end(), 1.0f);
    }
};

#endif // DISTANCEMEASURESHMT_ALGO_SETTINGS_H
