#include "trajectory_analysis.h"

std::tuple<float, std::vector<int>, float *>
Trajectoy_analysis::perform_DTW(const std::vector<Quaternion *> &inp_traj, const std::vector<Quaternion *> &ref_traj,
                                Distances dist) {
    float *c_matrix;
    if (dist == PHI_4)
        c_matrix = Dtw::dtw(inp_traj, ref_traj, quaternion_dist);
    else if (dist == PHI_4_WEIGHTED)
        c_matrix = Dtw::dtw(inp_traj, ref_traj, quaternion_dist_weighted);

    auto pair = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
Trajectoy_analysis::perform_standardized_DTW(const vector<Quaternion *> &inp_traj, const vector<Quaternion *> &ref_traj,
                                             Distances dist) {
    auto inp_max = Trajectories::max_rotations(inp_traj);
    auto ref_max = Trajectories::max_rotations(ref_traj);
    std::vector<Quaternion *> normalized_inp_traj = Dtw::normalize_trajectory(inp_traj, inp_max);
    std::vector<Quaternion *> normalized_ref_traj = Dtw::normalize_trajectory(ref_traj, ref_max);
    float *c_matrix;
    if (dist == PHI_4)
        c_matrix = Dtw::standardized_dtw(normalized_inp_traj, normalized_ref_traj, quaternion_dist);
    else if (dist == PHI_4_WEIGHTED)
        c_matrix = Dtw::standardized_dtw(normalized_inp_traj, normalized_ref_traj, quaternion_dist_weighted);
    auto pair = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    std::cout << pair.second.size() << std::endl;
    return {pair.first, pair.second, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
Trajectoy_analysis::perform_WDTW(const std::vector<Quaternion *> &inp_traj, const std::vector<Quaternion *> &ref_traj,
                                 float g, float w_max,
                                 Distances dist) {
    float *c_matrix;
    if (dist == PHI_4)
        c_matrix = Dtw::wdtw(inp_traj, ref_traj, quaternion_dist, g, w_max);
    else if (dist == PHI_4_WEIGHTED)
        c_matrix = Dtw::wdtw(inp_traj, ref_traj, quaternion_dist_weighted, g, w_max);
    auto pair = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
Trajectoy_analysis::perform_WDDTW(const std::vector<Quaternion *> &inp_traj, const std::vector<Quaternion *> &ref_traj,
                                  float g,
                                  float w_max, Distances dist) {
    float *c_matrix;
    if (dist == PHI_4)
        c_matrix = Dtw::wddtw(inp_traj, ref_traj, quaternion_dist, g, w_max);
    else if (dist == PHI_4_WEIGHTED)
        c_matrix = Dtw::wddtw(inp_traj, ref_traj, quaternion_dist_weighted, g, w_max);
    auto pair = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}

//Perform EDR on all Joint positions
float Trajectoy_analysis::perform_EDR_Pos(const std::vector<Vec3D *> &inpTraj, const std::vector<Vec3D *> &ref_traj,
                                          Distances type, float epsilon) {
    return static_cast<float>(EditDistance::edr(inpTraj, ref_traj, epsilon, vector_dist));
}

//Perform EDR on all Joint Angles
float Trajectoy_analysis::perform_EDR_Quat(const std::vector<Quaternion *> &inp_traj,
                                           const std::vector<Quaternion *> &ref_traj, Distances type, float epsilon) {
    if (type == PHI_4)
        return static_cast<float>(EditDistance::edr(inp_traj,
                                                    ref_traj,
                                                    epsilon, quaternion_dist));
    else if (type == PHI_4_WEIGHTED)
        return static_cast<float>(EditDistance::edr(inp_traj,
                                                    ref_traj,
                                                    epsilon, quaternion_dist_weighted));
    return 0.0f;
}

//Perform TWED on all Joint angles
float Trajectoy_analysis::perform_TWED_Quat(const std::vector<Quaternion *> &inp_traj,
                                            const std::vector<Quaternion *> &ref_traj, Distances type, float nu,
                                            float lambda) {
    if (type == PHI_4)
        return EditDistance::twed(inp_traj,
                                  ref_traj,
                                  nu, lambda, quaternion_dist);
    else if (type == PHI_4_WEIGHTED)
        return EditDistance::twed(inp_traj, ref_traj, nu, lambda, quaternion_dist_weighted);
    return 0.0f;
}

//Perform LCSS on all Joint angles
float Trajectoy_analysis::perform_LCSS_Quat(const std::vector<Quaternion *> &inp_traj,
                                            const std::vector<Quaternion *> &ref_traj, Distances type, float epsilon,
                                            float delta) {
    if (type == PHI_4)
        return LCSS::lcss(inp_traj, ref_traj, epsilon, delta, quaternion_dist);
    else if (type == PHI_4_WEIGHTED)
        return LCSS::lcss(inp_traj, ref_traj, epsilon, delta, quaternion_dist_weighted);
    return 0.0f;
}

// Perform Frechet distance on all Joint angles
float Trajectoy_analysis::perform_FRECHET_Quat(const std::vector<Quaternion *> &inp_traj,
                                               const std::vector<Quaternion *> &ref_traj, Distances type) {
    if (type == PHI_4)
        return Frechet::frechet(inp_traj, ref_traj, quaternion_dist);
    else if (type == PHI_4_WEIGHTED)
        return Frechet::frechet(inp_traj, ref_traj, quaternion_dist_weighted);
    return 0.0f;
}

float Trajectoy_analysis::perform_FRECHET_Pos(const std::vector<Vec3D *> &inpTraj, const std::vector<Vec3D *> &ref_traj,
                                              Distances type) {
    return Frechet::frechet(inpTraj, ref_traj, vector_dist);
}

std::tuple<float, std::vector<int>, float *>
Trajectoy_analysis::perform_SSC1_DTW(const vector<Quaternion *> &inp_traj, const vector<Quaternion *> &ref_traj,
                                     Distances dist) {
    float *c_matrix;
    if (dist == PHI_4)
        c_matrix = Dtw::ss1_dtw(inp_traj, ref_traj, quaternion_dist);
    else if (dist == PHI_4_WEIGHTED)
        c_matrix = Dtw::ss1_dtw(inp_traj, ref_traj, quaternion_dist_weighted);

    auto pair = Dtw::get_cost_and_alignment_ss1(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
Trajectoy_analysis::perform_SSC2_DTW(const vector<Quaternion *> &inp_traj, const vector<Quaternion *> &ref_traj,
                                     Distances dist) {
    float *c_matrix;
    if (dist == PHI_4)
        c_matrix = Dtw::ssc2_dtw(inp_traj, ref_traj, quaternion_dist);
    else if (dist == PHI_4_WEIGHTED)
        c_matrix = Dtw::ssc2_dtw(inp_traj, ref_traj, quaternion_dist_weighted);

    auto pair = Dtw::get_cost_and_alignment_ss2(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
Trajectoy_analysis::perform_LW_DTW(const vector<Quaternion *> &inp_traj, const vector<Quaternion *> &ref_traj,
                                   Distances dist, Vec3D &localWeights) {
    float *c_matrix;
    if (dist == PHI_4)
        c_matrix = Dtw::local_weights_dtw(inp_traj, ref_traj, quaternion_dist, localWeights);
    else if (dist == PHI_4_WEIGHTED)
        c_matrix = Dtw::local_weights_dtw(inp_traj, ref_traj, quaternion_dist_weighted, localWeights);

    auto pair = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}