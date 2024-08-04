#include "algorithm_executor.h"

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                               const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                               const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                               Distances dist) {
    float *c_matrix;
    if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
        c_matrix = Dtw::dtw(e_in, e_ref, dist == PHI_1_WEIGHTED);
    else if (dist <= PHI_4)
        c_matrix = Dtw::dtw(inp_traj, ref_traj, selectFunctions[dist]);
    else
        c_matrix = Dtw::dtw(inp_traj, ref_traj, weightFunctions[dist - 4]);

    auto pair = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_WDTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                                const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                                float g, float w_max, Distances dist) {
    float *c_matrix;
    if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
        c_matrix = Dtw::wdtw(e_in, e_ref, dist == PHI_1_WEIGHTED, g, w_max);
    else if (dist <= PHI_4)
        c_matrix = Dtw::wdtw(inp_traj, ref_traj, selectFunctions[dist], g, w_max);
    else
        c_matrix = Dtw::wdtw(inp_traj, ref_traj, weightFunctions[dist - 4], g, w_max);
    auto pair = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_WDDTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                 const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                                 const std::vector<EulerAngles *> &e_inp, const std::vector<EulerAngles *> &e_ref,
                                 float g,
                                 float w_max, Distances dist) {
    float *c_matrix;
    if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
        c_matrix = Dtw::wddtw(e_inp, e_ref, dist == PHI_1_WEIGHTED, g, w_max);
    if (dist <= PHI_4)
        c_matrix = Dtw::wddtw(inp_traj, ref_traj, selectFunctions[dist], g, w_max);
    else
        c_matrix = Dtw::wddtw(inp_traj, ref_traj, weightFunctions[dist - 4], g, w_max);
    auto pair = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}

//Perform EDR on all Joint Angles
float AlgorithmExecutor::perform_EDR_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                          const std::vector<Quaternion_ *> &inp_traj,
                                          const std::vector<Quaternion_ *> &ref_traj,
                                          const std::vector<EulerAngles *> &e_inp_traj,
                                          const std::vector<EulerAngles *> &e_ref_traj, Distances type, float epsilon) {
    if (type == PHI_1 || type == PHI_1_WEIGHTED)
        return static_cast<float>(EditDistance::edr(e_inp_traj,
                                                    e_ref_traj,
                                                    epsilon, type == PHI_1_WEIGHTED));
    if (type <= PHI_4)
        return static_cast<float>(EditDistance::edr(inp_traj,
                                                    ref_traj,
                                                    epsilon, selectFunctions[type]));

    return static_cast<float>(EditDistance::edr(inp_traj,
                                                ref_traj,
                                                epsilon, weightFunctions[type - 4]));
}

//Perform TWED on all Joint angles
float AlgorithmExecutor::perform_TWED_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                           const std::vector<Quaternion_ *> &inp_traj,
                                           const std::vector<Quaternion_ *> &ref_traj,
                                           const std::vector<EulerAngles *> &e_inp_traj,
                                           const std::vector<EulerAngles *> &e_ref_traj, Distances type, float nu,
                                           float lambda) {
    if (type == PHI_1 || type == PHI_1_WEIGHTED)
        return EditDistance::twed(e_inp_traj, e_ref_traj, nu, lambda, type == PHI_1_WEIGHTED);
    if (type <= PHI_4)
        return EditDistance::twed(inp_traj, ref_traj, nu, lambda, selectFunctions[type]);
    return EditDistance::twed(inp_traj, ref_traj, nu, lambda, weightFunctions[type - 4]);
}

//Perform LCSS on all Joint angles
float AlgorithmExecutor::perform_LCSS_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                           const std::vector<Quaternion_ *> &inp_traj,
                                           const std::vector<Quaternion_ *> &ref_traj,
                                           const std::vector<EulerAngles *> &e_inp_traj,
                                           const std::vector<EulerAngles *> &e_ref_traj, Distances type, float epsilon,
                                           float delta) {
    if (type == PHI_1 || type == PHI_1_WEIGHTED)
        return LCSS::lcss(e_inp_traj, e_ref_traj, epsilon, delta, type == PHI_1_WEIGHTED);
    if (type <= PHI_4)
        return LCSS::lcss(inp_traj, ref_traj, epsilon, delta, selectFunctions[type]);
    return LCSS::lcss(inp_traj, ref_traj, epsilon, delta, weightFunctions[type - 4]);
}

// Perform Frechet distance on all Joint angles
float AlgorithmExecutor::perform_FRECHET_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                              const std::vector<Quaternion_ *> &inp_traj,
                                              const std::vector<Quaternion_ *> &ref_traj,
                                              const std::vector<EulerAngles *> &e_inp_traj,
                                              const std::vector<EulerAngles *> &e_ref_traj, Distances type) {
    if (type == PHI_1 || type == PHI_1_WEIGHTED)
        return Frechet::frechet(e_inp_traj, e_ref_traj, type == PHI_1_WEIGHTED);
    if (type <= PHI_4)
        return Frechet::frechet(inp_traj, ref_traj, selectFunctions[type]);
    return Frechet::frechet(inp_traj, ref_traj, weightFunctions[type - 4]);
}

float AlgorithmExecutor::perform_FRECHET_Pos(const std::vector<Vec3D *> &inpTraj, const std::vector<Vec3D *> &ref_traj,
                                             Distances type) {
    return Frechet::frechet(inpTraj, ref_traj, selectVecFunctions[0]);
}

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_LCDFM(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                 const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                                 const std::vector<EulerAngles *> &e_inp, const std::vector<EulerAngles *> &e_ref,
                                 Distances dist) {
    std::tuple<float, std::vector<int>, float *> pair;
    if (dist == PHI_1 || dist == PHI_1_WEIGHTED) {
        pair = Frechet::locally_correct_matching(e_inp, e_ref, dist == PHI_1_WEIGHTED);
    } else if (dist <= PHI_4) {
        pair = Frechet::locally_correct_matching(inp_traj, ref_traj, selectFunctions[dist]);
    } else {
        pair = Frechet::locally_correct_matching(inp_traj, ref_traj, selectFunctions[dist - 4]);
    }
    return pair;
}

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_SSC1_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                    const vector<Quaternion_ *> &inp_traj, const vector<Quaternion_ *> &ref_traj,
                                    const std::vector<EulerAngles *> &e_inp_traj,
                                    const std::vector<EulerAngles *> &e_ref_traj,
                                    Distances dist) {
    float *c_matrix;
    if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
        c_matrix = Dtw::ss1_dtw(e_inp_traj, e_ref_traj, dist == PHI_1_WEIGHTED);
    else if (dist <= PHI_4)
        c_matrix = Dtw::ss1_dtw(inp_traj, ref_traj, selectFunctions[dist]);
    else
        c_matrix = Dtw::ss1_dtw(inp_traj, ref_traj, weightFunctions[dist - 4]);

    auto pair = Dtw::get_cost_and_alignment_ss1(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_SSC2_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                    const vector<Quaternion_ *> &inp_traj, const vector<Quaternion_ *> &ref_traj,
                                    const std::vector<EulerAngles *> &e_inp_traj,
                                    const std::vector<EulerAngles *> &e_ref_traj,
                                    Distances dist) {
    float *c_matrix;
    if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
        c_matrix = Dtw::ssc2_dtw(e_inp_traj, e_ref_traj, dist == PHI_1_WEIGHTED);
    else if (dist <= PHI_4)
        c_matrix = Dtw::ssc2_dtw(inp_traj, ref_traj, selectFunctions[dist]);
    else
        c_matrix = Dtw::ssc2_dtw(inp_traj, ref_traj, weightFunctions[dist - 4]);

    auto pair = Dtw::get_cost_and_alignment_ss2(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_LW_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                  const vector<Quaternion_ *> &inp_traj, const vector<Quaternion_ *> &ref_traj,
                                  const std::vector<EulerAngles *> &e_inp_traj,
                                  const std::vector<EulerAngles *> &e_ref_traj,
                                  Distances dist, Vec3D &localWeights) {
    float *c_matrix;
    if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
        c_matrix = Dtw::local_weights_dtw(e_inp_traj, e_ref_traj, dist == PHI_1_WEIGHTED, localWeights);
    else if (dist <= PHI_4)
        c_matrix = Dtw::local_weights_dtw(inp_traj, ref_traj, selectFunctions[dist], localWeights);
    else
        c_matrix = Dtw::local_weights_dtw(inp_traj, ref_traj, weightFunctions[dist - 4], localWeights);

    auto pair = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}
