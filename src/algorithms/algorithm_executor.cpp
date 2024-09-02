#include "algorithm_executor.h"

#include "msm.h"

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                               const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                               const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                               Distances dist) {
    float *c_matrix;
    if (isEulerFunction(dist))
        c_matrix = Dtw::dtw(e_in, e_ref, dist == PHI_1_WEIGHTED);
    else if (isQuaternionFunction(dist))
        c_matrix = Dtw::dtw(inp_traj, ref_traj, selectFunctions[dist]);
    else if (isQuaternionFunctionWeighted(dist))
        c_matrix = Dtw::dtw(inp_traj, ref_traj, weightFunctions[dist - 4]);
    else if (isVectorFunction(dist))
        c_matrix = Dtw::dtw(v_in, v_ref, selectVecFunctions[dist - 8]);
    else
        c_matrix = Dtw::dtw(v_in, v_ref, weightVecFunctions[dist - 18]);

    const auto &[cost, path] = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {cost, path, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_WDTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                                const std::vector<EulerAngles *> &e_in, const std::vector<EulerAngles *> &e_ref,
                                float g, float w_max, Distances dist) {
    float *c_matrix;
    if (isEulerFunction(dist))
        c_matrix = Dtw::wdtw(e_in, e_ref, dist == PHI_1_WEIGHTED, g, w_max);
    else if (isQuaternionFunction(dist))
        c_matrix = Dtw::wdtw(inp_traj, ref_traj, selectFunctions[dist], g, w_max);
    else if (isQuaternionFunctionWeighted(dist))
        c_matrix = Dtw::wdtw(inp_traj, ref_traj, weightFunctions[dist - 4], g, w_max);
    else if (isVectorFunction(dist))
        c_matrix = Dtw::wdtw(v_in, v_ref, selectVecFunctions[dist - 8], g, w_max);
    else
        c_matrix = Dtw::wdtw(v_in, v_ref, weightVecFunctions[dist - 18], g, w_max);
    const auto &[cost, path] = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {cost, path, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_WDDTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                 const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                                 const std::vector<EulerAngles *> &e_inp, const std::vector<EulerAngles *> &e_ref,
                                 float g,
                                 float w_max, Distances dist) {
    float *c_matrix;
    if (isEulerFunction(dist))
        c_matrix = Dtw::wddtw(e_inp, e_ref, dist == PHI_1_WEIGHTED, g, w_max);
    if (isQuaternionFunction(dist))
        c_matrix = Dtw::wddtw(inp_traj, ref_traj, selectFunctions[dist], g, w_max);
    else if (isQuaternionFunctionWeighted(dist))
        c_matrix = Dtw::wddtw(inp_traj, ref_traj, weightFunctions[dist - 4], g, w_max);
    else if (isVectorFunction(dist))
        c_matrix = Dtw::wddtw(v_in, v_ref, selectVecFunctions[dist - 8], g, w_max);
    else
        c_matrix = Dtw::wdtw(v_in, v_ref, weightVecFunctions[dist - 18], g, w_max);
    const auto &[cost, path] = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {cost, path, c_matrix};
}

//Perform EDR on all Joint Angles
float AlgorithmExecutor::perform_EDR_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                          const std::vector<Quaternion_ *> &inp_traj,
                                          const std::vector<Quaternion_ *> &ref_traj,
                                          const std::vector<EulerAngles *> &e_inp_traj,
                                          const std::vector<EulerAngles *> &e_ref_traj, Distances type, float epsilon) {
    if (isEulerFunction(type))
        return static_cast<float>(EditDistance::edr(e_inp_traj, e_ref_traj, epsilon, type == PHI_1_WEIGHTED));
    if (isQuaternionFunction(type))
        return static_cast<float>(EditDistance::edr(inp_traj, ref_traj, epsilon, selectFunctions[type]));
    if (isQuaternionFunctionWeighted(type))
        return static_cast<float>(EditDistance::edr(inp_traj, ref_traj, epsilon, weightFunctions[type - 4]));
    if (isVectorFunction(type))
        return static_cast<float>(EditDistance::edr(v_in, v_ref, epsilon, selectVecFunctions[type - 8]));
    return static_cast<float>(EditDistance::edr(v_in, v_ref, epsilon, weightVecFunctions[type - 18]));
}

//Perform TWED on all Joint angles
std::pair<float, std::vector<int> >
AlgorithmExecutor::perform_TWED_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                     const std::vector<Quaternion_ *> &q_in,
                                     const std::vector<Quaternion_ *> &q_ref,
                                     const std::vector<EulerAngles *> &e_in,
                                     const std::vector<EulerAngles *> &e_ref, Distances type, float nu,
                                     float lambda) {
    if (isEulerFunction(type)) {
        float *D = EditDistance::twed(e_in, e_ref, nu, lambda, type == PHI_1_WEIGHTED);
        const auto &[cost, path] = EditDistance::get_path_and_cost(D, e_in.size(), e_ref.size());
        return {cost, path};
    }
    if (isQuaternionFunction(type)) {
        float *D = EditDistance::twed(q_in, q_ref, nu, lambda, selectFunctions[type]);
        const auto &[cost, path] = EditDistance::get_path_and_cost(D, q_in.size(), q_ref.size());
        return {cost, path};
    }
    if (isQuaternionFunctionWeighted(type)) {
        float *D = EditDistance::twed(q_in, q_ref, nu, lambda, weightFunctions[type - 4]);
        const auto &[cost, path] = EditDistance::get_path_and_cost(D, q_in.size(), q_ref.size());
        return {cost, path};
    }
    if (isVectorFunction(type)) {
        float *D = EditDistance::twed(v_in, v_ref, nu, lambda, selectVecFunctions[type - 8]);
        const auto &[cost, path] = EditDistance::get_path_and_cost(D, v_in.size(), v_ref.size());
        return {cost, path};
    }

    float *D = EditDistance::twed(v_in, v_ref, nu, lambda, weightVecFunctions[type - 18]);
    const auto &[cost, path] = EditDistance::get_path_and_cost(D, v_in.size(), v_ref.size());
    return {cost, path};
}

//Perform LCSS on all Joint angles
float AlgorithmExecutor::perform_LCSS_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                           const std::vector<Quaternion_ *> &inp_traj,
                                           const std::vector<Quaternion_ *> &ref_traj,
                                           const std::vector<EulerAngles *> &e_inp_traj,
                                           const std::vector<EulerAngles *> &e_ref_traj, Distances type, float epsilon,
                                           float delta) {
    if (isEulerFunction(type))
        return LCSS::lcss(e_inp_traj, e_ref_traj, epsilon, delta, type == PHI_1_WEIGHTED);
    if (isQuaternionFunction(type))
        return LCSS::lcss(inp_traj, ref_traj, epsilon, delta, selectFunctions[type]);
    if (isQuaternionFunctionWeighted(type))
        return LCSS::lcss(inp_traj, ref_traj, epsilon, delta, weightFunctions[type - 4]);
    if (isVectorFunction(type))
        return LCSS::lcss(v_in, v_ref, epsilon, delta, selectVecFunctions[type - 8]);
    return LCSS::lcss(v_in, v_ref, epsilon, delta, weightVecFunctions[type - 18]);
}

// Perform Frechet distance on all Joint angles
float AlgorithmExecutor::perform_FRECHET_Quat(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                              const std::vector<Quaternion_ *> &inp_traj,
                                              const std::vector<Quaternion_ *> &ref_traj,
                                              const std::vector<EulerAngles *> &e_inp_traj,
                                              const std::vector<EulerAngles *> &e_ref_traj, Distances type) {
    if (isEulerFunction(type))
        return Frechet::frechet(e_inp_traj, e_ref_traj, type == PHI_1_WEIGHTED);
    if (isQuaternionFunction(type))
        return Frechet::frechet(inp_traj, ref_traj, selectFunctions[type]);
    if (isQuaternionFunctionWeighted(type))
        return Frechet::frechet(inp_traj, ref_traj, weightFunctions[type - 4]);
    if (isVectorFunction(type))
        return Frechet::frechet(v_in, v_ref, selectVecFunctions[type - 8]);
    return Frechet::frechet(v_in, v_ref, weightVecFunctions[type - 18]);
}

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_LCDFM(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                 const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                                 const std::vector<EulerAngles *> &e_inp, const std::vector<EulerAngles *> &e_ref,
                                 Distances dist) {
    if (isEulerFunction(dist))
        return Frechet::locally_correct_matching(e_inp, e_ref, dist == PHI_1_WEIGHTED);
    if (isQuaternionFunction(dist))
        return Frechet::locally_correct_matching(inp_traj, ref_traj, selectFunctions[dist]);
    if (isQuaternionFunctionWeighted(dist))
        return Frechet::locally_correct_matching(inp_traj, ref_traj, weightFunctions[dist - 4]);
    if (isVectorFunction(dist))
        return Frechet::locally_correct_matching(v_in, v_ref, selectVecFunctions[dist - 8]);
    return Frechet::locally_correct_matching(v_in, v_ref, weightVecFunctions[dist - 18]);
}

std::pair<float, std::vector<int> > AlgorithmExecutor::perform_MSM(const std::vector<Vec3D *> &v_in,
                                                                   const std::vector<Vec3D *> &v_ref,
                                                                   const std::vector<Quaternion_ *> &q_in,
                                                                   const std::vector<Quaternion_ *> &q_ref,
                                                                   const std::vector<EulerAngles *> &e_in,
                                                                   const std::vector<EulerAngles *> &e_ref,
                                                                   Distances dist, float c) {
    if (isEulerFunction(dist)) {
        const auto &[cost, matrix] = MSM::MSM_Distance(e_in, e_ref, dist == PHI_1_WEIGHTED, c);
        const auto path = MSM::getAlignment(e_in.size(), e_ref.size(), matrix);
        return {cost, path};
    }
    if (isQuaternionFunction(dist)) {
        const auto &[cost, matrix] = MSM::MSM_Distance(q_in, q_ref, selectFunctions[dist], c);
        const auto path = MSM::getAlignment(q_in.size(), q_ref.size(), matrix);
        return {cost, path};
    }

    if (isQuaternionFunctionWeighted(dist)) {
        const auto &[cost, matrix] = MSM::MSM_Distance(q_in, q_ref, weightFunctions[dist - 4], c);
        const auto path = MSM::getAlignment(q_in.size(), q_ref.size(), matrix);
        return {cost, path};
    }
    if (isVectorFunction(dist)) {
        const auto &[cost, matrix] = MSM::MSM_Distance(v_in, v_ref, selectVecFunctions[dist - 8], c);
        const auto path = MSM::getAlignment(v_in.size(), v_ref.size(), matrix);
        return {cost, path};
    }
    const auto &[cost, matrix] = MSM::MSM_Distance(v_in, v_ref, weightVecFunctions[dist - 18], c);
    const auto path = MSM::getAlignment(v_in.size(), v_ref.size(), matrix);
    return {cost, path};
}


std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_SSC1_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                    const vector<Quaternion_ *> &inp_traj, const vector<Quaternion_ *> &ref_traj,
                                    const std::vector<EulerAngles *> &e_in,
                                    const std::vector<EulerAngles *> &e_ref,
                                    Distances dist) {
    float *c_matrix;
    if (isEulerFunction(dist))
        c_matrix = Dtw::ss1_dtw(e_in, e_ref, dist == PHI_1_WEIGHTED);
    else if (isQuaternionFunction(dist))
        c_matrix = Dtw::ss1_dtw(inp_traj, ref_traj, selectFunctions[dist]);
    else if (isQuaternionFunctionWeighted(dist))
        c_matrix = Dtw::ss1_dtw(inp_traj, ref_traj, weightFunctions[dist - 4]);
    else if (isVectorFunction(dist))
        c_matrix = Dtw::ss1_dtw(v_in, v_ref, selectVecFunctions[dist - 8]);
    else
        c_matrix = Dtw::ss1_dtw(v_in, v_ref, weightVecFunctions[dist - 18]);
    auto [cost, alignment] = Dtw::get_cost_and_alignment_ss1(c_matrix, inp_traj.size(), ref_traj.size());
    return {cost, alignment, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_SSC2_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                    const vector<Quaternion_ *> &inp_traj, const vector<Quaternion_ *> &ref_traj,
                                    const std::vector<EulerAngles *> &e_in,
                                    const std::vector<EulerAngles *> &e_ref,
                                    Distances dist) {
    float *c_matrix;
    if (isEulerFunction(dist))
        c_matrix = Dtw::ssc2_dtw(e_in, e_ref, dist == PHI_1_WEIGHTED);
    else if (isQuaternionFunction(dist))
        c_matrix = Dtw::ssc2_dtw(inp_traj, ref_traj, selectFunctions[dist]);
    else if (isQuaternionFunctionWeighted(dist))
        c_matrix = Dtw::ssc2_dtw(inp_traj, ref_traj, weightFunctions[dist - 4]);
    else if (isVectorFunction(dist))
        c_matrix = Dtw::ssc2_dtw(v_in, v_ref, selectVecFunctions[dist - 8]);
    else
        c_matrix = Dtw::ssc2_dtw(v_in, v_ref, weightVecFunctions[dist - 18]);

    auto pair = Dtw::get_cost_and_alignment_ss2(c_matrix, inp_traj.size(), ref_traj.size());
    return {pair.first, pair.second, c_matrix};
}

std::tuple<float, std::vector<int>, float *>
AlgorithmExecutor::perform_LW_DTW(const std::vector<Vec3D *> &v_in, const std::vector<Vec3D *> &v_ref,
                                  const vector<Quaternion_ *> &inp_traj, const vector<Quaternion_ *> &ref_traj,
                                  const std::vector<EulerAngles *> &e_in,
                                  const std::vector<EulerAngles *> &e_ref,
                                  Distances dist, Vec3D &localWeights) {
    float *c_matrix;
    if (isEulerFunction(dist))
        c_matrix = Dtw::local_weights_dtw(e_in, e_ref, dist == PHI_1_WEIGHTED, localWeights);
    else if (isQuaternionFunction(dist))
        c_matrix = Dtw::local_weights_dtw(inp_traj, ref_traj, selectFunctions[dist], localWeights);
    else if (isQuaternionFunctionWeighted(dist))
        c_matrix = Dtw::local_weights_dtw(inp_traj, ref_traj, weightFunctions[dist - 4], localWeights);
    else if (isVectorFunction(dist))
        c_matrix = Dtw::local_weights_dtw(v_in, v_ref, selectVecFunctions[dist - 8], localWeights);
    else
        c_matrix = Dtw::local_weights_dtw(v_in, v_ref, weightVecFunctions[dist - 18], localWeights);

    auto [costLW, alignmentLW] = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
    return {costLW, alignmentLW, c_matrix};
}
