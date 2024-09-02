#include "trajectory_analysis_manager.h"
#include <imgui.h>
#include "dtw.h"
#include <utility>

TrajectoryAnalysisManager::TrajectoryAnalysisManager(std::string inputFile, std::string refFile,
                                                     Trajectories *p_inputTrajectories, Trajectories *p_refTrajectories)
    : inputFile(std::move(inputFile)), refFile(std::move(refFile)), inputTrajectories(p_inputTrajectories),
      refTrajectories(p_refTrajectories) {
    this->refFrames = this->refTrajectories->getFrames();
    this->inputFrames = this->inputTrajectories->getFrames();
    srand(0);
}

TrajectoryAnalysisManager::~TrajectoryAnalysisManager() {
    delete refTrajectories;
    delete inputTrajectories;
}

void TrajectoryAnalysisManager::performAnalysis() {
    AlgoSettings &settings = AlgoSettings::getInstance();
    auto v_in = inputTrajectories->get_positions_trajectories();
    auto v_ref = refTrajectories->get_positions_trajectories();
    auto q_in = settings.standardized
                    ? inputTrajectories->get_normalized_Quaternion_s()
                    : inputTrajectories->get_quatTrajectories();
    auto q_ref = settings.standardized
                     ? refTrajectories->get_normalized_Quaternion_s()
                     : refTrajectories->get_quatTrajectories();
    // TODO: Standardize euler trajectories ?
    auto e_in = settings.standardized
                    ? inputTrajectories->get_euler_trajectories()
                    : inputTrajectories->get_euler_trajectories();
    auto e_ref = settings.standardized
                     ? refTrajectories->get_euler_trajectories()
                     : refTrajectories->get_euler_trajectories();
    auto M = static_cast<float>(refTrajectories->size());
    auto N = static_cast<float>(inputTrajectories->size());
    auto normal = N + M;
    alignment = AlgorithmExecutor::perform_DTW(v_in, v_ref, q_in, q_ref, e_in, e_ref, settings.dtw_distance);
    IM_ASSERT(!std::get<1>(alignment).empty());
    wdtw_alignment = AlgorithmExecutor::perform_WDTW(v_in, v_ref, q_in, q_ref, e_in, e_ref, settings.wdtw_g,
                                                     settings.wdtw_w_max, settings.wdtw_distance);
    wddtw_alignment = AlgorithmExecutor::perform_WDDTW(v_in, v_ref, q_in, q_ref, e_in, e_ref, settings.wddtw_g,
                                                       settings.wddtw_w_max, settings.wddtw_distance);
    ssc1_alignment = AlgorithmExecutor::perform_SSC1_DTW(v_in, v_ref, q_in, q_ref, e_in, e_ref, settings.dtw_distance);
    ssc2_alignment = AlgorithmExecutor::perform_SSC2_DTW(v_in, v_ref, q_in, q_ref, e_in, e_ref, settings.dtw_distance);
    lw_alignment = AlgorithmExecutor::perform_LW_DTW(v_in, v_ref, q_in, q_ref, e_in, e_ref, settings.dtw_distance,
                                                     settings.localWeights);

    lc_frechet_alignment = AlgorithmExecutor::perform_LCDFM(v_in, v_ref, q_in, q_ref, e_in, e_ref,
                                                            settings.dtw_distance);
    twed_alignment = AlgorithmExecutor::perform_TWED_Quat(v_in, v_ref, q_in, q_ref, e_in, e_ref,
                                                          settings.twed_distance, settings.twed_nu,
                                                          settings.twed_lambda);

    msm_alignment = AlgorithmExecutor::perform_MSM(v_in, v_ref, q_in, q_ref, e_in, e_ref, settings.dtw_distance,
                                                   settings.msm_c);

    algorithms_results[DTW] = std::get<0>(alignment) / normal;
    algorithms_results[SSC1_DTW] = std::get<float>(ssc1_alignment) / normal;
    algorithms_results[SSC2_DTW] = std::get<float>(ssc2_alignment) / normal;
    algorithms_results[LW_DTW] = std::get<float>(lw_alignment) / normal;
    algorithms_results[WDTW] = std::get<float>(wdtw_alignment) / normal;
    algorithms_results[LC_FRECHET] = std::get<float>(lc_frechet_alignment) / normal;
    algorithms_results[EDR] = AlgorithmExecutor::perform_EDR_Quat(v_in, v_ref, q_in, q_ref, e_in, e_ref,
                                                                  settings.edr_distance, settings.edr_epsilon) /
                              (M + N);
    algorithms_results[TWED] = twed_alignment.first / normal;
    algorithms_results[MSM] = msm_alignment.first / normal;
    algorithms_results[LCSS] = AlgorithmExecutor::perform_LCSS_Quat(v_in, v_ref, q_in, q_ref, e_in, e_ref,
                                                                    settings.lcss_distance, settings.lcss_epsilon,
                                                                    settings.lcss_delta);
    algorithms_results[FRECHET] = AlgorithmExecutor::perform_FRECHET_Quat(v_in, v_ref, q_in, q_ref, e_in, e_ref,
                                                                          settings.frechet_distance);
    algorithms_results[WDDTW] = std::get<float>(wddtw_alignment) / normal;
}

void TrajectoryAnalysisManager::setSegmentsAndMatchings() {
    const int n = static_cast<int>(inputTrajectories->get_quatTrajectories().size());
    const int m = static_cast<int>(refTrajectories->get_quatTrajectories().size());
    // Classic DTW
    const auto cdtw_segments = calcSegmentsAligned(std::get<1>(alignment), inputFrames, refFrames);
    const auto cdtw_matching = new Matching(CDTW, std::get<1>(alignment), cdtw_segments, n, m,
                                            std::get<0>(alignment));
    this->matching_algorithms[CDTW] = cdtw_matching;
    // Weighted DTW
    const auto wdtw_segments = calcSegmentsAligned(std::get<1>(wdtw_alignment), inputFrames, refFrames);
    const auto wdtw_matching = new Matching(CDTW, std::get<1>(wdtw_alignment), wdtw_segments, n,
                                            m, std::get<0>(wdtw_alignment));
    this->matching_algorithms[WEIGHTDTW] = wdtw_matching;
    // Weighted Derivative DTW
    const auto wddtw_segments = calcSegmentsAligned(std::get<1>(wddtw_alignment), inputFrames, refFrames);
    const auto wddtw_matching = new Matching(CDTW, std::get<1>(wddtw_alignment), wddtw_segments,
                                             n,
                                             m, std::get<0>(wddtw_alignment));
    this->matching_algorithms[WEIGHTDDTW] = wddtw_matching;

    const auto ssc1_segments = calcSegmentsSSC1Aligned(std::get<1>(ssc1_alignment), inputFrames, refFrames);
    const auto ssc1_matching = new Matching(CDTW, std::get<1>(ssc1_alignment), ssc1_segments,
                                            n,
                                            m, std::get<0>(ssc1_alignment));
    this->matching_algorithms[SSC1_DTW] = ssc1_matching;

    const auto ssc2_segments = calcSegmentsSSC2Aligned(std::get<1>(ssc2_alignment), inputFrames, refFrames);
    const auto ssc2_matching = new Matching(CDTW, std::get<1>(ssc2_alignment), ssc2_segments,
                                            n,
                                            m, std::get<0>(ssc2_alignment));
    this->matching_algorithms[SSC2_DTW] = ssc2_matching;

    // LW-DTW
    const auto lwdtw_segments = calcSegmentsAligned(std::get<1>(lw_alignment), inputFrames, refFrames);
    const auto lwdtw_matching = new Matching(LOCAL_WEIGHTS_DTW, std::get<1>(lw_alignment),
                                             lwdtw_segments, n, m,
                                             std::get<0>(lw_alignment));
    this->matching_algorithms[LW_DTW] = lwdtw_matching;

    const auto lcdfm_segments = calcSegmentsAlignedNoOffset(std::get<1>(lc_frechet_alignment), inputFrames, refFrames);
    const auto lcdfm_matching = new Matching(LCD_FRECHET,
                                             std::get<1>(lc_frechet_alignment), lcdfm_segments, n, m,
                                             std::get<float>(lc_frechet_alignment));
    this->matching_algorithms[LC_FRECHET] = lcdfm_matching;

    const auto twed_segments = calcSegmentsAlignedNoOffset(twed_alignment.second, inputFrames, refFrames);
    const auto twed_matching = new Matching(TWEDM,
                                            twed_alignment.second, twed_segments, n, m,
                                            twed_alignment.first);
    this->matching_algorithms[TWEDM] = twed_matching;

    const auto msm_segments = calcSegmentsAlignedNoOffset(msm_alignment.second, inputFrames, refFrames);
    const auto msm_matching = new Matching(MSMM,
                                           msm_alignment.second, msm_segments, n, m,
                                           msm_alignment.first);
    this->matching_algorithms[MSMM] = msm_matching;

    // Calculate segments for reference and input (unaligned)
    this->inpSegments = calculateSegments(inputFrames);
    this->refSegments = calculateSegments(refFrames);
}

float TrajectoryAnalysisManager::getAlgorithmResult(enum Algorithm algorithm) {
    return algorithms_results[algorithm];
}

std::vector<Frame> TrajectoryAnalysisManager::getInputFrames() {
    return this->inputFrames;
}

std::vector<Frame> TrajectoryAnalysisManager::getRefFrames() {
    return this->refFrames;
}


