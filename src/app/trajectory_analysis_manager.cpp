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
    auto q_input_trajectories = settings.standardized
                                    ? inputTrajectories->get_normalized_Quaternion_s()
                                    : inputTrajectories->get_quatTrajectories();
    auto q_ref_trajectories = settings.standardized
                                  ? refTrajectories->get_normalized_Quaternion_s()
                                  : refTrajectories->get_quatTrajectories();
    // TODO: Standardize euler trajectories
    auto e_input_trajectories = settings.standardized
                                    ? inputTrajectories->get_euler_trajectories()
                                    : inputTrajectories->get_euler_trajectories();
    auto e_ref_trajectories = settings.standardized
                                  ? refTrajectories->get_euler_trajectories()
                                  : refTrajectories->get_euler_trajectories();
    alignment = AlgorithmExecutor::perform_DTW(
        q_input_trajectories,
        q_ref_trajectories, e_input_trajectories, e_ref_trajectories, settings.dtw_distance);
    IM_ASSERT(!std::get<1>(alignment).empty());
    wdtw_alignment = AlgorithmExecutor::perform_WDTW(q_input_trajectories,
                                                     q_ref_trajectories, e_input_trajectories, e_ref_trajectories,
                                                     settings.wdtw_g,
                                                     settings.wdtw_w_max, settings.wdtw_distance);
    wddtw_alignment = AlgorithmExecutor::perform_WDDTW(q_input_trajectories,
                                                       q_ref_trajectories, e_input_trajectories, e_ref_trajectories,
                                                       settings.wddtw_g,
                                                       settings.wddtw_w_max, settings.wddtw_distance);
    ssc1_alignment = AlgorithmExecutor::perform_SSC1_DTW(q_input_trajectories,
                                                         q_ref_trajectories, e_input_trajectories, e_ref_trajectories,
                                                         settings.dtw_distance);
    ssc2_alignment = AlgorithmExecutor::perform_SSC2_DTW(q_input_trajectories,
                                                         q_ref_trajectories, e_input_trajectories, e_ref_trajectories,
                                                         settings.dtw_distance);
    lw_alignment = AlgorithmExecutor::perform_LW_DTW(q_input_trajectories,
                                                     q_ref_trajectories, e_input_trajectories, e_ref_trajectories,
                                                     settings.dtw_distance,
                                                     settings.localWeights);

    lc_frechet_alignment = AlgorithmExecutor::perform_LCDFM(q_input_trajectories, q_ref_trajectories,
                                                            e_input_trajectories, e_ref_trajectories,
                                                            settings.dtw_distance);


    algorithms_results[DTW] = std::get<0>(alignment);
    algorithms_results[SSC1_DTW] = std::get<float>(ssc1_alignment);
    algorithms_results[SSC2_DTW] = std::get<float>(ssc2_alignment);
    algorithms_results[LW_DTW] = std::get<float>(lw_alignment);
    algorithms_results[WDTW] = std::get<float>(wdtw_alignment);
    algorithms_results[LC_FRECHET] = std::get<float>(lc_frechet_alignment);
    algorithms_results[EDR] = AlgorithmExecutor::perform_EDR_Quat(q_input_trajectories,
                                                                  q_ref_trajectories,
                                                                  e_input_trajectories,
                                                                  e_ref_trajectories,
                                                                  settings.edr_distance,
                                                                  settings.edr_epsilon);
    algorithms_results[TWED] = AlgorithmExecutor::perform_TWED_Quat(q_input_trajectories,
                                                                    q_ref_trajectories,
                                                                    e_input_trajectories,
                                                                    e_ref_trajectories,
                                                                    settings.twed_distance,
                                                                    settings.twed_nu,
                                                                    settings.twed_lambda);
    algorithms_results[LCSS] = AlgorithmExecutor::perform_LCSS_Quat(q_input_trajectories,
                                                                    q_ref_trajectories,
                                                                    e_input_trajectories,
                                                                    e_ref_trajectories,
                                                                    settings.lcss_distance,
                                                                    settings.lcss_epsilon,
                                                                    settings.lcss_delta);
    algorithms_results[FRECHET] = AlgorithmExecutor::perform_FRECHET_Pos(
        inputTrajectories->get_positions_trajectories(),
        refTrajectories->get_positions_trajectories(),
        settings.frechet_distance);
    algorithms_results[FRECHET_QUAT] = AlgorithmExecutor::perform_FRECHET_Quat(
        q_input_trajectories,
        q_ref_trajectories, e_input_trajectories, e_ref_trajectories,
        settings.frechet_distance);
    algorithms_results[WDDTW] = std::get<float>(wddtw_alignment);
}

void TrajectoryAnalysisManager::setSegmentsAndMatchings() {
    /*for (const auto &matching: this->matching_algorithms)
        delete matching;*/
    const int n = static_cast<int>(inputTrajectories->get_quatTrajectories().size());
    const int m = static_cast<int>(refTrajectories->get_quatTrajectories().size());
    // Classic DTW
    auto cdtw_segments = calcSegmentsAligned(std::get<1>(alignment), inputFrames, refFrames);
    auto cdtw_matching = new Matching(CDTW, std::get<2>(alignment), std::get<1>(alignment), cdtw_segments, n, m,
                                      std::get<0>(alignment));
    this->matching_algorithms[CDTW] = cdtw_matching;
    // Weighted DTW
    auto wdtw_segments = calcSegmentsAligned(std::get<1>(wdtw_alignment), inputFrames, refFrames);
    auto wdtw_matching = new Matching(CDTW, std::get<2>(wdtw_alignment), std::get<1>(wdtw_alignment), wdtw_segments, n,
                                      m, std::get<0>(wdtw_alignment));
    this->matching_algorithms[WEIGHTDTW] = wdtw_matching;
    // Weighted Derivative DTW
    auto wddtw_segments = calcSegmentsAligned(std::get<1>(wddtw_alignment), inputFrames, refFrames);
    auto wddtw_matching = new Matching(CDTW, std::get<2>(wddtw_alignment), std::get<1>(wddtw_alignment), wddtw_segments,
                                       n,
                                       m, std::get<0>(wddtw_alignment));
    this->matching_algorithms[WEIGHTDDTW] = wddtw_matching;

    auto ssc1_segments = calcSegmentsSSC1Aligned(std::get<1>(ssc1_alignment), inputFrames, refFrames);
    auto ssc1_matching = new Matching(CDTW, std::get<2>(ssc1_alignment), std::get<1>(ssc1_alignment), ssc1_segments,
                                      n,
                                      m, std::get<0>(ssc1_alignment));
    this->matching_algorithms[SSC1_DTW] = ssc1_matching;

    auto ssc2_segments = calcSegmentsSSC2Aligned(std::get<1>(ssc2_alignment), inputFrames, refFrames);
    auto ssc2_matching = new Matching(CDTW, std::get<2>(ssc2_alignment), std::get<1>(ssc2_alignment), ssc2_segments,
                                      n,
                                      m, std::get<0>(ssc2_alignment));
    this->matching_algorithms[SSC2_DTW] = ssc2_matching;

    // LW-DTW
    auto lwdtw_segments = calcSegmentsAligned(std::get<1>(lw_alignment), inputFrames, refFrames);
    auto lwdtw_matching = new Matching(LOCAL_WEIGHTS_DTW, std::get<2>(lw_alignment), std::get<1>(lw_alignment),
                                       lwdtw_segments, n, m,
                                       std::get<0>(lw_alignment));
    this->matching_algorithms[LW_DTW] = lwdtw_matching;

    auto lcdfm_segments = calcSegmentsAlignedFrechet(std::get<1>(lc_frechet_alignment), inputFrames, refFrames);
    auto lcdfm_matching = new Matching(LCD_FRECHET, std::get<float *>(lc_frechet_alignment),
                                       std::get<1>(lc_frechet_alignment), lcdfm_segments, n, m,
                                       std::get<float>(lc_frechet_alignment));
    this->matching_algorithms[LC_FRECHET] = lcdfm_matching;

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


