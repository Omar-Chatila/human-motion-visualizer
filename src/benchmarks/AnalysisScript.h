#ifndef DISTANCEMEASURESHMT_ANALYSISSCRIPT_H
#define DISTANCEMEASURESHMT_ANALYSISSCRIPT_H

#include <fstream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <input_parser.h>

#include "data.h"
#include "algo_settings.h"
#include "msm.h"
#include "segment_eval.h"

using namespace std;

inline Activity activity;
constexpr const char *rootDir = "../resources/benchmark_files/";

inline vector<string> in_files;
inline vector<string> re_files;
inline map<string, Trajectories *> input_trajectories;
inline map<string, Trajectories *> reference_trajectories;

inline map<Algorithm, string> algorithmMap = {
    {DTW, "DTW"},
    {WDTW, "WDTW"},
    {WDDTW, "WDDTW"},
    {SSC1_DTW, "SSC1 DTW"},
    {SSC2_DTW, "SSC2 DTW"},
    {LW_DTW, "LW DTW"},
    {LC_FRECHET, "LC Frechet"},
    {MSM, "MSM"},
    {TWED, "TW ED"},
    {EDR, "EDR"},
    {FRECHET, "Frechet"},
    {LCSS, "LCSS"},
};

inline map<Distances, string> distanceMap = {
    {PHI_1, "PHI 1"},
    {PHI_2, "PHI 2"},
    {PHI_3, "PHI 3"},
    {PHI_4, "PHI 4"},
    {PHI_1_WEIGHTED, "PHI 1 Weighted"},
    {PHI_2_WEIGHTED, "PHI 2 Weighted"},
    {PHI_3_WEIGHTED, "PHI 3 Weighted"},
    {PHI_4_WEIGHTED, "PHI 4 Weighted"},
    {EUCLID, "Euclid"},
    {MANHATTAN, "Manhattan"},
    {MINKOWSKI, "Minkowski"},
    {MAX_NORM, "Max Norm"},
    {MIN_DISTANCE, "Min Distance"},
    {CANBERRA, "Canberra"},
    {COS_SIMILARITY, "Cosine Similarity"},
    {COS_DIST1, "Cosine Distance 1"},
    {COS_DIST2, "Cosine Distance 2"},
    {HAMMING, "Hamming"},
    {EUCLID_W, "Euclid Weighted"},
    {MANHATTAN_W, "Manhattan Weighted"},
    {MINKOWSKI_W, "Minkowski Weighted"},
    {MAX_NORM_W, "Max Norm Weighted"},
    {MIN_DISTANCE_W, "Min Distance Weighted"},
    {CANBERRA_W, "Canberra Weighted"},
    {COSINE_SIMILARITY_W, "Cosine Similarity Weighted"},
    {COS_DISTANCE1_W, "Cosine Distance 1 Weighted"},
    {COS_DISTANCE2_W, "Cosine Distance 2 Weighted"},
    {HAMMING_W, "Hamming Weighted"}
};


static constexpr Distances AllFunctions[] = {
    PHI_1, PHI_2, PHI_3, PHI_4, PHI_1_WEIGHTED, PHI_2_WEIGHTED, PHI_3_WEIGHTED, PHI_4_WEIGHTED,
    EUCLID, MANHATTAN, MINKOWSKI, MAX_NORM, MIN_DISTANCE, CANBERRA, COS_SIMILARITY, COS_DIST1, COS_DIST2, HAMMING,
    EUCLID_W, MANHATTAN_W, MINKOWSKI_W, MAX_NORM_W, MIN_DISTANCE_W, CANBERRA_W, COSINE_SIMILARITY_W,
    COS_DISTANCE1_W,
    COS_DISTANCE2_W, HAMMING_W
};

// Example subsets
namespace Joint {
    enum SubsetType {
        LowerBody, UpperBody, FullBody, MinimalEssential, Essential
    };

    inline vector<Type> lower_body_subset = {l_hip, l_knee, l_ankle, r_hip, r_knee, r_ankle};
    inline vector<Type> upper_body_subset = {
        HumanoidRoot, vl5, vt10, vc7, skullbase, l_sternoclavicular, l_shoulder,
        l_elbow, l_wrist, r_sternoclavicular, r_shoulder, r_elbow, r_wrist
    };
    inline vector<Type> full_body_subset = {
        HumanoidRoot, vl5, vt10, vc7, skullbase, l_sternoclavicular, l_shoulder,
        l_elbow, l_wrist, r_sternoclavicular, r_shoulder, r_elbow, r_wrist, l_hip,
        l_knee, l_ankle, r_hip, r_knee, r_ankle
    };
    inline vector<Type> minimal_essential_subset = {HumanoidRoot, l_hip, r_hip, l_knee, r_knee, l_ankle, r_ankle};
    inline vector<Type> essential_subset = {
        HumanoidRoot, vl5, vt10, vc7, skullbase, l_hip, r_hip, l_knee, r_knee,
        l_ankle, r_ankle
    };
    static const vector<Type> AllSets[] = {
        /*lower_body_subset, upper_body_subset, */full_body_subset,
        /*minimal_essential_subset, */essential_subset
    };
}

inline std::map<int, std::string> subsetMap = {
    {0, "lower_body_subset"},
    {1, "upper_body_subset"},
    {2, "full_body_subset"},
    {3, "minimal_essential_subset"},
    {4, "essential_subset"}
};

inline vector<array<bool, JOINT_COUNT> > getJointSelectionCombinations() {
    vector<array<bool, JOINT_COUNT> > selectedJointsLists;
    for (auto &subset: Joint::AllSets) {
        array<bool, JOINT_COUNT> selectedJoints{};
        for (Joint::Type type: subset) {
            selectedJoints[type] = true;
        }
        selectedJointsLists.emplace_back(selectedJoints);
    }
    return selectedJointsLists;
}

inline vector<array<bool, JOINT_COUNT> > jointSubSets = getJointSelectionCombinations();

inline void initFilesLocations() {
    string activity_folder;
    if (activity == SQUATS) {
        activity_folder = "squats";
    } else if (activity == TAI_CHI) {
        activity_folder = "taichi";
    }

    string activity_path = filesystem::path(rootDir + activity_folder).generic_string();
    regex input_file_regex(".*\\.txt");
    regex ref_file_regex("expertise.*\\.txt");

    for (const auto &entry: filesystem::directory_iterator(activity_path)) {
        string file_name = entry.path().filename().generic_string(); // Ensure consistent filename format
        string full_path = entry.path().generic_string(); // Ensure consistent path format

        if (regex_match(file_name, ref_file_regex)) {
            re_files.push_back(full_path);
        } else if (regex_match(file_name, input_file_regex)) {
            in_files.push_back(full_path);
        }
    }
}

inline void createTrajectories() {
    size_t totalFiles = in_files.size() + re_files.size();
    size_t processedFiles = 0;

    // Process input files
    for (const auto &inputFile: in_files) {
        cout << "Processing input file " << ++processedFiles << " of " << totalFiles << ": " << inputFile
                << endl;
        auto *inputParser = new Input_parser(inputFile.c_str());
        vector<Frame> inputFrames = inputParser->get_frames();
        auto *current_inp_trajectories = new Trajectories(inputFrames);
        delete inputParser;
        input_trajectories[inputFile] = current_inp_trajectories;
    }

    // Process reference files
    for (const auto &refFile: re_files) {
        cout << "Processing reference file " << ++processedFiles << " of " << totalFiles << ": " << refFile
                << endl;
        auto *refParser = new Input_parser(refFile.c_str());
        vector<Frame> refFrames = refParser->get_frames();
        auto *current_ref_trajectories = new Trajectories(refFrames);
        delete refParser;
        reference_trajectories[refFile] = current_ref_trajectories;
    }
}


inline void performAlgorithm(const std::string &input, const std::string &ref, Algorithm algorithm, Distances dist,
                             const std::string &subsetName, int threadId, bool standard) {
    std::ofstream logFile("algorithm_results_" + std::to_string(threadId) + ".csv", std::ios_base::app);
    logFile << std::fixed << std::setprecision(4);

    auto key = std::make_pair(input, ref);
    auto inp_trajectories = input_trajectories[input];
    auto ref_trajectories = reference_trajectories[ref];

    auto inputFrames = inp_trajectories->getFrames();
    auto refFrames = ref_trajectories->getFrames();

    auto inp_traj = inp_trajectories->get_quatTrajectories();
    auto ref_traj = ref_trajectories->get_quatTrajectories();

    auto v_in = inp_trajectories->get_positions_trajectories();
    auto v_ref = ref_trajectories->get_positions_trajectories();

    const int N = inputFrames.size();
    const int M = refFrames.size();
    const float normal = static_cast<float>(N) / static_cast<float>(M);

    int st = standard;
    auto e_in = inp_trajectories->get_euler_trajectories();
    auto e_ref = ref_trajectories->get_euler_trajectories();

    if (standard && dist != PHI_1) {
        inp_traj = inp_trajectories->get_normalized_Quaternion_s();
        ref_traj = ref_trajectories->get_normalized_Quaternion_s();
    } else if (standard && dist == PHI_1) {
        e_in = inp_trajectories->get_normalized_euler_angles();
        e_ref = ref_trajectories->get_normalized_euler_angles();
    }

    float n = static_cast<float>(max(inp_traj.size(), ref_traj.size()));
    float m = static_cast<float>(min(inp_traj.size(), ref_traj.size()));
    auto normLW = Vec3D(sqrt(1.0f + (n / m)), 1, 1);

    vector<Vec3D> LocalWeights = {
        {2.0f, 1.0f, 1.0f},
        {sqrt(2.0f), 1.0f, 1.0f},
        {1.5f, 1.0f, 1.0f}
    };

    switch (algorithm) {
        case DTW: // DTW specific code
        {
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

            const auto &[dtw_cost, dtw_path] = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
            auto alignedSegments = calcSegmentsAligned(dtw_path, inputFrames, refFrames);
            std::array<int, 5> inAl{};
            std::array<int, 5> reAl{};
            calculateIntervals(alignedSegments, inAl, reAl);
            float dtw_segmentScore = alignmentScore(inAl, reAl);
            if (std::isnan(dtw_cost)) return;
            if (std::isnan(dtw_segmentScore)) return;
            logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' << algorithmMap[
                        algorithm] << ',' << distanceMap[dist]
                    << ',' << dtw_cost / normal
                    << ',' << dtw_segmentScore
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A," << subsetName << "," << st << '\n';
        }
        break;
        case WDTW: {
            float *c_matrix;
            float best_ss = 0;
            float best_g = 0;
            float best_cost = 0;
            for (float g = 0.001f; g <= 0.005f; g += 0.001f) {
                float w_max = 1.0f;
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

                const auto &[wdtw_cost, wdtw_path] = Dtw::get_cost_and_alignment(
                    c_matrix, inp_traj.size(), ref_traj.size());

                auto alignedSegments = calcSegmentsAligned(wdtw_path, inputFrames, refFrames);
                std::array<int, 5> inAl{};
                std::array<int, 5> reAl{};
                calculateIntervals(alignedSegments, inAl, reAl);
                float local_segmentScore = alignmentScore(inAl, reAl);
                if (best_ss < local_segmentScore) {
                    best_g = g;
                    best_ss = local_segmentScore;
                    best_cost = wdtw_cost;
                }
            }
            logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' << algorithmMap[
                        algorithm] << ','
                    << distanceMap[dist] << ','
                    << best_cost / normal << ','
                    << best_ss << ',' << best_g << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A," << subsetName << ","
                    <<
                    st <<
                    '\n';
        }
        break;
        case WDDTW: {
            float *wddtw_matrix;
            for (float g = 0.001f; g <= 0.005f; g += 0.001f) {
                float w_max = 1.0f;
                if (isEulerFunction(dist)) {
                    wddtw_matrix = Dtw::wddtw(e_in, e_ref, dist == PHI_1_WEIGHTED, g, w_max);
                } else if (isQuaternionFunction(dist)) {
                    wddtw_matrix = Dtw::wddtw(inp_traj, ref_traj, selectFunctions[dist], g, w_max);
                } else if (isQuaternionFunctionWeighted(dist)) {
                    wddtw_matrix = Dtw::wddtw(inp_traj, ref_traj, weightFunctions[dist - 4], g, w_max);
                } else if (isVectorFunction(dist)) {
                    wddtw_matrix = Dtw::wddtw(v_in, v_ref, selectVecFunctions[dist - 8], g, w_max);
                } else {
                    wddtw_matrix = Dtw::wddtw(v_in, v_ref, weightVecFunctions[dist - 18], g, w_max);
                }
                const auto &[wddtw_cost, wddtw_path] = Dtw::get_cost_and_alignment(
                    wddtw_matrix, inp_traj.size(), ref_traj.size());
                auto alignedSegments = calcSegmentsAligned(wddtw_path, inputFrames, refFrames);
                std::array<int, 5> inAl{};
                std::array<int, 5> reAl{};
                calculateIntervals(alignedSegments, inAl, reAl);
                auto segmentScore = alignmentScore(inAl, reAl);
                logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' << algorithmMap[
                            algorithm] << ','
                        << distanceMap[dist] << ','
                        << wddtw_cost / normal << ','
                        << segmentScore << ',' << g << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A," << subsetName <<
                        "," <<
                        st <<
                        '\n';
            }
        }
        break;
        case SSC1_DTW: {
            float *ssc1_matrix;
            if (isEulerFunction(dist)) {
                ssc1_matrix = Dtw::ss1_dtw(e_in, e_ref, dist == PHI_1_WEIGHTED);
            } else if (isQuaternionFunction(dist)) {
                ssc1_matrix = Dtw::ss1_dtw(inp_traj, ref_traj, selectFunctions[dist]);
            } else if (isQuaternionFunctionWeighted(dist)) {
                ssc1_matrix = Dtw::ss1_dtw(inp_traj, ref_traj, weightFunctions[dist - 4]);
            } else if (isVectorFunction(dist)) {
                ssc1_matrix = Dtw::ss1_dtw(v_in, v_ref, selectVecFunctions[dist - 8]);
            } else {
                ssc1_matrix = Dtw::ss1_dtw(v_in, v_ref, weightVecFunctions[dist - 18]);
            }
            const auto &[costssc, ssc1_alignment] = Dtw::get_cost_and_alignment_ss1(
                ssc1_matrix, inp_traj.size(), ref_traj.size());
            auto alignedSegments = calcSegmentsSSC1Aligned(ssc1_alignment, inputFrames, refFrames);
            std::array<int, 5> inAl{};
            std::array<int, 5> reAl{};
            calculateIntervals(alignedSegments, inAl, reAl);
            float segmentScore_ssc = alignmentScore(inAl, reAl);
            logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' << algorithmMap[
                        algorithm] << ',' << distanceMap[dist]
                    << ',' << costssc / normal
                    << ',' << segmentScore_ssc
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A," << subsetName << "," << st << '\n';
        }
        break;
        case SSC2_DTW: {
            float *ssc2_matrix;
            if (isEulerFunction(dist)) {
                ssc2_matrix = Dtw::ssc2_dtw(e_in, e_ref, dist == PHI_1_WEIGHTED);
            } else if (isQuaternionFunction(dist)) {
                ssc2_matrix = Dtw::ssc2_dtw(inp_traj, ref_traj, selectFunctions[dist]);
            } else if (isQuaternionFunctionWeighted(dist)) {
                ssc2_matrix = Dtw::ssc2_dtw(inp_traj, ref_traj, weightFunctions[dist - 4]);
            } else if (isVectorFunction(dist)) {
                ssc2_matrix = Dtw::ssc2_dtw(v_in, v_ref, selectVecFunctions[dist - 8]);
            } else {
                ssc2_matrix = Dtw::ssc2_dtw(v_in, v_ref, weightVecFunctions[dist - 18]);
            }
            const auto &[costssc2, alignment2] = Dtw::get_cost_and_alignment_ss1(
                ssc2_matrix, inp_traj.size(), ref_traj.size());
            auto alignedSegments = calcSegmentsSSC1Aligned(alignment2, inputFrames, refFrames);
            std::array<int, 5> inAl{};
            std::array<int, 5> reAl{};
            calculateIntervals(alignedSegments, inAl, reAl);
            auto segmentScore = alignmentScore(inAl, reAl);
            logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' << algorithmMap[
                        algorithm] << ',' << distanceMap[dist]
                    << ',' << costssc2 / normal
                    << ',' << segmentScore
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A," << subsetName << "," << st << '\n';
        }
        break;
        case LW_DTW: {
            float *c_matrix;
            LocalWeights.emplace_back(normLW);
            for (auto &lw: LocalWeights) {
                if (isEulerFunction(dist))
                    c_matrix = Dtw::local_weights_dtw(e_in, e_ref, dist == PHI_1_WEIGHTED, lw);
                else if (isQuaternionFunction(dist))
                    c_matrix = Dtw::local_weights_dtw(inp_traj, ref_traj, selectFunctions[dist], lw);
                else if (isQuaternionFunctionWeighted(dist))
                    c_matrix = Dtw::local_weights_dtw(inp_traj, ref_traj, weightFunctions[dist - 4], lw);
                else if (isVectorFunction(dist))
                    c_matrix = Dtw::local_weights_dtw(v_in, v_ref, selectVecFunctions[dist - 8], lw);
                else
                    c_matrix = Dtw::local_weights_dtw(v_in, v_ref, weightVecFunctions[dist - 18], lw);

                auto [costLW, alignmentLW] = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
                auto alignedSegments = calcSegmentsAligned(alignmentLW, inputFrames, refFrames);
                std::array<int, 5> inAl{};
                std::array<int, 5> reAl{};
                calculateIntervals(alignedSegments, inAl, reAl);
                auto segmentScore = alignmentScore(inAl, reAl);
                logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' << algorithmMap[
                            algorithm] << ','
                        << distanceMap[dist] << ','
                        << costLW / normal << ','
                        << segmentScore << ",N/A,N/A" << lw.x << ',' << lw.y << ',' << lw.z << ','
                        << ",N/A,N/A,N/A,N/A,N/A,N/A,"
                        << subsetName << "," << st << '\n';
            }
            LocalWeights.pop_back();
        }
        break;
        case EDR: {
            for (float epsilon = 0.1f; epsilon <= 1.5f; epsilon += 0.1f) {
                float edr_cost;
                if (isEulerFunction(dist)) {
                    edr_cost = static_cast<float>(
                        EditDistance::edr(e_in, e_ref, epsilon, dist == PHI_1_WEIGHTED));
                } else if (isQuaternionFunction(dist)) {
                    edr_cost = static_cast<float>(
                        EditDistance::edr(inp_traj, ref_traj, epsilon, selectFunctions[dist]));
                } else if (isQuaternionFunctionWeighted(dist))
                    edr_cost = static_cast<float>(
                        EditDistance::edr(inp_traj, ref_traj, epsilon, weightFunctions[dist - 4]));
                else if (isVectorFunction(dist))
                    edr_cost = static_cast<float>(
                        EditDistance::edr(v_in, v_ref, epsilon, selectVecFunctions[dist - 8]));
                else
                    edr_cost = static_cast<float>(EditDistance::edr(v_in, v_ref, epsilon,
                                                                    weightVecFunctions[dist - 18]));
                if (std::isnan(edr_cost)) return;
                logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' << algorithmMap[
                            algorithm] << ','
                        << distanceMap[dist] << ','
                        << edr_cost / normal << ','
                        << "N/A" << ",N/A,N/A,N/A,N/A,N/A,N/A," << epsilon << ",N/A,N/A,N/A,N/A," << subsetName
                        <<
                        "," << st << '\n';
            }
        }
        break;
        case TWED: {
            float *c_matrix;
            float twed_cost;
            for (int stepNu = 5; stepNu <= 15; stepNu++) {
                float nu = 0.05f * stepNu;
                for (int stepL = 4; stepL <= 10; stepL++) {
                    auto lambda = static_cast<float>(stepL * 0.5);
                    if (isEulerFunction(dist)) {
                        c_matrix = EditDistance::twed(e_in, e_ref, nu, lambda, dist == PHI_1_WEIGHTED);
                    } else if (isQuaternionFunction(dist)) {
                        c_matrix = EditDistance::twed(inp_traj, ref_traj, nu, lambda, selectFunctions[dist]);
                    } else if (isQuaternionFunctionWeighted(dist)) {
                        c_matrix = EditDistance::twed(inp_traj, ref_traj, nu, lambda, weightFunctions[dist - 4]);
                    } else if (isVectorFunction(dist)) {
                        c_matrix = EditDistance::twed(v_in, v_ref, nu, lambda, selectVecFunctions[dist - 8]);
                    } else {
                        c_matrix = EditDistance::twed(v_in, v_ref, nu, lambda, weightVecFunctions[dist - 18]);
                    }
                    const auto &[cost, path] = EditDistance::get_path_and_cost(
                        c_matrix, inp_traj.size(), ref_traj.size());
                    twed_cost = cost;
                    auto alignedSegments = calcSegmentsAligned(path, inputFrames, refFrames);
                    std::array<int, 5> inAl{};
                    std::array<int, 5> reAl{};
                    calculateIntervals(alignedSegments, inAl, reAl);
                    auto segmentScore = alignmentScore(inAl, reAl);
                    logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' <<
                            algorithmMap[algorithm] << ','
                            << distanceMap[dist] << ','
                            << twed_cost / normal << ','
                            << segmentScore << ",N/A,N/A,N/A,N/A,N/A,N/A," << nu << "," << lambda << ",N/A,N/A,N/A," <<
                            subsetName << "," << st << '\n';
                }
            }
        }
        break;
        case FRECHET: {
            float f_cost;
            if (isEulerFunction(dist))
                f_cost = Frechet::frechet(e_in, e_ref, false);
            else if (isQuaternionFunction(dist))
                f_cost = Frechet::frechet(inp_traj, ref_traj, selectFunctions[dist]);
            else if (isQuaternionFunctionWeighted(dist))
                f_cost = Frechet::frechet(inp_traj, ref_traj, weightFunctions[dist - 4]);
            else if (isVectorFunction(dist))
                f_cost = Frechet::frechet(v_in, v_ref, selectVecFunctions[dist - 8]);
            else
                f_cost = Frechet::frechet(v_in, v_ref, weightVecFunctions[dist - 18]);
            if (std::isnan(f_cost)) return;
            logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' << algorithmMap[
                        algorithm] << ',' << distanceMap[dist]
                    << ',' << f_cost
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A," << subsetName << "," << st << '\n';
        }
        break;
        case LC_FRECHET: {
            std::tuple<float, std::vector<int>, float *> frechet_result;
            float f_cost;
            if (isEulerFunction(dist))
                frechet_result = Frechet::locally_correct_matching(e_in, e_ref, dist == PHI_1_WEIGHTED);
            else if (isQuaternionFunction(dist))
                frechet_result = Frechet::locally_correct_matching(inp_traj, ref_traj, selectFunctions[dist]);
            else if (isQuaternionFunctionWeighted(dist))
                frechet_result = Frechet::locally_correct_matching(inp_traj, ref_traj, weightFunctions[dist - 4]);
            else if (isVectorFunction(dist))
                frechet_result = Frechet::locally_correct_matching(v_in, v_ref, selectVecFunctions[dist - 8]);
            else
                frechet_result = Frechet::locally_correct_matching(v_in, v_ref, weightVecFunctions[dist - 18]);
            auto f_path = std::get<1>(frechet_result);
            f_cost = std::get<0>(frechet_result);
            auto alignedSegments = calcSegmentsAligned(f_path, inputFrames, refFrames);
            std::array<int, 5> inAl{};
            std::array<int, 5> reAl{};
            calculateIntervals(alignedSegments, inAl, reAl);
            auto segmentScore = alignmentScore(inAl, reAl);

            logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' << algorithmMap[
                        algorithm] << ',' << distanceMap[dist]
                    << ',' << f_cost / normal
                    << ',' << segmentScore
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A," << subsetName << "," << st << '\n';
        }

        break;
        case LCSS: {
            float lcss_cost;
            for (int stepEps = 1; stepEps <= 8; stepEps += 1) {
                float epsilon = 0.1f * stepEps;
                for (int stepD = 10; stepD <= 50; stepD += 10) {
                    auto delta = static_cast<float>(stepD);
                    if (isEulerFunction(dist))
                        lcss_cost = LCSS::lcss(e_in, e_ref, epsilon, delta, dist == PHI_1_WEIGHTED);
                    else if (isQuaternionFunction(dist))
                        lcss_cost = LCSS::lcss(inp_traj, ref_traj, epsilon, delta, selectFunctions[dist]);
                    else if (isQuaternionFunctionWeighted(dist))
                        lcss_cost = LCSS::lcss(inp_traj, ref_traj, epsilon, delta, weightFunctions[dist - 4]);
                    else if (isVectorFunction(dist))
                        lcss_cost = LCSS::lcss(v_in, v_ref, epsilon, delta, selectVecFunctions[dist - 8]);
                    else
                        lcss_cost = LCSS::lcss(v_in, v_ref, epsilon, delta, weightVecFunctions[dist - 18]);

                    if (std::isnan(lcss_cost)) return;
                    logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' <<
                            algorithmMap[algorithm] << ','
                            << distanceMap[dist] << ','
                            << (lcss_cost) <<
                            ','
                            << "N/A" << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A," << epsilon << ',' << delta << ',' <<
                            "N/A," << subsetName << "," << st << '\n';
                }
            }
        }
        break;
        case MSM: {
            float msm_cost = 0;
            float msm_score = 0;
            float best_c = 0;
            for (float c = 0.0f; c <= 1.2f; c += 0.1f) {
                float local_cost = 0.0f;
                vector<int> msm_path;
                std::pair<float, int *> pair;
                if (isEulerFunction(dist)) {
                    pair = MSM::MSM_Distance(e_in, e_ref, false, c);
                    msm_path = MSM::getAlignment(e_in.size(), e_ref.size(), pair.second);
                } else if (isQuaternionFunction(dist)) {
                    pair = MSM::MSM_Distance(inp_traj, ref_traj, selectFunctions[dist], c);
                    msm_path = MSM::getAlignment(inp_traj.size(), ref_traj.size(), pair.second);
                } else if (isQuaternionFunctionWeighted(dist)) {
                    pair = MSM::MSM_Distance(inp_traj, ref_traj, weightFunctions[dist - 4], c);
                    msm_path = MSM::getAlignment(inp_traj.size(), ref_traj.size(), pair.second);
                } else if (isVectorFunction(dist)) {
                    pair = MSM::MSM_Distance(v_in, v_ref, selectVecFunctions[dist - 8], c);
                    msm_path = MSM::getAlignment(v_in.size(), v_ref.size(), pair.second);
                } else {
                    pair = MSM::MSM_Distance(v_in, v_ref, weightVecFunctions[dist - 18], c);
                    msm_path = MSM::getAlignment(v_in.size(), v_ref.size(), pair.second);
                }
                local_cost = pair.first;
                auto msm_segments = calcSegmentsAlignedNoOffset(msm_path, inputFrames, refFrames);
                std::array<int, 5> inAl{};
                std::array<int, 5> reAl{};
                calculateIntervals(msm_segments, inAl, reAl);
                float local_segmentScore = alignmentScore(inAl, reAl);
                if (std::isnan(local_cost)) continue;
                if (std::isnan(local_segmentScore)) continue;
                if (local_segmentScore > msm_score) {
                    msm_score = local_segmentScore;
                    msm_cost = local_cost;
                    best_c = c;
                }
            }
            if (msm_score > 1.0f) std::exit(EXIT_FAILURE);
            logFile << cropString(input) << ',' << cropString(ref) << ',' << N << ',' << M << ',' << algorithmMap[
                        algorithm] << ',' << distanceMap[dist]
                    << ',' << (msm_cost / normal)
                    << ',' << msm_score
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A" << "," << best_c << "," << subsetName << "," << st <<
                    '\n';
        }
        break;
    }
    logFile.close();
}

inline void processInput(const string &inputFile, int tn) {
    int i = 0;
    for (auto &refFile: re_files) {
        for (int k = 0; k <= 1; ++k) {
            bool standard = k == 0;
            for (const auto algorithm: AllAlgorithms) {
                if (!((algorithm == DTW) || (algorithm == SSC1_DTW) || (algorithm == MSM) || (algorithm == WDTW)))
                    continue;
                for (int j = 0; j < jointSubSets.size(); j++) {
                    const auto &jointSelection = jointSubSets[j];
                    AlgoSettings::getInstance().selected_joints = jointSelection;
                    for (const auto distFunc: AllFunctions) {
                        if (distFunc >= PHI_1_WEIGHTED && distFunc <= PHI_4_WEIGHTED || distFunc >= EUCLID_W || distFunc
                            == COS_SIMILARITY)
                            continue;
                        if (standard && distFunc > PHI_4) continue;
                        auto name = subsetMap[j];
                        performAlgorithm(inputFile, refFile, algorithm, distFunc, name, tn, standard);
                    }
                }
            }
        }
        i++;
        std::cout << "Thread " << tn << ": " << static_cast<float>(i) / static_cast<float>(re_files.size()) *
                100.0f << "%" << std::endl;
    }
}


inline void mergeCSVFiles(int numThreads, const int fold) {
    std::ofstream outputFile("algorithm_results.csv");
    outputFile
            << "InputFile,ReferenceFile,N,M,Algorithm,DistanceFunction,Cost,SegmentScore,wdtw_g,wddtw_g,lw_x,lw_y,lw_z,edr_eps,nu,lambda,lcss_eps,lcss_delta,msm_c,joints_subset,normalized\n";

    for (int i = 0; i < numThreads; i++) {
        std::ifstream inputFile("algorithm_results_" + std::to_string(i) + ".csv");
        std::string line;
        while (std::getline(inputFile, line)) {
            outputFile << line << "\n";
        }
        inputFile.close();
    }
    outputFile.close();
}

inline void runAnalysis(const int fold) {
    constexpr int LIMIT = 10;
    std::vector<std::thread> threads;
    threads.reserve(LIMIT);

    initFilesLocations();
    createTrajectories();

    auto start = std::chrono::steady_clock::now();

    int i = 0;
    while (threads.size() < LIMIT - 1) {
        if (input_trajectories[in_files[i]]->size() > 650) continue;
        threads.emplace_back(processInput, in_files[i], i++);
    }

    std::cout << "here" << std::endl;

    std::string inputFile;
    for (auto file: in_files) {
        if (file.contains("fb_21_pre_splitted_5")) {
            inputFile = file;
            break;
        }
    }

    threads.emplace_back(processInput, inputFile, LIMIT - 1);

    for (auto &thread: threads) {
        thread.join();
    }

    auto end = std::chrono::steady_clock::now();
    std::chrono::duration<double> elapsed = end - start;
    int seconds = static_cast<int>(elapsed.count());
    std::cout << "Overall execution time: " << seconds / 3600 << ":" << seconds / 60 << ":" << seconds % 60
            << std::endl;

    mergeCSVFiles(LIMIT, fold);
}

inline void runAnalysis() {
    runAnalysis(0);
}

#endif //DISTANCEMEASURESHMT_ANALYSISSCRIPT_H
