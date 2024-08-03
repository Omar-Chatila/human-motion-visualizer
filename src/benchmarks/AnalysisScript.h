#ifndef DISTANCEMEASURESHMT_ANALYSISSCRIPT_H
#define DISTANCEMEASURESHMT_ANALYSISSCRIPT_H

#include <fstream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <input_parser.h>

#include "data.h"
#include "algo_settings.h"
#include "segment_eval.h"

using namespace std;

inline Activity activity;
constexpr const char *rootDirectory = "../resources/benchmark_files/";

inline vector<string> input_files;
inline vector<string> ref_files;
inline map<string, Trajectories *> input_trajectories;
inline map<string, Trajectories *> reference_trajectories;

inline map<Algorithm, string> algorithmMap = {
    {DTW, "DTW"},
    {WDTW, "WDTW"},
    {WDDTW, "WDDTW"},
    {SSC1_DTW, "SSC1 DTW"},
    {SSC2_DTW, "SSC2 DTW"},
    {LW_DTW, "LW DTW"},
    {EDR, "EDR"},
    {TWED, "TW ED"},
    {FRECHET, "Frechet Vec"},
    {FRECHET_QUAT, "Frechet Quat"},
    {LC_FRECHET, "LC Frechet"},
    {LCSS, "LCSS"}
};


static constexpr Distances AllFunctions[] = {
    PHI_1, PHI_2, PHI_3, PHI_4, PHI_1_WEIGHTED, PHI_2_WEIGHTED, PHI_3_WEIGHTED,
    PHI_4_WEIGHTED
};


inline function<float(const Vec3D *, const Vec3D *)> vector_euclid = vec_dist;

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
        lower_body_subset, upper_body_subset, full_body_subset,
        minimal_essential_subset, essential_subset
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

    string activity_path = filesystem::path(rootDirectory + activity_folder).generic_string();
    regex input_file_regex(".*\\.txt");
    regex ref_file_regex("expertise.*\\.txt");

    for (const auto &entry: filesystem::directory_iterator(activity_path)) {
        string file_name = entry.path().filename().generic_string(); // Ensure consistent filename format
        string full_path = entry.path().generic_string(); // Ensure consistent path format

        if (regex_match(file_name, ref_file_regex)) {
            ref_files.push_back(full_path);
        } else if (regex_match(file_name, input_file_regex)) {
            input_files.push_back(full_path);
        }
    }
}

inline void createTrajectories() {
    size_t totalFiles = input_files.size() + ref_files.size();
    size_t processedFiles = 0;

    // Process input files
    for (const auto &inputFile: input_files) {
        cout << "Processing input file " << ++processedFiles << " of " << totalFiles << ": " << inputFile
                << endl;
        auto *inputParser = new Input_parser(inputFile.c_str());
        vector<Frame> inputFrames = inputParser->get_frames();
        auto *current_inp_trajectories = new Trajectories(inputFrames);
        delete inputParser;
        input_trajectories[inputFile] = current_inp_trajectories;
    }

    // Process reference files
    for (const auto &refFile: ref_files) {
        cout << "Processing reference file " << ++processedFiles << " of " << totalFiles << ": " << refFile
                << endl;
        auto *refParser = new Input_parser(refFile.c_str());
        vector<Frame> refFrames = refParser->get_frames();
        auto *current_ref_trajectories = new Trajectories(refFrames);
        delete refParser;
        reference_trajectories[refFile] = current_ref_trajectories;
    }
}

inline void PrepareData(const std::array<int, 10> &values, int *data_reg) {
    for (int i = 0; i < 10; i++) {
        data_reg[i] = std::max(values[i], 0);
    }
    for (int i = 2; i < 10; i++) {
        data_reg[i] -= values[i - 2];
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

    int st = standard;

    if (standard && dist != PHI_1) {
        inp_traj = inp_trajectories->get_normalized_Quaternion_s();
        ref_traj = ref_trajectories->get_normalized_Quaternion_s();
    }

    auto e_inp_traj = inp_trajectories->get_euler_trajectories();
    auto e_ref_traj = ref_trajectories->get_euler_trajectories();

    pair<float, vector<int> > dtw_result;
    float cost;
    float segmentScore = 0.0f;
    array<int, 10> alignedSegments;
    std::array<int, 5> inAl{};
    std::array<int, 5> reAl{};

    float n = static_cast<float>(max(inp_traj.size(), ref_traj.size()));
    float m = static_cast<float>(min(inp_traj.size(), ref_traj.size()));
    auto normLW = Vec3D(sqrt(1.0f + (n / m)), 1, 1);

    vector<Vec3D> LocalWeights = {
        {2.0f, 1.0f, 1.0f},
        {sqrt(2.0f), 1.0f, 1.0f},
        {1.5f, 1.0f, 1.0f}
    };

    switch (algorithm) {
        case DTW:
            // DTW specific code
            float *c_matrix;
            if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
                c_matrix = Dtw::dtw(e_inp_traj, e_ref_traj, dist == PHI_1_WEIGHTED);
            else if (dist <= PHI_4)
                c_matrix = Dtw::dtw(inp_traj, ref_traj, selectFunctions[dist]);
            else
                c_matrix = Dtw::dtw(inp_traj, ref_traj, weightFunctions[dist - 4]);
            dtw_result = Dtw::get_cost_and_alignment(c_matrix, inp_traj.size(), ref_traj.size());
            cost = dtw_result.first;
            alignedSegments = calcSegmentsAligned(dtw_result.second, inputFrames, refFrames);
            calculateIntervals(alignedSegments, inAl, reAl);
            segmentScore = alignmentScore(inAl, reAl);
            logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ',' << dist
                    << ',' << cost
                    << ',' << segmentScore
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A" << subsetName << "," << st << '\n';
            break;
        case WDTW:
            for (float g = 0.0001f; g <= 0.002f; g += 0.0001f) {
                float *wdtw_matrix;
                // Log g
                if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
                    wdtw_matrix = Dtw::wdtw(e_inp_traj, e_ref_traj, dist == PHI_1_WEIGHTED, g, 1.0f);
                else if (dist <= PHI_4)
                    wdtw_matrix = Dtw::wdtw(inp_traj, ref_traj, selectFunctions[dist], g, 1.0f);
                else
                    wdtw_matrix = Dtw::wdtw(inp_traj, ref_traj, weightFunctions[dist - 4], g, 1.0f);
                dtw_result = Dtw::get_cost_and_alignment(wdtw_matrix, inp_traj.size(), ref_traj.size());
                cost = dtw_result.first;
                alignedSegments = calcSegmentsAligned(dtw_result.second, inputFrames, refFrames);
                calculateIntervals(alignedSegments, inAl, reAl);
                segmentScore = alignmentScore(inAl, reAl);
                logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ','
                        << dist << ','
                        << cost << ','
                        << segmentScore << ',' << g << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A," << subsetName << "," <<
                        st <<
                        '\n';
            }
            break;
        case WDDTW:
            // Add logging here
            break;
        case SSC1_DTW:
            float *ssc1_matrix;
            if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
                ssc1_matrix = Dtw::ss1_dtw(e_inp_traj, e_ref_traj, dist == PHI_1_WEIGHTED);
            else if (dist <= PHI_4)
                ssc1_matrix = Dtw::ss1_dtw(inp_traj, ref_traj, selectFunctions[dist]);
            else
                ssc1_matrix = Dtw::ss1_dtw(inp_traj, ref_traj, weightFunctions[dist - 4]);
            dtw_result = Dtw::get_cost_and_alignment_ss1(ssc1_matrix, inp_traj.size(), ref_traj.size());
            cost = dtw_result.first;
            alignedSegments = calcSegmentsSSC1Aligned(dtw_result.second, inputFrames, refFrames);
            calculateIntervals(alignedSegments, inAl, reAl);
            segmentScore = alignmentScore(inAl, reAl);
            logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ',' << dist
                    << ',' << cost
                    << ',' << segmentScore
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A" << subsetName << "," << st << '\n';
            break;
        case SSC2_DTW:
            float *ssc2_matrix;
            if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
                ssc2_matrix = Dtw::ssc2_dtw(e_inp_traj, e_ref_traj, dist == PHI_1_WEIGHTED);
            else if (dist <= PHI_4)
                ssc2_matrix = Dtw::ssc2_dtw(inp_traj, ref_traj, selectFunctions[dist]);
            else
                ssc2_matrix = Dtw::ssc2_dtw(inp_traj, ref_traj, weightFunctions[dist - 4]);
            dtw_result = Dtw::get_cost_and_alignment_ss2(ssc2_matrix, inp_traj.size(), ref_traj.size());
            cost = dtw_result.first;
            alignedSegments = calcSegmentsSSC2Aligned(dtw_result.second, inputFrames, refFrames);
            calculateIntervals(alignedSegments, inAl, reAl);
            segmentScore = alignmentScore(inAl, reAl);
            logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ',' << dist
                    << ',' << cost
                    << ',' << segmentScore
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A" << subsetName << "," << st << '\n';
            break;
        case LW_DTW:
            LocalWeights.emplace_back(normLW);
            for (auto &lw: LocalWeights) {
                float *lw_matrix;
                // Log lw.x, lw.y, lw.z
                if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
                    lw_matrix = Dtw::local_weights_dtw(e_inp_traj, e_ref_traj, dist == PHI_1_WEIGHTED, lw);
                else if (dist <= PHI_4)
                    lw_matrix = Dtw::local_weights_dtw(inp_traj, ref_traj, selectFunctions[dist], lw);
                else
                    lw_matrix = Dtw::local_weights_dtw(inp_traj, ref_traj, weightFunctions[dist - 4], lw);
                dtw_result = Dtw::get_cost_and_alignment(lw_matrix, inp_traj.size(), ref_traj.size());
                cost = dtw_result.first;
                alignedSegments = calcSegmentsAligned(dtw_result.second, inputFrames, refFrames);
                calculateIntervals(alignedSegments, inAl, reAl);
                segmentScore = alignmentScore(inAl, reAl);
                logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ','
                        << dist << ','
                        << cost << ','
                        << segmentScore << ",N/A,N/A" << lw.x << ',' << lw.y << ',' << lw.z << ','
                        << ",N/A,N/A,N/A,N/A,N/A,"
                        << subsetName << "," << st << '\n';
            }
            LocalWeights.pop_back();
            break;
        case EDR:
            for (float epsilon = 0.01f; epsilon <= 0.28f; epsilon += 0.01f) {
                if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
                    cost = static_cast<float>(EditDistance::edr(e_inp_traj,
                                                                e_ref_traj,
                                                                epsilon, dist == PHI_1_WEIGHTED));
                else if (dist <= PHI_4)
                    cost = static_cast<float>(EditDistance::edr(inp_traj,
                                                                ref_traj,
                                                                epsilon, selectFunctions[dist]));
                else
                    cost = static_cast<float>(EditDistance::edr(inp_traj,
                                                                ref_traj,
                                                                epsilon, weightFunctions[dist - 4]));
                logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ','
                        << dist << ','
                        << cost << ','
                        << segmentScore << ",N/A,N/A,N/A,N/A,N/A," << epsilon << ",N/A,N/A,N/A,N/A," << subsetName <<
                        "," << st << '\n';
            }
            break;
        case TWED:
            for (int stepNu = 1; stepNu <= 10; stepNu++) {
                float nu = 0.1f * stepNu;
                for (int stepL = 1; stepL <= 10; stepL++) {
                    auto lambda = static_cast<float>(stepL);
                    if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
                        cost = EditDistance::twed(e_inp_traj, e_ref_traj, nu, lambda, dist == PHI_1_WEIGHTED);
                    else if (dist <= PHI_4)
                        cost = EditDistance::twed(inp_traj, ref_traj, nu, lambda, selectFunctions[dist]);
                    else
                        cost = EditDistance::twed(inp_traj, ref_traj, nu, lambda, weightFunctions[dist - 4]);
                    logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ','
                            << dist << ','
                            << cost << ','
                            << segmentScore << ",N/A,N/A,N/A,N/A,N/A,N/A," << nu << "," << lambda << ",N/A,N/A," <<
                            subsetName << "," << st << '\n';
                }
            }
            break;
        case FRECHET:
            break;
        case FRECHET_QUAT:
            if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
                cost = Frechet::frechet(e_inp_traj, e_ref_traj, dist == PHI_1_WEIGHTED);
            else if (dist <= PHI_4)
                cost = Frechet::frechet(inp_traj, ref_traj, selectFunctions[dist]);
            else
                cost = Frechet::frechet(inp_traj, ref_traj, weightFunctions[dist - 4]);
            logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ',' << dist
                    << ',' << cost
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A," << subsetName << "," << st << '\n';
            break;
        case LC_FRECHET:
            // Add logging here
            break;
        case LCSS:
            for (int stepEps = 8; stepEps <= 20; stepEps++) {
                float epsilon = 0.1f * stepEps;
                for (int stepD = 5; stepD <= 15; stepD++) {
                    auto delta = static_cast<float>(stepD);
                    if (dist == PHI_1 || dist == PHI_1_WEIGHTED)
                        cost = LCSS::lcss(e_inp_traj, e_ref_traj, epsilon, delta, dist == PHI_1_WEIGHTED);
                    else if (dist <= PHI_4)
                        cost = LCSS::lcss(inp_traj, ref_traj, epsilon, delta, selectFunctions[dist]);
                    else
                        cost = LCSS::lcss(inp_traj, ref_traj, epsilon, delta, weightFunctions[dist - 4]);

                    logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ','
                            << dist << ','
                            << cost << ','
                            << segmentScore << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A," << epsilon << ',' << delta << ',' <<
                            subsetName
                            << "," << st << '\n';
                }
            }
            break;
    }
    logFile.close();
}


inline void processInput(const string &inputFile, int tn) {
    int i = 0;
    for (auto &refFile: ref_files) {
        for (int k = 0; k <= 1; ++k) {
            bool standard = k == 0;
            for (const auto algorithm: AllAlgorithms) {
                for (int j = 0; j < jointSubSets.size(); j++) {
                    auto &jointSelection = jointSubSets[j];
                    AlgoSettings::getInstance().selected_joints = jointSelection;
                    for (const auto distFunc: AllFunctions) {
                        if (distFunc == PHI_1 || distFunc == PHI_2 || distFunc == PHI_4) {
                            auto name = subsetMap[j];
                            performAlgorithm(inputFile, refFile, algorithm, distFunc, name, tn, standard);
                        }
                    }
                }
            }
        }
        i++;
        std::cout << "Thread " << tn << ": " << static_cast<float>(i) / static_cast<float>(ref_files.size()) *
                100.0f << "%" << std::endl;
    }
}

inline void mergeCSVFiles(int numThreads, const int fold) {
    std::ofstream outputFile("algorithm_results_" + std::to_string(fold) + ".csv");
    outputFile
            << "InputFile,ReferenceFile,Algorithm,DistanceFunction,Cost,SegmentScore,wdtw_g,wddtw_g,lw_x,lw_y,lw_z,edr_eps,nu,lambda,lc_eps,delta,joints_subset,normalized\n";

    for (int i = 0; i < numThreads; i++) {
        std::ifstream inputFile("algorithm_results_" + std::to_string(i) + ".csv");
        std::string line;
        while (std::getline(inputFile, line)) {
            outputFile << line << "\n";
        }
        inputFile.close();
        std::remove(
            ("algorithm_results_" + std::to_string(i) + ".csv").c_str()); // Optionally remove the temporary file
    }
    outputFile.close();
}

inline void runAnalysis(const int fold) {
    constexpr int LIMIT = 12;
    std::vector<std::thread> threads;
    threads.reserve(LIMIT);

    initFilesLocations();
    createTrajectories();

    auto start = std::chrono::steady_clock::now();

    const int startFile = fold * LIMIT;

    for (int i = startFile; i < startFile + LIMIT; i++) {
        const std::string inputFile = input_files[i];
        threads.emplace_back(processInput, inputFile, i);
    }

    for (auto &thread: threads)
        thread.join();

    auto end = std::chrono::steady_clock::now();
    std::chrono::duration<double> elapsed = end - start;
    int seconds = static_cast<int>(elapsed.count());
    std::cout << "Overall execution time: " << seconds / 3600 << ":" << seconds / 60 << ":" << seconds % 60
            << std::endl;

    mergeCSVFiles(LIMIT, fold);
}

inline void runAnalysis() {
    for (int fold = 0; fold < 5; ++fold) {
        runAnalysis(fold);
    }
}

#endif //DISTANCEMEASURESHMT_ANALYSISSCRIPT_H
