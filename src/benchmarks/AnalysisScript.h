#ifndef DISTANCEMEASURESHMT_ANALYSISSCRIPT_H
#define DISTANCEMEASURESHMT_ANALYSISSCRIPT_H

#include <fstream>
#include <iomanip>
#include <thread>

#include "data.h"
#include "algo_settings.h"
#include "../tests/tests.h"
#include "segment_eval.h"

using namespace std;

Activity activity;
constexpr const char *rootDirectory = "../resources/motion_data/";

vector<string> input_files;
vector<string> ref_files;
map<string, Trajectories *> input_trajectories;
map<string, Trajectories *> reference_trajectories;

map<Algorithm, string> algorithmMap = {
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


static const Distances AllFunctions[] = {PHI_1, PHI_2, PHI_3, PHI_4, PHI_1_WEIGHTED, PHI_2_WEIGHTED, PHI_3_WEIGHTED,
                                         PHI_4_WEIGHTED};
static const Vec3D LocalWeights[] = {{2.0f,       1.0f, 1.0f},
                                     {sqrt(2.0f), 1.0f, 1.0f},
                                     {1.5f,       1.0f, 1.0f}};

function<float(const Vec3D *, const Vec3D *)> vector_euclid = vec_dist;

// Example subsets
namespace Joint {
    enum SubsetType {
        LowerBody, UpperBody, FullBody, MinimalEssential, Essential
    };
    vector<Type> lower_body_subset = {l_hip, l_knee, l_ankle, r_hip, r_knee, r_ankle};
    vector<Type> upper_body_subset = {HumanoidRoot, vl5, vt10, vc7, skullbase, l_sternoclavicular, l_shoulder,
                                      l_elbow, l_wrist, r_sternoclavicular, r_shoulder, r_elbow, r_wrist};
    vector<Type> full_body_subset = {HumanoidRoot, vl5, vt10, vc7, skullbase, l_sternoclavicular, l_shoulder,
                                     l_elbow, l_wrist, r_sternoclavicular, r_shoulder, r_elbow, r_wrist, l_hip,
                                     l_knee, l_ankle, r_hip, r_knee, r_ankle};
    vector<Type> minimal_essential_subset = {HumanoidRoot, l_hip, r_hip, l_knee, r_knee, l_ankle, r_ankle};
    vector<Type> essential_subset = {HumanoidRoot, vl5, vt10, vc7, skullbase, l_hip, r_hip, l_knee, r_knee,
                                     l_ankle, r_ankle};
    static const vector<Type> AllSets[] = {lower_body_subset, upper_body_subset, full_body_subset,
                                           minimal_essential_subset, essential_subset};
}

inline vector<array<bool, JOINT_COUNT>> getJointSelectionCombinations() {
    vector<array<bool, JOINT_COUNT>> selectedJointsLists;
    for (auto &subset: Joint::AllSets) {
        array<bool, JOINT_COUNT> selectedJoints{};
        for (Joint::Type type: subset) {
            selectedJoints[type] = true;
        }
        selectedJointsLists.emplace_back(selectedJoints);
    }
    return selectedJointsLists;
}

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

inline std::string adjustString(const std::string &input) {
    std::string result = input;
    if (!input.contains("resources")) {
        if (activity == SQUATS) {
            result = "../resources/motion_data/squats/" + input;
        } else {
            result = "../resources/motion_data/taichi/" + input;
        }
    }
    return result;
}

inline void
performAlgorithm(const std::string &input, const std::string &ref, Algorithm algorithm, Distances distance) {
    std::ofstream logFile("algorithm_results.csv", std::ios_base::app);
    logFile << std::fixed << std::setprecision(4);

    auto key = std::make_pair(input, ref);
    auto inp_trajectories = input_trajectories[input];
    auto ref_trajectories = reference_trajectories[ref];

    auto inputFrames = inp_trajectories->getFrames();
    auto refFrames = inp_trajectories->getFrames();

    auto in_q_traj = inp_trajectories->get_anglesTrajectories();
    auto ref_q_traj = ref_trajectories->get_anglesTrajectories();

    pair<float, vector<int>> dtw_result;
    float cost = 0.0f;
    float segmentScore = 0.0f;
    array<int, 10> alignedSegments{};
    std::array<int, 5> inAl{};
    std::array<int, 5> reAl{};

    switch (algorithm) {
        case DTW:
            // DTW specific code
            float *c_matrix;
            if (distance <= PHI_4) {
                c_matrix = Dtw::dtw(in_q_traj, ref_q_traj, selectFunctions[distance]);
            } else {
                c_matrix = Dtw::dtw(in_q_traj, ref_q_traj, weightFunctions[distance - 4]);
            }
            dtw_result = Dtw::get_cost_and_alignment(c_matrix, in_q_traj.size(), ref_q_traj.size());
            cost = dtw_result.first;
            alignedSegments = calcSegmentsAligned(dtw_result.second, inputFrames, refFrames);
            calculateIntervals(alignedSegments, inAl, reAl);
            segmentScore = alignmentScore(inAl, reAl);
            logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ',' << distance
                    << ',' << cost
                    << ',' << segmentScore
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A\n";
            break;
        case WDTW:
            for (float g = 0.0001f; g <= 0.002f; g += 0.0001f) {
                float *wdtw_matrix;
                // Log g
                if (distance <= PHI_4) {
                    wdtw_matrix = Dtw::wdtw(in_q_traj, ref_q_traj, selectFunctions[distance], g,
                                            1.0f); // w_max parameter doesnt change anything relevant , so constant
                } else {
                    wdtw_matrix = Dtw::wdtw(in_q_traj, ref_q_traj, weightFunctions[distance - 4], g,
                                            1.0f); // w_max parameter doesnt change anything relevant , so constant
                }
                dtw_result = Dtw::get_cost_and_alignment(wdtw_matrix, in_q_traj.size(), ref_q_traj.size());
                cost = dtw_result.first;
                alignedSegments = calcSegmentsAligned(dtw_result.second, inputFrames, refFrames);
                calculateIntervals(alignedSegments, inAl, reAl);
                segmentScore = alignmentScore(inAl, reAl);
                logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ','
                        << distance << ','
                        << cost << ','
                        << segmentScore << ",N/A,N/A," << g << ",N/A,N/A,N/A,N/A,N/A\n";
            }
            break;
        case WDDTW:
            // Add logging here
            break;
        case SSC1_DTW:
            float *ssc1_matrix;
            if (distance <= PHI_4) {
                ssc1_matrix = Dtw::ss1_dtw(in_q_traj, ref_q_traj, selectFunctions[distance]);
            } else {
                ssc1_matrix = Dtw::ss1_dtw(in_q_traj, ref_q_traj, weightFunctions[distance - 4]);
            }
            dtw_result = Dtw::get_cost_and_alignment_ss1(ssc1_matrix, in_q_traj.size(), ref_q_traj.size());
            alignedSegments = calcSegmentsSSC1Aligned(dtw_result.second, inputFrames, refFrames);
            calculateIntervals(alignedSegments, inAl, reAl);
            segmentScore = alignmentScore(inAl, reAl);
            logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ',' << distance
                    << ',' << cost
                    << ',' << segmentScore
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A\n";
            break;
        case SSC2_DTW:
            float *ssc2_matrix;
            if (distance <= PHI_4) {
                ssc2_matrix = Dtw::ssc2_dtw(in_q_traj, ref_q_traj, selectFunctions[distance]);
            } else {
                ssc2_matrix = Dtw::ssc2_dtw(in_q_traj, ref_q_traj, weightFunctions[distance - 4]);
            }
            dtw_result = Dtw::get_cost_and_alignment_ss2(ssc2_matrix, in_q_traj.size(), ref_q_traj.size());
            cost = dtw_result.first;
            alignedSegments = calcSegmentsSSC2Aligned(dtw_result.second, inputFrames, refFrames);
            calculateIntervals(alignedSegments, inAl, reAl);
            segmentScore = alignmentScore(inAl, reAl);
            logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ',' << distance
                    << ',' << cost
                    << ',' << segmentScore
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A\n";
            break;
        case LW_DTW:
            for (auto &lw: LocalWeights) {
                float *lw_matrix;
                // Log lw.x, lw.y, lw.z
                if (distance <= PHI_4) {
                    lw_matrix = Dtw::local_weights_dtw(in_q_traj, ref_q_traj, selectFunctions[distance], lw);
                } else {
                    lw_matrix = Dtw::local_weights_dtw(in_q_traj, ref_q_traj, weightFunctions[distance - 4], lw);
                }
                dtw_result = Dtw::get_cost_and_alignment(lw_matrix, in_q_traj.size(), ref_q_traj.size());
                cost = dtw_result.first;
                alignedSegments = calcSegmentsAligned(dtw_result.second, inputFrames, refFrames);
                calculateIntervals(alignedSegments, inAl, reAl);
                segmentScore = alignmentScore(inAl, reAl);
                logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ','
                        << distance << ','
                        << cost << ','
                        << segmentScore << ",N/A,N/A,N/A,N/A,N/A," << lw.x << ',' << lw.y << ',' << lw.z << '\n';
            }
            break;
        case EDR:
            for (float epsilon = 0.01f; epsilon <= 0.28f; epsilon += 0.01f) {
                if (distance <= PHI_4)
                    cost = static_cast<float>(EditDistance::edr(in_q_traj, ref_q_traj, epsilon,
                                                                selectFunctions[distance]));
                else
                    cost = static_cast<float>(EditDistance::edr(in_q_traj, ref_q_traj, epsilon,
                                                                weightFunctions[distance - 4]));
                logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ','
                        << distance << ','
                        << cost
                        << ",N/A,N/A,N/A,N/A," << epsilon << ",N/A,N/A,N/A\n";
            }
            break;
        case TWED:
            for (int stepNu = 1; stepNu <= 10; stepNu++) {
                float nu = 0.1f * stepNu;
                for (int stepL = 1; stepL <= 10; stepL++) {
                    auto lambda = static_cast<float>(stepL);
                    if (distance <= PHI_4)
                        cost = EditDistance::twed(in_q_traj, ref_q_traj, nu, lambda, selectFunctions[distance]);
                    else
                        cost = EditDistance::twed(in_q_traj, ref_q_traj, nu, lambda, weightFunctions[distance - 4]);
                    logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ','
                            << distance << ','
                            << cost << ",N/A,"
                            << nu << ',' << lambda << ",N/A,N/A,N/A,N/A,N/A\n";
                }
            }
            break;
        case FRECHET:
            return;
            break;
        case FRECHET_QUAT:
            if (distance <= PHI_4)
                cost = Frechet::frechet(in_q_traj, ref_q_traj, selectFunctions[distance]);
            else
                cost = Frechet::frechet(in_q_traj, ref_q_traj, weightFunctions[distance - 4]);
            logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ',' << distance
                    << ',' << cost
                    << ",N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A\n";
            break;
        case LC_FRECHET:
            // Add logging here
            break;
        case LCSS:
            for (int stepEps = 8; stepEps <= 20; stepEps++) {
                float epsilon = 0.1f * stepEps;
                for (int stepD = 5; stepD <= 15; stepD++) {
                    auto delta = static_cast<float>(stepD);
                    if (distance <= PHI_4)
                        cost = LCSS::lcss(in_q_traj, ref_q_traj, epsilon, delta, selectFunctions[distance]);
                    else
                        cost = LCSS::lcss(in_q_traj, ref_q_traj, epsilon, delta, weightFunctions[distance - 4]);
                    logFile << cropString(input) << ',' << cropString(ref) << ',' << algorithmMap[algorithm] << ','
                            << distance << ','
                            << cost
                            << ",N/A,N/A,N/A,N/A," << epsilon << ',' << delta << ",N/A,N/A\n";
                }
            }
            break;
    }
    logFile.close();
}

inline void processInput(const string &inputFile, int tn) {
    int i = 0;
    for (auto &refFile: ref_files) {
        for (auto algorithm: AllAlgorithms) {
            for (auto &jointSelection: Joint::AllSets) {
                auto jointSelectionList = AlgoSettings::getInstance().selected_joints;
                std::fill(jointSelectionList.begin(), jointSelectionList.end(), false);
                for (auto joint: jointSelection) {
                    jointSelectionList[joint] = true;
                }
                for (auto distFunc: AllFunctions) {
                    if (distFunc == PHI_4)
                        performAlgorithm(inputFile, refFile, algorithm, distFunc);
                }
            }
        }
        i++;
        std::cout << "Thread " << tn << ": " << static_cast<float>(i) / 16.0f * 100.0f << "%" << std::endl;
    }
}


inline void runAnalysis() {
    std::ofstream logFile("algorithm_results.csv");
    logFile
            << "InputFile,ReferenceFile,Algorithm,DistanceFunction,Cost,SegmentScore,nu,lambda,g,epsilon,delta,lw_x,lw_y,lw_z\n";
    logFile.close();

    initFilesLocations();
    createTrajectories();
    const int LIMIT = 3;
    std::vector<std::thread> threads;
    threads.reserve(LIMIT);
    for (int i = 0; i < LIMIT; i++) {
        const std::string inputFile = input_files[i];
        threads.emplace_back(processInput, inputFile, i);
    }
    for (auto &thread: threads)
        thread.join();
}


#endif //DISTANCEMEASURESHMT_ANALYSISSCRIPT_H
