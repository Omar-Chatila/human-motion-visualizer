#ifndef DISTANCEMEASURESHMT_ANALYSISSCRIPT_H
#define DISTANCEMEASURESHMT_ANALYSISSCRIPT_H

#include "data.h"
#include "algo_settings.h"
#include "../tests/tests.h"

using namespace std;

Activity activity;
constexpr const char *rootDirectory = "../resources/motion_data/";

vector<string> input_files;
vector<string> ref_files;
map<string, set<Trajectories *>> input_trajectories;
map<string, set<Trajectories *>> reference_trajectories;

enum SelectionDistances {
    Q_PHI_4, Q_PHI_4_WEIGHTED, Q_PHI_3, Q_PHI_3_WEIGHTED, Q_PHI_2, Q_PHI_2_WEIGHTED, Q_PHI_1, Q_PHI_1_WEIGHTED
};
static const SelectionDistances AllSelections[] = {Q_PHI_4, Q_PHI_4_WEIGHTED, Q_PHI_3, Q_PHI_3_WEIGHTED, Q_PHI_2,
                                                   Q_PHI_2_WEIGHTED, Q_PHI_1, Q_PHI_1_WEIGHTED
};
// Distance functions, mode: Joint selection
function<float(const Quaternion *, const Quaternion *,
               const array<bool, JOINT_COUNT> &selectedJ)> Q_phi_1 = q_phi_1;

function<float(const Quaternion *, const Quaternion *,
               const array<bool, JOINT_COUNT> &selectedJ)> Q_phi_2 = q_phi_2;

function<float(const Quaternion *, const Quaternion *,
               const array<bool, JOINT_COUNT> &selectedJ)> Q_phi_3 = q_phi_3;

function<float(const Quaternion *, const Quaternion *,
               const array<bool, JOINT_COUNT> &selectedJ)> Q_phi_4 = q_phi_4;

vector<function<float(const Quaternion *, const Quaternion *,
                      const array<bool, JOINT_COUNT> &selectedJ)>> quaternion_selection_functions = {
        Q_phi_2, Q_phi_2, Q_phi_3, Q_phi_4
};

enum WeightDistances {
    Q_PHI_4_W,
    Q_PHI_4_WEIGHTED_W,
    Q_PHI_3_W,
    Q_PHI_3_WEIGHTED_W,
    Q_PHI_2_W,
    Q_PHI_2_WEIGHTED_W,
    Q_PHI_1_W,
    Q_PHI_1_WEIGHTED_W
};
static const WeightDistances AllWeights[] = {Q_PHI_4_W, Q_PHI_4_WEIGHTED_W, Q_PHI_3_W, Q_PHI_3_WEIGHTED_W, Q_PHI_2_W,
                                             Q_PHI_2_WEIGHTED_W, Q_PHI_1_W, Q_PHI_1_WEIGHTED_W
};

// Distance functions, mode: Joint weights
function<float(const Quaternion *, const Quaternion *,
               const array<float, JOINT_COUNT> &selectedJ)> Q_phi_1_weighted = q_phi_1_w;

function<float(const Quaternion *, const Quaternion *,
               const array<float, JOINT_COUNT> &selectedJ)> Q_phi_2_weighted = q_phi_2_weight;

function<float(const Quaternion *, const Quaternion *,
               const array<float, JOINT_COUNT> &selectedJ)> Q_phi_3_weighted = q_phi_3_weight;

function<float(const Quaternion *, const Quaternion *,
               const array<float, JOINT_COUNT> &selectedJ)> Q_phi_4_weighted = q_phi_4_weighted;

vector<function<float(const Quaternion *, const Quaternion *,
                      const array<float, JOINT_COUNT> &jointWeights)>> quaternion_weight_functions = {
        Q_phi_1_weighted, Q_phi_2_weighted, Q_phi_3_weighted, Q_phi_4_weighted
};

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
        input_trajectories[inputFile].insert(current_inp_trajectories);
    }

    // Process reference files
    for (const auto &refFile: ref_files) {
        cout << "Processing reference file " << ++processedFiles << " of " << totalFiles << ": " << refFile
             << endl;
        auto *refParser = new Input_parser(refFile.c_str());
        vector<Frame> refFrames = refParser->get_frames();
        auto *current_ref_trajectories = new Trajectories(refFrames);
        delete refParser;
        reference_trajectories[refFile].insert(current_ref_trajectories);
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

inline float performAlgorithm(const std::string &input, const std::string &ref, Algorithm algorithm) {
    switch (algorithm) {
        case DTW:
            break;
        case WDTW:
            break;
        case WDDTW:
            break;
        case SSC1_DTW:
            break;
        case SSC2_DTW:
            break;
        case LW_DTW:
            break;
        case EDR:
            break;
        case TWED:
            break;
        case FRECHET:
            break;
        case FRECHET_QUAT:
            break;
        case LC_FRECHET:
            break;
        case LCSS:
            break;
    }
}

inline void analyzeInputFile(const std::string &input) {
    std::string inputFile;
    inputFile = adjustString(input);
    for (const auto &refFile: ref_files) {
        auto key = std::make_pair(inputFile, refFile);

    }
}

inline void runAnalysis() {
    AlgoSettings &settings = AlgoSettings::getInstance();
    initFilesLocations();
    createTrajectories();
    for (auto &file: input_files) {
        analyzeInputFile(file);
    }
}

#endif //DISTANCEMEASURESHMT_ANALYSISSCRIPT_H
