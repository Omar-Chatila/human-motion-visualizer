#include "motion_file_processor.h"
#include "segment_eval.h"
#include <imgui.h>
#include <input_parser.h>

MotionFileProcessor::MotionFileProcessor(Activity p_activity) : activity(p_activity) {
    initFileLocations();
}

MotionFileProcessor::~MotionFileProcessor() {
    for (auto &entry: trajectoryManagers)
        delete entry.second;
}

void MotionFileProcessor::initFileLocations() {
    std::string activity_folder;
    if (activity == SQUATS) {
        activity_folder = "squats";
    } else if (activity == TAI_CHI) {
        activity_folder = "taichi";
    }

    std::string activity_path = std::filesystem::path(rootDirectory + activity_folder).generic_string();
    std::regex ref_file_regex("expertise.*\\.txt");
    std::regex ref_file_regex_TC("TaiChi_Stoss_01_annotated_Tai_Chi_Push.*\\.txt");

    for (const auto &entry: std::filesystem::directory_iterator(activity_path)) {
        std::string file_name = entry.path().filename().generic_string(); // Ensure consistent filename format
        std::string full_path = entry.path().generic_string(); // Ensure consistent path format

        if (activity == SQUATS) {
            if (std::regex_match(file_name, ref_file_regex)) {
                this->ref_files.push_back(full_path);
            } else {
                this->input_files.push_back(full_path);
            }
        } else {
            if (std::regex_match(file_name, ref_file_regex_TC)) {
                this->ref_files.push_back(full_path);
            } else {
                this->input_files.push_back(full_path);
            }
        }
    }
}

void MotionFileProcessor::processAllFiles() {
    std::vector<std::thread> threads;

    size_t totalFiles = input_files.size() + ref_files.size();
    size_t processedFiles = 0;

    auto processFileLambda = [this](size_t &processedFiles, size_t totalFiles, const std::string &file, bool isInput) {
        std::cout << "Processing " << (isInput ? "input" : "reference") << " file "
                << ++processedFiles << " of " << totalFiles << ": " << file << std::endl;

        auto *parser = new Input_parser(file.c_str());
        std::vector<Frame> frames = parser->get_frames();
        auto *trajectories = new Trajectories(frames);
        delete parser;

        if (isInput) {
            input_trajectories[file].insert(trajectories);
        } else {
            reference_trajectories[file].insert(trajectories);
        }
    };

    // Process input files
    for (const auto &inputFile: input_files) {
        threads.emplace_back(processFileLambda, std::ref(processedFiles), totalFiles, inputFile, true);
    }

    // Process reference files
    for (const auto &refFile: ref_files) {
        threads.emplace_back(processFileLambda, std::ref(processedFiles), totalFiles, refFile, false);
    }

    for (auto &thread: threads) {
        thread.join();
    }
}


void MotionFileProcessor::createTrajectoryAnalysisManagers() {
    for (const auto &inputFile: input_files) {
        for (const auto &refFile: ref_files) {
            Trajectories *inputTrajectories = *input_trajectories[inputFile].begin();
            Trajectories *refTrajectories = *reference_trajectories[refFile].begin();
            trajectoryManagers[{inputFile, refFile}] = new TrajectoryAnalysisManager(inputFile, refFile,
                inputTrajectories,
                refTrajectories);
        }
    }
}

void MotionFileProcessor::processInputFile(const std::string &input) {
    std::string inputFile = adjustString(input);
    trajectoryInfos.clear();

    std::mutex mutex;

    auto processRefFileLambda = [&](const std::string &refFile) {
        TrajectoryInfo info;
        info.reference = refFile;
        auto key = std::make_pair(inputFile, refFile);
        auto it = trajectoryManagers.find(key);
        IM_ASSERT(it != trajectoryManagers.end());
        TrajectoryAnalysisManager *manager = it->second;
        info.manager = manager;
        manager->performAnalysis();
        manager->setSegmentsAndMatchings();
        std::vector<float> costs;
        std::vector<float> scores;
        for (int i = 0; i < ALGO_COUNT; i++) {
            float score;
            if (static_cast<Algorithm>(i) <= TWED) {
                std::array<int, 10> values = manager->matching_algorithms[i]->squat_segments;
                static int data_reg[10];
                std::array<int, 5> inAl{};
                std::array<int, 5> reAl{};
                calculateIntervals(values, inAl, reAl);
                PrepareData(values, data_reg);
                score = alignmentScore(inAl, reAl) * 100.0f;
            } else
                score = 0.0f;

            float cost = manager->getAlgorithmResult(static_cast<Algorithm>(i));
            costs.push_back(cost);
            scores.push_back(score);
        }

        std::lock_guard<std::mutex> lock(mutex);
        info.costs = costs;
        info.scores = scores;
        trajectoryInfos.push_back(info);
    };

    std::vector<std::thread> threads;
    for (const auto &refFile: ref_files) {
        threads.emplace_back(processRefFileLambda, refFile);
    }

    for (auto &thread: threads) {
        thread.join();
    }
}

TrajectoryAnalysisManager *MotionFileProcessor::getTrajectoryAnalysisManager(
    const std::string &input, const std::string &reference) const {
    auto key = std::make_pair(input, reference);
    auto it = trajectoryManagers.find(key);
    IM_ASSERT(it != trajectoryManagers.end());
    return it->second;
}


std::vector<TrajectoryAnalysisManager *>
MotionFileProcessor::getKClosestMatches(int k, const std::string &input, Algorithm algorithm) {
    std::string inputFile = adjustString(input);
    std::vector<TrajectoryAnalysisManager *> kClosest;
    for (const auto &[filePair, second]: trajectoryManagers) {
        if (filePair.first == inputFile)
            kClosest.emplace_back(second);
    }
    IM_ASSERT(!kClosest.empty());
    std::sort(kClosest.begin(), kClosest.end(),
              [&algorithm](const TrajectoryAnalysisManager *a, const TrajectoryAnalysisManager *b) {
                  return a->algorithms_results[static_cast<int>(algorithm)] <
                         b->algorithms_results[static_cast<int>(algorithm)];
              });
    return kClosest;
}

Activity MotionFileProcessor::getActivity() {
    return activity;
}
