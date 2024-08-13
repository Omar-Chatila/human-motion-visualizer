// Updated mybenchmark.h
#ifndef DISTANCEMEASURES_HMT_MYBENCHMARK_H
#define DISTANCEMEASURES_HMT_MYBENCHMARK_H

#include <vector>
#include <filesystem>
#include <regex>
#include <string>
#include <algorithm>
#include <iostream>

#include "util.h"
#include "motion_file_processor.h"
#include "distance_measures.h"
#include "distance_functions.h"
#include "input_parser.h"
#include "dtw.h"
#include "lcss.h"
#include "frechet.h"
#include "edit_distance.h"
#include "trajectories.h"

constexpr const char *rootDirectory = "../../../resources/motion_data/";
inline std::vector<std::string> input_files;
inline std::vector<std::string> ref_files;
inline std::vector<std::string> squat_files;

inline std::vector<Quaternion_ *> in_quat_frames;
inline std::vector<Quaternion_ *> ref_quat_frames;

inline void initFileLocations(Activity activity) {
    std::cout << "Initializing file locations" << std::endl;
    std::string activity_folder;
    if (activity == SQUATS) {
        activity_folder = "squats";
    } else if (activity == TAI_CHI) {
        activity_folder = "taichi";
    }

    std::string activity_path = std::string(rootDirectory) + activity_folder;
    std::regex input_file_regex(".*\\.txt");
    std::regex ref_file_regex("expertise.*\\.txt");

    for (const auto &entry: std::filesystem::directory_iterator(activity_path)) {
        std::string file_name = entry.path().filename().string();
        if (std::regex_match(file_name, ref_file_regex)) {
            ref_files.push_back(entry.path().string());
        } else if (std::regex_match(file_name, input_file_regex)) {
            input_files.push_back(entry.path().string());
        }
    }
    squat_files.reserve(input_files.size() + ref_files.size());
    squat_files.insert(squat_files.end(), input_files.begin(), input_files.end());
    squat_files.insert(squat_files.end(), ref_files.begin(), ref_files.end());
}

inline void initTrajectories() {
    std::cout << "Initializing Trajectories" << std::endl;
    // Init input trajectories
    int count = 0;
    for (auto &file: input_files) {
        if (++count == 16) break;
        auto *parser = new Input_parser(file.c_str());
        std::vector<Frame> frames = parser->get_frames();
        auto *t = new Trajectories(frames);
        std::vector<Quaternion_ *> quats = t->get_quatTrajectories();
        in_quat_frames.insert(std::end(in_quat_frames), std::begin(quats), std::end(quats));
    }
    // Init ref trajectories
    for (auto &file: ref_files) {
        auto *parser = new Input_parser(file.c_str());
        std::vector<Frame> frames = parser->get_frames();
        auto *t = new Trajectories(frames);
        std::vector<Quaternion_ *> quats = t->get_quatTrajectories();
        ref_quat_frames.insert(std::end(ref_quat_frames), std::begin(quats), std::end(quats));
    }
}

#endif //DISTANCEMEASURES_HMT_MYBENCHMARK_H
