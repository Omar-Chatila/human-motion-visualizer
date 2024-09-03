// Updated mybenchmark.h
#ifndef DISTANCEMEASURES_HMT_MYBENCHMARK_H
#define DISTANCEMEASURES_HMT_MYBENCHMARK_H

#include <vector>
#include <filesystem>
#include <regex>
#include <string>
#include <algorithm>
#include <iostream>
#include <random>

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

inline int run_benchmarks();

inline constexpr const char *rootDirectory = "../resources/motion_data/";
inline std::vector<std::string> input_files;
inline std::vector<std::string> reference_files;
inline std::vector<std::string> squat_files;

inline std::vector<Quaternion_ *> in_quat_frames;
inline std::vector<Quaternion_ *> ref_quat_frames;

inline std::vector<EulerAngles *> in_ea_frames;
inline std::vector<EulerAngles *> ref_ea_frames;

inline std::vector<Vec3D *> in_vec_frames;
inline std::vector<Vec3D *> ref_vec_frames;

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
            reference_files.push_back(entry.path().string());
        } else if (std::regex_match(file_name, input_file_regex)) {
            input_files.push_back(entry.path().string());
        }
    }
    squat_files.reserve(input_files.size() + reference_files.size());
    squat_files.insert(squat_files.end(), input_files.begin(), input_files.end());
    squat_files.insert(squat_files.end(), reference_files.begin(), reference_files.end());
}

inline void initTrajectories() {
    std::cout << "Initializing Trajectories for Benchmarking" << std::endl;

    std::vector<Quaternion_ *> all_in_quats;
    std::vector<Quaternion_ *> all_ref_quats;

    std::vector<EulerAngles *> all_in_ea;
    std::vector<EulerAngles *> all_ref_ea;

    std::vector<Vec3D *> all_in_vecs;
    std::vector<Vec3D *> all_ref_vecs;

    // Init input trajectories
    for (auto &file: input_files) {
        auto *parser = new Input_parser(file.c_str());
        std::vector<Frame> frames = parser->get_frames();
        auto *t = new Trajectories(frames);
        std::vector<Quaternion_ *> quats = t->get_quatTrajectories();
        std::vector<EulerAngles *> eas = t->get_euler_trajectories();
        std::vector<Vec3D *> vecs = t->get_positions_trajectories();
        all_in_quats.insert(std::end(all_in_quats), std::begin(quats), std::end(quats));
        all_in_ea.insert(std::end(all_in_ea), std::begin(eas), std::end(eas));
        all_in_vecs.insert(std::end(all_in_vecs), std::begin(vecs), std::end(vecs));
    }

    // Init ref trajectories
    for (auto &file: reference_files) {
        auto *parser = new Input_parser(file.c_str());
        std::vector<Frame> frames = parser->get_frames();
        auto *t = new Trajectories(frames);
        std::vector<Quaternion_ *> quats = t->get_quatTrajectories();
        std::vector<EulerAngles *> eas = t->get_euler_trajectories();
        std::vector<Vec3D *> vecs = t->get_positions_trajectories();
        all_ref_quats.insert(std::end(all_ref_quats), std::begin(quats), std::end(quats));
        all_ref_ea.insert(std::end(all_ref_ea), std::begin(eas), std::end(eas));
        all_ref_vecs.insert(std::end(all_ref_vecs), std::begin(vecs), std::end(vecs));
    }

    // Create input trajectories with length ~100k
    while (in_quat_frames.size() < 100000) {
        std::shuffle(all_in_quats.begin(), all_in_quats.end(), std::default_random_engine());
        in_quat_frames.insert(in_quat_frames.end(), all_in_quats.begin(), all_in_quats.end());

        std::shuffle(all_in_ea.begin(), all_in_ea.end(), std::default_random_engine());
        in_ea_frames.insert(in_ea_frames.end(), all_in_ea.begin(), all_in_ea.end());

        std::shuffle(all_in_quats.begin(), all_in_quats.end(), std::default_random_engine());
        in_vec_frames.insert(in_vec_frames.end(), all_in_vecs.begin(), all_in_vecs.end());
    }
    in_vec_frames.resize(100000);
    in_quat_frames.resize(100000);
    in_ea_frames.resize(100000);

    // Create ref trajectories with length ~100k
    while (ref_quat_frames.size() < 100000) {
        std::shuffle(all_ref_quats.begin(), all_ref_quats.end(), std::default_random_engine());
        ref_quat_frames.insert(ref_quat_frames.end(), all_ref_quats.begin(), all_ref_quats.end());

        std::shuffle(all_ref_ea.begin(), all_ref_ea.end(), std::default_random_engine());
        ref_ea_frames.insert(ref_ea_frames.end(), all_ref_ea.begin(), all_ref_ea.end());

        std::shuffle(all_ref_quats.begin(), all_ref_quats.end(), std::default_random_engine());
        ref_vec_frames.insert(ref_vec_frames.end(), all_ref_vecs.begin(), all_ref_vecs.end());
    }
    ref_vec_frames.resize(100000);
    ref_quat_frames.resize(100000);
    ref_ea_frames.resize(100000);
}


#endif //DISTANCEMEASURES_HMT_MYBENCHMARK_H
