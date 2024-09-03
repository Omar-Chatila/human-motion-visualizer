#ifndef PROGRAM_H
#define PROGRAM_H

#include <iostream>
#include <chrono>
#include <string>
#include "engine/engine.h"
#include "motion_file_processor.h"
#include "data.h"
#include "../tests/tests.h"
#include "AnalysisScript.h"
#include "fft_example.h"
#include "imgui/my_layers/parser.h"
#include "mybenchmark.h"

enum Options {
    ANALYSIS,
    ENGINE,
    BENCHMARK
};

Data *Data::instance = nullptr;
Activity DEFAULT_ACTIVITY = SQUATS;
const char *DEFAULT_FILE =
        DEFAULT_ACTIVITY == SQUATS ? "fb_21_pre_splitted_5.txt" : "mr_15_annotated_Tai_Chi_Push_003_annotated.txt";

class Program {
public:
    static void run(const Options option) {
        ios_base::sync_with_stdio(false);
        cin.tie(nullptr);
        switch (option) {
            case ANALYSIS:
                run_analysis();
                break;
            case BENCHMARK:
                runBenchmark();
                break;
            default:
                runApp();
        }
    }

private:
    static void runBenchmark() {
        run_benchmarks();
        auto benchResults = algoResult("../resources/algobench.txt");
        for (const auto &result: benchResults) {
            std::cout << result << std::endl;
        }
    }

    static void run_analysis() {
        runAnalysis();
    }

    static void runApp() {
        // Start time measurement
        auto cpu_start = std::chrono::system_clock::now();
        std::cout << "Process all files..." << std::endl;
        // Parse all files
        auto *motionFileProcessor = new MotionFileProcessor(DEFAULT_ACTIVITY);
        motionFileProcessor->processAllFiles();
        auto cpu_end = std::chrono::system_clock::now();
        auto cpu_total_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(cpu_end - cpu_start).count();
        std::cout << cpu_total_time_ms << " ms" << std::endl;

        // Create objects for algorithms executions
        motionFileProcessor->createTrajectoryAnalysisManagers();
        std::cout << "All files processed." << std::endl;

        // Load first file
        std::cout << "Load default file: " << DEFAULT_FILE << std::endl;
        motionFileProcessor->processInputFile(std::string(DEFAULT_FILE));
        std::cout << "Find closest matches" << std::endl;

        // Find best match based on DTW
        auto kNNResults = motionFileProcessor->getKClosestMatches(15, std::string(DEFAULT_FILE), DTW);
        TrajectoryAnalysisManager *manager = kNNResults.front();
        Data *data = Data::getInstance(motionFileProcessor, manager);

        auto cpu_end2 = std::chrono::system_clock::now();
        auto cpu_total_time_ms2 = std::chrono::duration_cast<std::chrono::milliseconds>(cpu_end2 - cpu_start).count();
        std::cout << std::endl;
        std::cout << "Overall setup time: " << cpu_total_time_ms2 << " ms" << std::endl;

        // Start engine
        std::cout << "Start GUI" << std::endl;
        PLAY = true;
        Renderer rend(data);
        rend.display();

        Data::free();
    }
};
#endif //PROGRAM_H
