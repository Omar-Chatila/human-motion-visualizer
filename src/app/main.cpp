#include "engine/engine.h"
#include "motion_file_processor.h"
#include "data.h"
#include "../tests/tests.h"
#include "AnalysisScript.h"
#include "test_lcdfm.h"
#include <chrono>
#include "fft_example.h"

Data *Data::instance = nullptr;
Activity c_activity = SQUATS;
const char *default_file =
        c_activity == SQUATS ? "fb_21_pre_splitted_5.txt" : "mr_15_annotated_Tai_Chi_Push_003_annotated.txt";

int main(int argc, char *argv[]) {
    ios_base::sync_with_stdio(false);
    cin.tie(nullptr);

    //fft_example();
    //return 0;

    //testLcdfm();
    //return 0;
    //runAnalysis();
    //return 0;

    // start time measurement
    std::chrono::time_point<std::chrono::system_clock> cpu_start = std::chrono::system_clock::now();
    std::cout << "Process all files..." << std::endl;
    // Parse all files
    auto *motionFileProcessor = new MotionFileProcessor(c_activity);
    motionFileProcessor->processAllFiles();
    std::chrono::time_point<std::chrono::system_clock> cpu_end = std::chrono::system_clock::now();
    auto cpu_total_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(cpu_end - cpu_start).count();
    std::cout << cpu_total_time_ms << " ms" << std::endl;

    // Create objects for algorithms executions
    motionFileProcessor->createTrajectoryAnalysisManagers();
    std::cout << "All files processed." << std::endl;

    // Load first file
    std::cout << "Load default file: " << default_file << std::endl;
    motionFileProcessor->processInputFile(std::string(default_file));
    std::cout << "find closest matches" << std::endl;

    // Find best match based on DTW
    auto kNNResults = motionFileProcessor->getKClosestMatches(15, std::string(default_file), DTW);
    TrajectoryAnalysisManager *manager = kNNResults.front();
    manager->setSegmentsAndMatchings();
    Data *data = Data::getInstance(motionFileProcessor, manager);

    std::chrono::time_point<std::chrono::system_clock> cpu_end2 = std::chrono::system_clock::now();
    auto cpu_total_time_ms2 = std::chrono::duration_cast<std::chrono::milliseconds>(cpu_end2 - cpu_start).count();
    std::cout << std::endl;
    std::cout << "Overall setup time: " << cpu_total_time_ms2 << " ms" << std::endl;

    // Start engine
    std::cout << "Start GUI" << std::endl;
    PLAY = true;
    auto *rend = new Renderer(data);
    rend->display();

    // Let the OS free most the memory...
    Data::free();
    delete rend;

    return 0;
}
