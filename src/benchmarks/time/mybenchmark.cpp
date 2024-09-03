#include <benchmark/benchmark.h>
#include "mybenchmark.h"

#include "msm.h"

#define START1 20
#define START2 20

#define STEP1 20
#define STEP2 20

#define END1 1000
#define END2 1000
#define ITERATIONS 5

class MotionFileFixture : public benchmark::Fixture {
public:
    void SetUp(const ::benchmark::State &state) override {
        if (squat_files.empty())
            initFileLocations(SQUATS);
        if (in_quat_frames.empty() || ref_quat_frames.empty())
            initTrajectories();
    }
};

/*
// Benchmark parsing process
BENCHMARK_DEFINE_F(MotionFileFixture, MotionFile_Parsing)(benchmark::State &state) {
    int num_files = state.range(0);
    for (auto _: state) {
        for (int i = 0; i < num_files; ++i) {
            Input_parser parser(squat_files[i].c_str());
            benchmark::DoNotOptimize(parser);
            parser.get_frames();
        }
    }
    state.SetComplexityN(benchmark::oAuto);
}
*/

/*
BENCHMARK_REGISTER_F(MotionFileFixture, MotionFile_Parsing)
    ->Name("Motion File Parsing")
    ->DenseRange(START, END, 1)
    ->Complexity(benchmark::oN)
    ->Unit(benchmark::kMillisecond);

 */

/*
// Benchmark Distance Functions
BENCHMARK_DEFINE_F(MotionFileFixture, PHI1_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_ea_frames.size();
    size_t r_size = ref_ea_frames.size();
    const std::vector v1(in_ea_frames.begin(), in_ea_frames.end() - i_size + i_index);
    const std::vector v2(ref_ea_frames.begin(), ref_ea_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, eulerFunction);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, PHI1_Execution)
        ->Name("PHI_1")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, PHI2_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectFunctions[PHI_2]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, PHI2_Execution)
        ->Name("PHI_2")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, PHI3_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectFunctions[PHI_3]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, PHI3_Execution)
        ->Name("PHI_3")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, PHI4_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectFunctions[PHI_4]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, PHI4_Execution)
        ->Name("PHI_4")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

*/

/*

BENCHMARK_DEFINE_F(MotionFileFixture, EUCLID_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_vec_frames.size();
    size_t r_size = ref_vec_frames.size();
    std::vector v1(in_vec_frames.begin(), in_vec_frames.end() - i_size + i_index);
    std::vector v2(ref_vec_frames.begin(), ref_vec_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectVecFunctions[EUCLID - 8]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, EUCLID_Execution)
        ->Name("Euclid")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, MANHATTAN_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_vec_frames.size();
    size_t r_size = ref_vec_frames.size();
    std::vector v1(in_vec_frames.begin(), in_vec_frames.end() - i_size + i_index);
    std::vector v2(ref_vec_frames.begin(), ref_vec_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectVecFunctions[MANHATTAN - 8]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, MANHATTAN_Execution)
        ->Name("Manhattan")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, MINKOWSKI_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_vec_frames.size();
    size_t r_size = ref_vec_frames.size();
    std::vector v1(in_vec_frames.begin(), in_vec_frames.end() - i_size + i_index);
    std::vector v2(ref_vec_frames.begin(), ref_vec_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectVecFunctions[MINKOWSKI - 8]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, MINKOWSKI_Execution)
        ->Name("Minkowski")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, MAX_NORM)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_vec_frames.size();
    size_t r_size = ref_vec_frames.size();
    std::vector v1(in_vec_frames.begin(), in_vec_frames.end() - i_size + i_index);
    std::vector v2(ref_vec_frames.begin(), ref_vec_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectVecFunctions[MAX_NORM - 8]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, MAX_NORM)
        ->Name("Max Norm")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, MIN_NORM)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_vec_frames.size();
    size_t r_size = ref_vec_frames.size();
    std::vector v1(in_vec_frames.begin(), in_vec_frames.end() - i_size + i_index);
    std::vector v2(ref_vec_frames.begin(), ref_vec_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectVecFunctions[MIN_DISTANCE - 8]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, MIN_NORM)
        ->Name("Min Distance")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, CANBERRA_NORM)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_vec_frames.size();
    size_t r_size = ref_vec_frames.size();
    std::vector v1(in_vec_frames.begin(), in_vec_frames.end() - i_size + i_index);
    std::vector v2(ref_vec_frames.begin(), ref_vec_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectVecFunctions[CANBERRA - 8]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, CANBERRA_NORM)
        ->Name("Canberra Distance")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, COS_SIMILARITY)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_vec_frames.size();
    size_t r_size = ref_vec_frames.size();
    std::vector v1(in_vec_frames.begin(), in_vec_frames.end() - i_size + i_index);
    std::vector v2(ref_vec_frames.begin(), ref_vec_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectVecFunctions[COS_SIMILARITY - 8]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, COS_SIMILARITY)
        ->Name("Cosine Similarity")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, COS_DIST1)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_vec_frames.size();
    size_t r_size = ref_vec_frames.size();
    std::vector v1(in_vec_frames.begin(), in_vec_frames.end() - i_size + i_index);
    std::vector v2(ref_vec_frames.begin(), ref_vec_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectVecFunctions[COS_DIST1 - 8]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, COS_DIST1)
        ->Name("Cosine Distance 1")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, COS_DIST2)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_vec_frames.size();
    size_t r_size = ref_vec_frames.size();
    std::vector v1(in_vec_frames.begin(), in_vec_frames.end() - i_size + i_index);
    std::vector v2(ref_vec_frames.begin(), ref_vec_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectVecFunctions[COS_DIST2 - 8]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, COS_DIST2)
        ->Name("Cosine Distance 2")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

BENCHMARK_DEFINE_F(MotionFileFixture, HAMMING)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_vec_frames.size();
    size_t r_size = ref_vec_frames.size();
    std::vector v1(in_vec_frames.begin(), in_vec_frames.end() - i_size + i_index);
    std::vector v2(ref_vec_frames.begin(), ref_vec_frames.end() - r_size + r_index);

    for (auto _: state) {
        auto res = Frechet::getCostMatrix(v1, v2, selectVecFunctions[HAMMING - 8]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, HAMMING)
        ->Name("Hamming")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);
*/
// Benchmark Dynamic Time Warping
BENCHMARK_DEFINE_F(MotionFileFixture, DTW_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);

    for (auto _: state) {
        float *res = Dtw::dtw(v1, v2, selectFunctions[PHI_4]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, DTW_Execution)
        ->Name("Dynamic Time Warping")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

// Benchmark Weighted Dynamic Time Warping
BENCHMARK_DEFINE_F(MotionFileFixture, WDTW_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);
    const float g = 0.003f;
    const float w_max = 1.0f;
    for (auto _: state) {
        float *res = Dtw::wdtw(v1, v2, selectFunctions[PHI_4], g, w_max);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, WDTW_Execution)
        ->Name("Weighted Dynamic Time Warping")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

// Benchmark Weighted Derivative Dynamic Time Warping
BENCHMARK_DEFINE_F(MotionFileFixture, WDDTW_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);
    const float g = 0.003f;
    const float w_max = 1.0f;
    for (auto _: state) {
        float *res = Dtw::wddtw(v1, v2, selectFunctions[PHI_4], g, w_max);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, WDDTW_Execution)
        ->Name("Weighted Derivative Dynamic Time Warping")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);


// Benchmark Dynamic Time Warping SSC1
BENCHMARK_DEFINE_F(MotionFileFixture, DTW_SSC1_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector<Quaternion_ *> v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector<Quaternion_ *> v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);

    for (auto _: state) {
        float *res = Dtw::ss1_dtw(v1, v2, selectFunctions[PHI_4]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, DTW_SSC1_Execution)
        ->Name("DTW - Step-size-condition 1")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

// Benchmark Dynamic Time Warping SSC2
BENCHMARK_DEFINE_F(MotionFileFixture, DTW_SSC2_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector<Quaternion_ *> v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector<Quaternion_ *> v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);

    for (auto _: state) {
        float *res = Dtw::ssc2_dtw(v1, v2, selectFunctions[PHI_4]);
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, DTW_SSC2_Execution)
        ->Name("DTW - Step-size-condition 2")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

// Benchmark Dynamic Time Warping with local weights
BENCHMARK_DEFINE_F(MotionFileFixture, DTW_Local_Weights_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector<Quaternion_ *> v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector<Quaternion_ *> v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);

    for (auto _: state) {
        float *res = Dtw::local_weights_dtw(v1, v2, selectFunctions[PHI_4], {2.0, 1.0, 1.0});
        benchmark::DoNotOptimize(res);
        free(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, DTW_Local_Weights_Execution)
        ->Name("DTW_Local-Weights (2, 1, 1)")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

// Benchmark LCDFM
BENCHMARK_DEFINE_F(MotionFileFixture, LCDFM_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);
    for (auto _: state) {
        auto res = Frechet::locally_correct_matching(v1, v2, selectFunctions[PHI_4]);
        benchmark::DoNotOptimize(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, LCDFM_Execution)
        ->Name("LCD Frechet Matching")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);


// Benchmark LCDFM
BENCHMARK_DEFINE_F(MotionFileFixture, MSM_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);
    for (auto _: state) {
        auto res = MSM::MSM_Distance(v1, v2, selectFunctions[PHI_4], 0.5f);
        benchmark::DoNotOptimize(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, MSM_Execution)
        ->Name("Move Split Merge")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

// Benchmark TWED
BENCHMARK_DEFINE_F(MotionFileFixture, TWED_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector<Quaternion_ *> v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector<Quaternion_ *> v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);

    for (const auto _: state) {
        auto res = EditDistance::twed(v1, v2, 0.3f, 1.0f, selectFunctions[PHI_4]);
        benchmark::DoNotOptimize(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, TWED_Execution)
        ->Name("TWED")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);

// Benchmark EDR
BENCHMARK_DEFINE_F(MotionFileFixture, EDR_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector<Quaternion_ *> v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector<Quaternion_ *> v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);

    for (const auto _: state) {
        float res = EditDistance::edr(v1, v2, 0.3f, selectFunctions[PHI_4]);
        benchmark::DoNotOptimize(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, EDR_Execution)
        ->Name("EDR")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);


// Benchmark Frechet
BENCHMARK_DEFINE_F(MotionFileFixture, FRECHET_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector<Quaternion_ *> v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector<Quaternion_ *> v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);

    for (const auto _: state) {
        float res = Frechet::frechet(v1, v2, selectFunctions[PHI_4]);
        benchmark::DoNotOptimize(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, FRECHET_Execution)
        ->Name("Frechet")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);


// Benchmark LCSS
BENCHMARK_DEFINE_F(MotionFileFixture, LCSS_Execution)(benchmark::State &state) {
    int i_index = state.range(0);
    int r_index = state.range(0);
    size_t i_size = in_quat_frames.size();
    size_t r_size = ref_quat_frames.size();
    std::vector<Quaternion_ *> v1(in_quat_frames.begin(), in_quat_frames.end() - i_size + i_index);
    std::vector<Quaternion_ *> v2(ref_quat_frames.begin(), ref_quat_frames.end() - r_size + r_index);

    for (const auto _: state) {
        float res = LCSS::lcss(v1, v2, 0.3f, 5.0f, selectFunctions[PHI_4]);
        benchmark::DoNotOptimize(res);
    }
    state.SetComplexityN(state.range(0));
}

BENCHMARK_REGISTER_F(MotionFileFixture, LCSS_Execution)
        ->Name("LCSS")
        ->DenseRange(START1, END1, STEP1)
        ->Unit(benchmark::kMillisecond)
        ->Complexity(benchmark::oAuto)
        ->Iterations(ITERATIONS);


int run_benchmarks() {
    char arg0_default[] = "benchmark";
    char *args_default = arg0_default;

    auto argc = 1;
    auto argv = &args_default;

    ::benchmark::Initialize(&argc, argv);
    if (::benchmark::ReportUnrecognizedArguments(argc, argv)) return 1;
    ::benchmark::RunSpecifiedBenchmarks();
    ::benchmark::Shutdown();
    return 0;
}

//BENCHMARK_MAIN();
