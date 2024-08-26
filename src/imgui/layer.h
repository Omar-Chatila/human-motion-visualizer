#pragma once

#include "layer_data.h"
#include "data/data.h"

struct MatrixContext {
    std::vector<int> align_path;
    int n, m;
    bool isCostDeviation;
};

class Layer {
public:
    virtual ~Layer() = default;

    virtual void onAttach() {
    };

    virtual void onDettach() {
    };

    virtual void onRender() {
    };

protected:
    void precomputeDeviation(MatrixContext &context);

    void precomputePathDeviation();

    std::vector<ImVec2> pathCoordinates; // cheap fix for alignment paths of DTW variants with other SSC
    std::vector<float> distances;
    float **costM{};
    std::unique_ptr<float[]> values1;
    std::unique_ptr<float[]> values2;
    float s_min{}, s_max{};
    std::vector<std::pair<int, int> > pathCoords;
    std::vector<int> align_path;
    bool is_1NN;
};
