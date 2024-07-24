#include "layer.h"

void Layer::precomputePathDeviation() {
    auto data = Data::getInstance();
    auto selected_matching = data->bestMatch->matching_algorithms[data->mainLayerContext->dtwVariant];
    IM_ASSERT(selected_matching != nullptr);
    MatrixContext context{
            selected_matching->alignmentPath,
            selected_matching->n,
            selected_matching->m,
            selected_matching->distMatrix,
            false
    };
    precomputeDeviation(context);
}

void Layer::precomputeDeviation(MatrixContext &context) {
    auto data = Data::getInstance();
    int COL;
    align_path.clear();
    values1.reset();
    values2.reset();
    int n = context.n;
    int m = context.m;
    if (DTW_VARIANT != SSC1DTW && DTW_VARIANT != SSC2DTW) {
        COL = m + 1;
    } else if (DTW_VARIANT == SSC1DTW) {
        COL = m + 2;
    } else {
        COL = m + 3;
    }

    values1 = std::make_unique<float[]>(n * m);
    values2 = std::make_unique<float[]>(n * m);
    align_path = context.align_path;

    auto *inT = data->bestMatch->inputTrajectories;
    auto *reT = data->bestMatch->refTrajectories;
    float *costMatrix;
    auto dist = AlgoSettings::getInstance().dtw_distance;
    if (dist <= PHI_4) {
        costMatrix = Dtw::get_cost_matrix(inT->get_anglesTrajectories(),
                                          reT->get_anglesTrajectories(),
                                          selectFunctions[dist]);
    } else {
        costMatrix = Dtw::get_cost_matrix(inT->get_anglesTrajectories(),
                                          reT->get_anglesTrajectories(),
                                          weightFunctions[dist - 4]);
    }

    costM = new float *[n];
    for (int i = 0; i < n; i++) {
        costM[i] = new float[m];
    }

    for (int i = 0; i <= n; i++) {
        for (int j = 0; j <= m; j++) {
            float minCostToPath;
            int r = 0;
            for (auto num: context.align_path) {
                if (num / COL == i && num % COL == j) {
                    r = num;
                    break;
                }
            }
            minCostToPath = std::abs(costMatrix[i * (m + 1) + j] - costMatrix[r]);
            if (i > 0 && j > 0) {
                costM[i - 1][j - 1] = minCostToPath;
            }
        }
    }

    for (int i = 0; i < n; i++) {
        for (int j = 0; j < m; j++) {
            if (costM[i][j] != 0) {
                values1[(n - i - 1) * m + j] = 1;
                values2[(n - i - 1) * m + j] = log10f(costM[i][j]);
            }
            if (s_max < values2[i * m + j]) s_max = values2[i * m + j];
            if (s_min > values2[i * m + j]) s_min = values2[i * m + j];
        }
    }

    free(costM);
    free(costMatrix);
}