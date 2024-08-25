#include "layer.h"

void Layer::precomputePathDeviation() {
    auto data = Data::getInstance();
    auto selected_matching = data->bestMatch->matching_algorithms[data->mainLayerContext->dtwVariant];
    IM_ASSERT(selected_matching != nullptr);
    MatrixContext context{
        selected_matching->alignmentPath,
        selected_matching->n,
        selected_matching->m,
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
    if (DTW_VARIANT == LC_DFM || DTW_VARIANT == TWEDV || DTW_VARIANT == MSMV) {
        COL = m;
    } else if (DTW_VARIANT != SSC1DTW && DTW_VARIANT != SSC2DTW) {
        COL = m + 1;
    } else if (DTW_VARIANT == SSC1DTW) {
        COL = m + 2;
    } else {
        COL = m + 3;
    }

    values1 = std::make_unique<float[]>(n * m);
    values2 = std::make_unique<float[]>(n * m);
    align_path = context.align_path;

    const auto *inT = data->bestMatch->inputTrajectories;
    const auto *reT = data->bestMatch->refTrajectories;
    float *costMatrix;
    auto dist = AlgoSettings::getInstance().dtw_distance;
    if (DTW_VARIANT == LC_DFM || DTW_VARIANT == TWEDV || DTW_VARIANT == MSMV) {
        if (isEulerFunction(dist)) // TODO: Euler dist func
            costMatrix = Frechet::getCostMatrix(inT->get_quatTrajectories(), reT->get_quatTrajectories(),
                                                selectFunctions[dist]);
        else if (isQuaternionFunction(dist))
            costMatrix = Frechet::getCostMatrix(inT->get_quatTrajectories(), reT->get_quatTrajectories(),
                                                selectFunctions[dist]);
        else if (isQuaternionFunctionWeighted(dist))
            costMatrix = Frechet::getCostMatrix(inT->get_quatTrajectories(), reT->get_quatTrajectories(),
                                                weightFunctions[dist - 4]);
        else if (isVectorFunction(dist))
            costMatrix = Frechet::getCostMatrix(inT->get_positions_trajectories(), reT->get_positions_trajectories(),
                                                selectVecFunctions[dist - 8]);
        else
            costMatrix = Frechet::getCostMatrix(inT->get_positions_trajectories(), reT->get_positions_trajectories(),
                                                weightVecFunctions[dist - 18]);
    } else {
        if (isEulerFunction(dist)) // TODO: Euler dist func
            costMatrix = Dtw::get_cost_matrix(inT->get_quatTrajectories(), reT->get_quatTrajectories(),
                                              selectFunctions[dist]);
        else if (isQuaternionFunction(dist))
            costMatrix = Dtw::get_cost_matrix(inT->get_quatTrajectories(), reT->get_quatTrajectories(),
                                              selectFunctions[dist]);
        else if (isQuaternionFunctionWeighted(dist))
            costMatrix = Dtw::get_cost_matrix(inT->get_quatTrajectories(), reT->get_quatTrajectories(),
                                              weightFunctions[dist - 4]);
        else if (isVectorFunction(dist))
            costMatrix = Dtw::get_cost_matrix(inT->get_positions_trajectories(), reT->get_positions_trajectories(),
                                              selectVecFunctions[dist - 8]);
        else
            costMatrix = Dtw::get_cost_matrix(inT->get_positions_trajectories(), reT->get_positions_trajectories(),
                                              weightVecFunctions[dist - 18]);
    }

    costM = new float *[n];
    for (int i = 0; i < n; i++) {
        costM[i] = new float[m];
    }

    for (int i = 0; i <= n; i++) {
        for (int j = 0; j <= m; j++) {
            if ((DTW_VARIANT == LC_DFM || DTW_VARIANT == TWEDV || DTW_VARIANT == MSMV) && (i == n || j == m)) continue;
            float minCostToPath;
            int r = 0;
            for (auto num: context.align_path) {
                if ((DTW_VARIANT == LC_DFM || DTW_VARIANT == TWEDV || DTW_VARIANT == MSMV) && num / m >= n) goto END;
                if (num / COL == i && num % COL == j) {
                    r = num;
                    break;
                }
            }

            if (DTW_VARIANT == LC_DFM || DTW_VARIANT == TWEDV || DTW_VARIANT == MSMV) {
                minCostToPath = std::abs(costMatrix[i * (m) + j] - costMatrix[r]);
            } else {
                minCostToPath = std::abs(costMatrix[i * (m + 1) + j] - costMatrix[r]);
            }
            if (DTW_VARIANT == LC_DFM || DTW_VARIANT == TWEDV || DTW_VARIANT == MSMV) {
                costM[i][j] = minCostToPath;
            } else {
                if (i > 0 && j > 0) {
                    costM[i - 1][j - 1] = minCostToPath;
                }
            }
        }
    END:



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
