#ifndef DISTANCEMEASURES_HMT_RESULT_LAYER_H
#define DISTANCEMEASURES_HMT_RESULT_LAYER_H

#include "layer.h"
#include "../layer_data.h"
#include <imgui/imgui.h>
#include <Eigen/Dense>
#include <cmath>
#include <algorithm>
#include <numeric>

enum SortCriteria { COST = 0, SCORE = 1 };

class ResultLayer : public Layer {
public:
    explicit ResultLayer(Data *p_data);

    void onRender() override;

    void sortTrajectoryInfos(SortCriteria criterium) const;

private:
    int currentSortIndex;
    int selectedFileIndex;
    Data *data;
    SortCriteria sortCriteria;
};


#endif //DISTANCEMEASURES_HMT_RESULT_LAYER_H
