#include "classifier_layer.h"

ClassifierLayer::ClassifierLayer(Data *p_data) : data(p_data) {
    this->currentFrame = data->mainLayerContext->c_frame;
    this->is_continuous = true;
    ImGui::CreateContext();
    ImPlot::CreateContext();
}

ClassifierLayer::~ClassifierLayer() {
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
}

void ClassifierLayer::onRender() {
    ImGui::Begin("Errors");
    segmentPlot();
    segmentPlotUnAligned();
    errorPlot();
    ImGui::End();
}

void ClassifierLayer::errorPlot() {
    ImGui::Checkbox("Continuous##", &this->is_continuous);
    this->currentFrame = data->mainLayerContext->c_frame;
    std::vector<Frame> inp_frames = data->bestMatch->getInputFrames();
    int num_frames = static_cast<int>(data->bestMatch->matching_algorithms[data->mainLayerContext->dtwVariant]->
        alignmentPath.size());

    int c_t = this->currentFrame;
    static std::vector<float> x_data;
    static std::vector<std::vector<float> > y_data(ERROR_COUNT + 2, std::vector<float>());

    x_data.resize(num_frames);
    for (auto &vec: y_data) {
        vec.resize(num_frames, 0.0f);
    }

    int m = data->bestMatch->getRefFrames().size();

    for (int frame_idx = 0; frame_idx < num_frames; ++frame_idx) {
        int align_index = data->bestMatch->matching_algorithms[data->mainLayerContext->dtwVariant]->alignmentPath[
            frame_idx];
        int inp_index;
        if (DTW_VARIANT == LC_DFM || DTW_VARIANT == TWEDV || DTW_VARIANT == MSMV) {
            inp_index = align_index / (m);
        } else {
            inp_index = align_index / (m + 1) - 1;
        }
        x_data[frame_idx] = static_cast<float>(frame_idx);
        std::array<Vec3D, ERROR_COUNT> errors = inp_frames[inp_index].meta_info.parameters;
        for (int i = 0; i < ERROR_COUNT; ++i) {
            float value = (errors[i].x + errors[i].y + errors[i].z) / 3.0f;
            y_data[i][frame_idx] = value;
        }
        y_data[ERROR_COUNT][frame_idx] = -0.05;
        y_data[ERROR_COUNT + 1][frame_idx] = 1.05;
    }

    int plot_frames = this->is_continuous ? c_t + 1 : num_frames;
    if (ImPlot::BeginPlot("Occurrence of each error pattern", ImVec2(-1, 200))) {
        ImPlot::SetupAxes("Time [ms]", "Values", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisLimits(ImAxis_X1, 0, num_frames - 1, ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -0.1f, 1.1f);
        ImPlot::SetupLegend(ImPlotLocation_South, ImPlotLegendFlags_Outside | ImPlotLegendFlags_Horizontal);
        for (int i = 0; i < ERROR_COUNT + 2; ++i) {
            std::string label = "";
            if (i < ERROR_COUNT)
                label = errorPatternMap.at(static_cast<ErrorPattern>(i));
            ImPlot::PlotLine(label.c_str(), x_data.data(), y_data[i].data(), plot_frames);
        }
        ImPlot::EndPlot();
    }
}

void SetupPlot(const char *title, const char *const *politicians, int *data_reg, const char *const *labels_reg,
               ImPlotColormap colormap) {
    ImPlot::PushColormap(colormap);
    if (ImPlot::BeginPlot(title, ImVec2(-1, 100), ImPlotFlags_NoMouseText)) {
        ImPlot::SetupLegend(ImPlotLocation_South, ImPlotLegendFlags_Outside | ImPlotLegendFlags_Horizontal);
        ImPlot::SetupAxes(nullptr, nullptr, ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_NoDecorations,
                          ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_Invert);
        ImPlot::PushStyleVar(ImPlotStyleVar_PlotPadding, ImVec2(10, 10));
        ImPlot::SetupAxisTicks(ImAxis_Y1, 0, 1, 2, politicians, false);
        ImPlot::PlotBarGroups(labels_reg, data_reg, 5, 2, 0.75, 0,
                              ImPlotBarGroupsFlags_Stacked | ImPlotBarGroupsFlags_Horizontal);
        ImPlot::PopStyleVar();
        ImPlot::EndPlot();
    }
    ImPlot::PopColormap();
}

void PrepareUnalignedData(const std::array<int, 5> &in_values, const std::array<int, 5> &ref_values, int *data_reg2) {
    for (int i = 0; i < 10; i++) {
        if (i % 2 == 0)
            data_reg2[i] = std::max(in_values[i / 2], 0);
        else
            data_reg2[i] = std::max(ref_values[i / 2], 0);
    }
    int values[10];
    for (int i = 0; i < 10; i++) values[i] = data_reg2[i];
    for (int i = 2; i < 10; i++) {
        data_reg2[i] -= values[i - 2];
    }
}

void ClassifierLayer::segmentPlot() {
    static ImPlotColormap Liars = -1;
    if (Liars == -1) {
        static const ImU32 Liars_Data[6] = {4282515870, 4282609140, 4287357182, 4294630301, 4294945280, 4294921472};
        Liars = ImPlot::AddColormap("Liars", Liars_Data, 5);
    }

    static const char *politicians[] = {"Input", "Expert"};
    int variant = static_cast<int>(DTW_VARIANT);
    std::array<int, 10> values = data->bestMatch->matching_algorithms[variant]->squat_segments;
    static int data_reg[10];
    std::array<int, 5> inAl{};
    std::array<int, 5> reAl{};
    calculateIntervals(values, inAl, reAl);
    PrepareData(values, data_reg);
    float score = alignmentScore(inAl, reAl) * 100.0f;
    std::ostringstream out;
    out << std::fixed << std::setprecision(2) << score;
    std::string score_str = out.str() + "%";
    ImGui::Text("Segments Overlap - Aligned: ");
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "%s", score_str.c_str());

    static const char *labels_reg[5];

    if (Data::getInstance()->motionFileProcessor->getActivity() == SQUATS) {
        labels_reg[0] = "Squat preparation";
        labels_reg[1] = "Squat going down";
        labels_reg[2] = "Squat is down";
        labels_reg[3] = "Squat going up";
        labels_reg[4] = "Squat wrap up";
    } else {
        labels_reg[0] = "Tai Chi Push Rest Preparation";
        labels_reg[1] = "Tai Chi Push Preparation Push";
        labels_reg[2] = "Tai Chi Push";
        labels_reg[3] = "Tai Chi Push Return";
        labels_reg[4] = "Tai Chi Push Return Rest";
    }

    SetupPlot("Movement Segments aligned", politicians, data_reg, labels_reg, Liars);

    int path_size = data->bestMatch->matching_algorithms[DTW_VARIANT]->alignmentPath.size();

    float progress = static_cast<float>(data->mainLayerContext->c_frame %
                                        path_size) / path_size;
    ImGui::Dummy(ImVec2(50, 2));
    ImGui::SameLine();
    ImGui::ProgressBar(progress, ImVec2(-1, 2));
}

void ClassifierLayer::segmentPlotUnAligned() {
    static ImPlotColormap Liars2 = -1;
    if (Liars2 == -1) {
        static const ImU32 Liars_Data2[6] = {4282515870, 4282609140, 4287357182, 4294630301, 4294945280, 4294921472};
        Liars2 = ImPlot::AddColormap("Liars2", Liars_Data2, 5);
    }

    static const char *politicians2[] = {"Input", "Expert"};
    std::array<int, 5> in_values = data->bestMatch->inpSegments;
    std::array<int, 5> ref_values = data->bestMatch->refSegments;
    std::ostringstream out;
    float score = alignmentScore(in_values, ref_values) * 100.0f;
    out << std::fixed << std::setprecision(2) << score;
    std::string score_str = out.str() + "%";
    ImGui::Text("Segments Overlap - Not Aligned: ");
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "%s", score_str.c_str());
    static int data_reg2[10];
    PrepareUnalignedData(in_values, ref_values, data_reg2);
    static const char *labels_reg2[5];

    if (Data::getInstance()->motionFileProcessor->getActivity() == SQUATS) {
        labels_reg2[0] = "Squat preparation";
        labels_reg2[1] = "Squat going down";
        labels_reg2[2] = "Squat is down";
        labels_reg2[3] = "Squat going up";
        labels_reg2[4] = "Squat wrap up";
    } else {
        labels_reg2[0] = "Tai Chi Push Rest Preparation";
        labels_reg2[1] = "Tai Chi Push Preparation Push";
        labels_reg2[2] = "Tai Chi Push";
        labels_reg2[3] = "Tai Chi Push Return";
        labels_reg2[4] = "Tai Chi Push Return Rest";
    }

    SetupPlot("Movement Segments not aligned", politicians2, data_reg2, labels_reg2, Liars2);
}
