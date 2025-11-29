#include "input_parser.h"
#include <array>

Input_parser::Input_parser(const char *path_to_file) {
    this->file = path_to_file;
}

Input_parser::~Input_parser() = default;

static std::vector<const char *> joint_names = {
    "HumanoidRoot", "vl5", "vt10", "vc7", "skullbase", "l_sternoclavicular", "l_shoulder", "l_elbow", "l_wrist",
    "r_sternoclavicular", "r_shoulder", "r_elbow",
    "r_wrist", "l_hip", "l_knee", "l_ankle", "r_hip", "r_knee", "r_ankle"
};

Frame Input_parser::line_to_frame(Skeleton &skeleton, std::string &line, int time_frame) {
    // separate movement data and meta info
    std::vector<std::string> parts_and_meta = split(line, ';');
    std::vector<std::string> parts = split(parts_and_meta[0], ',');

    auto root_string = split(parts[1], ' ');

    // Extract root translation
    const float x = std::stof(root_string[0]);
    const float y = std::stof(root_string[1]);
    const float z = std::stof(root_string[2]);
    const Vec3D root_translation{x, y, z};

    // delete timeframe part
    parts.erase(parts.begin());
    //delete root translation part
    parts.erase(parts.begin());

    auto *joint_rotations = static_cast<Quaternion_ *>(malloc(JOINT_COUNT * sizeof(Quaternion_)));
    auto *joint_translations = static_cast<Vec3D *>(malloc(JOINT_COUNT * sizeof(Vec3D)));

    // Extract joint rotations
    for (int joint_index = 0; joint_index < JOINT_COUNT; joint_index++) {
        const std::string& component = parts[joint_index];
        std::vector<std::string> coords = split(component, ' ');
        const float w = std::stof(coords[0]);
        const float x1 = std::stof(coords[1]);
        const float y1 = std::stof(coords[2]);
        const float z1 = std::stof(coords[3]);
        joint_rotations[joint_index] = Quaternion_{w, x1, y1, z1};
    }

    // Extract joint translations
    for (int j = 0; j < JOINT_COUNT; ++j) {
        vec3 pos = skeleton.get_joint(joint_names[j])->get_global_translation();
        joint_translations[j] = {pos[0], pos[1], pos[2]};
    }

    std::vector<std::string> meta_data;
    // MovementSegment
    const std::string& metaData = parts_and_meta[1];
    MovementSegment currentSegment = {};
    const std::vector<std::string> labels = split(metaData, ',');
    const std::string& segment = labels[0];

    for (const auto &[segIndex, segType]: movementSegmentMap) {
        if (segment.find(segType) != std::string::npos) {
            currentSegment = segIndex;
            break;
        }
    }

    std::array<Vec3D, ERROR_COUNT> parameters;

    // PSPS
    const std::string& errors = labels[1];
    // Single errors~2~2~2
    std::vector<std::string> errors_n_confidences = split(errors, ' ');
    const std::string not_active = "not-active";

    for (auto &single_error: errors_n_confidences) {
        for (const auto &[errPattern, errType]: errorPatternMap) {
            const int errIndex = static_cast<int>(errPattern);
            if (single_error.find(errType) != std::string::npos && single_error.find(not_active) == std::string::npos) {
                root_string = split(single_error, '~');
                const float confidence = std::stof(root_string[1]);
                const float intensity = std::stof(root_string[2]);
                const float intensityConfidence = std::stof(root_string[3]);
                parameters[errIndex] = Vec3D{confidence, intensity, intensityConfidence};
                break;
            }
        }
    }
    return {time_frame, root_translation, joint_rotations, joint_translations, {currentSegment, parameters}};
}

std::vector<Frame> Input_parser::get_frames() {
    Skeleton skeleton;
    skeleton.init();

    Animation animation(skeleton);

    if (!animation.load(this->file)) {
        std::cerr << "Failed to load animation file." << std::endl;
        std::exit(EXIT_FAILURE);
    }

    std::vector<std::string> lines = readAllLines(this->file, 15);
    int time_frame = 0;

    for (auto &line: lines) {
        animation.step(1);
        this->frames.push_back(line_to_frame(skeleton, line, time_frame++));
    }
    return this->frames;
}
