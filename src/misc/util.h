#ifndef UTIL_H
#define UTIL_H

#include <cmath>
#include <vector>
#include <string>
#include <iostream>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <unordered_map>
#include <array>
#include <iterator>
#include <cassert>

constexpr int JOINT_COUNT = 19;
constexpr int ERROR_COUNT = 9;

constexpr float PI = 3.1415926535f;

namespace Joint {
    enum Type {
        HumanoidRoot,
        vl5, vt10, vc7, skullbase,
        l_sternoclavicular, l_shoulder, l_elbow, l_wrist,
        r_sternoclavicular, r_shoulder, r_elbow, r_wrist,
        l_hip, l_knee, l_ankle,
        r_hip, r_knee, r_ankle
    };

    static const Type All[] = {
            HumanoidRoot, vl5, vt10, vc7, skullbase,
            l_sternoclavicular, l_shoulder, l_elbow, l_wrist,
            r_sternoclavicular, r_shoulder, r_elbow, r_wrist,
            l_hip, l_knee, l_ankle,
            r_hip, r_knee, r_ankle
    };
}

struct Vec3D {
    float x, y, z;

    Vec3D() : x(0.0f), y(0.0f), z(0.0f) {
    }

    Vec3D(float p_x, float p_y, float p_z) : x(p_x), y(p_y), z(p_z) {
    }

    Vec3D(const Vec3D &other) = default;

    Vec3D(const Vec3D *other)
            : x(other->x), y(other->y), z(other->z) {
    }

    friend std::ostream &operator<<(std::ostream &os, const Vec3D &vec) {
        os << "V(" << vec.x << ", " << vec.y << ", " << vec.z << ")";
        return os;
    }
};

inline Vec3D operator+(const Vec3D &a, const Vec3D &b) {
    return {a.x + b.x, a.y + b.y, a.y + b.y};
}

inline Vec3D operator-(const Vec3D &a, const Vec3D &b) {
    return {a.x - b.x, a.y - b.y, a.y - b.y};
}

inline Vec3D operator/(const Vec3D &vec, const float div) {
    return {vec.x / div, vec.y / div, vec.z / div};
}

struct Quaternion_ {
    float w, x, y, z;

    Quaternion_(float w_, float x_, float y_, float z_)
            : w(w_), x(x_), y(y_), z(z_) {
    }

    Quaternion_() : w(0.0f), x(0.0f), y(0.0f), z(0.0f) {
    }

    // Copy constructor
    Quaternion_(const Quaternion_ &other) = default;

    Quaternion_(const Quaternion_ *other)
            : w(other->w), x(other->x), y(other->y), z(other->z) {
    }

    friend std::ostream &operator<<(std::ostream &os, const Quaternion_ &quat) {
        os << "Q(" << quat.w << ", " << quat.x << ", " << quat.y << ", " << quat.z << ")";
        return os;
    }
};

inline float operator*(const Quaternion_ &q1, const Quaternion_ &q2) {
    return q1.w * q2.w + q1.x * q2.x + q1.y * q2.y + q1.z * q2.z;
}

inline Quaternion_ operator-(const Quaternion_ &q1, const Quaternion_ &q2) {
    return {q1.w - q2.w, q1.x - q2.x, q1.y - q2.y, q1.z - q2.z};
}

inline Quaternion_ operator+(const Quaternion_ &q1, const Quaternion_ &q2) {
    return {q1.w + q2.w, q1.x + q2.x, q1.y + q2.y, q1.z + q2.z};
}

inline Quaternion_ operator/(const Quaternion_ &q1, const float divisor) {
    return {q1.w / divisor, q1.x / divisor, q1.y / divisor, q1.z / divisor};
}

inline Quaternion_ operator/(const Quaternion_ &q1, const Quaternion_ &q2) {
    return {
            q2.w != 0 ? q1.w / q2.w : q1.w, q2.x != 0 ? q1.x / q2.x : q1.x, q2.y != 0 ? q1.y / q2.y : q1.y,
            q2.z != 0 ? q1.z / q2.z : q1.z
    };
}

struct EulerAngles {
    float roll, pitch, yaw;

    EulerAngles(float p_roll, float p_pitch, float p_yaw) : roll(p_roll), pitch(p_pitch), yaw(p_yaw) {
    }

    EulerAngles() : roll(0.0f), pitch(0.0f), yaw(0.0f) {
    }

    // Copy constructor
    EulerAngles(const EulerAngles *other)
            : roll(other->roll), pitch(other->pitch), yaw(other->yaw) {
    }
};

inline EulerAngles operator+(const EulerAngles &ea1, const EulerAngles &ea2) {
    return EulerAngles{ea1.pitch + ea2.pitch, ea1.roll + ea2.roll, ea1.yaw + ea2.yaw};
}

inline EulerAngles operator-(const EulerAngles &ea1, const EulerAngles &ea2) {
    return EulerAngles{ea1.pitch - ea2.pitch, ea1.roll - ea2.roll, ea1.yaw - ea2.yaw};
}

inline EulerAngles operator/(const EulerAngles &ea1, const EulerAngles &ea2) {
    return {
            ea2.roll != 0 ? ea1.roll / ea2.roll : ea1.roll, ea2.pitch != 0 ? ea1.pitch / ea2.pitch : ea1.pitch,
            ea2.yaw != 0 ? ea1.yaw / ea2.yaw : ea1.yaw
    };
}

inline EulerAngles operator/(const EulerAngles &ea, const float divisor) {
    return {ea.roll / divisor, ea.pitch / divisor, ea.yaw / divisor};
}

// this implementation assumes normalized quaternion
// converts to Euler angles in 3-2-1 sequence
inline EulerAngles ToEulerAngles(Quaternion_ q) {
    EulerAngles angles{};

    // roll (x-axis rotation)
    float sinr_cosp = 2 * (q.w * q.x + q.y * q.z);
    float cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y);
    angles.roll = std::atan2f(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    float sinp = std::sqrtf(1 + 2 * (q.w * q.y - q.x * q.z));
    float cosp = std::sqrtf(1 - 2 * (q.w * q.y - q.x * q.z));
    angles.pitch = 2.0f * std::atan2f(sinp, cosp) - PI / 2;

    // yaw (z-axis rotation)
    float siny_cosp = 2 * (q.w * q.z + q.x * q.y);
    float cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
    angles.yaw = std::atan2f(siny_cosp, cosy_cosp);

    return angles;
}

inline EulerAngles *FrameToEulerAngles(Quaternion_ *q_array) {
    auto *angles = static_cast<EulerAngles *>(malloc(JOINT_COUNT * sizeof(EulerAngles)));
    for (int i = 0; i < JOINT_COUNT; i++) {
        angles[i] = ToEulerAngles(q_array[i]);
    }
    return angles;
}


inline float norm(const Quaternion_ &q) {
    return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

inline std::vector<Quaternion_> compute_stdev(const std::vector<Quaternion_ *> &data, int num_joints,
                                              const std::vector<Quaternion_> &means) {
    // Initialize a vector to hold the sum of squares of differences
    std::vector<Quaternion_> sum_of_squares(num_joints, Quaternion_());

    // Calculate sum of squared differences for each joint
    for (const auto &traj: data) {
        for (int i = 0; i < num_joints; ++i) {
            Quaternion_ diff = traj[i] - means[i];
            sum_of_squares[i].w += diff.w * diff.w;
            sum_of_squares[i].x += diff.x * diff.x;
            sum_of_squares[i].y += diff.y * diff.y;
            sum_of_squares[i].z += diff.z * diff.z;
        }
    }

    // Compute variance and then standard deviation for each joint
    std::vector<Quaternion_> stdevs(num_joints);
    int total_count = data.size();

    for (int i = 0; i < num_joints; ++i) {
        Quaternion_ variance;
        variance.w = sum_of_squares[i].w / total_count;
        variance.x = sum_of_squares[i].x / total_count;
        variance.y = sum_of_squares[i].y / total_count;
        variance.z = sum_of_squares[i].z / total_count;
        stdevs[i] = {std::sqrt(variance.w), std::sqrt(variance.x), std::sqrt(variance.y), std::sqrt(variance.z)};
    }

    return stdevs;
}

enum class MovementSegment {
    SQUAT_PREPARATION,
    SQUAT_GOING_DOWN,
    SQUAT_IS_DOWN,
    SQUAT_GOING_UP,
    SQUAT_WRAP_UP,
};

enum class TaichiSegment {
    TAICHI_PUSH_REST_PREPARATION,
    TAICHI_PUSH_REST_PREPARATION_PUSH,
    TAICHI_PUSH,
    TAICHI_PUSH_RETURN,
    TAICHI_PUSH_RETURN_RETURN_REST,
};

enum class ErrorPattern {
    TOO_DEEP,
    FEET_DISTANCE_NOT_SUFFICIENT,
    INCORRECT_WEIGHT_DISTRIBUTION,
    HIPS_DONT_START,
    WRONG_MOVEMENT_DYNAMICS,
    ARCHED_NECK,
    HOLLOW_BACK,
    KNEES_SIDEWAYS,
    SYMMETRY,
};

enum class TaichiError {
    ARMS_RETURN_AT_CHEST_HEIGHT,
    BACKMOST_FOOT_INCORRECTLY_ROTATED,
    INCORRECT_WEIGHT_DISTRIBUTION,
    KNEE_TOO_MUCH_IN_FRONT,
    LEFT_LEG_MOVES_FORWARD,
    INCORRECT_WEIGHT_DISTRIBUTION_TAICHI,
    NON_UNIFORM_MOVEMENT,
    ASYNCHRONOUS
};

const std::unordered_map<MovementSegment, std::string> movementSegmentMap = {
        {MovementSegment::SQUAT_PREPARATION, "Squat-preparation"},
        {MovementSegment::SQUAT_GOING_DOWN,  "Squat-going_down"},
        {MovementSegment::SQUAT_IS_DOWN,     "Squat-is_down"},
        {MovementSegment::SQUAT_GOING_UP,    "Squat-going_up"},
        {MovementSegment::SQUAT_WRAP_UP,     "Squat-wrap_up"},
};

const std::unordered_map<TaichiSegment, std::string> taichi_segment = {
        {TaichiSegment::TAICHI_PUSH_REST_PREPARATION,      "Tai_Chi_Push-rest_preparation"},
        {TaichiSegment::TAICHI_PUSH_REST_PREPARATION_PUSH, "Tai_Chi_Push-preparation_push"},
        {TaichiSegment::TAICHI_PUSH,                       "Tai_Chi_Push-push"},
        {TaichiSegment::TAICHI_PUSH_RETURN,                "Tai_Chi_Push-push_return"},
        {TaichiSegment::TAICHI_PUSH_RETURN_RETURN_REST,    "Tai_Chi_Push-return_rest"},
};

const std::unordered_map<ErrorPattern, std::string> errorPatternMap = {
        {ErrorPattern::TOO_DEEP,                      "too-deep"},
        {ErrorPattern::FEET_DISTANCE_NOT_SUFFICIENT,  "feet-distance"},
        {ErrorPattern::INCORRECT_WEIGHT_DISTRIBUTION, "weight-distribution"},
        {ErrorPattern::HIPS_DONT_START,               "hips-do-not-start"},
        {ErrorPattern::WRONG_MOVEMENT_DYNAMICS,       "movement-dynamics"},
        {ErrorPattern::ARCHED_NECK,                   "arched_neck"},
        {ErrorPattern::HOLLOW_BACK,                   "hollow-back"},
        {ErrorPattern::KNEES_SIDEWAYS,                "knees-sideways"},
        {ErrorPattern::SYMMETRY,                      "symmetry"},
};

const std::unordered_map<TaichiError, std::string> Taichi_errorPatternMap = {
        {TaichiError::ARMS_RETURN_AT_CHEST_HEIGHT,          "ArmsReturnAtChestHeight"},
        {TaichiError::BACKMOST_FOOT_INCORRECTLY_ROTATED,    "BackmostFootIncorrectlyRotated"},
        {TaichiError::KNEE_TOO_MUCH_IN_FRONT,               "KneeTooMuchInFront"},
        {TaichiError::LEFT_LEG_MOVES_FORWARD,               "LeftLegMovesForward"},
        {TaichiError::INCORRECT_WEIGHT_DISTRIBUTION_TAICHI, "IncorrectWeightDistribution"},
        {TaichiError::NON_UNIFORM_MOVEMENT,                 "NonUniformMovement"},
        {TaichiError::ASYNCHRONOUS,                         "Asynchronous"},
};

struct Meta {
    MovementSegment segment;
    std::array<Vec3D, ERROR_COUNT> parameters;

    friend std::ostream &operator<<(std::ostream &os, const Meta &meta) {
        os << "Movement Segment: " << movementSegmentMap.at(meta.segment) << "\n";
        os << "Errors and Parameters:\n";

        for (int i = 0; i < ERROR_COUNT; ++i) {
            os << "  " << errorPatternMap.at(static_cast<ErrorPattern>(i)) << ": " << meta.parameters[i] << "\n";
        }

        return os;
    }
};

struct Frame {
    int time_frame;
    Vec3D root_translation;
    Quaternion_ *joint_rotations = static_cast<Quaternion_ *>(malloc(JOINT_COUNT * sizeof(Quaternion_)));
    Vec3D *joint_translations = static_cast<Vec3D *>(malloc(JOINT_COUNT * sizeof(Vec3D)));
    Meta meta_info;

    friend std::ostream &operator<<(std::ostream &os, const Frame &frame) {
        os << "Frame " << frame.time_frame << ": Root translation: " << frame.root_translation << "\n";

        os << "Joint Rotations:\n";
        for (int i = 0; i < JOINT_COUNT; ++i) {
            os << "  " << frame.joint_rotations[i] << "\n";
        }

        os << "Joint Translations:\n";
        for (int i = 0; i < JOINT_COUNT; ++i) {
            os << "  " << frame.joint_translations[i] << "\n";
        }

        os << frame.meta_info;
        os << "\n";

        return os;
    }
};

inline std::string cropString(const std::string &input, char token) {
    size_t lastSlash = input.rfind(token);
    size_t lastDot = input.rfind('.');
    if (lastSlash == std::string::npos || lastDot == std::string::npos || lastSlash >= lastDot) {
        return input; // Return the original string if conditions aren't met
    }
    return input.substr(lastSlash + 1, lastDot - lastSlash - 1);
}

inline std::string cropString(const std::string &input) {
    return cropString(input, '/');
}


inline std::vector<std::string> readAllLines(const char *p_file, int start_line) {
    std::ifstream file(p_file);
    std::vector<std::string> lines;
    std::string line;

    if (!file.is_open()) {
        throw std::runtime_error("Could not open file");
    }
    int line_number = 1;
    while (std::getline(file, line)) {
        // filter meta info
        if (line_number++ > start_line)
            lines.push_back(line);
    }
    file.close();
    return lines;
}

inline std::array<int, 5> calculateSegments(const std::vector<Frame> &frames) {
    std::array<int, 5> result = {0, 0, 0, 0, 0};
    int currentSegment = 0;
    for (size_t i = 0; i < frames.size(); ++i) {
        int segment = static_cast<int>(frames[i].meta_info.segment);
        if (segment != currentSegment) {
            result[currentSegment] = std::max(0, static_cast<int>(i) - 1);
            currentSegment = segment;
        }
    }
    result[currentSegment] = frames.size() - 1;
    result[4] = frames.size() - 1;
    return result;
}

inline void calculateSegments(const std::vector<int> &alignmentPath, const std::vector<Frame> &inp_frames,
                              const std::vector<Frame> &ref_frames, std::array<int, 5> &inp_result,
                              std::array<int, 5> &ref_result, int m, int offset) {
    int current_inp_segment = 0;
    int current_ref_segment = 0;
    int f_index = 0;
    for (int align_index: alignmentPath) {
        int inp_index = align_index / (m + offset) - 1;
        int ref_index = align_index % (m + offset) - 1;
        if (inp_index < 0 || ref_index < 0 || inp_index >= inp_frames.size() || ref_index >= ref_frames.size())
            continue;
        if (static_cast<int>(inp_frames[inp_index].meta_info.segment) != current_inp_segment) {
            inp_result[current_inp_segment] = f_index - 1;
            current_inp_segment = static_cast<int>(inp_frames[inp_index].meta_info.segment);
        }
        if (static_cast<int>(ref_frames[ref_index].meta_info.segment) != current_ref_segment) {
            ref_result[current_ref_segment] = f_index - 1;
            current_ref_segment = static_cast<int>(ref_frames[ref_index].meta_info.segment);
        }
        f_index++;
    }
    inp_result[4] = f_index - 1;
    ref_result[4] = f_index - 1;
    for (int i = 0; i < 4; i++) {
        if (inp_result[i] == 0) inp_result[i] = inp_result[i + 1];
        if (ref_result[i] == 0) ref_result[i] = ref_result[i + 1];
    }
}

inline std::array<int, 10>
createResultArray(const std::array<int, 5> &inp_result, const std::array<int, 5> &ref_result) {
    std::array<int, 10> result{};
    int ind = 0;
    for (int i = 0; i < 5; i++) {
        result[ind] = inp_result[i];
        result[ind + 1] = ref_result[i];
        ind += 2;
    }
    return result;
}

inline std::array<int, 10>
calcSegmentsAligned(const std::vector<int> &alignmentPath, const std::vector<Frame> &inp_frames,
                    const std::vector<Frame> &ref_frames) {
    std::array<int, 5> inp_result = {0, 0, 0, 0, 0};
    std::array<int, 5> ref_result = {0, 0, 0, 0, 0};
    int m = ref_frames.size();
    calculateSegments(alignmentPath, inp_frames, ref_frames, inp_result, ref_result, m, 1);
    return createResultArray(inp_result, ref_result);
}

inline std::array<int, 10>
calcSegmentsAlignedNoOffset(const std::vector<int> &alignmentPath, const std::vector<Frame> &inp_frames,
                            const std::vector<Frame> &ref_frames) {
    std::array<int, 5> inp_result = {0, 0, 0, 0, 0};
    std::array<int, 5> ref_result = {0, 0, 0, 0, 0};
    int m = ref_frames.size();
    calculateSegments(alignmentPath, inp_frames, ref_frames, inp_result, ref_result, m, 0);
    return createResultArray(inp_result, ref_result);
}

inline std::array<int, 10>
calcSegmentsSSC1Aligned(const std::vector<int> &alignmentPath, const std::vector<Frame> &inp_frames,
                        const std::vector<Frame> &ref_frames) {
    std::array<int, 5> inp_result = {0, 0, 0, 0, 0};
    std::array<int, 5> ref_result = {0, 0, 0, 0, 0};
    int m = ref_frames.size();
    calculateSegments(alignmentPath, inp_frames, ref_frames, inp_result, ref_result, m, 2);
    return createResultArray(inp_result, ref_result);
}

inline std::array<int, 10>
calcSegmentsSSC2Aligned(const std::vector<int> &alignmentPath, const std::vector<Frame> &inp_frames,
                        const std::vector<Frame> &ref_frames) {
    std::array<int, 5> inp_result = {0, 0, 0, 0, 0};
    std::array<int, 5> ref_result = {0, 0, 0, 0, 0};
    int m = ref_frames.size();
    calculateSegments(alignmentPath, inp_frames, ref_frames, inp_result, ref_result, m, 3);
    return createResultArray(inp_result, ref_result);
}


inline std::vector<std::string> split(const std::string &str, char delimiter) {
    std::vector<std::string> tokens;
    std::string token;
    std::stringstream ss(str);

    while (std::getline(ss, token, delimiter)) {
        tokens.push_back(token);
    }
    return tokens;
}

inline std::vector<std::string> splitBySpaces(const std::string &str) {
    std::istringstream iss(str);
    std::vector<std::string> result((std::istream_iterator<std::string>(iss)),
                                    std::istream_iterator<std::string>());
    return result;
}

#endif
