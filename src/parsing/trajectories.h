#ifndef TRAJECTORY_H
#define TRAJECTORY_H

#include "util.h"
#include <vector>
#include <cassert>

class Trajectories {
private:
    std::vector<Frame> frames;
    int length;
    std::vector<Vec3D *> positions_per_joint;
    std::vector<Quaternion_ *> Quaternion_s_per_joint;
    std::vector<Quaternion_ *> normalized_Quaternion_s;
    std::vector<EulerAngles *> normalized_euler_angles;
    std::vector<EulerAngles *> angles_per_joint;

public:
    explicit Trajectories(const std::vector<Frame> &p_frames) : frames{p_frames},
                                                                length{static_cast<int>(p_frames.size())},
                                                                positions_per_joint{p_frames.size(), nullptr},
                                                                Quaternion_s_per_joint{p_frames.size(), nullptr},
                                                                normalized_Quaternion_s(p_frames.size(), nullptr),
                                                                angles_per_joint{p_frames.size(), nullptr},
                                                                normalized_euler_angles(p_frames.size(), nullptr) {
        for (int i = 0; i < length; i++) {
            positions_per_joint[i] = p_frames[i].joint_translations;
            Quaternion_s_per_joint[i] = p_frames[i].joint_rotations;
            angles_per_joint[i] = FrameToEulerAngles(p_frames[i].joint_rotations);
        }
        const auto min_max = max_rotations(Quaternion_s_per_joint);
        for (int i = 0; i < length; i++) {
            const auto quats = Quaternion_s_per_joint[i];
            auto *Quaternion_s = static_cast<Quaternion_ *>(malloc(JOINT_COUNT * sizeof(Quaternion_)));
            for (int j = 0; j < JOINT_COUNT; ++j) {
                const float w = (quats[j].w - min_max[j].first.w) / (min_max[j].second.w - min_max[j].first.w);
                const float x = (quats[j].x - min_max[j].first.x) / (min_max[j].second.x - min_max[j].first.x);
                const float y = (quats[j].y - min_max[j].first.y) / (min_max[j].second.y - min_max[j].first.y);
                const float z = (quats[j].z - min_max[j].first.z) / (min_max[j].second.z - min_max[j].first.z);

                Quaternion_ current = {w, x, y, z};
                const float norm_val = norm(current);
                current = current / norm_val;
                Quaternion_s[j] = current;
            }
            normalized_Quaternion_s[i] = Quaternion_s;
        }
        assert(Quaternion_s_per_joint.size() == angles_per_joint.size());

        const auto min_max_ea = max_rotations(angles_per_joint);
        for (int i = 0; i < length; i++) {
            const auto EAs = angles_per_joint[i];
            auto *eulerAngles = static_cast<EulerAngles *>(malloc(JOINT_COUNT * sizeof(EulerAngles)));
            for (int j = 0; j < JOINT_COUNT; ++j) {
                const float w = (EAs[j].roll - min_max_ea[j].first.roll) / (
                                    min_max_ea[j].second.roll - min_max_ea[j].first.roll);
                const float x = (EAs[j].pitch - min_max_ea[j].first.pitch) / (
                                    min_max_ea[j].second.pitch - min_max_ea[j].first.pitch);
                const float y = (EAs[j].yaw - min_max_ea[j].first.yaw) / (
                                    min_max_ea[j].second.yaw - min_max_ea[j].first.yaw);

                EulerAngles current = {w, x, y};
                eulerAngles[j] = current;
            }
            normalized_euler_angles[i] = eulerAngles;
        }
    }

    ~Trajectories() {
        for (const auto &vecs: positions_per_joint) free(vecs);
        for (const auto &quats: Quaternion_s_per_joint) free(quats);
    }

    std::vector<Frame> getFrames() {
        return this->frames;
    }

    [[nodiscard]] const std::vector<Quaternion_ *> &get_quatTrajectories() const {
        return Quaternion_s_per_joint;
    }

    [[nodiscard]] const std::vector<Quaternion_ *> &get_normalized_Quaternion_s() const {
        return normalized_Quaternion_s;
    }

    [[nodiscard]] const std::vector<EulerAngles *> &get_normalized_euler_angles() const {
        return normalized_euler_angles;
    }

    [[nodiscard]] const std::vector<EulerAngles *> &get_euler_trajectories() const {
        return angles_per_joint;
    }

    [[nodiscard]] const std::vector<Vec3D *> &get_positions_trajectories() const {
        return positions_per_joint;
    }

    [[nodiscard]] int size() const {
        return this->length;
    }

    static std::vector<std::pair<Quaternion_, Quaternion_> >
    max_rotations(const std::vector<Quaternion_ *> &trajectory) {
        std::vector<Quaternion_> max(JOINT_COUNT, Quaternion_(-std::numeric_limits<float>::infinity(),
                                                              -std::numeric_limits<float>::infinity(),
                                                              -std::numeric_limits<float>::infinity(),
                                                              -std::numeric_limits<float>::infinity()));
        std::vector<Quaternion_> min(JOINT_COUNT, Quaternion_(std::numeric_limits<float>::infinity(),
                                                              std::numeric_limits<float>::infinity(),
                                                              std::numeric_limits<float>::infinity(),
                                                              std::numeric_limits<float>::infinity()));
        for (const auto &quat: trajectory) {
            for (int joint = 0; joint < JOINT_COUNT; ++joint) {
                max[joint].w = std::max(max[joint].w, quat[joint].w);
                max[joint].x = std::max(max[joint].x, quat[joint].x);
                max[joint].y = std::max(max[joint].y, quat[joint].y);
                max[joint].z = std::max(max[joint].z, quat[joint].z);

                min[joint].w = std::min(min[joint].w, quat[joint].w);
                min[joint].x = std::min(min[joint].x, quat[joint].x);
                min[joint].y = std::min(min[joint].y, quat[joint].y);
                min[joint].z = std::min(min[joint].z, quat[joint].z);
            }
        }

        std::vector<std::pair<Quaternion_, Quaternion_> > range(JOINT_COUNT);
        for (int joint = 0; joint < JOINT_COUNT; ++joint) {
            range[joint] = {min[joint], max[joint]};
        }
        return range;
    }

    static std::vector<std::pair<EulerAngles, EulerAngles> >
    max_rotations(const std::vector<EulerAngles *> &trajectory) {
        std::vector<EulerAngles> max(JOINT_COUNT, EulerAngles(-std::numeric_limits<float>::infinity(),
                                                              -std::numeric_limits<float>::infinity(),
                                                              -std::numeric_limits<float>::infinity()));
        std::vector<EulerAngles> min(JOINT_COUNT, EulerAngles(std::numeric_limits<float>::infinity(),
                                                              std::numeric_limits<float>::infinity(),
                                                              std::numeric_limits<float>::infinity()));
        for (const auto &quat: trajectory) {
            for (int joint = 0; joint < JOINT_COUNT; ++joint) {
                max[joint].roll = std::max(max[joint].roll, quat[joint].roll);
                max[joint].pitch = std::max(max[joint].pitch, quat[joint].pitch);
                max[joint].yaw = std::max(max[joint].yaw, quat[joint].yaw);

                min[joint].roll = std::min(min[joint].roll, quat[joint].roll);
                min[joint].pitch = std::min(min[joint].pitch, quat[joint].pitch);
                min[joint].yaw = std::min(min[joint].yaw, quat[joint].yaw);
            }
        }

        std::vector<std::pair<EulerAngles, EulerAngles> > range(JOINT_COUNT);
        for (int joint = 0; joint < JOINT_COUNT; ++joint) {
            range[joint] = {min[joint], max[joint]};
        }
        return range;
    }
};

#endif
