#ifndef TRAJECTORY_H
#define TRAJECTORY_H

#include "util.h"
#include <vector>
#include <cassert>

class Trajectories {
private:
    int length;
    std::vector<Vec3D *> positions_per_joint;
    std::vector<Quaternion *> quaternions_per_joint;
    std::vector<Quaternion *> normalized_quaternions;
    std::vector<EulerAngles *> angles_per_joint;
    std::vector<Frame> frames;

public:
    explicit Trajectories(std::vector<Frame> &p_frames) : frames{p_frames},
                                                          length{static_cast<int>(p_frames.size())},
                                                          positions_per_joint{p_frames.size(), nullptr},
                                                          quaternions_per_joint{p_frames.size(), nullptr},
                                                          normalized_quaternions(p_frames.size(), nullptr),
                                                          angles_per_joint{p_frames.size(), nullptr} {
        for (int i = 0; i < length; i++) {
            positions_per_joint[i] = p_frames[i].joint_translations;
            quaternions_per_joint[i] = p_frames[i].joint_rotations;
            angles_per_joint[i] = FrameToEulerAngles(p_frames[i].joint_rotations);
        }
        auto min_max = max_rotations(quaternions_per_joint);
        for (int i = 0; i < length; i++) {
            auto quats = quaternions_per_joint[i];
            auto *quaternions = static_cast<Quaternion *>(malloc(JOINT_COUNT * sizeof(Quaternion)));
            for (int j = 0; j < JOINT_COUNT; ++j) {
                const float w = (quats[j].w - min_max[j].first.w) /
                                (min_max[j].second.w - min_max[j].first.w);
                const float x =
                        (quats[j].x - min_max[j].first.x) /
                        (min_max[j].second.x - min_max[j].first.x);
                const float y =
                        (quats[j].y - min_max[j].first.y) /
                        (min_max[j].second.y - min_max[j].first.y);
                const float z =
                        (quats[j].z - min_max[j].first.z) /
                        (min_max[j].second.z - min_max[j].first.z);
                Quaternion current = {w, x, y, z};
                current = current / norm(quats[j]);
                quaternions[j] = current;
            }
            normalized_quaternions[i] = quaternions;
        }
        assert(quaternions_per_joint.size() == angles_per_joint.size());
    }

    ~Trajectories() {
        for (const auto &vecs: positions_per_joint) free(vecs);
        for (const auto &quats: quaternions_per_joint) free(quats);
    }

    std::vector<Frame> getFrames() {
        return this->frames;
    }

    [[nodiscard]] const std::vector<Quaternion *> &get_quatTrajectories() const {
        return quaternions_per_joint;
    }

    [[nodiscard]] const std::vector<Quaternion *> &get_normalized_quaternions() const {
        return normalized_quaternions;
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

    static std::vector<std::pair<Quaternion, Quaternion> > max_rotations(const std::vector<Quaternion *> &trajectory) {
        std::vector<Quaternion> max(JOINT_COUNT, Quaternion(-std::numeric_limits<float>::infinity(),
                                                            -std::numeric_limits<float>::infinity(),
                                                            -std::numeric_limits<float>::infinity(),
                                                            -std::numeric_limits<float>::infinity()));
        std::vector<Quaternion> min(JOINT_COUNT, Quaternion(std::numeric_limits<float>::infinity(),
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

        std::vector<std::pair<Quaternion, Quaternion> > range(JOINT_COUNT);
        for (int joint = 0; joint < JOINT_COUNT; ++joint) {
            range[joint] = {min[joint], max[joint]};
        }
        return range;
    }
};

#endif
