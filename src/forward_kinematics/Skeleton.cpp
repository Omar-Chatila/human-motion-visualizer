//=============================================================================
//
//   Exercise code for the lecture
//   "Computer Animation"
//   by Prof. Dr. Mario Botsch, TU Dortmund
//
//   Copyright (C)  Computer Graphics Group, TU Dortmund.
//
//=============================================================================

//== INCLUDES =================================================================

#include "Skeleton.h"
#include <float.h>
#include <filesystem>

#include "BIM_file.h"

//== IMPLEMENTATION ===========================================================

Skeleton::Skeleton()
    : selected_joint_(-1), vertex_array_(0), vertex_buffer_(0), color_buffer_(0) {
    // init shaders
}

//-----------------------------------------------------------------------------

Skeleton::~Skeleton() {
    if (vertex_buffer_)
        glDeleteBuffers(1, &vertex_buffer_);
    if (color_buffer_)
        glDeleteBuffers(1, &color_buffer_);
    if (vertex_array_)
        glDeleteVertexArrays(1, &vertex_array_);

    // delete joints
    for (auto j: joints_)
        delete j;
}

//-----------------------------------------------------------------------------

void Skeleton::init() {
    bim::BIM_file file;
    std::filesystem::path currentPath = std::filesystem::current_path();
    std::filesystem::path filePath = currentPath / "../src/forward_kinematics/mario.bim";

    if (!file.read(filePath.string().c_str())) {
        std::cerr << "Failed to load animation file." << std::endl;
        return;
    }

    // clear existing data first
    root_ = nullptr;
    joints_.clear();

    // read skeleton
    mat4 lcl_transform;
    Joint_ *joint;

    // get all joints
    for (size_t i = 0; i < file.skeleton_.joints_.size(); ++i) {
        if (file.skeleton_.transforms_[i].size() == 16) {
            memcpy(lcl_transform.data(), &file.skeleton_.transforms_[i][0],
                   sizeof(mat4));
        } else {
            lcl_transform = mat4::identity();
            std::cerr << "bim_skeleton_to_skeleton(): Transform has wrong size"
                    << std::endl;
        }

        joint = new Joint_(file.skeleton_.joints_[i].c_str(), lcl_transform);

        joints_.push_back(joint);
    }

    // get parents and construct hierarchy
    for (size_t i = 0; i < file.skeleton_.joints_.size(); ++i) {
        joint = joints_[i];
        joint->parent_ = get_joint(file.skeleton_.parents_[i].c_str());
        if (joint->parent_ != NULL) {
            joint->parent_->children_.push_back(joint);
        } else {
            root_ = joint;
        }
    }
    root_->initialize_kinematics();
    update();
}

//-----------------------------------------------------------------------------

void Skeleton::forward_kinematics() {
    if (root_ == NULL)
        return;

    // trigger recursive traversal of joint hierarchy
    root_->forward_kinematics();
}

//-----------------------------------------------------------------------------

Joint_ *Skeleton::get_joint(int idx) const {
    assert(idx < joints_.size());
    return joints_[idx];
}

//-----------------------------------------------------------------------------

Joint_ *Skeleton::get_joint(const char *joint_name) const {
    for (auto joint: joints_) {
        if (joint->name_ == joint_name) {
            return joint;
        }
    }
    return nullptr;
}

//-----------------------------------------------------------------------------

int Skeleton::get_joint_idx(const char *joint_name) const {
    size_t i;
    Joint_ *j;
    for (i = 0; i < joints_.size(); ++i) {
        j = joints_[i];
        if (j->name_ == joint_name) {
            return (int) i;
        }
    }
    return -1;
}

//-----------------------------------------------------------------------------

void Skeleton::select_joint(int j) {
    selected_joint_ = j;

    if (selected_joint_ < 0)
        selected_joint_ = joints_.size() - 1;
    else if (selected_joint_ >= joints_.size())
        selected_joint_ = 0;
}

//-----------------------------------------------------------------------------

void Skeleton::rotate_joint(unsigned int joint_idx, vec3 axis, float angle) {
    if (joint_idx < joints_.size()) {
        Joint_ *joint = joints_[joint_idx];
        joint->local_ = joint->local_ * rotation_matrix(axis, angle);
        update();
    }
}

//-----------------------------------------------------------------------------

int Skeleton::pick_joint(const vec2 &coord2d, const mat4 &mvp) {
    float closest_dist = FLT_MAX;

    int joint;
    for (size_t i = 0; i < joints_.size(); ++i) {
        const vec3 p = joints_[i]->get_global_translation();
        vec4 ndc = mvp * vec4(p, 1.0f);
        ndc /= ndc[3];

        const float d = distance(vec2(ndc[0], ndc[1]), coord2d);
        if (d < closest_dist) {
            closest_dist = d;
            joint = (int) i;
        }
    }

    return joint;
}

//-----------------------------------------------------------------------------

void Skeleton::reset() {
    // reset local transformations
    for (Joint_ *joint: joints_) {
        joint->local_ = joint->local_initial_;
        joint->is_effector_ = false;
        selected_joint_ = 0;
    }

    // perform forward kinematics
    update();
}

//-----------------------------------------------------------------------------

void Skeleton::reset_locals() {
    // reset local transformations
    for (Joint_ *joint: joints_) {
        joint->local_ = joint->local_initial_;
    }

    // perform forward kinematics
    update();
}
