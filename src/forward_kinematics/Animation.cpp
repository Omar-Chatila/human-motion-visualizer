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

#include "Animation.h"
#include "Skeleton.h"
#include <fstream>
#include <sstream>

//== IMPLEMENTATION ===========================================================

// helper function
void tokenize(const std::string &str, const char delim,
              std::vector<std::string> &inout_tokens) {
    std::string token("");
    unsigned int i;
    for (i = 0; i < str.size(); ++i) {
        if (str[i] == delim) {
            inout_tokens.push_back(token);
            token.clear();
        } else {
            token += str[i];
        }
    }
    if (!token.empty())
        inout_tokens.push_back(token);
}

//-----------------------------------------------------------------------------

Animation::Animation(Skeleton &s) : skeleton_(s), posture_idx_(0) {
}

//-----------------------------------------------------------------------------

bool Animation::load(const char *filename) {
    joint_indices.clear();
    joint_names.clear();
    postures.clear();
    posture_idx_ = 0;

    std::ifstream ifs;
    std::string line, jname;
    size_t j;

    std::stringstream ss;
    std::vector<std::string> tokens;

    ifs.open(filename);

    if (!ifs)
        return false;

    while (true) {
        std::getline(ifs, line);
        if (line[0] != '#' || !ifs)
            break;
    }

    ss.clear();
    ss.str(line);

    while (true) {
        ss >> jname;
        if (!ss)
            break;
        joint_names.push_back(jname);
    }

    vec3 initial_root_translation(0);
    bool first = true;
    while (true) {
        std::getline(ifs, line);
        if (!ifs)
            break;

        postures.push_back(Posture());
        Posture &p = postures.back();
        p.local_transform.reserve(joint_names.size());

        tokens.clear();
        tokenize(line, ',', tokens);

        const std::string &t = tokens[1];
        ss.clear();
        ss.str(t);
        ss >> p.root_translation[0] >> p.root_translation[1] >>
                p.root_translation[2];

        // set translation of initial frame to zero
        if (first) {
            initial_root_translation = p.root_translation;
            p.root_translation = vec3(0, 0, 0);
            first = false;
        } else
            p.root_translation -= initial_root_translation;

        const size_t end = 2 + joint_names.size();
        vec4 q;
        for (j = 2; j < end; ++j) {
            const std::string &t = tokens[j];
            ss.clear();
            ss.str(t);
            ss >> q[3] >> q[0] >> q[1] >> q[2];
            p.local_transform.push_back(rotation_matrix(q));
        }
    }

    ifs.close();

    // match joints from animation file to joints of this skeleton

    joint_indices.clear();
    joint_indices.reserve(joint_names.size());

    for (size_t i = 0; i < joint_names.size(); ++i) {
        const std::string &s = joint_names[i];
        joint_indices.push_back(skeleton_.get_joint_idx(s.c_str()));
        if (joint_indices.back() == -1) {
            break;
        }
    }

    if (joint_names.size() != joint_indices.size()) {
        std::cerr << "Error: Could not match joints of animation to joints of "
                "loaded skeleton."
                << std::endl;
        return false;
    }

    return true;
}

//-----------------------------------------------------------------------------

void Animation::step(unsigned int s) {
    if (postures.empty())
        return;

    // select next frame
    posture_idx_ += s;
    if (posture_idx_ >= (unsigned int) postures.size()) {
        posture_idx_ = 0;
    }

    // update local joint transformations
    update_posture();

    // trigger forward kinematics (and skinning)
    skeleton_.update();
    /*
    auto trans = skeleton_.get_joint("HumanoidRoot")->get_global_translation();
    std::cout << trans[0] << ", " << trans[1] << ", " << trans[2] << std::endl;
    */
}

//-----------------------------------------------------------------------------

void Animation::update_posture() {
    // get current frame's posture
    const Posture &p = postures[posture_idx_];
    if (p.local_transform.empty())
        return;

    mat4 t1 = mat4::identity();
    for (size_t i = 0; i < joint_indices.size(); ++i) {
        Joint_ *joint = skeleton_.get_joint(joint_indices[i]);

        // add our retargeting
        for (int m = 0; m < 3; ++m) {
            for (int n = 0; n < 3; ++n) {
                t1(m, n) = joint->local_initial_(n, m);
            }
        }

        mat4 plocal = p.local_transform[i];
        if (joint->is_root()) {
            plocal(0, 3) = p.root_translation[0];
            plocal(1, 3) = p.root_translation[1];
            plocal(2, 3) = p.root_translation[2];
        }
        joint->local_ = joint->local_initial_ * t1 * plocal;
    }
}

//=============================================================================
