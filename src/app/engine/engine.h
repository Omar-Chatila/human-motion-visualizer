#pragma once

#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include <iostream>
#include <vector>
#include <tuple>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <thread>
#include <imgui/imgui.h>
#include <imgui/imgui_impl_glfw.h>
#include <imgui/imgui_impl_opengl3.h>
#include "data/data.h"
#include "enums.h"
#include "motion_file_processor.h"
#include "shader_.h"
#include "sphere.h"
#include "line.h"
#include "imgui_layers.h"
#include "layer.h"
#include "layers.h"
#include "../../imgui/layer_data.h"

inline void framebuffer_size_callback(GLFWwindow *window, int width, int height) {
    glViewport(0, 0, width, height);
}

class Renderer {
private:
    const char *vertexShaderPath = "../src/shader/vertex_shader.glsl";
    const char *fragmentShaderPath = "../src/shader/fragment_shader.glsl";
    const char *background_vertex_shader_path = "../src/shader/background_vertex_shader.glsl";
    const char *background_fragment_shader_path = "../src/shader/background_fragment_shader.glsl";
    const char *floor_vertex_shader_path = "../src/shader/floorVertexShader.glsl";
    const char *floor_fragment_shader_path = "../src/shader/floorFragmentShader.glsl";

    Data *data;

    std::vector<glm::vec3> ref_spherePositions;
    std::vector<glm::vec3> input_spherePositions;
    GLFWwindow *window;
    GLuint fbo1, fboTexture1, rbo1;
    GLuint fbo2, fboTexture2, rbo2;

    void update_SpherePos_noAlign(const Frame &ref_frame, const Frame &inp_frame);

    void update_SpherePos_Aligned(const std::vector<Frame> &input_frames, const std::vector<Frame> &ref_frames,
                                  int mapping);

    GLFWwindow *init_window();

    static ImGuiIO &init_imgui(GLFWwindow *p_window);

    void
    update_SpherePos_Aligned(const std::vector<Frame> &input_frames, const std::vector<Frame> &ref_frames, int in,
                             int ref);

    void init_fbo();

    void
    draw_scene(const std::vector<glm::vec3> &spherePositions, Sphere &sphere, Shader_ &sphereShader,
               bool ref);

public:
    Renderer(Data *p_data);

    ~Renderer();

    int display();
};
