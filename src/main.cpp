#include "cart_pole.hpp"
#define GL_SILENCE_DEPRECATION
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl2.h>

#include <chrono>
#include <iostream>
#include <stdexcept>

void render_cart_pole(const CartPoleState& state);

int main() {
    glfwSetErrorCallback([](int error, const char* description) {
        std::cerr << "GLFW error " << error << ": " << description << '\n';
    });
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    if (!glfwInit()) {
        throw std::runtime_error("Failed to initialize GLFW");
    }

    float main_scale
        = ImGui_ImplGlfw_GetContentScaleForMonitor(glfwGetPrimaryMonitor());
    GLFWwindow* window = glfwCreateWindow(
        static_cast<int>(1280 * main_scale), static_cast<int>(720 * main_scale),
        "Inverted Pendulum Lab", nullptr, nullptr);

    if (window == nullptr) {
        glfwTerminate();
        throw std::runtime_error("Failed to create GLFW window");
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();

    ImGui::StyleColorsDark();

    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL2_Init();

    // Application state
    float force = 0.0f;

    CartPole cart_pole({.cart_mass = 1.0,
                        .pole_mass = 0.1,
                        .pole_length = 0.5,
                        .gravity = 9.81,
                        .cart_damping = 0.0});
    cart_pole.reset({.x = 0.0, .x_dot = 0.0, .theta = 0.0, .theta_dot = 0.0});

    // Simulation
    static constexpr double sim_dt = 1e-3;
    double sim_accumulator = 0.0;
    auto prev_time = std::chrono::steady_clock::now();

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();

        const auto current_time = std::chrono::steady_clock::now();
        const double frame_time = std::min(
            std::chrono::duration<double>(current_time - prev_time).count(),
            0.1);
        // std::clog << "frame time: " << frame_time << '\n';
        prev_time = current_time;

        sim_accumulator += frame_time;
        while (sim_accumulator >= sim_dt) {
            cart_pole.step(force, sim_dt);
            sim_accumulator -= sim_dt;
        }

        ImGui_ImplOpenGL2_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        {
            ImGui::Begin("Simulation");

            ImGui::SliderFloat("Force", &force, -1.0f, 1.0f, "%.1f N");

            if (ImGui::Button("Reset")) {
                force = 0.0;
                cart_pole.reset(
                    {.x = 0.0, .x_dot = 0.0, .theta = 0.0, .theta_dot = 0.0});
            }

            ImGui::Separator();

            const auto& state = cart_pole.state();
            ImGui::Text("x       %8.3f m", state.x);
            ImGui::Text("x_dot   %8.3f m/s", state.x_dot);
            ImGui::Text("th      %8.3f rad", state.theta);
            ImGui::Text("th_dot  %8.3f rad/s", state.theta_dot);

            ImGui::End();
        }

        render_cart_pole(cart_pole.state());

        // Rendering
        ImGui::Render();

        int display_w = 0;
        int display_h = 0;
        glfwGetFramebufferSize(window, &display_w, &display_h);

        glViewport(0, 0, display_w, display_h);
        glClear(GL_COLOR_BUFFER_BIT);

        ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

        glfwMakeContextCurrent(window);
        glfwSwapBuffers(window);
    }

    // Cleanup
    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    return 0;
}

void render_cart_pole(const CartPoleState& state) {
    ImGui::Begin("Cart Pole");

    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 size = ImGui::GetContentRegionAvail();

    auto* draw_list = ImGui::GetWindowDrawList();

    static constexpr float pixel_per_meter = 150.0f;
    static constexpr float cart_width = 100.0f;
    static constexpr float cart_height = 50.0f;
    static constexpr float pole_length = 200.0f;
    static constexpr float pole_width = 6.0f;

    const float ground_y = origin.y + size.y * 0.7f;
    const float center_x = origin.x + size.x / 2.0f;

    const ImVec2 cart_pos{
        center_x + static_cast<float>(state.x) * pixel_per_meter,
        ground_y - cart_height / 2.0f};

    // Ground
    draw_list->AddLine(ImVec2{origin.x, ground_y},
                       ImVec2{origin.x + size.x, ground_y},
                       IM_COL32(150, 150, 150, 255), 2.0f);

    // Cart
    const ImVec2 cart_min{cart_pos.x - cart_width / 2.0f,
                          cart_pos.y - cart_height / 2.0f};
    const ImVec2 cart_max{cart_pos.x + cart_width / 2.0f,
                          cart_pos.y + cart_height / 2.0f};

    draw_list->AddRectFilled(cart_min, cart_max, IM_COL32(100, 160, 220, 255));

    // Pole
    const ImVec2 pole_pivot{cart_pos.x, cart_pos.y - cart_height / 2.0f};

    const float theta = static_cast<float>(state.theta);
    const ImVec2 pole_tip{pole_pivot.x - pole_length * std::sin(theta),
                          pole_pivot.y - pole_length * std::cos(theta)};

    draw_list->AddLine(pole_pivot, pole_tip, IM_COL32(230, 180, 80, 255),
                       pole_width);
    draw_list->AddCircleFilled(pole_pivot, 8.0f, IM_COL32(230, 230, 230, 255));
    draw_list->AddCircleFilled(pole_tip, 12.0f, IM_COL32(220, 80, 80, 255));

    ImGui::End();
}