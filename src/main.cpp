#include <cmath>
#include <cstdlib>
#include <utility>

#include "controller.hpp"
#include "utils.hpp"
#define GL_SILENCE_DEPRECATION
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl2.h>
#include <implot.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <functional>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <optional>
#include <stdexcept>

#include "cart_pole.hpp"
#include "signals_buffer.hpp"

static constexpr double sim_dt = 1e-3;
static constexpr double telemetry_dt = 1e-2;
static constexpr double telemetry_history_sec = 10.0;
static constexpr double swing_up_on_threshold = 45.0 * std::numbers::pi / 180.0;
static constexpr double swing_up_off_threshold
    = 20.0 * std::numbers::pi / 180.0;

struct SimState {
    double time{0.0};
    double accumulator{0.0};
    double telemetry_accumulator{0.0};
    bool is_running{true};
    std::chrono::steady_clock::time_point prev_time{};
};

struct TelemetryState {
    double accumulator{0.0};
    SignalsBuffer buffer;
};

struct ApplicationState {
    CartPole cart_pole;
    StateFeedbackController ctrl;
    EnergySwingUpController ctrl_swing_up;
    ControlResult ctrl_result;
    double force_command{0.0};
    double force_applied{0.0};

    bool enable_ctrl{true};
    float x_ref{0.0};
    float manual_force{0.0};
    float force_limit{5.0};
};

GLFWwindow* setup_glfw();
void cleanup_glfw(GLFWwindow* window);
void setup_imgui(GLFWwindow* window);
void cleanup_imgui();

bool sim_step(
    SimState& sim, ApplicationState& app,
    std::optional<
        std::function<void(const ApplicationState&, const SimState&, double)>>
        callback
    = std::nullopt);
ControlResult ctrl_compute_force(const ApplicationState& app);
void render_cart_pole(const CartPoleState& state);
void render_controls(ApplicationState& app, SimState& sim);
void render_plots(SimState& sim, const SignalsBuffer& telemetry_buffer);
void render_overview_plots(SimState& sim,
                           const SignalsBuffer& telemetry_buffer);
void render_cart_pos_plot(SimState& sim, const SignalsBuffer& telemetry_buffer);
void render_pole_angle_plot(SimState& sim,
                            const SignalsBuffer& telemetry_buffer);
void render_force_plot(SimState& sim, const SignalsBuffer& telemetry_buffer);

void render_energy_plot(SimState& sim, const SignalsBuffer& telemetry_buffer);
void render_cart_acc_target_plot(SimState& sim,
                                 const SignalsBuffer& telemetry_buffer);
void render_swing_up_plots(SimState& sim,
                           const SignalsBuffer& telemetry_buffer);
void capture_signals(SignalsBuffer& telemetry_buffer,
                     const ApplicationState& app, const SimState& sim);
int telemetry_buffer_size();

int main() {
    GLFWwindow* window = setup_glfw();

    // Setup Dear ImGui context
    setup_imgui(window);

    // Application state
    CartPoleParams cart_pole_params = {.cart_mass = 1.0,
                                       .pole_mass = 0.1,
                                       .pole_length = 0.5,
                                       .gravity = 9.81,
                                       .cart_damping = 0.0};

    StateFeedbackControllerGains ctrl_gains_lqr = {.x = -3.16227766,
                                                   .x_dot = -4.32586379,
                                                   .theta = 38.2657359,
                                                   .theta_dot = 8.32203874};
    EnergySwingUpControllerParams ctrl_swing_up_params = {.cart_mass = 1.0,
                                                          .pole_mass = 0.1,
                                                          .pole_length = 0.5,
                                                          .gravity = 9.81,
                                                          .cart_damping = 0.0,
                                                          .k_e = 3.0,
                                                          .k_p = 1.0};
    ApplicationState app{.cart_pole = CartPole{cart_pole_params},
                         .ctrl{ctrl_gains_lqr},
                         .ctrl_swing_up{ctrl_swing_up_params},
                         .manual_force = 0.0,
                         .enable_ctrl = true};

    app.cart_pole.reset({.x = 0.0,
                         .x_dot = 0.0,
                         .theta = -std::numbers::pi,
                         .theta_dot = 0.01});

    // Simulation
    SimState sim{.time = 0.0,
                 .accumulator = 0.0,
                 .prev_time = std::chrono::steady_clock::now()};

    // Telemetry
    TelemetryState telemetry{.accumulator = 0.0,
                             .buffer{telemetry_buffer_size()}};
    auto on_simulation_step = [&telemetry](const ApplicationState& app,
                                           const SimState& sim, double dt) {
        telemetry.accumulator += dt;

        while (telemetry.accumulator >= telemetry_dt) {
            capture_signals(telemetry.buffer, app, sim);
            telemetry.accumulator -= telemetry_dt;
        }
    };
    capture_signals(telemetry.buffer, app, sim);

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();

        sim_step(sim, app, on_simulation_step);

        ImGui_ImplOpenGL2_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // Rendering
        render_cart_pole(app.cart_pole.state());
        render_controls(app, sim);
        render_plots(sim, telemetry.buffer);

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
    cleanup_imgui();
    cleanup_glfw(window);

    return 0;
}

GLFWwindow* setup_glfw() {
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

    return window;
}

void cleanup_glfw(GLFWwindow* window) {
    glfwDestroyWindow(window);
    glfwTerminate();
}

void setup_imgui(GLFWwindow* window) {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();

    ImGui::StyleColorsDark();

    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL2_Init();
}

void cleanup_imgui() {
    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
}

bool sim_step(
    SimState& sim, ApplicationState& app,
    std::optional<
        std::function<void(const ApplicationState&, const SimState&, double)>>
        callback) {
    const auto current_time = std::chrono::steady_clock::now();
    const double frame_time = std::min(
        std::chrono::duration<double>(current_time - sim.prev_time).count(),
        0.1);

    sim.prev_time = current_time;

    if (sim.is_running) {
        sim.accumulator += frame_time;
        while (sim.accumulator >= sim_dt) {
            sim.time += sim_dt;

            app.force_command = app.manual_force;
            if (app.enable_ctrl) {
                app.ctrl_result = ctrl_compute_force(app);
                app.force_command = app.ctrl_result.force;
            }
            app.force_applied = std::clamp(
                app.force_command, -static_cast<double>(app.force_limit),
                static_cast<double>(app.force_limit));
            app.cart_pole.step(app.force_applied, sim_dt);
            sim.accumulator -= sim_dt;

            if (callback.has_value()) {
                callback.value()(app, sim, sim_dt);
            }
        }
        return true;
    }
    return false;
}

ControlResult ctrl_compute_force(const ApplicationState& app) {
    static ControllerMode mode{ControllerMode::SwingUp};
    const auto& state = app.cart_pole.state();
    double theta = wrap_to_pi(state.theta);

    if (mode == ControllerMode::SwingUp
        && std::abs(theta) < swing_up_off_threshold) {
        mode = ControllerMode::Stabilize;
    } else if (mode == ControllerMode::Stabilize
               && std::abs(theta) >= swing_up_on_threshold) {
        mode = ControllerMode::SwingUp;
    }

    if (mode == ControllerMode::Stabilize) {
        double force = app.ctrl.compute_force(state, app.x_ref);
        return {.mode = mode, .force = force};
    } else if (mode == ControllerMode::SwingUp) {
        const EnergySwingUpControllerResult res
            = app.ctrl_swing_up.compute(state, app.x_ref);
        return {.mode = mode,
                .force = res.force,
                .energy = res.energy,
                .energy_target = res.energy_target,
                .cart_acc_target = res.cart_acc_target};
    }
    return {.mode = ControllerMode::Stabilize, .force = 0.0};
}

void render_controls(ApplicationState& app, SimState& sim) {
    if (ImGui::Begin("Simulation")) {
        ImGui::SliderFloat("Cart Pos Ref", &app.x_ref, -5.0f, 5.0f, "%.1f m");

        ImGui::SliderFloat("Force Limit", &app.force_limit, 0.0f, 20.0f,
                           "%.0f N");

        ImGui::BeginDisabled(app.enable_ctrl);
        ImGui::SliderFloat("Force", &app.manual_force, -1.0f, 1.0f, "%.1f N");
        ImGui::EndDisabled();

        if (ImGui::Button(sim.is_running ? "Pause###PlayPauseBtn"
                                         : "Play###PlayPauseBtn")) {
            sim.is_running = !sim.is_running;
        }
        ImGui::SameLine();
        if (ImGui::Button("Reset")) {
            app.manual_force = 0.0;
            app.x_ref = 0.0;
            app.cart_pole.reset({.x = 0.0,
                                 .x_dot = 0.0,
                                 .theta = -std::numbers::pi,
                                 .theta_dot = 0.01});
        }

        if (ImGui::Button(app.enable_ctrl ? "Disable Controller###EnblCtrl"
                                          : "Enable Controller###EnblCtrl")) {
            app.enable_ctrl = !app.enable_ctrl;
        }
        ImGui::SameLine();

        if (ImGui::Button("Disturb")) {
            auto state = app.cart_pole.state();
            state.theta_dot += -0.01;
            app.cart_pole.reset(state);
        }

        ImGui::Separator();

        const auto& state = app.cart_pole.state();
        ImGui::Text("x       %8.3f m", state.x);
        ImGui::Text("x_dot   %8.3f m/s", state.x_dot);
        ImGui::Text("th      %8.3f rad", state.theta);
        ImGui::Text("th_dot  %8.3f rad/s", state.theta_dot);

        ImGui::Separator();
        ImGui::Text("FPS: %.1f", ImGui::GetIO().Framerate);
    }
    ImGui::End();
}

void render_cart_pole(const CartPoleState& state) {
    const ImGuiViewport* main_viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(main_viewport->WorkPos);
    ImGui::SetNextWindowSize(main_viewport->WorkSize);
    const auto win_flags = ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize
                           | ImGuiWindowFlags_NoBringToFrontOnFocus
                           | ImGuiWindowFlags_NoTitleBar;
    ImGui::Begin("Cart Pole", nullptr, win_flags);

    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 size = ImGui::GetContentRegionAvail();

    auto* draw_list = ImGui::GetWindowDrawList();

    static constexpr float pixel_per_meter = 150.0f;
    static constexpr float cart_width = 100.0f;
    static constexpr float cart_height = 50.0f;
    static constexpr float pole_length = 200.0f;
    static constexpr float pole_width = 6.0f;

    const float ground_y = origin.y + size.y * 0.8f;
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

void render_plots(SimState& sim, const SignalsBuffer& telemetry_buffer) {
    if (ImGui::Begin("Plots")) {
        if (ImGui::BeginTabBar("PlotTabs", ImGuiTabBarFlags_None)) {
            if (ImGui::BeginTabItem("Overview")) {
                render_overview_plots(sim, telemetry_buffer);
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Swing Up")) {
                render_swing_up_plots(sim, telemetry_buffer);
                ImGui::EndTabItem();
            }

            ImGui::EndTabBar();
        }
    }

    ImGui::End();
}

void render_overview_plots(SimState& sim,
                           const SignalsBuffer& telemetry_buffer) {
    static constexpr ImPlotSubplotFlags subplot_flags
        = ImPlotSubplotFlags_NoTitle | ImPlotSubplotFlags_NoResize
          | ImPlotSubplotFlags_LinkAllX;
    if (ImPlot::BeginSubplots("", 3, 1,
                              ImVec2{-1, ImGui::GetTextLineHeight() * 40},
                              subplot_flags)) {
        render_cart_pos_plot(sim, telemetry_buffer);
        render_pole_angle_plot(sim, telemetry_buffer);
        render_force_plot(sim, telemetry_buffer);
        ImPlot::EndSubplots();
    }
}

void render_cart_pos_plot(SimState& sim,
                          const SignalsBuffer& telemetry_buffer) {
    static constexpr float history = static_cast<float>(telemetry_history_sec);
    const auto& telemetry_data = telemetry_buffer.get_data_ref();

    if (ImPlot::BeginPlot("Cart Position")) {
        ImPlot::SetupAxes(nullptr, "[m]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -5.0f, 5.0f);
        ImPlotSpec spec;
        spec.Offset = telemetry_buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        ImPlot::PlotLine("x_ref", &telemetry_data[0].t,
                         &telemetry_data[0].x_ref, telemetry_buffer.size(),
                         spec);
        ImPlot::PlotLine("x", &telemetry_data[0].t, &telemetry_data[0].x,
                         telemetry_buffer.size(), spec);
        ImPlot::EndPlot();
    }
}

void render_pole_angle_plot(SimState& sim,
                            const SignalsBuffer& telemetry_buffer) {
    static constexpr float history = static_cast<float>(telemetry_history_sec);
    const auto& telemetry_data = telemetry_buffer.get_data_ref();

    if (ImPlot::BeginPlot("Pole Angle")) {
        ImPlot::SetupAxes(nullptr, "[rad]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -3.2f, 3.2f);
        ImPlotSpec spec;
        spec.Offset = telemetry_buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        ImPlot::PlotLine("th", &telemetry_data[0].t, &telemetry_data[0].theta,
                         telemetry_buffer.size(), spec);
        ImPlot::EndPlot();
    }
}

void render_force_plot(SimState& sim, const SignalsBuffer& telemetry_buffer) {
    static constexpr float history = static_cast<float>(telemetry_history_sec);
    const auto& telemetry_data = telemetry_buffer.get_data_ref();

    if (ImPlot::BeginPlot("Force")) {
        ImPlot::SetupAxes("time [sec]", "[N]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -21.0f, 21.0f);

        ImPlotSpec spec;
        spec.Offset = telemetry_buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        spec.FillAlpha = 0.40f;
        ImPlot::PlotShaded(
            "limits", &telemetry_data[0].t, &telemetry_data[0].force_limit_min,
            &telemetry_data[0].force_limit_max, telemetry_buffer.size(), spec);

        spec.FillAlpha = 1.0f;
        ImPlot::PlotLine("limits", &telemetry_data[0].t,
                         &telemetry_data[0].force_limit_min,
                         telemetry_buffer.size(), spec);
        ImPlot::PlotLine("limits", &telemetry_data[0].t,
                         &telemetry_data[0].force_limit_max,
                         telemetry_buffer.size(), spec);

        ImPlot::PlotLine("actuated", &telemetry_data[0].t,
                         &telemetry_data[0].force_applied,
                         telemetry_buffer.size(), spec);
        ImPlot::PlotLine("command", &telemetry_data[0].t,
                         &telemetry_data[0].force_command,
                         telemetry_buffer.size(), spec);

        ImPlot::EndPlot();
    }
}

void render_energy_plot(SimState& sim, const SignalsBuffer& telemetry_buffer) {
    static constexpr float history = static_cast<float>(telemetry_history_sec);
    const auto& telemetry_data = telemetry_buffer.get_data_ref();
    if (ImPlot::BeginPlot("Energy")) {
        ImPlot::SetupAxes(nullptr, "[J]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -0.8f, 0.8f);
        ImPlotSpec spec;
        spec.Offset = telemetry_buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        ImPlot::PlotLine("energy target", &telemetry_data[0].t,
                         &telemetry_data[0].energy_target,
                         telemetry_buffer.size(), spec);
        ImPlot::PlotLine("energy", &telemetry_data[0].t,
                         &telemetry_data[0].energy, telemetry_buffer.size(),
                         spec);
        ImPlot::EndPlot();
    }
}

void render_cart_acc_target_plot(SimState& sim,
                                 const SignalsBuffer& telemetry_buffer) {
    static constexpr float history = static_cast<float>(telemetry_history_sec);
    const auto& telemetry_data = telemetry_buffer.get_data_ref();
    if (ImPlot::BeginPlot("Cart Target Acceleration")) {
        ImPlot::SetupAxes(nullptr, "[m/s^2]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -11.0f, 11.0f);
        ImPlotSpec spec;
        spec.Offset = telemetry_buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        ImPlot::PlotLine("target acc", &telemetry_data[0].t,
                         &telemetry_data[0].cart_acc_target,
                         telemetry_buffer.size(), spec);
        ImPlot::EndPlot();
    }
}
void render_swing_up_plots(SimState& sim,
                           const SignalsBuffer& telemetry_buffer) {
    static constexpr ImPlotSubplotFlags subplot_flags
        = ImPlotSubplotFlags_NoTitle | ImPlotSubplotFlags_NoResize
          | ImPlotSubplotFlags_LinkAllX;
    if (ImPlot::BeginSubplots("", 2, 1,
                              ImVec2{-1, ImGui::GetTextLineHeight() * 40},
                              subplot_flags)) {
        render_energy_plot(sim, telemetry_buffer);
        render_cart_acc_target_plot(sim, telemetry_buffer);

        ImPlot::EndSubplots();
    }
}

void capture_signals(SignalsBuffer& telemetry_buffer,
                     const ApplicationState& app, const SimState& sim) {
    telemetry_buffer.add_result(
        {.t = static_cast<float>(sim.time),
         .x = static_cast<float>(app.cart_pole.state().x),
         .x_dot = static_cast<float>(app.cart_pole.state().x_dot),
         .theta = static_cast<float>(wrap_to_pi(app.cart_pole.state().theta)),
         .theta_dot = static_cast<float>(app.cart_pole.state().theta_dot),
         .x_ref = static_cast<float>(app.x_ref),
         .force_command = static_cast<float>(app.force_command),
         .force_applied = static_cast<float>(app.force_applied),
         .force_limit_min = static_cast<float>(-app.force_limit),
         .force_limit_max = static_cast<float>(app.force_limit),
         .energy = static_cast<float>(app.ctrl_result.energy.value_or(0.0)),
         .energy_target
         = static_cast<float>(app.ctrl_result.energy_target.value_or(0.0)),
         .cart_acc_target
         = static_cast<float>(app.ctrl_result.cart_acc_target.value_or(0.0))});
}

int telemetry_buffer_size() {
    int buffer_size
        = static_cast<int>(std::ceil(telemetry_history_sec / telemetry_dt));
    return buffer_size;
}