#define GL_SILENCE_DEPRECATION

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl2.h>
#include <implot.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <tl/expected.hpp>
#include <utility>

#include "cart_pole.hpp"
#include "config.hpp"
#include "controller.hpp"
#include "observer.hpp"
#include "signals_buffer.hpp"
#include "statistics.hpp"
#include "utils.hpp"

struct SimState {
    const double sim_dt;
    double time{0.0};
    double accumulator{0.0};
    bool is_running{true};
    std::chrono::steady_clock::time_point prev_time{};
};

struct TelemetryState {
    const double dt;
    const double history;
    double accumulator{0.0};
    SignalsBuffer buffer;
};

struct ApplicationState {
    const CartPoleState cart_initial_state;
    const CartPoleEKFInitialState ekf_initial_state;
    CartPole cart_pole;
    CartPoleSensor sensor;
    CartPoleMeasurement measurement;
    CartPoleController ctrl;
    ControlResult ctrl_result;
    CartPoleEKF ekf;
    double force_command{0.0};
    double force_applied{0.0};

    bool enable_ctrl{true};
    float x_ref{0.0};
    float manual_force{0.0};
    double force_limit{5.0};
};

struct Statistics {
    struct {
        RMSEStatistic x_rmse;
        RMSEStatistic x_dot_rmse;
        RMSEStatistic theta_rmse;
        RMSEStatistic theta_dot_rmse;
    } ekf;
};

enum class AppErrorType { SimulationError, GLFWError };

struct AppError {
    AppErrorType category;
    std::string reason;
};

tl::expected<GLFWwindow*, AppError> setup_glfw();
void cleanup_glfw(GLFWwindow* window);
void setup_imgui(GLFWwindow* window);
void cleanup_imgui();

[[nodiscard]] tl::expected<bool, AppError> sim_step(
    SimState& sim, ApplicationState& app, Statistics& statistics,
    std::optional<
        std::function<void(const ApplicationState&, const SimState&, double)>>
        callback
    = std::nullopt);
void reset_state(ApplicationState& app);
void reset_statistics(Statistics& statistics);
void render_cart_pole(const CartPoleState& state);
void render_controls(ApplicationState& app, SimState& sim,
                     Statistics& statistics);
void render_plots(const SimState& sim, const TelemetryState& telemetry);
void render_overview_plots(const SimState& sim,
                           const TelemetryState& telemetry);
void render_cart_pos_plot(const SimState& sim, const TelemetryState& telemetry);
void render_pole_angle_plot(const SimState& sim,
                            const TelemetryState& telemetry);
void render_force_plot(const SimState& sim, const TelemetryState& telemetry);

void render_energy_plot(const SimState& sim, const TelemetryState& telemetry);
void render_cart_acc_target_plot(const SimState& sim,
                                 const TelemetryState& telemetry);
void render_swing_up_plots(const SimState& sim,
                           const TelemetryState& telemetry);
void render_position_meas_plot(const SimState& sim,
                               const TelemetryState& telemetry);
void render_angle_meas_plot(const SimState& sim,
                            const TelemetryState& telemetry);
void render_measurement_plots(const SimState& sim,
                              const TelemetryState& telemetry);
void render_position_obs_plot(const SimState& sim,
                              const TelemetryState& telemetry);
void render_angle_obs_plot(const SimState& sim,
                           const TelemetryState& telemetry);
void render_angular_velocity_obs_plot(const SimState& sim,
                                      const TelemetryState& telemetry);
void render_velocity_obs_plot(const SimState& sim,
                              const TelemetryState& telemetry);
void render_observer_plots(const SimState& sim,
                           const TelemetryState& telemetry);

void capture_signals(SignalsBuffer& telemetry_buffer,
                     const ApplicationState& app, const SimState& sim);

const char* controller_mode_to_str(ControllerMode mode);
void update_statistics(const ApplicationState& app, Statistics& statistics);

int main() {
    // Reading configuration
    const tl::expected<AppConfig, ConfigError> config
        = parse_config("config/default.toml");
    if (!config) {
        std::cerr << config.error() << '\n';
        return -1;
    }

    // Telemetry buffer
    const tl::expected<int, std::string> telemetry_buffer_size
        = get_telemetry_buffer_size(config->telemetry);
    if (!telemetry_buffer_size) {
        std::cerr << "invalid telemetry buffer size: "
                  << telemetry_buffer_size.error() << '\n';
        return -1;
    }
    tl::expected<SignalsBuffer, SignalsBufferError> telemetry_buffer
        = SignalsBuffer::create(*telemetry_buffer_size);
    if (!telemetry_buffer) {
        std::cerr << "error while creating telemetry buffer\n";
        return -1;
    }

    tl::expected<GLFWwindow*, AppError> window = setup_glfw();
    if (!window) {
        std::cerr << "GLFW Error: " << window.error().reason << '\n';
        return -1;
    }

    // Setup Dear ImGui context
    setup_imgui(*window);

    // Application stateß
    ApplicationState app{.cart_initial_state = config->plant_initial_state,
                         .ekf_initial_state = config->ekf_initial_state,
                         .cart_pole = CartPole{config->plant_params},
                         .sensor{config->sensor},
                         .ctrl{config->controller},
                         .ekf{config->ekf},
                         .force_limit = config->actuator.force_limit,
                         .manual_force = 0.0,
                         .enable_ctrl = true};
    reset_state(app);

    // Simulation
    SimState sim{.sim_dt = config->simulation.dt,
                 .time = 0.0,
                 .accumulator = 0.0,
                 .prev_time = std::chrono::steady_clock::now()};

    // Telemetry
    TelemetryState telemetry{.dt = config->telemetry.dt,
                             .history = config->telemetry.history,
                             .accumulator = 0.0,
                             .buffer = std::move(*telemetry_buffer)};
    auto on_simulation_step = [&telemetry](const ApplicationState& app,
                                           const SimState& sim, double dt) {
        telemetry.accumulator += dt;

        while (telemetry.accumulator >= telemetry.dt) {
            capture_signals(telemetry.buffer, app, sim);
            telemetry.accumulator -= telemetry.dt;
        }
    };
    capture_signals(telemetry.buffer, app, sim);

    // Statistics
    Statistics statistics;

    bool hasError = false;
    while (!glfwWindowShouldClose(*window)) {
        glfwPollEvents();

        const tl::expected<bool, AppError> sim_res
            = sim_step(sim, app, statistics, on_simulation_step);
        if (!sim_res) {
            std::cerr << "Unexpected simulation error: "
                      << sim_res.error().reason << '\n';
            hasError = true;
            break;
        }

        ImGui_ImplOpenGL2_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // Rendering
        render_cart_pole(app.cart_pole.state());
        render_controls(app, sim, statistics);
        render_plots(sim, telemetry);

        ImGui::Render();

        int display_w = 0;
        int display_h = 0;
        glfwGetFramebufferSize(*window, &display_w, &display_h);

        glViewport(0, 0, display_w, display_h);
        glClear(GL_COLOR_BUFFER_BIT);

        ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

        glfwMakeContextCurrent(*window);
        glfwSwapBuffers(*window);
    }

    // Cleanup
    cleanup_imgui();
    cleanup_glfw(*window);

    return hasError;
}

tl::expected<GLFWwindow*, AppError> setup_glfw() {
    if (!glfwInit()) {
        return tl::unexpected(AppError{.category = AppErrorType::GLFWError,
                                       .reason = "failed to initialize GLFW"});
    }

    glfwSetErrorCallback([](int error, const char* description) {
        std::cerr << "GLFW error " << error << ": " << description << '\n';
    });

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);

    GLFWmonitor* monitor = glfwGetPrimaryMonitor();
    if (monitor == nullptr) {
        glfwTerminate();
        return tl::unexpected(AppError{.category = AppErrorType::GLFWError,
                                       .reason = "no monitor found"});
    }

    float main_scale = ImGui_ImplGlfw_GetContentScaleForMonitor(monitor);
    GLFWwindow* window = glfwCreateWindow(
        static_cast<int>(1280 * main_scale), static_cast<int>(720 * main_scale),
        "Inverted Pendulum Lab", nullptr, nullptr);

    if (window == nullptr) {
        glfwTerminate();
        return tl::unexpected(
            AppError{.category = AppErrorType::GLFWError,
                     .reason = "failed to create GLFW window"});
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

tl::expected<bool, AppError> sim_step(
    SimState& sim, ApplicationState& app, Statistics& statistics,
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
        while (sim.accumulator >= sim.sim_dt) {
            app.measurement = app.sensor.measure(app.cart_pole.state());
            app.ekf.correct(app.measurement);
            app.ctrl_result
                = app.ctrl.compute(app.ekf.state(), app.x_ref, app.force_limit);
            app.force_command = app.ctrl_result.force;

            if (!app.enable_ctrl) {
                // the force_command override in manual mode is done
                // after the controller execution to ensure that the
                // signals displayed in the telemetry are updated
                app.force_command = app.manual_force;
            }

            if (!std::isfinite(app.force_command)) {
                return tl::unexpected{AppError{
                    .category = AppErrorType::SimulationError,
                    .reason = "not finite force at simulation time t = "
                              + std::to_string(sim.time)}};
            }

            app.force_limit = std::abs(
                app.force_limit);  // ensuring that force_limit is positive
                                   // before calling std::clamp
            app.force_applied = std::clamp(
                app.force_command, -static_cast<double>(app.force_limit),
                static_cast<double>(app.force_limit));

            if (callback.has_value()) {
                callback.value()(app, sim, sim.sim_dt);
            }

            update_statistics(app, statistics);

            app.cart_pole.step(app.force_applied, sim.sim_dt);
            app.ekf.predict(app.force_applied);

            sim.accumulator -= sim.sim_dt;
            sim.time += sim.sim_dt;
        }
        return true;
    }
    return false;
}

void reset_state(ApplicationState& app) {
    app.manual_force = 0.0;
    app.x_ref = 0.0;
    app.ctrl.reset();
    app.cart_pole.reset(app.cart_initial_state);
    app.ekf.reset(app.ekf_initial_state);
}

void reset_statistics(Statistics& statistics) {
    statistics.ekf.x_rmse.reset();
    statistics.ekf.x_dot_rmse.reset();
    statistics.ekf.theta_rmse.reset();
    statistics.ekf.theta_dot_rmse.reset();
}

void render_controls(ApplicationState& app, SimState& sim,
                     Statistics& statistics) {
    if (ImGui::Begin("Simulation")) {
        ImGui::SliderFloat("Cart Pos Ref", &app.x_ref, -5.0f, 5.0f, "%.1f m",
                           ImGuiSliderFlags_AlwaysClamp);

        static const double force_limit_min = 0.0;
        static const double force_limit_max = 20.0;
        ImGui::SliderScalar("Force Limit", ImGuiDataType_Double,
                            &app.force_limit, &force_limit_min,
                            &force_limit_max, "%.0f N",
                            ImGuiSliderFlags_AlwaysClamp);

        ImGui::BeginDisabled(app.enable_ctrl);
        ImGui::SliderFloat("Force", &app.manual_force, -1.0f, 1.0f, "%.1f N",
                           ImGuiSliderFlags_AlwaysClamp);
        ImGui::EndDisabled();

        if (ImGui::Button(sim.is_running ? "Pause###PlayPauseBtn"
                                         : "Play###PlayPauseBtn")) {
            sim.is_running = !sim.is_running;
        }
        ImGui::SameLine();
        if (ImGui::Button("Reset")) {
            reset_state(app);
            reset_statistics(statistics);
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
        ImGui::Text("state");
        ImGui::Text("x       %8.3f m", state.x);
        ImGui::Text("x_dot   %8.3f m/s", state.x_dot);
        ImGui::Text("th      %8.3f rad", state.theta);
        ImGui::Text("th_dot  %8.3f rad/s", state.theta_dot);

        ImGui::Separator();
        ImGui::Text("controller");
        ImGui::Text(
            "mode       %-s",
            std::string(controller_mode_to_str(app.ctrl.get_mode())).c_str());
        ImGui::Text("force   %8.3f N", app.force_applied);

        ImGui::Separator();
        ImGui::Text("observer");
        ImGui::Text("RMSE x      %8.3f m", statistics.ekf.x_rmse.get());
        ImGui::Text("RMSE x_dot  %8.3f m/s", statistics.ekf.x_dot_rmse.get());
        ImGui::Text("RMSE th     %8.3f rad", statistics.ekf.theta_rmse.get());
        ImGui::Text("RMSE th_dot %8.3f rad/s",
                    statistics.ekf.theta_dot_rmse.get());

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

void render_plots(const SimState& sim, const TelemetryState& telemetry) {
    if (ImGui::Begin("Plots")) {
        if (ImGui::BeginTabBar("PlotTabs", ImGuiTabBarFlags_None)) {
            if (ImGui::BeginTabItem("Overview")) {
                render_overview_plots(sim, telemetry);
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Swing Up")) {
                render_swing_up_plots(sim, telemetry);
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Measurement")) {
                render_measurement_plots(sim, telemetry);
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Observer")) {
                render_observer_plots(sim, telemetry);
                ImGui::EndTabItem();
            }

            ImGui::EndTabBar();
        }
    }

    ImGui::End();
}

void render_overview_plots(const SimState& sim,
                           const TelemetryState& telemetry) {
    static constexpr ImPlotSubplotFlags subplot_flags
        = ImPlotSubplotFlags_NoTitle | ImPlotSubplotFlags_NoResize
          | ImPlotSubplotFlags_LinkAllX;
    if (ImPlot::BeginSubplots("", 3, 1,
                              ImVec2{-1, ImGui::GetTextLineHeight() * 40},
                              subplot_flags)) {
        render_cart_pos_plot(sim, telemetry);
        render_pole_angle_plot(sim, telemetry);
        render_force_plot(sim, telemetry);
        ImPlot::EndSubplots();
    }
}

void render_cart_pos_plot(const SimState& sim,
                          const TelemetryState& telemetry) {
    const float history = static_cast<float>(telemetry.history);
    const auto& telemetry_data = telemetry.buffer.get_data_ref();

    if (ImPlot::BeginPlot("Cart Position")) {
        ImPlot::SetupAxes(nullptr, "[m]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -5.0f, 5.0f);
        ImPlotSpec spec;
        spec.Offset = telemetry.buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        ImPlot::PlotLine("x_ref", &telemetry_data[0].t,
                         &telemetry_data[0].x_ref, telemetry.buffer.size(),
                         spec);
        ImPlot::PlotLine("x", &telemetry_data[0].t, &telemetry_data[0].x,
                         telemetry.buffer.size(), spec);
        ImPlot::EndPlot();
    }
}

void render_pole_angle_plot(const SimState& sim,
                            const TelemetryState& telemetry) {
    const float history = static_cast<float>(telemetry.history);
    const auto& telemetry_data = telemetry.buffer.get_data_ref();

    if (ImPlot::BeginPlot("Pole Angle")) {
        ImPlot::SetupAxes(nullptr, "[rad]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -3.2f, 3.2f);
        ImPlotSpec spec;
        spec.Offset = telemetry.buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        ImPlot::PlotLine("th", &telemetry_data[0].t, &telemetry_data[0].theta,
                         telemetry.buffer.size(), spec);
        ImPlot::EndPlot();
    }
}

void render_force_plot(const SimState& sim, const TelemetryState& telemetry) {
    const float history = static_cast<float>(telemetry.history);
    const auto& telemetry_data = telemetry.buffer.get_data_ref();

    if (ImPlot::BeginPlot("Force")) {
        ImPlot::SetupAxes("time [sec]", "[N]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -21.0f, 21.0f);

        ImPlotSpec spec;
        spec.Offset = telemetry.buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        spec.FillAlpha = 0.40f;
        ImPlot::PlotShaded(
            "limits", &telemetry_data[0].t, &telemetry_data[0].force_limit_min,
            &telemetry_data[0].force_limit_max, telemetry.buffer.size(), spec);

        spec.FillAlpha = 1.0f;
        ImPlot::PlotLine("limits", &telemetry_data[0].t,
                         &telemetry_data[0].force_limit_min,
                         telemetry.buffer.size(), spec);
        ImPlot::PlotLine("limits", &telemetry_data[0].t,
                         &telemetry_data[0].force_limit_max,
                         telemetry.buffer.size(), spec);

        ImPlot::PlotLine("actuated", &telemetry_data[0].t,
                         &telemetry_data[0].force_applied,
                         telemetry.buffer.size(), spec);
        ImPlot::PlotLine("command", &telemetry_data[0].t,
                         &telemetry_data[0].force_command,
                         telemetry.buffer.size(), spec);

        ImPlot::EndPlot();
    }
}

void render_energy_plot(const SimState& sim, const TelemetryState& telemetry) {
    const float history = static_cast<float>(telemetry.history);
    const auto& telemetry_data = telemetry.buffer.get_data_ref();
    if (ImPlot::BeginPlot("Energy")) {
        ImPlot::SetupAxes(nullptr, "[J]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -0.8f, 0.8f);
        ImPlotSpec spec;
        spec.Offset = telemetry.buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        ImPlot::PlotLine("energy target", &telemetry_data[0].t,
                         &telemetry_data[0].energy_target,
                         telemetry.buffer.size(), spec);
        ImPlot::PlotLine("energy", &telemetry_data[0].t,
                         &telemetry_data[0].energy, telemetry.buffer.size(),
                         spec);
        ImPlot::EndPlot();
    }
}

void render_cart_acc_target_plot(const SimState& sim,
                                 const TelemetryState& telemetry) {
    const float history = static_cast<float>(telemetry.history);
    const auto& telemetry_data = telemetry.buffer.get_data_ref();
    if (ImPlot::BeginPlot("Cart Target Acceleration")) {
        ImPlot::SetupAxes(nullptr, "[m/s^2]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -11.0f, 11.0f);
        ImPlotSpec spec;
        spec.Offset = telemetry.buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        ImPlot::PlotLine("target acc", &telemetry_data[0].t,
                         &telemetry_data[0].cart_acc_target,
                         telemetry.buffer.size(), spec);
        ImPlot::EndPlot();
    }
}
void render_swing_up_plots(const SimState& sim,
                           const TelemetryState& telemetry) {
    static constexpr ImPlotSubplotFlags subplot_flags
        = ImPlotSubplotFlags_NoTitle | ImPlotSubplotFlags_NoResize
          | ImPlotSubplotFlags_LinkAllX;
    if (ImPlot::BeginSubplots("", 2, 1,
                              ImVec2{-1, ImGui::GetTextLineHeight() * 40},
                              subplot_flags)) {
        render_energy_plot(sim, telemetry);
        render_cart_acc_target_plot(sim, telemetry);

        ImPlot::EndSubplots();
    }
}

void render_position_meas_plot(const SimState& sim,
                               const TelemetryState& telemetry) {
    const float history = static_cast<float>(telemetry.history);
    const auto& telemetry_data = telemetry.buffer.get_data_ref();
    if (ImPlot::BeginPlot("Cart Position")) {
        ImPlot::SetupAxes(nullptr, "[m]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -0.8f, 0.8f);
        ImPlotSpec spec;
        spec.Offset = telemetry.buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        ImPlot::PlotLine("real", &telemetry_data[0].t, &telemetry_data[0].x,
                         telemetry.buffer.size(), spec);
        ImPlot::PlotLine("meas", &telemetry_data[0].t,
                         &telemetry_data[0].x_meas, telemetry.buffer.size(),
                         spec);
        ImPlot::EndPlot();
    }
}

void render_angle_meas_plot(const SimState& sim,
                            const TelemetryState& telemetry) {
    const float history = static_cast<float>(telemetry.history);
    const auto& telemetry_data = telemetry.buffer.get_data_ref();
    if (ImPlot::BeginPlot("Pole Angle")) {
        ImPlot::SetupAxes(nullptr, "[rad]");
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -0.8f, 0.8f);
        ImPlotSpec spec;
        spec.Offset = telemetry.buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        ImPlot::PlotLine("real", &telemetry_data[0].t, &telemetry_data[0].theta,
                         telemetry.buffer.size(), spec);
        ImPlot::PlotLine("meas", &telemetry_data[0].t,
                         &telemetry_data[0].theta_meas, telemetry.buffer.size(),
                         spec);
        ImPlot::EndPlot();
    }
}

void render_measurement_plots(const SimState& sim,
                              const TelemetryState& telemetry) {
    static constexpr ImPlotSubplotFlags subplot_flags
        = ImPlotSubplotFlags_NoTitle | ImPlotSubplotFlags_NoResize
          | ImPlotSubplotFlags_LinkAllX;
    if (ImPlot::BeginSubplots("", 2, 1,
                              ImVec2{-1, ImGui::GetTextLineHeight() * 40},
                              subplot_flags)) {
        render_position_meas_plot(sim, telemetry);

        render_angle_meas_plot(sim, telemetry);

        ImPlot::EndSubplots();
    }
}

void render_position_obs_plot(const SimState& sim,
                              const TelemetryState& telemetry) {
    const float history = static_cast<float>(telemetry.history);
    const auto& telemetry_data = telemetry.buffer.get_data_ref();
    if (ImPlot::BeginPlot("Cart Position")) {
        ImPlot::SetupAxes(nullptr, "[m]", ImPlotAxisFlags_None,
                          ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);

        ImPlotSpec spec;
        spec.Offset = telemetry.buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        spec.FillAlpha = 0.30f;
        ImPlot::PlotShaded(
            "CI", &telemetry_data[0].t, &telemetry_data[0].x_obs_ci_lower,
            &telemetry_data[0].x_obs_ci_upper, telemetry.buffer.size(), spec);

        ImPlot::PlotLine("real", &telemetry_data[0].t, &telemetry_data[0].x,
                         telemetry.buffer.size(), spec);
        ImPlot::PlotLine("meas", &telemetry_data[0].t,
                         &telemetry_data[0].x_meas, telemetry.buffer.size(),
                         spec);
        ImPlot::PlotLine("obsv", &telemetry_data[0].t, &telemetry_data[0].x_obs,
                         telemetry.buffer.size(), spec);
        ImPlot::EndPlot();
    }
}

void render_velocity_obs_plot(const SimState& sim,
                              const TelemetryState& telemetry) {
    const float history = static_cast<float>(telemetry.history);
    const auto& telemetry_data = telemetry.buffer.get_data_ref();
    if (ImPlot::BeginPlot("Cart Velocity")) {
        ImPlot::SetupAxes(nullptr, "[m/s]", ImPlotAxisFlags_None,
                          ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -0.8f, 0.8f);

        ImPlotSpec spec;
        spec.Offset = telemetry.buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        spec.FillAlpha = 0.30f;
        ImPlot::PlotShaded("CI", &telemetry_data[0].t,
                           &telemetry_data[0].x_dot_obs_ci_lower,
                           &telemetry_data[0].x_dot_obs_ci_upper,
                           telemetry.buffer.size(), spec);

        ImPlot::PlotLine("real", &telemetry_data[0].t, &telemetry_data[0].x_dot,
                         telemetry.buffer.size(), spec);
        ImPlot::PlotLine("obsv", &telemetry_data[0].t,
                         &telemetry_data[0].x_dot_obs, telemetry.buffer.size(),
                         spec);
        ImPlot::EndPlot();
    }
}

void render_angle_obs_plot(const SimState& sim,
                           const TelemetryState& telemetry) {
    const float history = static_cast<float>(telemetry.history);
    const auto& telemetry_data = telemetry.buffer.get_data_ref();
    if (ImPlot::BeginPlot("Pole Angle")) {
        ImPlot::SetupAxes(nullptr, "[rad]", ImPlotAxisFlags_None,
                          ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -3.2f, 3.2f);

        ImPlotSpec spec;
        spec.Offset = telemetry.buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        spec.FillAlpha = 0.30f;
        ImPlot::PlotShaded("CI", &telemetry_data[0].t,
                           &telemetry_data[0].theta_obs_ci_lower,
                           &telemetry_data[0].theta_obs_ci_upper,
                           telemetry.buffer.size(), spec);

        ImPlot::PlotLine("real", &telemetry_data[0].t, &telemetry_data[0].theta,
                         telemetry.buffer.size(), spec);
        ImPlot::PlotLine("meas", &telemetry_data[0].t,
                         &telemetry_data[0].theta_meas, telemetry.buffer.size(),
                         spec);
        ImPlot::PlotLine("obsv", &telemetry_data[0].t,
                         &telemetry_data[0].theta_obs, telemetry.buffer.size(),
                         spec);
        ImPlot::EndPlot();
    }
}

void render_angular_velocity_obs_plot(const SimState& sim,
                                      const TelemetryState& telemetry) {
    const float history = static_cast<float>(telemetry.history);
    const auto& telemetry_data = telemetry.buffer.get_data_ref();
    if (ImPlot::BeginPlot("Pole Ang Vel")) {
        ImPlot::SetupAxes(nullptr, "[rad/s]", ImPlotAxisFlags_None,
                          ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisLimits(ImAxis_X1, sim.time - history, sim.time,
                                ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -0.8f, 0.8f);

        ImPlotSpec spec;
        spec.Offset = telemetry.buffer.get_offset();
        spec.Stride = sizeof(SignalsBuffer::Signals);
        spec.FillAlpha = 0.30f;
        ImPlot::PlotShaded("CI", &telemetry_data[0].t,
                           &telemetry_data[0].theta_dot_obs_ci_lower,
                           &telemetry_data[0].theta_dot_obs_ci_upper,
                           telemetry.buffer.size(), spec);

        ImPlot::PlotLine("real", &telemetry_data[0].t,
                         &telemetry_data[0].theta_dot, telemetry.buffer.size(),
                         spec);
        ImPlot::PlotLine("obsv", &telemetry_data[0].t,
                         &telemetry_data[0].theta_dot_obs,
                         telemetry.buffer.size(), spec);
        ImPlot::EndPlot();
    }
}

void render_observer_plots(const SimState& sim,
                           const TelemetryState& telemetry) {
    static constexpr ImPlotSubplotFlags subplot_flags
        = ImPlotSubplotFlags_NoTitle | ImPlotSubplotFlags_NoResize
          | ImPlotSubplotFlags_LinkAllX;
    if (ImPlot::BeginSubplots("", 4, 1,
                              ImVec2{-1, ImGui::GetTextLineHeight() * 40},
                              subplot_flags)) {
        render_position_obs_plot(sim, telemetry);
        render_velocity_obs_plot(sim, telemetry);
        render_angle_obs_plot(sim, telemetry);
        render_angular_velocity_obs_plot(sim, telemetry);

        ImPlot::EndSubplots();
    }
}

void capture_signals(SignalsBuffer& telemetry_buffer,
                     const ApplicationState& app, const SimState& sim) {
    const double x_obs_var = std::max(0.0, app.ekf.covariance()(0, 0));
    const double x_dot_obs_var = std::max(0.0, app.ekf.covariance()(1, 1));
    const double theta_obs_var = std::max(0.0, app.ekf.covariance()(2, 2));
    const double theta_dot_obs_var = std::max(0.0, app.ekf.covariance()(3, 3));
    const double x_obs_std = std::sqrt(x_obs_var);
    const double x_dot_obs_std = std::sqrt(x_dot_obs_var);
    const double theta_obs_std = std::sqrt(theta_obs_var);
    const double theta_dot_obs_std = std::sqrt(theta_dot_obs_var);

    telemetry_buffer.add_result({
        .t = static_cast<float>(sim.time),
        .x = static_cast<float>(app.cart_pole.state().x),
        .x_dot = static_cast<float>(app.cart_pole.state().x_dot),
        .theta = static_cast<float>(wrap_to_pi(app.cart_pole.state().theta)),
        .theta_dot = static_cast<float>(app.cart_pole.state().theta_dot),
        .x_ref = static_cast<float>(app.x_ref),
        .force_command = static_cast<float>(app.force_command),
        .force_applied = static_cast<float>(app.force_applied),
        .force_limit_min = static_cast<float>(-app.force_limit),
        .force_limit_max = static_cast<float>(app.force_limit),
        .energy = static_cast<float>(app.ctrl_result.energy),
        .energy_target = static_cast<float>(app.ctrl_result.energy_target),
        .cart_acc_target = static_cast<float>(app.ctrl_result.cart_acc_target),
        .x_meas = static_cast<float>(app.measurement.x),
        .theta_meas = static_cast<float>(wrap_to_pi(app.measurement.theta)),
        .x_obs = static_cast<float>(app.ekf.state().x),
        .x_dot_obs = static_cast<float>(app.ekf.state().x_dot),
        .theta_obs = static_cast<float>(wrap_to_pi(app.ekf.state().theta)),
        .theta_dot_obs = static_cast<float>(app.ekf.state().theta_dot),
        .x_obs_ci_upper = static_cast<float>(app.ekf.state().x + 3 * x_obs_std),
        .x_obs_ci_lower = static_cast<float>(app.ekf.state().x - 3 * x_obs_std),
        .x_dot_obs_ci_upper
        = static_cast<float>(app.ekf.state().x_dot + 3 * x_dot_obs_std),
        .x_dot_obs_ci_lower
        = static_cast<float>(app.ekf.state().x_dot - 3 * x_dot_obs_std),
        .theta_obs_ci_upper
        = static_cast<float>(app.ekf.state().theta + 3 * theta_obs_std),
        .theta_obs_ci_lower
        = static_cast<float>(app.ekf.state().theta - 3 * theta_obs_std),
        .theta_dot_obs_ci_upper
        = static_cast<float>(app.ekf.state().theta_dot + 3 * theta_dot_obs_std),
        .theta_dot_obs_ci_lower
        = static_cast<float>(app.ekf.state().theta_dot - 3 * theta_dot_obs_std),
    });
}

const char* controller_mode_to_str(ControllerMode mode) {
    switch (mode) {
        case ControllerMode::Stabilize:
            return "Stabilize";
        case ControllerMode::SwingUp:
            return "SwingUp";
    }
    return "Unknown";
}

void update_statistics(const ApplicationState& app, Statistics& statistics) {
    statistics.ekf.x_rmse.update(app.cart_pole.state().x - app.ekf.state().x);
    statistics.ekf.x_dot_rmse.update(app.cart_pole.state().x_dot
                                     - app.ekf.state().x_dot);
    statistics.ekf.theta_rmse.update(
        wrap_to_pi(app.cart_pole.state().theta - app.ekf.state().theta));
    statistics.ekf.theta_dot_rmse.update(app.cart_pole.state().theta_dot
                                         - app.ekf.state().theta_dot);
}