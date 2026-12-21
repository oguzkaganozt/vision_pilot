#ifndef VISIONPILOT_PLANNING_CONFIG_HPP
#define VISIONPILOT_PLANNING_CONFIG_HPP

#include <config/config.hpp>

#include <string>

namespace planning
{
    // Planning settings, read once from the configuration at start-up.
    struct Config
    {
        double speed_limit = 0.0; // [m/s]
        double L = 0.0;           // front axle to CoG [m]

        // What the planner hands on: steering and acceleration commands
        // (Output::Control), or the planned trajectory (Output::Trajectory) for a
        // trajectory follower. Key planning.output = control | trajectory.
        enum class Output { Control, Trajectory };
        Output output = Output::Control;

        // Trajectory output (planning.output = trajectory).
        std::string trajectory_topic = "/planning/trajectory";
        // map: placed with the ego pose from the kinematic state, for Autoware's
        // control. base_link: in the vehicle frame, as planned.
        bool trajectory_map_frame = true;
        std::string trajectory_kinematic_state_topic = "/localization/kinematic_state";
        double origin_to_base_link_x_m = 0.0; // camera ground point ahead of base_link [m]

        // Reads speed_limit and L; both are required (throws std::runtime_error when missing).
        // The output keys are optional; an unknown planning.output throws.
        static Config init(const visionpilot::config::Config& cfg);
    };
} // namespace planning

#endif // VISIONPILOT_PLANNING_CONFIG_HPP
