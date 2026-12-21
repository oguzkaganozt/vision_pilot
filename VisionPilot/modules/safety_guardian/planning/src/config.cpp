#include <planning/config.hpp>

#include <stdexcept>

namespace planning
{
    Config Config::init(const visionpilot::config::Config& cfg)
    {
        // MISRA Rule 21.6.1: start-up only; called once from main() before the processing loop (deviation below).
        // codeql::misra_deviation_begin(misra-21-6-1-startup-alloc)
        // MISRA Rule 0.1.1: every member of c written below is observed by "return c" (deviation below).
        // codeql::misra_deviation_begin(misra-0-1-1-observed-write)
        Config c; // misra-0-1-1-observed-object
        c.speed_limit = cfg.get_double("speed_limit");
        c.L = cfg.get_double("L");
        const std::string output = cfg.get_string("planning.output", "control");
        if (output == "control")
        {
            c.output = Config::Output::Control;
        }
        else if (output == "trajectory")
        {
            c.output = Config::Output::Trajectory;
        }
        else
        {
            throw std::runtime_error("planning.output must be control or trajectory, not '" + output + "'");
        }
        c.trajectory_topic = cfg.get_string("trajectory.topic", c.trajectory_topic);
        const std::string frame = cfg.get_string("trajectory.frame", "map");
        if ((frame != "map") && (frame != "base_link"))
        {
            throw std::runtime_error("trajectory.frame must be map or base_link, not '" + frame + "'");
        }
        c.trajectory_map_frame = (frame == "map");
        c.trajectory_kinematic_state_topic =
            cfg.get_string("trajectory.kinematic_state_topic", c.trajectory_kinematic_state_topic);
        c.origin_to_base_link_x_m = cfg.get_double("trajectory.origin_to_base_link_x_m", c.origin_to_base_link_x_m);
        // codeql::misra_deviation_end(misra-0-1-1-observed-write)
        // codeql::misra_deviation_end(misra-21-6-1-startup-alloc)
        return c;
    }
} // namespace planning
