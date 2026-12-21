#ifndef VISIONPILOT_TRAJECTORY_ROS2_INTERFACE_HPP
#define VISIONPILOT_TRAJECTORY_ROS2_INTERFACE_HPP

#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <trajectory/message_fields.hpp>
#include <trajectory/trajectory_generator.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

// ── Topics ────────────────────────────────────────────────────────────────────
//
//  Publish    <topic>   autoware_planning_msgs/Trajectory
//                       frame map (default): in the map frame, ready for
//                         Autoware's control, so publish it as
//                         /planning/trajectory.
//                       frame base_link: in the vehicle frame, as planned.
//
//  Subscribe  <kinematic_state_topic>  nav_msgs/Odometry, map frame
//                       (default /localization/kinematic_state): the ego pose
//                       that moves the trajectory to the map frame, and the
//                       ego speed the planner starts from.
//
// ─────────────────────────────────────────────────────────────────────────────

namespace trajectory_interface
{
    class TrajectoryRos2Interface
    {
    public:
        struct Config
        {
            std::string topic = "/planning/trajectory";
            bool map_frame = true;            // false: publish in base_link
            std::string map_frame_id = "map";
            std::string vehicle_frame_id = "base_link";
            std::string kinematic_state_topic = "/localization/kinematic_state";
            double max_pose_age_s = 0.5;      // older ego pose: publish nothing
        };

        explicit TrajectoryRos2Interface(const Config& config);
        ~TrajectoryRos2Interface();
        TrajectoryRos2Interface(const TrajectoryRos2Interface&) = delete;
        TrajectoryRos2Interface(TrajectoryRos2Interface&&) = delete;
        TrajectoryRos2Interface& operator=(const TrajectoryRos2Interface&) = delete;
        TrajectoryRos2Interface& operator=(TrajectoryRos2Interface&&) = delete;

        // Ego speed from the kinematic state [m/s]; nullopt before the first one.
        std::optional<double> ego_speed() const;

        // Publishes a valid trajectory. Publishes nothing for an invalid one, or
        // in the map frame without a fresh ego pose, so Autoware's control does
        // not get a trajectory placed from a stale pose.
        void publish(const trajectory::Trajectory& trajectory);

    private:
        Config config_;
        std::shared_ptr<rclcpp::Node> node_;
        rclcpp::Publisher<autoware_planning_msgs::msg::Trajectory>::SharedPtr pub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
        rclcpp::executors::SingleThreadedExecutor executor_;
        std::thread spin_thread_;

        mutable std::mutex pose_mutex_;
        std::optional<trajectory::Pose2D> ego_pose_;   // guarded by pose_mutex_
        // Stamp of the ego pose, in the kinematic state's own clock (simulation
        // time in CARLA), and when it arrived, by this process's steady clock.
        builtin_interfaces::msg::Time ego_pose_stamp_;            // guarded by pose_mutex_
        std::chrono::steady_clock::time_point ego_pose_received_; // guarded by pose_mutex_
        std::atomic<double> ego_speed_{0.0};
        std::atomic<bool> has_speed_{false};

        // Reused every cycle: its points vector is sized once, at start-up.
        autoware_planning_msgs::msg::Trajectory msg_;
    };
} // namespace trajectory_interface

#endif // VISIONPILOT_TRAJECTORY_ROS2_INTERFACE_HPP
