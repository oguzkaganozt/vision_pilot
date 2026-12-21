#include <trajectory_ros2_interface/trajectory_ros2_interface.hpp>

#include <logging/logger.hpp>

namespace trajectory_interface
{
    TrajectoryRos2Interface::TrajectoryRos2Interface(const Config& config)
        : config_(config)
        , node_(std::make_shared<rclcpp::Node>("VisionPilotTrajectory")) // misra-21-6-1-startup-alloc
    { // misra-21-6-1-bounded-worker
        // Reliable, depth 1: the follower needs the newest plan, every plan.
        auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
        pub_ = node_->create_publisher<autoware_planning_msgs::msg::Trajectory>(config_.topic, qos);

        sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
            config_.kinematic_state_topic, rclcpp::QoS(rclcpp::KeepLast(1)),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) // misra-21-6-1-startup-alloc
            {
                const auto& q = msg->pose.pose.orientation;
                trajectory::Pose2D pose;
                pose.x = msg->pose.pose.position.x;
                pose.y = msg->pose.pose.position.y;
                pose.yaw = trajectory::yaw_from_quaternion(q.x, q.y, q.z, q.w);
                {
                    const std::lock_guard<std::mutex> lock(pose_mutex_);
                    ego_pose_ = pose;
                    ego_pose_stamp_ = msg->header.stamp;
                    ego_pose_received_ = std::chrono::steady_clock::now();
                }
                ego_speed_.store(msg->twist.twist.linear.x, std::memory_order_relaxed);
                has_speed_.store(true, std::memory_order_relaxed);
            });

        msg_.points.resize(trajectory::kHorizonSteps); // misra-21-6-1-startup-alloc
        executor_.add_node(node_);
        spin_thread_ = std::thread([this]() { executor_.spin(); }); // misra-21-6-1-bounded-worker

        logging::info("[TrajectoryRos2Interface] pub  {} (frame {})", config_.topic,
                      config_.map_frame ? config_.map_frame_id : config_.vehicle_frame_id);
        logging::info("[TrajectoryRos2Interface] sub  {}", config_.kinematic_state_topic);
    }

    TrajectoryRos2Interface::~TrajectoryRos2Interface()
    {
        executor_.cancel();
        if (spin_thread_.joinable()) spin_thread_.join(); // misra-0-0-2-runtime-member-state
    }

    std::optional<double> TrajectoryRos2Interface::ego_speed() const
    {
        if (!has_speed_.load(std::memory_order_relaxed))
        {
            return std::nullopt;
        }
        return ego_speed_.load(std::memory_order_relaxed);
    }

    void TrajectoryRos2Interface::publish(const trajectory::Trajectory& trajectory)
    {
        if (!trajectory.valid || (trajectory.size != msg_.points.size()))
        {
            return;
        }
        // The ego pose that places the plan in the map frame. The plan was made
        // from the camera frame a little before now; the newest pose is used,
        // which shifts the plan by the ego motion over that latency.
        trajectory::Pose2D ego; // identity: base_link output
        builtin_interfaces::msg::Time stamp = node_->now();
        if (config_.map_frame)
        {
            const std::lock_guard<std::mutex> lock(pose_mutex_);
            const double age_s = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - ego_pose_received_).count();
            if (!ego_pose_.has_value() || (age_s > config_.max_pose_age_s))
            {
                logging::warn("[TrajectoryRos2Interface] no fresh ego pose on {}; trajectory not published",
                              config_.kinematic_state_topic);
                return;
            }
            ego = *ego_pose_;
            // The pose's own stamp keeps the trajectory on the localization's
            // clock, which is simulation time in CARLA.
            stamp = ego_pose_stamp_;
        }

        msg_.header.stamp = stamp;
        msg_.header.frame_id = config_.map_frame ? config_.map_frame_id : config_.vehicle_frame_id;
        for (std::size_t k = 0U; k < trajectory.size; ++k)
        {
            const trajectory::TrajectoryPoint& in = trajectory.points[k];
            autoware_planning_msgs::msg::TrajectoryPoint& out = msg_.points[k];

            const trajectory::Duration d = trajectory::duration_from_seconds(in.t_s);
            out.time_from_start.sec = d.sec;
            out.time_from_start.nanosec = d.nanosec;

            const trajectory::Pose2D pose = trajectory::to_frame_of(ego, {in.x_m, in.y_m, in.yaw_rad});
            out.pose.position.x = pose.x;
            out.pose.position.y = pose.y;
            out.pose.position.z = 0.0;
            const trajectory::Quaternion q = trajectory::quaternion_from_yaw(pose.yaw);
            out.pose.orientation.x = q.x;
            out.pose.orientation.y = q.y;
            out.pose.orientation.z = q.z;
            out.pose.orientation.w = q.w;

            out.longitudinal_velocity_mps = static_cast<float>(in.v_mps);
            out.lateral_velocity_mps = 0.0F;
            out.acceleration_mps2 = static_cast<float>(in.a_mps2);
            out.heading_rate_rps = static_cast<float>(trajectory::heading_rate(in.v_mps, in.curvature));
            out.front_wheel_angle_rad = 0.0F;
            out.rear_wheel_angle_rad = 0.0F;
        }
        pub_->publish(msg_);
    }
} // namespace trajectory_interface
