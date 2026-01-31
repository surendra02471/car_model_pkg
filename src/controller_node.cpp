#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <cmath>
#include <algorithm>

class CarController : public rclcpp::Node
{
public:
    CarController() : Node("car_controller")
    {
        // Parameters
        declare_parameter("max_steering_angle", 0.5);
        declare_parameter("max_velocity", 3.0);
        declare_parameter("wheel_radius", 0.1);
        declare_parameter("wheelbase", 1.0);
        declare_parameter("track_width", 0.55);
        declare_parameter("allow_reversing", true);  // NEW: Enable reversing
        declare_parameter("max_reverse_velocity", 1.5);  // NEW: Max reverse speed

        max_steering_angle_ = get_parameter("max_steering_angle").as_double();
        max_velocity_ = get_parameter("max_velocity").as_double();
        wheel_radius_ = get_parameter("wheel_radius").as_double();
        wheelbase_ = get_parameter("wheelbase").as_double();
        track_width_ = get_parameter("track_width").as_double();
        allow_reversing_ = get_parameter("allow_reversing").as_bool();
        max_reverse_velocity_ = get_parameter("max_reverse_velocity").as_double();

        // Subscribe to Nav2's standard cmd_vel topic (Twist messages)
        cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            std::bind(&CarController::cmdVelCallback, this, std::placeholders::_1));

        // Subscribe to joint states for feedback (optional, for monitoring)
        joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            std::bind(&CarController::jointStateCallback, this, std::placeholders::_1));

        // Publishers to ros2_control controllers
        wheel_vel_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
            "/wheel_velocity_controller/commands", 10);

        steering_pos_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
            "/steering_position_controller/commands", 10);

        RCLCPP_INFO(get_logger(), "╔════════════════════════════════════════════════════╗");
        RCLCPP_INFO(get_logger(), "║   Car Controller Node Started                      ║");
        RCLCPP_INFO(get_logger(), "╚════════════════════════════════════════════════════╝");
        RCLCPP_INFO(get_logger(), " ");
        RCLCPP_INFO(get_logger(), "Configuration:");
        RCLCPP_INFO(get_logger(), "  • Drive Type: Rear Wheel Drive");
        RCLCPP_INFO(get_logger(), "  • Steering: Front Ackermann Steering");
        RCLCPP_INFO(get_logger(), "  • Max Forward Velocity: %.2f m/s", max_velocity_);
        RCLCPP_INFO(get_logger(), "  • Max Reverse Velocity: %.2f m/s", max_reverse_velocity_);
        RCLCPP_INFO(get_logger(), "  • Reversing Allowed: %s", allow_reversing_ ? "YES" : "NO");
        RCLCPP_INFO(get_logger(), "  • Max Steering: %.2f rad (%.1f°)", 
                   max_steering_angle_, max_steering_angle_ * 180.0 / M_PI);
        RCLCPP_INFO(get_logger(), "  • Wheelbase: %.2f m", wheelbase_);
        RCLCPP_INFO(get_logger(), "  • Track Width: %.2f m", track_width_);
        RCLCPP_INFO(get_logger(), "  • Wheel Radius: %.2f m", wheel_radius_);
        RCLCPP_INFO(get_logger(), " ");
        RCLCPP_INFO(get_logger(), "Subscribed to:");
        RCLCPP_INFO(get_logger(), "  • /cmd_vel (Twist commands from Nav2)");
        RCLCPP_INFO(get_logger(), "  • /joint_states (Joint feedback)");
        RCLCPP_INFO(get_logger(), " ");
        RCLCPP_INFO(get_logger(), "Publishing to:");
        RCLCPP_INFO(get_logger(), "  • /wheel_velocity_controller/commands");
        RCLCPP_INFO(get_logger(), "  • /steering_position_controller/commands");
        RCLCPP_INFO(get_logger(), " ");
        RCLCPP_INFO(get_logger(), "✓ Ready to receive velocity commands!");
    }

private:
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        // Extract linear and angular velocities from Twist message
        double linear_vel = msg->linear.x;
        double angular_vel = msg->angular.z;

        // Detect if we're going in reverse
        bool is_reversing = (linear_vel < 0.0);

        // Clamp linear velocity to safe limits based on direction
        if (is_reversing) {
            if (allow_reversing_) {
                linear_vel = std::clamp(linear_vel, -max_reverse_velocity_, 0.0);
            } else {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                    "Reversing not allowed! Ignoring negative velocity command.");
                linear_vel = 0.0;
            }
        } else {
            linear_vel = std::clamp(linear_vel, 0.0, max_velocity_);
        }

        // Convert Twist to center steering angle using Ackermann geometry
        double center_steering_angle = 0.0;
        
        if (std::abs(linear_vel) > 0.01) {
            // Normal turning: calculate steering angle from velocity commands
            center_steering_angle = std::atan2(angular_vel * wheelbase_, std::abs(linear_vel));
            
            // When reversing, invert the angular relationship for proper turning
            if (is_reversing && std::abs(angular_vel) > 0.01) {
                center_steering_angle = -center_steering_angle;
            }
        } else if (std::abs(angular_vel) > 0.01) {
            // In-place rotation attempt: use maximum steering
            center_steering_angle = (angular_vel > 0) ? max_steering_angle_ : -max_steering_angle_;
            // For Ackermann, set small forward velocity to enable rotation
            linear_vel = 0.1 * ((angular_vel > 0) ? 1.0 : -1.0);
        }

        // Clamp center steering angle to physical limits
        center_steering_angle = std::clamp(center_steering_angle, 
                                          -max_steering_angle_, max_steering_angle_);

        // Calculate individual Ackermann steering angles for left and right wheels
        double left_steering_angle = 0.0;
        double right_steering_angle = 0.0;
        
        if (std::abs(center_steering_angle) > 0.001) {
            // Calculate turning radius at the center of rear axle
            double turning_radius = wheelbase_ / std::tan(std::abs(center_steering_angle));
            
            if (center_steering_angle > 0) {
                // Turning left
                // Left wheel (inner) has smaller turning radius
                left_steering_angle = std::atan2(wheelbase_, 
                                                 turning_radius - track_width_ / 2.0);
                // Right wheel (outer) has larger turning radius
                right_steering_angle = std::atan2(wheelbase_, 
                                                  turning_radius + track_width_ / 2.0);
            } else {
                // Turning right
                // Right wheel (inner) has smaller turning radius
                right_steering_angle = -std::atan2(wheelbase_, 
                                                   turning_radius - track_width_ / 2.0);
                // Left wheel (outer) has larger turning radius
                left_steering_angle = -std::atan2(wheelbase_, 
                                                  turning_radius + track_width_ / 2.0);
            }
            
            // Clamp individual wheel steering angles to limits
            left_steering_angle = std::clamp(left_steering_angle, 
                                            -max_steering_angle_, max_steering_angle_);
            right_steering_angle = std::clamp(right_steering_angle, 
                                             -max_steering_angle_, max_steering_angle_);
        } else {
            // Going straight - zero steering angles
            left_steering_angle = 0.0;
            right_steering_angle = 0.0;
        }

        // Convert linear velocity to wheel angular velocity (rad/s)
        double wheel_speed = linear_vel / wheel_radius_;
        
        // Clamp wheel speeds to limits
        double max_wheel_speed = max_velocity_ / wheel_radius_;
        double max_reverse_wheel_speed = max_reverse_velocity_ / wheel_radius_;
        
        if (is_reversing) {
            wheel_speed = std::clamp(wheel_speed, -max_reverse_wheel_speed, 0.0);
        } else {
            wheel_speed = std::clamp(wheel_speed, 0.0, max_wheel_speed);
        }

        // Publish to wheel_velocity_controller
        // Order: [rear_left_wheel_joint, rear_right_wheel_joint]
        auto wheel_msg = std_msgs::msg::Float64MultiArray();
        wheel_msg.data = {wheel_speed, wheel_speed};
        wheel_vel_pub_->publish(wheel_msg);

        // Publish to steering_position_controller
        // Order: [front_left_steering_joint, front_right_steering_joint]
        auto steering_msg = std_msgs::msg::Float64MultiArray();
        steering_msg.data = {left_steering_angle, right_steering_angle};
        steering_pos_pub_->publish(steering_msg);

        // Log at INFO level when movement commanded (throttled to avoid spam)
        if (std::abs(linear_vel) > 0.01 || std::abs(angular_vel) > 0.01) {
            static auto last_log = this->now();
            auto current_time = this->now();
            if ((current_time - last_log).seconds() > 1.0) {  // Log every 1 second
                std::string direction = is_reversing ? "REVERSE" : "FORWARD";
                RCLCPP_INFO(get_logger(), 
                           "[%s] Cmd: lin=%.2f m/s, ang=%.2f rad/s → "
                           "Wheels: %.2f rad/s | Steering: L=%.1f° R=%.1f°",
                           direction.c_str(),
                           linear_vel, angular_vel, 
                           wheel_speed,
                           left_steering_angle * 180.0 / M_PI,
                           right_steering_angle * 180.0 / M_PI);
                last_log = current_time;
            }
        }

        // Always log at DEBUG level for detailed monitoring
        RCLCPP_DEBUG(get_logger(), 
                    "Twist: lin=%.3f m/s, ang=%.3f rad/s → "
                    "Rear wheels: %.3f rad/s | Front steering: L=%.2f° R=%.2f°",
                    msg->linear.x, msg->angular.z, 
                    wheel_speed,
                    left_steering_angle * 180.0 / M_PI,
                    right_steering_angle * 180.0 / M_PI);
    }

    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        // Optional: Monitor joint states for debugging
        // Store current joint positions/velocities if needed for control feedback
        // This is useful for more advanced control schemes
        
        RCLCPP_DEBUG(get_logger(), "Joint states received: %zu joints", msg->name.size());
    }

    // Subscriber for Nav2 cmd_vel (Twist)
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    
    // Subscriber for joint states feedback
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

    // Publishers to Gazebo ros2_control controllers
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr steering_pos_pub_;

    // Vehicle parameters
    double max_steering_angle_;    // Maximum steering angle (rad)
    double max_velocity_;          // Maximum forward linear velocity (m/s)
    double max_reverse_velocity_;  // Maximum reverse linear velocity (m/s)
    double wheel_radius_;          // Wheel radius (m)
    double wheelbase_;             // Distance between front and rear axles (m)
    double track_width_;           // Distance between left and right wheels (m)
    bool allow_reversing_;         // Whether reversing is allowed
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CarController>();
    
    RCLCPP_INFO(node->get_logger(), "Spinning car_controller_node...");
    
    rclcpp::spin(node);
    
    RCLCPP_INFO(node->get_logger(), "Shutting down car_controller_node");
    rclcpp::shutdown();
    return 0;
}