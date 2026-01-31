#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <stdio.h>

class KeyboardCarController : public rclcpp::Node
{
public:
    KeyboardCarController() : Node("keyboard_car_controller")
    {
        // Publishers for velocity and steering controllers
        wheel_velocity_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/wheel_velocity_controller/commands", 10);
        
        steering_position_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/steering_position_controller/commands", 10);
        
        // Declare parameters
        this->declare_parameter("max_velocity", 5.0);
        this->declare_parameter("max_steering_angle", 0.5);
        this->declare_parameter("velocity_increment", 0.5);
        this->declare_parameter("steering_increment", 0.1);
        
        // Get parameters
        max_velocity_ = this->get_parameter("max_velocity").as_double();
        max_steering_angle_ = this->get_parameter("max_steering_angle").as_double();
        velocity_increment_ = this->get_parameter("velocity_increment").as_double();
        steering_increment_ = this->get_parameter("steering_increment").as_double();
        
        // Initialize current values
        current_velocity_ = 0.0;
        current_steering_ = 0.0;
        
        // Setup terminal for non-blocking keyboard input
        setupTerminal();
        
        // Create timer for reading keyboard input
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&KeyboardCarController::readKeyboard, this));
        
        printInstructions();
    }
    
    ~KeyboardCarController()
    {
        // Restore terminal settings
        tcsetattr(STDIN_FILENO, TCSANOW, &old_terminal_settings_);
    }

private:
    void setupTerminal()
    {
        // Get current terminal settings
        tcgetattr(STDIN_FILENO, &old_terminal_settings_);
        
        // Set terminal to non-canonical mode (no line buffering)
        struct termios new_settings = old_terminal_settings_;
        new_settings.c_lflag &= ~(ICANON | ECHO);
        new_settings.c_cc[VMIN] = 0;
        new_settings.c_cc[VTIME] = 0;
        
        tcsetattr(STDIN_FILENO, TCSANOW, &new_settings);
        
        // Set stdin to non-blocking
        int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    }
    
    void printInstructions()
    {
        RCLCPP_INFO(this->get_logger(), "\n");
        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "  Keyboard Car Controller");
        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "Controls:");
        RCLCPP_INFO(this->get_logger(), "  W/w - Increase forward velocity");
        RCLCPP_INFO(this->get_logger(), "  S/s - Decrease velocity (reverse)");
        RCLCPP_INFO(this->get_logger(), "  A/a - Steer left");
        RCLCPP_INFO(this->get_logger(), "  D/d - Steer right");
        RCLCPP_INFO(this->get_logger(), "  X/x - Emergency stop");
        RCLCPP_INFO(this->get_logger(), "  C/c - Center steering");
        RCLCPP_INFO(this->get_logger(), "  Q/q - Quit");
        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "Max velocity: %.2f rad/s", max_velocity_);
        RCLCPP_INFO(this->get_logger(), "Max steering: %.2f rad", max_steering_angle_);
        RCLCPP_INFO(this->get_logger(), "========================================\n");
    }
    
    void readKeyboard()
    {
        char c;
        if (read(STDIN_FILENO, &c, 1) > 0)
        {
            bool changed = false;
            
            switch(c)
            {
                case 'w':
                case 'W':
                    current_velocity_ += velocity_increment_;
                    if (current_velocity_ > max_velocity_)
                        current_velocity_ = max_velocity_;
                    changed = true;
                    break;
                    
                case 's':
                case 'S':
                    current_velocity_ -= velocity_increment_;
                    if (current_velocity_ < -max_velocity_)
                        current_velocity_ = -max_velocity_;
                    changed = true;
                    break;
                    
                case 'a':
                case 'A':
                    current_steering_ += steering_increment_;
                    if (current_steering_ > max_steering_angle_)
                        current_steering_ = max_steering_angle_;
                    changed = true;
                    break;
                    
                case 'd':
                case 'D':
                    current_steering_ -= steering_increment_;
                    if (current_steering_ < -max_steering_angle_)
                        current_steering_ = -max_steering_angle_;
                    changed = true;
                    break;
                    
                case 'x':
                case 'X':
                    current_velocity_ = 0.0;
                    changed = true;
                    RCLCPP_WARN(this->get_logger(), "EMERGENCY STOP!");
                    break;
                    
                case 'c':
                case 'C':
                    current_steering_ = 0.0;
                    changed = true;
                    break;
                    
                case 'q':
                case 'Q':
                    RCLCPP_INFO(this->get_logger(), "Shutting down...");
                    current_velocity_ = 0.0;
                    current_steering_ = 0.0;
                    publishCommands();
                    rclcpp::shutdown();
                    return;
            }
            
            if (changed)
            {
                publishCommands();
                printStatus();
            }
        }
    }
    
    void publishCommands()
    {
        // Publish wheel velocity (rear_left_wheel, rear_right_wheel)
        auto vel_msg = std_msgs::msg::Float64MultiArray();
        vel_msg.data = {current_velocity_, current_velocity_};
        wheel_velocity_pub_->publish(vel_msg);
        
        // Publish steering position (front_left_steering, front_right_steering)
        auto steer_msg = std_msgs::msg::Float64MultiArray();
        steer_msg.data = {current_steering_, current_steering_};
        steering_position_pub_->publish(steer_msg);
    }
    
    void printStatus()
    {
        printf("\rVelocity: %6.2f rad/s | Steering: %6.2f rad     ", 
               current_velocity_, current_steering_);
        fflush(stdout);
    }
    
    // ROS2 publishers
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_velocity_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr steering_position_pub_;
    
    // Timer
    rclcpp::TimerBase::SharedPtr timer_;
    
    // Terminal settings
    struct termios old_terminal_settings_;
    
    // Control parameters
    double max_velocity_;
    double max_steering_angle_;
    double velocity_increment_;
    double steering_increment_;
    
    // Current state
    double current_velocity_;
    double current_steering_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<KeyboardCarController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}