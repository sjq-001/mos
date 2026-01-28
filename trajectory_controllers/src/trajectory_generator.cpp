#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <cmath>
#include <memory>

class TrajectoryGenerator : public rclcpp::Node {
private:
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    // 轨迹类型
    enum TrajectoryType {
        LINE,
        CIRCLE,
        S_CURVE,
        LEMNISCATE
    };
    
    TrajectoryType current_trajectory_ = LINE;
    double trajectory_time_ = 0.0;
    
public:
    TrajectoryGenerator() : Node("trajectory_generator") {
        traj_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/target_trajectory", 10);
            
        // 发布定时器（50Hz）
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            [this]() { generateTrajectory(); });
            
        // 参数：可以动态切换轨迹类型
        this->declare_parameter("trajectory_type", "line");
        
        RCLCPP_INFO(this->get_logger(), "Trajectory Generator Initialized");
    }
    
private:
    void generateTrajectory() {
        trajectory_time_ += 0.02;  // 20ms间隔
        
        auto msg = trajectory_msgs::msg::JointTrajectory();
        msg.joint_names = {
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"
        };
        
        trajectory_msgs::msg::JointTrajectoryPoint point;
        
        // 根据轨迹类型生成不同的参考位置
        std::string traj_type;
        this->get_parameter("trajectory_type", traj_type);
        
        if (traj_type == "circle") {
            generateCircleTrajectory(point);
        } else if (traj_type == "s_curve") {
            generateSCurveTrajectory(point);
        } else if (traj_type == "lemniscate") {
            generateLemniscateTrajectory(point);
        } else {
            generateLineTrajectory(point);
        }
        
        msg.points.push_back(point);
        traj_pub_->publish(msg);
    }
    
    void generateLineTrajectory(trajectory_msgs::msg::JointTrajectoryPoint& point) {
        // 直线轨迹：各关节做线性运动
        double amplitude = 1.0;
        double frequency = 0.5;
        
        for (int i = 0; i < 6; i++) {
            double target = amplitude * sin(2 * M_PI * frequency * trajectory_time_ + i * 0.5);
            point.positions.push_back(target);
            point.velocities.push_back(amplitude * 2 * M_PI * frequency * 
                                      cos(2 * M_PI * frequency * trajectory_time_ + i * 0.5));
        }
    }
    
    void generateCircleTrajectory(trajectory_msgs::msg::JointTrajectoryPoint& point) {
        // 圆形轨迹：两个关节做圆周运动，其余关节保持
        double radius = 0.5;
        double frequency = 0.3;
        
        // 关节1和2做圆周运动
        point.positions.push_back(radius * cos(2 * M_PI * frequency * trajectory_time_));
        point.positions.push_back(radius * sin(2 * M_PI * frequency * trajectory_time_));
        
        // 关节3有相位差
        point.positions.push_back(0.3 * sin(2 * M_PI * frequency * trajectory_time_ + M_PI/2));
        
        // 剩余关节保持小幅度运动
        for (int i = 3; i < 6; i++) {
            point.positions.push_back(0.1 * sin(2 * M_PI * 0.2 * trajectory_time_ + i * 0.3));
        }
        
        // 计算速度（简化）
        for (int i = 0; i < 6; i++) {
            point.velocities.push_back(0.0);  // 实际应根据位置微分计算
        }
    }
    
    void generateSCurveTrajectory(trajectory_msgs::msg::JointTrajectoryPoint& point) {
        // S型曲线轨迹：平滑的加速-匀速-减速过程
        double total_time = 10.0;  // 轨迹周期
        double t = fmod(trajectory_time_, total_time);
        
        // 使用五次多项式生成平滑轨迹
        double normalized_time = t / total_time;
        
        // 五次多项式系数
        double position = 10 * pow(normalized_time, 3) - 
                         15 * pow(normalized_time, 4) + 
                          6 * pow(normalized_time, 5);
        
        double velocity = (30 * pow(normalized_time, 2) - 
                          60 * pow(normalized_time, 3) + 
                          30 * pow(normalized_time, 4)) / total_time;
        
        for (int i = 0; i < 6; i++) {
            double scale = 0.5 + 0.1 * i;
            double phase = i * 0.2;
            
            point.positions.push_back(scale * position * sin(2 * M_PI * normalized_time + phase));
            point.velocities.push_back(scale * velocity * sin(2 * M_PI * normalized_time + phase) +
                                      scale * position * 2 * M_PI * cos(2 * M_PI * normalized_time + phase) / total_time);
        }
    }
    
    void generateLemniscateTrajectory(trajectory_msgs::msg::JointTrajectoryPoint& point) {
        // 双纽线轨迹（无穷大符号）：更复杂的轨迹
        double a = 0.4;
        double frequency = 0.2;
        
        double t = 2 * M_PI * frequency * trajectory_time_;
        
        // 双纽线参数方程
        double x = a * cos(t) / (1 + sin(t) * sin(t));
        double y = a * sin(t) * cos(t) / (1 + sin(t) * sin(t));
        
        // 映射到关节空间（简化）
        point.positions.push_back(x);
        point.positions.push_back(y);
        point.positions.push_back(0.2 * sin(t));
        point.positions.push_back(0.1 * cos(t));
        point.positions.push_back(0.05 * sin(2 * t));
        point.positions.push_back(0.05 * cos(2 * t));
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TrajectoryGenerator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
