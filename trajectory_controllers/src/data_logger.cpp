#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include <fstream>
#include <chrono>

class DataLogger : public rclcpp::Node {
private:
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr target_sub_;
    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr control_sub_;
    
    std::ofstream data_file_;
    std::chrono::steady_clock::time_point start_time_;
    
public:
    DataLogger() : Node("data_logger") {
        // 创建数据文件
        data_file_.open("controller_performance.csv");
        data_file_ << "timestamp,target_joint1,target_joint2,target_joint3,"
                   << "target_joint4,target_joint5,target_joint6,"
                   << "actual_joint1,actual_joint2,actual_joint3,"
                   << "actual_joint4,actual_joint5,actual_joint6,"
                   << "control_joint1,control_joint2,control_joint3,"
                   << "control_joint4,control_joint5,control_joint6\n";
        
        start_time_ = std::chrono::steady_clock::now();
        
        // 订阅相关话题
        state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
                logJointState(msg);
            });
            
        target_sub_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
            "/target_trajectory", 10,
            [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
                logTargetTrajectory(msg);
            });
            
        control_sub_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
            "/joint_trajectory_controller/commands", 10,
            [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
                logControlCommand(msg);
            });
            
        RCLCPP_INFO(this->get_logger(), "Data Logger Started");
    }
    
    ~DataLogger() {
        if (data_file_.is_open()) {
            data_file_.close();
        }
    }
    
private:
    void logJointState(const sensor_msgs::msg::JointState::SharedPtr msg) {
        auto now = std::chrono::steady_clock::now();
        auto timestamp = std::chrono::duration<double>(now - start_time_).count();
        
        data_file_ << timestamp << ",";
        
        // 记录实际关节位置
        for (size_t i = 0; i < 6 && i < msg->position.size(); i++) {
            data_file_ << msg->position[i];
            if (i < 5) data_file_ << ",";
        }
        
        // 如果关节数不足6个，补零
        for (size_t i = msg->position.size(); i < 6; i++) {
            data_file_ << "0";
            if (i < 5) data_file_ << ",";
        }
        
        data_file_ << "\n";
    }
    
    void logTargetTrajectory(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
        // 记录目标轨迹（可以单独处理或与状态同步）
    }
    
    void logControlCommand(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
        // 记录控制命令
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DataLogger>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
