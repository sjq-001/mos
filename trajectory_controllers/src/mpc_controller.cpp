#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "mpc_solver.hpp"
#include <memory>
#include <chrono>

class MPC_Controller : public rclcpp::Node {
private:
    std::unique_ptr<MPC_Solver> mpc_solver_;
    std::vector<double> current_state_;
    
    // 机器人动力学参数（简化线性模型）
    Eigen::MatrixXd A_matrix_;
    Eigen::MatrixXd B_matrix_;
    
    // 订阅和发布
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_sub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr control_pub_;
    
    // 定时器
    rclcpp::TimerBase::SharedPtr control_timer_;
    
public:
    MPC_Controller() : Node("mpc_controller"), current_state_(6, 0.0) {
        // 初始化MPC求解器
        mpc_solver_ = std::make_unique<MPC_Solver>(10, 5);
        
        // 简化的线性模型（实际应用中应从机器人模型获取）
        initializeSystemModel();
        
        // 设置权重
        Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(12, 12) * 10.0;
        Eigen::MatrixXd R = Eigen::MatrixXd::Identity(6, 6) * 0.1;
        mpc_solver_->setWeightMatrices(Q, R);
        
        // 设置约束（位置、速度、控制量限制）
        std::vector<double> state_limits = {
            -3.14, 3.14,  // 关节1位置限制
            -3.14, 3.14,  // 关节2
            -3.14, 3.14,  // 关节3
            -3.14, 3.14,  // 关节4
            -3.14, 3.14,  // 关节5
            -3.14, 3.14,  // 关节6
            -2.0, 2.0,    // 关节1速度限制
            -2.0, 2.0,    // 关节2
            -2.0, 2.0,    // 关节3
            -2.0, 2.0,    // 关节4
            -2.0, 2.0,    // 关节5
            -2.0, 2.0     // 关节6
        };
        
        std::vector<double> control_limits(12, -10.0);  // 控制量限制
        for (size_t i = 0; i < 12; i += 2) control_limits[i + 1] = 10.0;
        
        mpc_solver_->setConstraints(state_limits, control_limits);
        
        // 创建订阅和发布
        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
                updateState(msg);
            });
            
        trajectory_sub_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
            "/target_trajectory", 10,
            [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
                processTrajectory(msg);
            });
            
        control_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/joint_trajectory_controller/commands", 10);
            
        // 控制定时器（100Hz）
        control_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            [this]() { controlLoop(); });
            
        RCLCPP_INFO(this->get_logger(), "MPC Controller Initialized");
    }
    
private:
    void initializeSystemModel() {
        // 状态维度：12（6个位置 + 6个速度）
        // 控制维度：6（关节力矩）
        A_matrix_ = Eigen::MatrixXd::Identity(12, 12);
        B_matrix_ = Eigen::MatrixXd::Zero(12, 6);
        
        // 简化的双积分器模型
        double dt = 0.01;
        for (int i = 0; i < 6; i++) {
            A_matrix_(i, i + 6) = dt;  // 位置受速度影响
            B_matrix_(i + 6, i) = dt;  // 速度受控制量影响
        }
        
        mpc_solver_->setSystemModel(A_matrix_, B_matrix_);
    }
    
    void updateState(const sensor_msgs::msg::JointState::SharedPtr msg) {
        // 提取关节位置和速度
        for (size_t i = 0; i < 6 && i < msg->position.size(); i++) {
            current_state_[i] = msg->position[i];
            if (i < msg->velocity.size()) {
                current_state_[i + 6] = msg->velocity[i];
            }
        }
    }
    
    void processTrajectory(const trajectory_msgs::msg::JointTrajectory::SharedPtr /*msg*/) {
        // 存储参考轨迹
        (void)msg; 
        // 在实际实现中，这里应该缓存未来的参考轨迹点
    }
    
    void controlLoop() {
        // 简化的参考轨迹（正弦波）
        std::vector<double> reference(12, 0.0);
        auto now = this->now();
        double t = now.seconds();
        
        for (int i = 0; i < 6; i++) {
            reference[i] = 0.5 * sin(t + i * 0.5);  // 参考位置
            reference[i + 6] = 0.5 * cos(t + i * 0.5);  // 参考速度
        }
        
        // 求解MPC
        auto start_time = std::chrono::high_resolution_clock::now();
        std::vector<double> control = mpc_solver_->solve(current_state_, reference);
        auto end_time = std::chrono::high_resolution_clock::now();
        
        // 发布控制命令
        if (!control.empty()) {
            auto control_msg = trajectory_msgs::msg::JointTrajectory();
            control_msg.joint_names = {
                "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"
            };
            
            trajectory_msgs::msg::JointTrajectoryPoint point;
            for (int i = 0; i < 6; i++) {
                point.positions.push_back(control[i]);
            }
            
            control_msg.points.push_back(point);
            control_pub_->publish(control_msg);
        }
        
        // 记录计算时间（用于后续分析）
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
            end_time - start_time);
        RCLCPP_DEBUG(this->get_logger(), "MPC computation time: %ld µs", duration.count());
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MPC_Controller>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
