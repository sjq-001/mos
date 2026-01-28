#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "ghost_mpc_solver.hpp"
#include <memory>
#include <chrono>
#include <fstream>

class GhostMPC_Controller : public rclcpp::Node {
private:
    std::unique_ptr<GhostMPC_Solver> ghost_mpc_;
    std::vector<double> current_state_;
    
    // 性能记录
    std::vector<double> computation_times_;
    std::vector<double> tracking_errors_;
    std::ofstream log_file_;
    
    // 订阅和发布
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_sub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr control_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr debug_pub_;
    
    // 定时器
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::TimerBase::SharedPtr update_timer_;
    
public:
    GhostMPC_Controller() : Node("ghost_mpc_controller"), current_state_(12, 0.0) {
        // 初始化日志文件
        log_file_.open("ghost_mpc_performance.csv");
        log_file_ << "timestamp,computation_time,tracking_error,states_selected,"
                  << "reduction_ratio\n";
        
        // 初始化GhostMPC求解器
        float keep_ratio = 0.4;  // 初始保留40%的状态
        ghost_mpc_ = std::make_unique<GhostMPC_Solver>(12, 5, keep_ratio);
        
        // 创建订阅
        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
                updateCurrentState(msg);
            });
            
        trajectory_sub_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
            "/target_trajectory", 10,
            [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
                processTrajectory(msg);
            });
            
        // 创建发布
        control_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/joint_trajectory_controller/commands", 10);
            
        debug_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
            "/ghost_mpc_debug", 10);
            
        // 控制定时器（100Hz）
        control_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            [this]() { controlLoop(); });
            
        // 状态更新定时器（10Hz）
        update_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            [this]() { updateLoop(); });
            
        RCLCPP_INFO(this->get_logger(), 
                   "GhostMPC Controller Initialized with adaptive state selection");
    }
    
    ~GhostMPC_Controller() {
        if (log_file_.is_open()) {
            log_file_.close();
        }
        
        // 输出性能统计
        outputPerformanceStatistics();
    }
    
private:
    void updateCurrentState(const sensor_msgs::msg::JointState::SharedPtr msg) {
        // 提取关节位置和速度
        for (size_t i = 0; i < 6 && i < msg->position.size(); i++) {
            current_state_[i] = msg->position[i];
            if (i < msg->velocity.size()) {
                current_state_[i + 6] = msg->velocity[i];
            }
        }
    }
    
    void processTrajectory(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
        // 处理参考轨迹（可缓存多步参考）
    }
    
    void controlLoop() {
        // 生成参考轨迹（与之前控制器保持一致）
        std::vector<double> reference = generateReferenceTrajectory();
        
        // 记录开始时间
        auto start_time = std::chrono::high_resolution_clock::now();
        
        // 使用GhostMPC求解控制量
        std::vector<double> control = ghost_mpc_->solve(current_state_, reference);
        
        // 记录结束时间
        auto end_time = std::chrono::high_resolution_clock::now();
        
        // 计算耗时
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
            end_time - start_time);
        double comp_time_ms = duration.count() / 1000.0;
        
        computation_times_.push_back(comp_time_ms);
        
        // 发布控制命令
        if (!control.empty()) {
            publishControlCommand(control);
        }
        
        // 发布调试信息
        publishDebugInfo(comp_time_ms);
        
        // 记录日志
        double tracking_error = computeTrackingError(current_state_, reference);
        tracking_errors_.push_back(tracking_error);
        
        auto selected_states = ghost_mpc_->getSelectedStates();
        double reduction = ghost_mpc_->getComputationalReduction();
        
        log_file_ << this->now().seconds() << ","
                  << comp_time_ms << ","
                  << tracking_error << ","
                  << selected_states.size() << ","
                  << reduction << "\n";
    }
    
    std::vector<double> generateReferenceTrajectory() {
        // 生成参考轨迹（与测试轨迹生成器保持一致）
        std::vector<double> reference(12, 0.0);
        auto now = this->now();
        double t = now.seconds();
        
        // 与轨迹生成器相同的模式
        for (int i = 0; i < 6; i++) {
            reference[i] = 0.5 * sin(t * 0.5 + i * 0.3);  // 位置参考
            reference[i + 6] = 0.25 * cos(t * 0.5 + i * 0.3);  // 速度参考
        }
        
        return reference;
    }
    
    void publishControlCommand(const std::vector<double>& control) {
        auto msg = trajectory_msgs::msg::JointTrajectory();
        msg.joint_names = {
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"
        };
        
        trajectory_msgs::msg::JointTrajectoryPoint point;
        for (int i = 0; i < 6 && i < control.size(); i++) {
            point.positions.push_back(control[i]);
        }
        
        msg.points.push_back(point);
        control_pub_->publish(msg);
    }
    
    void publishDebugInfo(double comp_time_ms) {
        auto msg = std_msgs::msg::Float32MultiArray();
        
        // 添加调试信息
        msg.data.push_back(comp_time_ms);  // 计算时间
        msg.data.push_back(tracking_errors_.back());  // 跟踪误差
        
        auto selected = ghost_mpc_->getSelectedStates();
        msg.data.push_back(selected.size());  // 选中状态数
        
        debug_pub_->publish(msg);
    }
    
    double computeTrackingError(const std::vector<double>& actual,
                               const std::vector<double>& reference) {
        double error = 0.0;
        for (size_t i = 0; i < actual.size(); i++) {
            error += std::pow(actual[i] - reference[i], 2);
        }
        return std::sqrt(error / actual.size());
    }
    
    void updateLoop() {
        // 定期更新控制器参数
        // 可以在这里实现自适应调整策略
    }
    
    void outputPerformanceStatistics() {
        if (computation_times_.empty() || tracking_errors_.empty()) return;
        
        // 计算平均性能
        double avg_time = 0.0, avg_error = 0.0;
        double max_time = 0.0, max_error = 0.0;
        
        for (double t : computation_times_) {
            avg_time += t;
            if (t > max_time) max_time = t;
        }
        avg_time /= computation_times_.size();
        
        for (double e : tracking_errors_) {
            avg_error += e;
            if (e > max_error) max_error = e;
        }
        avg_error /= tracking_errors_.size();
        
        std::cout << "\n=== GhostMPC Performance Statistics ===" << std::endl;
        std::cout << "Average computation time: " << avg_time << " ms" << std::endl;
        std::cout << "Maximum computation time: " << max_time << " ms" << std::endl;
        std::cout << "Average tracking error: " << avg_error << " rad" << std::endl;
        std::cout << "Maximum tracking error: " << max_error << " rad" << std::endl;
        std::cout << "Total control cycles: " << computation_times_.size() << std::endl;
        std::cout << "====================================\n" << std::endl;
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GhostMPC_Controller>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
