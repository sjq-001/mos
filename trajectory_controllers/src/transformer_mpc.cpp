#include "rclcpp/rclcpp.hpp"
#include "mpc_solver.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include <Eigen/Dense>
#include <memory>
#include <vector>

class TransformerAttention {
private:
    int d_model_;      // 特征维度
    int n_heads_;      // 注意力头数
    int seq_len_;      // 序列长度
    
    Eigen::MatrixXd Wq_, Wk_, Wv_;  // 权重矩阵
    
public:
    TransformerAttention(int d_model = 64, int n_heads = 4) 
        : d_model_(d_model), n_heads_(n_heads) {
        // 初始化权重矩阵
        int d_k = d_model_ / n_heads_;
        Wq_ = Eigen::MatrixXd::Random(d_model_, d_k);
        Wk_ = Eigen::MatrixXd::Random(d_model_, d_k);
        Wv_ = Eigen::MatrixXd::Random(d_model_, d_k);
    }
    
    // 多头注意力机制
    Eigen::MatrixXd multiHeadAttention(const Eigen::MatrixXd& X) {
        int batch_size = X.rows();
        int d_k = d_model_ / n_heads_;
        
        Eigen::MatrixXd output = Eigen::MatrixXd::Zero(batch_size, d_model_);
        
        // 分割为多个头
        for (int h = 0; h < n_heads_; h++) {
            // 线性变换
            Eigen::MatrixXd Q = X * Wq_.block(h * d_k, 0, d_k, d_k);
            Eigen::MatrixXd K = X * Wk_.block(h * d_k, 0, d_k, d_k);
            Eigen::MatrixXd V = X * Wv_.block(h * d_k, 0, d_k, d_k);
            
            // 缩放点积注意力
            Eigen::MatrixXd scores = Q * K.transpose() / sqrt(d_k);
            Eigen::MatrixXd attention = softmax(scores) * V;
            
            // 拼接输出
            output.block(0, h * d_k, batch_size, d_k) = attention;
        }
        
        return output;
    }
    
    // 前馈网络
    Eigen::MatrixXd feedForward(const Eigen::MatrixXd& X) {
        Eigen::MatrixXd W1 = Eigen::MatrixXd::Random(d_model_, 4 * d_model_);
        Eigen::MatrixXd W2 = Eigen::MatrixXd::Random(4 * d_model_, d_model_);
        
        Eigen::MatrixXd hidden = (X * W1).unaryExpr([](double x) {
            return x > 0 ? x : 0.01 * x;  // LeakyReLU
        });
        
        return hidden * W2;
    }
    
private:
    Eigen::MatrixXd softmax(const Eigen::MatrixXd& X) {
        Eigen::MatrixXd exp_X = X.array().exp();
        Eigen::VectorXd sum_exp = exp_X.rowwise().sum();
        return exp_X.array().colwise() / sum_exp.array();
    }
};

class TransformerMPC : public rclcpp::Node {
private:
    std::shared_ptr<TransformerAttention> attention_module_;
    std::unique_ptr<MPC_Solver> mpc_solver_;
    
    // 历史状态序列
    std::vector<std::vector<double>> state_history_;
    const int history_length_ = 20;
    
    // 订阅和发布
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr control_pub_;
    
public:
    TransformerMPC() : Node("transformer_mpc") {
        // 初始化注意力模块
        attention_module_ = std::make_shared<TransformerAttention>(64, 4);
        
        // 初始化MPC求解器
        mpc_solver_ = std::make_unique<MPC_Solver>(15, 5);
        
        // 初始化历史缓冲区
        state_history_.resize(history_length_, std::vector<double>(12, 0.0));
        
        // 创建订阅和发布
        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
                processState(msg);
            });
            
        control_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/joint_trajectory_controller/commands", 10);
            
        RCLCPP_INFO(this->get_logger(), "Transformer MPC Controller Initialized");
    }
    
private:
    void processState(const sensor_msgs::msg::JointState::SharedPtr msg) {
        // 更新历史状态
        std::vector<double> current_state(12, 0.0);
        
        // 提取当前状态
        for (size_t i = 0; i < 6 && i < msg->position.size(); i++) {
            current_state[i] = msg->position[i];
            if (i < msg->velocity.size()) {
                current_state[i + 6] = msg->velocity[i];
            }
        }
        
        // 添加到历史（滑动窗口）
        state_history_.erase(state_history_.begin());
        state_history_.push_back(current_state);
        
        // 使用Transformer处理历史状态
        processWithTransformer();
    }
    
    void processWithTransformer() {
        // 将历史状态转换为矩阵
        Eigen::MatrixXd state_matrix(history_length_, 12);
        for (int i = 0; i < history_length_; i++) {
            for (int j = 0; j < 12; j++) {
                state_matrix(i, j) = state_history_[i][j];
            }
        }
        
        // Transformer编码
        auto start_time = std::chrono::high_resolution_clock::now();
        
        // 注意力机制
        Eigen::MatrixXd attended = attention_module_->multiHeadAttention(state_matrix);
        
        // 前馈网络
        Eigen::MatrixXd encoded = attention_module_->feedForward(attended);
        
        // 提取关键特征（简化：取最后一个时间步）
        Eigen::VectorXd features = encoded.row(history_length_ - 1);
        
        auto end_time = std::chrono::high_resolution_clock::now();
        
        // 基于特征调整MPC权重（简化实现）
        adjustMPCWeights(features);
        
        // 计算控制量（使用MPC）
        std::vector<double> current_state = state_history_.back();
        std::vector<double> reference = generateReference();
        
        std::vector<double> control = mpc_solver_->solve(current_state, reference);

        // 发布控制命令
        publishControl(control);
        
        // 记录计算时间
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
            end_time - start_time);
        RCLCPP_DEBUG(this->get_logger(), 
                    "Transformer+MPC computation time: %ld µs", duration.count());
    }
    
    void adjustMPCWeights(const Eigen::VectorXd& features) {
        // 基于注意力特征调整MPC权重
        // 简化实现：根据特征范数调整权重
        double feature_norm = features.norm();
        double scale = 1.0 + 0.1 * feature_norm;
        
        Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(12, 12) * 10.0 * scale;
        Eigen::MatrixXd R = Eigen::MatrixXd::Identity(6, 6) * 0.1 / scale;
        
        mpc_solver_->setWeightMatrices(Q, R);
    }
    
    std::vector<double> generateReference() {
        // 生成参考轨迹
        std::vector<double> reference(12, 0.0);
        auto now = this->now();
        double t = now.seconds();
        
        for (int i = 0; i < 6; i++) {
            reference[i] = sin(t * 0.5 + i * 0.3);
            reference[i + 6] = 0.5 * cos(t * 0.5 + i * 0.3);
        }
        
        return reference;
    }
    
    void publishControl(const std::vector<double>& control) {
        if (control.empty()) return;
        
        auto control_msg = trajectory_msgs::msg::JointTrajectory();
        control_msg.joint_names = {
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"
        };
        
        trajectory_msgs::msg::JointTrajectoryPoint point;
        for (size_t i = 0; i < 6 && i < control.size(); i++) {
            point.positions.push_back(control[i]);
        }
        
        control_msg.points.push_back(point);
        control_pub_->publish(control_msg);
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TransformerMPC>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
