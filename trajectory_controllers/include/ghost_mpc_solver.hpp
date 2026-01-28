#pragma once
#include "mpc_solver.hpp"
#include "ghost_attention.hpp"
#include <memory>

class GhostMPC_Solver : public MPC_Solver {
private:
    std::shared_ptr<GhostAttention> ghost_attention_;
    
    // 状态掩码（指示哪些状态被选中）
    std::vector<bool> state_mask_;
    
    // 精简后的系统矩阵
    Eigen::MatrixXd A_reduced_;
    Eigen::MatrixXd B_reduced_;
    Eigen::MatrixXd Q_reduced_;
    
    // 跟踪误差（用于动态调整）
    double tracking_error_;
    std::vector<double> error_history_;
    
public:
    GhostMPC_Solver(int pred_horizon = 10, int ctrl_horizon = 5,
                    float keep_ratio = 0.3);
    
    // 重写求解函数
    std::vector<double> solve(const std::vector<double>& current_state,
                             const std::vector<double>& reference_trajectory) override;
    
    // 获取Ghost Attention信息
    std::vector<int> getSelectedStates() const;
    double getComputationalReduction() const;
    
private:
    // 基于Ghost Attention筛选状态
    std::vector<bool> selectStates(const std::vector<double>& state);
    
    // 构建精简的QP问题
    Eigen::MatrixXd buildReducedHessian();
    Eigen::VectorXd buildReducedGradient(const Eigen::VectorXd& current_state,
                                        const Eigen::VectorXd& reference);
    
    // 恢复完整控制量
    std::vector<double> recoverFullControl(const Eigen::VectorXd& reduced_control);
    
    // 性能监控
    void updatePerformanceMetrics(const std::vector<double>& actual_state,
                                 const std::vector<double>& reference);
};
