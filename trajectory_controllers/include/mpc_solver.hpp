#pragma once
#include <Eigen/Dense>
#include <vector>
#include <memory>

class MPC_Solver {
private:
    // 预测时域和控制时域
    int prediction_horizon_;
    int control_horizon_;
    
    // 系统矩阵
    Eigen::MatrixXd A_;  // 状态矩阵
    Eigen::MatrixXd B_;  // 控制矩阵
    Eigen::MatrixXd Q_;  // 状态权重
    Eigen::MatrixXd R_;  // 控制权重
    
    // 约束
    std::vector<double> state_constraints_;
    std::vector<double> control_constraints_;
    
public:
    MPC_Solver(int pred_horizon = 10, int ctrl_horizon = 5);
    
    // 设置系统模型（线性化模型）
    void setSystemModel(const Eigen::MatrixXd& A, const Eigen::MatrixXd& B);
    
    // 设置权重矩阵
    void setWeightMatrices(const Eigen::MatrixXd& Q, const Eigen::MatrixXd& R);
    
    // 设置约束
    void setConstraints(const std::vector<double>& state_limits,
                       const std::vector<double>& control_limits);
    
    // 求解MPC问题
    std::vector<double> solve(const std::vector<double>& current_state,
                             const std::vector<double>& reference_trajectory);
    
private:
    // 构建QP问题
    Eigen::MatrixXd buildHessianMatrix();
    Eigen::VectorXd buildGradientVector(const Eigen::VectorXd& current_state,
                                       const Eigen::VectorXd& reference);
    
    // QP求解（简化：使用最小二乘）
    Eigen::VectorXd solveQP(const Eigen::MatrixXd& H, const Eigen::VectorXd& g);
};
