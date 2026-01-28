#include "mpc_solver.hpp"
#include <Eigen/QR>
#include <stdexcept>

MPC_Solver::MPC_Solver(int pred_horizon, int ctrl_horizon) 
    : prediction_horizon_(pred_horizon), control_horizon_(ctrl_horizon) {
    // 默认初始化矩阵
    A_ = Eigen::MatrixXd::Identity(12, 12);
    B_ = Eigen::MatrixXd::Zero(12, 6);
    Q_ = Eigen::MatrixXd::Identity(12, 12);
    R_ = Eigen::MatrixXd::Identity(6, 6);
}

void MPC_Solver::setSystemModel(const Eigen::MatrixXd& A, const Eigen::MatrixXd& B) {
    if (A.rows() != 12 || A.cols() != 12 || B.rows() != 12 || B.cols() != 6) {
        throw std::invalid_argument("System model dimensions must be A(12x12), B(12x6)");
    }
    A_ = A;
    B_ = B;
}

void MPC_Solver::setWeightMatrices(const Eigen::MatrixXd& Q, const Eigen::MatrixXd& R) {
    if (Q.rows() != 12 || Q.cols() != 12 || R.rows() != 6 || R.cols() != 6) {
        throw std::invalid_argument("Weight matrices dimensions must be Q(12x12), R(6x6)");
    }
    Q_ = Q;
    R_ = R;
}

void MPC_Solver::setConstraints(const std::vector<double>& state_limits,
                               const std::vector<double>& control_limits) {
    state_constraints_ = state_limits;
    control_constraints_ = control_limits;
}

std::vector<double> MPC_Solver::solve(const std::vector<double>& current_state,
                                     const std::vector<double>& reference_trajectory) {
    // 转换输入为Eigen向量
    Eigen::VectorXd x0(12);
    Eigen::VectorXd ref(12);
    for (int i = 0; i < 12; i++) {
        x0(i) = current_state[i];
        ref(i) = reference_trajectory[i];
    }
    
    // 构建QP问题
    Eigen::MatrixXd H = buildHessianMatrix();
    Eigen::VectorXd g = buildGradientVector(x0, ref);
    
    // 求解QP
    Eigen::VectorXd u_opt = solveQP(H, g);
    
    // 转换为std::vector并返回第一个控制量
    std::vector<double> control(6);
    for (int i = 0; i < 6; i++) {
        control[i] = u_opt(i);
    }
    
    return control;
}

Eigen::MatrixXd MPC_Solver::buildHessianMatrix() {
    // 简化Hessian矩阵构建（仅考虑控制时域）
    int n_ctrl = control_horizon_ * 6;
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n_ctrl, n_ctrl);
    
    // 填充R权重
    for (int t = 0; t < control_horizon_; t++) {
        H.block(t*6, t*6, 6, 6) = R_;
    }
    
    return H;
}

Eigen::VectorXd MPC_Solver::buildGradientVector(const Eigen::VectorXd& current_state,
                                               const Eigen::VectorXd& reference) {
    // 简化梯度向量构建
    int n_ctrl = control_horizon_ * 6;
    Eigen::VectorXd g = Eigen::VectorXd::Zero(n_ctrl);
    
    // 计算状态误差
    Eigen::VectorXd error = current_state - reference;
    
    // 填充梯度
    for (int t = 0; t < control_horizon_; t++) {
        g.block(t*6, 0, 6, 1) = B_.transpose() * Q_ * error;
    }
    
    return g;
}

Eigen::VectorXd MPC_Solver::solveQP(const Eigen::MatrixXd& H, const Eigen::VectorXd& g) {
    // 简化QP求解：使用伪逆（实际应使用OSQP/IPOPT等求解器）
    Eigen::VectorXd u = H.completeOrthogonalDecomposition().solve(-g);
    
    // 应用控制约束
    for (size_t i = 0; i < u.size(); i++) {
        if (i < control_constraints_.size()) {
            u(i) = std::max(control_constraints_[i], std::min(control_constraints_[i+1], u(i)));
        }
    }
    
    return u;
}
