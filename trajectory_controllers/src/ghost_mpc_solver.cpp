#include "ghost_mpc_solver.hpp"
#include <iostream>
#include <chrono>

GhostMPC_Solver::GhostMPC_Solver(int pred_horizon, int ctrl_horizon, float keep_ratio)
    : MPC_Solver(pred_horizon, ctrl_horizon), tracking_error_(0.0) {
    
    // 初始化Ghost Attention模块
    int state_dim = 12;  // 6位置 + 6速度
    ghost_attention_ = std::make_shared<GhostAttention>(state_dim, 64, keep_ratio);
    
    // 初始化状态掩码
    state_mask_.resize(state_dim, true);
    
    // 初始化误差历史
    error_history_.resize(10, 0.0);
    
    std::cout << "GhostMPC Solver Initialized with keep_ratio = " 
              << keep_ratio << std::endl;
}

std::vector<bool> GhostMPC_Solver::selectStates(const std::vector<double>& state) {
    // 将状态转换为Eigen矩阵
    Eigen::MatrixXd state_matrix(1, state.size());
    for (size_t i = 0; i < state.size(); i++) {
        state_matrix(0, i) = state[i];
    }
    
    // 使用Ghost Attention筛选状态
    auto start_time = std::chrono::high_resolution_clock::now();
    Eigen::MatrixXd attention_output = ghost_attention_->forward(state_matrix);
    auto end_time = std::chrono::high_resolution_clock::now();
    
    // 获取选中的状态索引
    std::vector<int> selected_indices = ghost_attention_->getSelectedIndices();
    
    // 更新状态掩码
    std::vector<bool> new_mask(state.size(), false);
    for (int idx : selected_indices) {
        if (idx >= 0 && idx < static_cast<int>(state.size())) {
            new_mask[idx] = true;
        }
    }
    
    // 确保至少选中一半的状态（稳定性保障）
    int selected_count = 0;
    for (bool selected : new_mask) {
        if (selected) selected_count++;
    }
    
    if (selected_count < static_cast<int>(state.size()) / 2) {
        // 如果选中的太少，补充最重要的几个状态
        auto scores = ghost_attention_->getImportanceScores();
        std::vector<int> all_indices(state.size());
        std::iota(all_indices.begin(), all_indices.end(), 0);
        
        std::sort(all_indices.begin(), all_indices.end(),
                  [&scores](int a, int b) { return scores(a) > scores(b); });
        
        for (int i = 0; i < static_cast<int>(state.size()) / 2; i++) {
            new_mask[all_indices[i]] = true;
        }
    }
    
    state_mask_ = new_mask;
    
    // 记录计算时间
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);
    std::cout << "State selection time: " << duration.count() << " µs" << std::endl;
    std::cout << "Selected " << selected_count << "/" << state.size() 
              << " states for MPC optimization" << std::endl;
    
    return new_mask;
}

Eigen::MatrixXd GhostMPC_Solver::buildReducedHessian() {
    // 构建精简的Hessian矩阵（只包含被选中的状态）
    
    int full_dim = A_.rows();
    int reduced_dim = 0;
    for (bool selected : state_mask_) {
        if (selected) reduced_dim++;
    }
    
    // 扩展考虑预测时域和控制时域
    int total_reduced_dim = reduced_dim * prediction_horizon_ + 
                           control_constraints_.size()/2 * control_horizon_;
    
    Eigen::MatrixXd H_reduced = Eigen::MatrixXd::Zero(total_reduced_dim, total_reduced_dim);
    
    // 构建精简的Q矩阵（只考虑选中的状态）
    Eigen::MatrixXd Q_reduced = Eigen::MatrixXd::Zero(reduced_dim, reduced_dim);
    int row_idx = 0;
    for (int i = 0; i < full_dim; i++) {
        if (state_mask_[i]) {
            int col_idx = 0;
            for (int j = 0; j < full_dim; j++) {
                if (state_mask_[j]) {
                    Q_reduced(row_idx, col_idx) = Q_(i, j);
                    col_idx++;
                }
            }
            row_idx++;
        }
    }
    
    // 构建预测时域内的Hessian矩阵
    for (int t = 0; t < prediction_horizon_; t++) {
        int start_idx = t * reduced_dim;
        H_reduced.block(start_idx, start_idx, reduced_dim, reduced_dim) = Q_reduced;
    }
    
    // 添加控制项的R矩阵
    int ctrl_start_idx = prediction_horizon_ * reduced_dim;
    int ctrl_dim = control_constraints_.size() / 2;
    for (int t = 0; t < control_horizon_; t++) {
        int start_idx = ctrl_start_idx + t * ctrl_dim;
        H_reduced.block(start_idx, start_idx, ctrl_dim, ctrl_dim) = R_;
    }
    
    return H_reduced;
}

Eigen::VectorXd GhostMPC_Solver::buildReducedGradient(
    const Eigen::VectorXd& current_state,
    const Eigen::VectorXd& reference) {
    
    int full_dim = current_state.size();
    int reduced_dim = 0;
    for (bool selected : state_mask_) {
        if (selected) reduced_dim++;
    }
    
    // 构建精简的当前状态和参考
    Eigen::VectorXd current_reduced(reduced_dim);
    Eigen::VectorXd reference_reduced(reduced_dim * prediction_horizon_);
    
    int idx = 0;
    for (int i = 0; i < full_dim; i++) {
        if (state_mask_[i]) {
            current_reduced(idx) = current_state(i);
            
            // 填充预测时域内的参考
            for (int t = 0; t < prediction_horizon_; t++) {
                int ref_idx = t * reduced_dim + idx;
                reference_reduced(ref_idx) = reference(i);
            }
            
            idx++;
        }
    }
    
    int total_dim = reduced_dim * prediction_horizon_ + 
                   control_constraints_.size()/2 * control_horizon_;
    Eigen::VectorXd g = Eigen::VectorXd::Zero(total_dim);
    
    // 填充状态部分的梯度
    for (int t = 0; t < prediction_horizon_; t++) {
        Eigen::VectorXd predicted_state = current_reduced;
        for (int tau = 0; tau < t; tau++) {
            // 使用简化的状态预测（实际中应使用A_reduced_）
            predicted_state = A_reduced_ * predicted_state;
        }
        
        int start_idx = t * reduced_dim;
        Eigen::VectorXd error = predicted_state - 
            reference_reduced.segment(start_idx, reduced_dim);
        
        g.segment(start_idx, reduced_dim) = Q_reduced_ * error;
    }
    
    return g;
}

std::vector<double> GhostMPC_Solver::recoverFullControl(
    const Eigen::VectorXd& reduced_control) {
    
    int full_dim = state_mask_.size();
    std::vector<double> full_control(full_dim, 0.0);
    
    // 提取实际控制量部分
    int reduced_state_dim = 0;
    for (bool selected : state_mask_) {
        if (selected) reduced_state_dim++;
    }
    
    int ctrl_dim = control_constraints_.size() / 2;
    
    // 对于被选中的状态，使用优化得到的控制量
    // 对于未选中的状态，使用简化的控制策略（如PID或前一次控制量）
    int ctrl_start_idx = reduced_state_dim * prediction_horizon_;
    
    // 这里简化处理：对所有状态使用相同的平均控制量
    double avg_control = 0.0;
    for (int i = 0; i < ctrl_dim; i++) {
        avg_control += reduced_control(ctrl_start_idx + i);
    }
    avg_control /= ctrl_dim;
    
    for (int i = 0; i < full_dim; i++) {
        if (state_mask_[i]) {
            // 对于重要状态，可以使用更精细的分配
            full_control[i] = avg_control;
        } else {
            // 对于不重要状态，使用较小的控制量
            full_control[i] = avg_control * 0.5;
        }
    }
    
    return full_control;
}

void GhostMPC_Solver::updatePerformanceMetrics(
    const std::vector<double>& actual_state,
    const std::vector<double>& reference) {
    
    // 计算跟踪误差
    double error = 0.0;
    for (size_t i = 0; i < actual_state.size(); i++) {
        error += std::pow(actual_state[i] - reference[i], 2);
    }
    tracking_error_ = std::sqrt(error / actual_state.size());
    
    // 更新误差历史
    error_history_.erase(error_history_.begin());
    error_history_.push_back(tracking_error_);
    
    // 动态调整Ghost Attention的保留比例
    ghost_attention_->adaptKeepRatio(tracking_error_);
}

std::vector<double> GhostMPC_Solver::solve(
    const std::vector<double>& current_state,
    const std::vector<double>& reference_trajectory) {
    
    auto total_start = std::chrono::high_resolution_clock::now();
    
    // 1. 状态筛选
    auto select_start = std::chrono::high_resolution_clock::now();
    std::vector<bool> mask = selectStates(current_state);
    auto select_end = std::chrono::high_resolution_clock::now();
    
    // 2. 构建精简系统矩阵
    // (这里需要根据mask构建A_reduced_, B_reduced_, Q_reduced_)
    // 简化实现：使用完整的系统矩阵但只更新选中的部分
    
    // 3. 构建并求解精简QP问题
    auto qp_start = std::chrono::high_resolution_clock::now();
    
    Eigen::VectorXd current_eigen(current_state.size());
    Eigen::VectorXd reference_eigen(reference_trajectory.size());
    
    for (size_t i = 0; i < current_state.size(); i++) {
        current_eigen(i) = current_state[i];
        reference_eigen(i) = reference_trajectory[i];
    }
    
    // 构建精简的QP问题
    Eigen::MatrixXd H_reduced = buildReducedHessian();
    Eigen::VectorXd g_reduced = buildReducedGradient(current_eigen, reference_eigen);
    
    // 求解QP（简化：使用最小二乘）
    Eigen::VectorXd reduced_control = solveQP(H_reduced, g_reduced);
    
    auto qp_end = std::chrono::high_resolution_clock::now();
    
    // 4. 恢复完整控制量
    std::vector<double> full_control = recoverFullControl(reduced_control);
    
    auto total_end = std::chrono::high_resolution_clock::now();
    
    // 5. 性能监控
    updatePerformanceMetrics(current_state, reference_trajectory);
    
    // 输出计时信息
    auto select_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        select_end - select_start);
    auto qp_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        qp_end - qp_start);
    auto total_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        total_end - total_start);
    
    std::cout << "\n=== GhostMPC Timing ===" << std::endl;
    std::cout << "State selection: " << select_duration.count() << " µs" << std::endl;
    std::cout << "QP solving: " << qp_duration.count() << " µs" << std::endl;
    std::cout << "Total: " << total_duration.count() << " µs" << std::endl;
    std::cout << "Tracking error: " << tracking_error_ << std::endl;
    std::cout << "=====================\n" << std::endl;
    
    return full_control;
}

std::vector<int> GhostMPC_Solver::getSelectedStates() const {
    std::vector<int> selected;
    for (size_t i = 0; i < state_mask_.size(); i++) {
        if (state_mask_[i]) {
            selected.push_back(i);
        }
    }
    return selected;
}

double GhostMPC_Solver::getComputationalReduction() const {
    int total = state_mask_.size();
    int selected = 0;
    for (bool mask : state_mask_) {
        if (mask) selected++;
    }
    
    return 1.0 - static_cast<double>(selected) / total;
}
