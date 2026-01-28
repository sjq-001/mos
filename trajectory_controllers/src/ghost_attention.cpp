#include "ghost_attention.hpp"
#include <iostream>
#include <algorithm>
#include <cmath>

GhostAttention::GhostAttention(int input_dim, int feature_dim, 
                               float keep_ratio, int history_size)
    : input_dim_(input_dim), feature_dim_(feature_dim),
      keep_ratio_(keep_ratio), history_size_(history_size),
      selected_indices_(input_dim, 0),
      importance_scores_(Eigen::VectorXd::Zero(input_dim)) {
    
    // 初始化权重矩阵
    W_importance_ = Eigen::MatrixXd::Random(feature_dim, 1);
    W_q_ = Eigen::MatrixXd::Random(input_dim, feature_dim) * 0.1;
    W_k_ = Eigen::MatrixXd::Random(input_dim, feature_dim) * 0.1;
    W_v_ = Eigen::MatrixXd::Random(input_dim, feature_dim) * 0.1;
    
    // 初始化历史缓冲区
    state_history_.resize(history_size, std::vector<double>(input_dim, 0.0));
    
    std::cout << "Ghost Attention Module Initialized:" << std::endl;
    std::cout << "  Input dim: " << input_dim_ << std::endl;
    std::cout << "  Feature dim: " << feature_dim_ << std::endl;
    std::cout << "  Keep ratio: " << keep_ratio_ << std::endl;
    std::cout << "  History size: " << history_size_ << std::endl;
}

Eigen::VectorXd GhostAttention::computeImportanceScores(const Eigen::MatrixXd& states) {
    // 方法1：基于变化率的重要性评估（针对状态筛选优化）
    Eigen::VectorXd scores = Eigen::VectorXd::Zero(input_dim_);
    
    if (state_history_[0][0] != 0.0) {  // 历史数据可用
        // 计算状态变化率
        for (int i = 0; i < input_dim_; i++) {
            double sum_diff = 0.0;
            for (int h = 1; h < history_size_; h++) {
                sum_diff += std::abs(state_history_[h][i] - state_history_[h-1][i]);
            }
            scores(i) = sum_diff / (history_size_ - 1);
        }
    } else {
        // 方法2：基于模型驱动的重要性评估（系统矩阵特征值分析）
        // 对于机械臂，末端执行器相关状态通常更重要
        for (int i = 0; i < input_dim_; i++) {
            // 位置状态比速度状态更重要（可根据实际调整）
            if (i < input_dim_ / 2) {
                scores(i) = 1.5;  // 位置状态权重更高
            } else {
                scores(i) = 1.0;  // 速度状态权重
            }
        }
    }
    
    // 方法3：结合学习到的权重
    Eigen::VectorXd learned_scores = (states * W_importance_).col(0);
    
    // 综合评估：变化率 + 先验知识 + 学习权重
    double alpha = 0.4, beta = 0.3, gamma = 0.3;
    Eigen::VectorXd final_scores = alpha * scores.normalized() + 
                                   beta * learned_scores.normalized() +
                                   gamma * Eigen::VectorXd::Ones(input_dim_);
    
    // 应用sigmoid激活
    for (int i = 0; i < input_dim_; i++) {
        final_scores(i) = 1.0 / (1.0 + std::exp(-final_scores(i)));
    }
    
    importance_scores_ = final_scores;
    return final_scores;
}

std::vector<int> GhostAttention::selectTopKStates(const Eigen::VectorXd& scores, int k) {
    // 使用优先队列选择top-k重要状态
    using ScoreIndex = std::pair<double, int>;
    std::priority_queue<ScoreIndex, std::vector<ScoreIndex>, 
                        std::greater<ScoreIndex>> min_heap;
    
    for (int i = 0; i < scores.size(); i++) {
        min_heap.push({scores(i), i});
        if (min_heap.size() > k) {
            min_heap.pop();
        }
    }
    
    std::vector<int> indices;
    while (!min_heap.empty()) {
        indices.push_back(min_heap.top().second);
        min_heap.pop();
    }
    
    // 按重要性排序
    std::sort(indices.begin(), indices.end(), 
              [&scores](int a, int b) { return scores(a) > scores(b); });
    
    selected_indices_ = indices;
    return indices;
}

Eigen::MatrixXd GhostAttention::applyDFCAttention(const Eigen::MatrixXd& features) {
    // Decoupled Fully Connected Attention (GhostNetV2核心思想)
    int batch_size = features.rows();
    int feature_dim = features.cols();
    
    // 水平方向的全连接（空间注意力）
    Eigen::MatrixXd W_horizontal = Eigen::MatrixXd::Random(feature_dim, feature_dim) * 0.1;
    Eigen::MatrixXd horizontal_attention = features * W_horizontal;
    
    // 垂直方向的全连接（通道注意力）
    Eigen::MatrixXd W_vertical = Eigen::MatrixXd::Random(feature_dim, feature_dim) * 0.1;
    Eigen::MatrixXd vertical_attention = features * W_vertical;
    
    // 解耦的注意力融合（逐元素相乘）
    Eigen::MatrixXd fused_attention = horizontal_attention.array() * 
                                      vertical_attention.array();
    
    // 残差连接
    return features + 0.1 * fused_attention;
}

Eigen::MatrixXd GhostAttention::computeGhostAttention(const Eigen::MatrixXd& states,
                                                      const std::vector<int>& indices) {
    int batch_size = states.rows();
    int k = indices.size();
    
    // 提取关键状态（Ghost KV）
    Eigen::MatrixXd selected_states(k, input_dim_);
    for (int i = 0; i < k; i++) {
        selected_states.row(i) = states.row(indices[i]);
    }
    
    // 计算注意力（在精简状态集上）
    Eigen::MatrixXd Q = states * W_q_;           // 完整查询
    Eigen::MatrixXd K = selected_states * W_k_;  // 精简键
    Eigen::MatrixXd V = selected_states * W_v_;  // 精简值
    
    // 缩放点积注意力
    Eigen::MatrixXd attention_scores = Q * K.transpose();
    attention_scores = attention_scores / std::sqrt(feature_dim_);
    
    // Softmax归一化
    for (int i = 0; i < attention_scores.rows(); i++) {
        Eigen::RowVectorXd row = attention_scores.row(i);
        double max_val = row.maxCoeff();
        row = (row.array() - max_val).exp();
        double sum = row.sum();
        row = row / sum;
        attention_scores.row(i) = row;
    }
    
    // 注意力输出
    Eigen::MatrixXd attention_output = attention_scores * V;
    
    // 应用DFC注意力增强
    attention_output = applyDFCAttention(attention_output);
    
    return attention_output;
}

void GhostAttention::adaptKeepRatio(const Eigen::MatrixXd& states, 
                                    double tracking_error) {
    // 动态调整状态保留比例
    // 跟踪误差大 → 保留更多状态（提高精度）
    // 跟踪误差小 → 保留更少状态（提高效率）
    
    double error_threshold_low = 0.01;
    double error_threshold_high = 0.1;
    
    if (tracking_error > error_threshold_high) {
        keep_ratio_ = std::min(0.8, keep_ratio_ + 0.1);  // 增加保留比例
    } else if (tracking_error < error_threshold_low) {
        keep_ratio_ = std::max(0.2, keep_ratio_ - 0.05);  // 减少保留比例
    }
    
    // 平滑调整
    static double smoothed_ratio = keep_ratio_;
    smoothed_ratio = 0.9 * smoothed_ratio + 0.1 * keep_ratio_;
    keep_ratio_ = smoothed_ratio;
}

Eigen::MatrixXd GhostAttention::forward(const Eigen::MatrixXd& states) {
    // 更新历史状态
    for (int i = history_size_ - 1; i > 0; i--) {
        state_history_[i] = state_history_[i - 1];
    }
    for (int i = 0; i < input_dim_; i++) {
        state_history_[0][i] = states(0, i);
    }
    
    // 1. 计算状态重要性分数
    Eigen::VectorXd importance_scores = computeImportanceScores(states);
    
    // 2. 选择关键状态
    int k = static_cast<int>(input_dim_ * keep_ratio_);
    k = std::max(3, std::min(input_dim_, k));  // 确保合理范围
    std::vector<int> selected_indices = selectTopKStates(importance_scores, k);
    
    // 3. 计算Ghost Attention
    Eigen::MatrixXd output = computeGhostAttention(states, selected_indices);
    
    // 记录选择结果（用于调试和分析）
    std::cout << "Ghost Attention - Selected " << selected_indices.size() 
              << "/" << input_dim_ << " states" << std::endl;
    std::cout << "Selected indices: ";
    for (int idx : selected_indices) std::cout << idx << " ";
    std::cout << std::endl;
    
    return output;
}
