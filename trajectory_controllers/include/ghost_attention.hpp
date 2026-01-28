#pragma once
#include <Eigen/Dense>
#include <vector>
#include <queue>
#include <memory>

class GhostAttention {
private:
    // 网络参数
    int input_dim_;      // 输入状态维度
    int feature_dim_;    // 特征维度
    int reduced_dim_;    // 精简后的状态维度
    float keep_ratio_;   // 状态保留比例
    
    // 权重矩阵
    Eigen::MatrixXd W_importance_;  // 重要性评估权重
    Eigen::MatrixXd W_q_, W_k_, W_v_;  // 注意力权重
    
    // 历史信息（用于动态调整）
    std::vector<std::vector<double>> state_history_;
    int history_size_;
    
public:
    GhostAttention(int input_dim = 12, int feature_dim = 64, 
                   float keep_ratio = 0.3, int history_size = 10);
    
    // 核心函数：状态筛选与注意力计算
    Eigen::MatrixXd forward(const Eigen::MatrixXd& states);
    
    // 获取中间结果（用于分析和可视化）
    std::vector<int> getSelectedIndices() const { return selected_indices_; }
    Eigen::VectorXd getImportanceScores() const { return importance_scores_; }
    
private:
    // 中间结果存储
    std::vector<int> selected_indices_;
    Eigen::VectorXd importance_scores_;
    
    // 私有方法
    Eigen::VectorXd computeImportanceScores(const Eigen::MatrixXd& states);
    std::vector<int> selectTopKStates(const Eigen::VectorXd& scores, int k);
    Eigen::MatrixXd computeGhostAttention(const Eigen::MatrixXd& states, 
                                          const std::vector<int>& indices);
    
    // DFC注意力机制（Decoupled Fully Connected）
    Eigen::MatrixXd applyDFCAttention(const Eigen::MatrixXd& features);
    
    // 动态调整保留比例
    void adaptKeepRatio(const Eigen::MatrixXd& states, double tracking_error);
};
