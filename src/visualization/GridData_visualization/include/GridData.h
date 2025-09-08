#pragma once

struct GridData {
    double uncertainty_; //该栅格的环境不确定性
    double probability_; //该栅格的目标存在概率
    int detect_num_;
};
