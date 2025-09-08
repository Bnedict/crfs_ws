#include <vector>
#include <utility>
#include <ros/ros.h>
#include <Eigen/Dense> // 添加Eigen库

struct Grid {
    double uncertainty_; // 环境不确定性
    double probability_; // 目标存在概率
    int detect_num_; // 网格被探测次数
};

class SensorPorperty {
public:
    SensorPorperty(ros::NodeHandle& nh);
    int getType();
    double getBias();
    double getCoverLength();
    double getCoverWidth();
    std::vector<Eigen::Vector2i> seekerForward(const Eigen::Vector2d& position, double theta);
    double estEnvValue(std::vector<Grid>& grids, const Eigen::Vector2d& position, double theta);
    double estTargetValue(std::vector<Grid>& grids, const Eigen::Vector2d& position, double theta);
    double getMapXmin();
    double getMapXmax();
    double getMapYmin();
    double getMapYmax();
    double getlength();
    typedef std::shared_ptr<SensorPorperty> Ptr;

private:
    int seeker_type_; // 传感器类型（rosparam）
    double bias_; // 视野前向偏置值
    double cover_length_; // 前向覆盖区域长度
    double cover_width_; // 前向覆盖区域宽度
    double Map_xmax_; // 地图宽度（rosparam）
    double Map_ymax_; // 地图长度（rosparam）
    double Map_xmin_; // 地图宽度（rosparam）
    double Map_ymin_; // 地图长度（rosparam）

    double length_; // 栅格的单位宽度

};




