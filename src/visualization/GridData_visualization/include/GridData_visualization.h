#ifndef GRIDDATA_VISUALIZATION_H
#define GRIDDATA_VISUALIZATION_H

#include <ros/ros.h>
#include <std_msgs/ColorRGBA.h>
#include <visualization_msgs/Marker.h>
#include <vector>
#include <limits>
#include <ros/timer.h>
#include <mutex>
#include "GridData.h"

class GaussianPlaneVisualizer {
public:
    GaussianPlaneVisualizer(ros::NodeHandle& nh, const std::string& topic);

    void initGrid(ros::NodeHandle& nh);
    void visualizeUncertainty(const std::vector<GridData>& grids);
    void visualizeProbability(const std::vector<GridData>& grids);
    void startTimer(double period);
    void updateGrid(const std::vector<GridData>* newGridsPtr);

    std::mutex& getGridMutex(); // 新增：提供对 grids_mutex_ 的访问

private:
    ros::NodeHandle& nh_;
    ros::Publisher marker_pub_;
    ros::Subscriber grid_sub_;
    double xMin_, xMax_, yMin_, yMax_, resolution_;
    int sampleCount_;
    ros::Timer timer_;
    std::mutex grids_mutex_; // 
    
    const std::vector<GridData>* grids_ptr_{nullptr}; // 

    void timerCallback(const ros::TimerEvent&);

};

#endif // GRIDDATA_VISUALIZATION_H
