#pragma once
#include <cstdint>
namespace rn_odometry {
// Compare elapsed ROS time with elapsed steady time. A late callback alone
// does not establish a clock jump; sensor/output watchdogs handle that loss.
struct ClockContinuity {
  bool initialized=false;
  int64_t ros=0,steady=0,ros_interval=0,steady_interval=0,skew=0;
  bool observe(int64_t ros_ns,int64_t steady_ns) {
    bool jumped=false;
    if(initialized){
      ros_interval=ros_ns-ros;steady_interval=steady_ns-steady;
      skew=ros_interval-steady_interval;
      jumped=ros_interval<0||steady_interval<0||skew>1000000000LL||skew< -1000000000LL;
    }
    initialized=true;ros=ros_ns;steady=steady_ns;
    return jumped;
  }
};
}
