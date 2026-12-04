#include "nav2_rpp_port/costmap.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace nav2_rpp_port {
RollingCostmap::RollingCostmap(CostmapConfig c):config_(c){}
void RollingCostmap::reset(){obstacles_.clear();}
void RollingCostmap::insertScanPoints(const std::vector<ObstaclePoint>& p){obstacles_=p;}
double RollingCostmap::clearanceAt(double x,double y) const {
  double d=std::numeric_limits<double>::infinity();
  for(const auto&o:obstacles_) d=std::min(d,std::hypot(o.x-x,o.y-y));
  return d;
}
bool RollingCostmap::trajectoryCollisionFree(const Trajectory&t) const {
  if(!config_.use_circular_footprint&&
     config_.footprint_half_length>0&&config_.footprint_half_width>0){
    const double hx=config_.footprint_half_length+config_.safety_margin;
    const double hy=config_.footprint_half_width+config_.safety_margin;
    for(const auto&p:t){
      const double c=std::cos(p.yaw),s=std::sin(p.yaw);
      for(const auto&o:obstacles_){
        const double dx=o.x-p.x,dy=o.y-p.y;
        const double lx=c*dx+s*dy,ly=-s*dx+c*dy;
        if(std::abs(lx)<=hx&&std::abs(ly)<=hy)return false;
      }
    }
    return true;
  }
  const double limit=config_.robot_radius+config_.safety_margin;
  for(const auto&p:t) if(clearanceAt(p.x,p.y)<=limit) return false;
  return true;
}
}
