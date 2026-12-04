extern "C" {
#include "node_api.h"
}
#include "nav2_rpp_port/costmap.hpp"
#include "nav2_rpp_port/path_handler.hpp"
#include "nav2_rpp_port/path_json.hpp"
#include "nav2_rpp_port/rotation_shim.hpp"
#include "nav2_rpp_port/rpp_controller.hpp"
#include "nav2_rpp_port/terminal_pose_controller.hpp"
#include "nav2_rpp_port/holonomic_recovery.hpp"
#include "timed_obstacle_memory.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <nlohmann/json.hpp>
#include <string>
using json=nlohmann::json;
using namespace nav2_rpp_port;
namespace {
struct Config {
  double resolution{0.05}; int map_height{400}; double origin_x{-10},origin_y{-10};
  double goal_tol{0.05},yaw_tol{0.035},lidar_x{0.09},lidar_y{0.06},lidar_yaw{0};
  double footprint_x{0.17},footprint_y{0.17},self_padding{0.01};
  int scan_stride{2}; double scan_range{4}; int pose_timeout{1000},path_timeout{2500},scan_timeout{500};
  int obstacle_retention_ms{10000};
  RppConfig rpp{}; CostmapConfig costmap{}; PathHandlerConfig path{};
  TerminalPoseConfig terminal{};
  RecoveryConfig recovery{};
  double point4_rectangular_path_radius{0.45};
};
double ed(const char*n,double v){auto*p=std::getenv(n);return p&&*p?std::stod(p):v;}
int ei(const char*n,int v){auto*p=std::getenv(n);return p&&*p?std::stoi(p):v;}
bool circularFootprint(){auto*p=std::getenv("COLLISION_FOOTPRINT_MODE");return p&&std::string(p)=="circle";}
Config load(){Config c;c.resolution=ed("RESOLUTION",c.resolution);c.map_height=ei("MAP_HEIGHT",c.map_height);
 c.origin_x=ed("ORIGIN_X",c.origin_x);c.origin_y=ed("ORIGIN_Y",c.origin_y);
 c.goal_tol=ed("GOAL_TOLERANCE",c.goal_tol);c.yaw_tol=ed("YAW_GOAL_TOLERANCE",c.yaw_tol);
 c.costmap.robot_radius=ed("ROBOT_RADIUS",.15);c.costmap.safety_margin=ed("SAFETY_MARGIN",.03);
 c.lidar_x=ed("LIDAR_X",c.lidar_x);c.lidar_y=ed("LIDAR_Y",c.lidar_y);c.lidar_yaw=ed("LIDAR_YAW",0);
 c.footprint_x=ed("FOOTPRINT_HALF_LENGTH",.17);c.footprint_y=ed("FOOTPRINT_HALF_WIDTH",.17);
 c.costmap.footprint_half_length=c.footprint_x;c.costmap.footprint_half_width=c.footprint_y;
 c.costmap.use_circular_footprint=circularFootprint();
 c.self_padding=ed("SELF_FILTER_PADDING",.01);c.scan_stride=ei("SCAN_POINT_STRIDE",2);
 c.obstacle_retention_ms=ei("DYNAMIC_OBSTACLE_RETENTION_MS",10000);
 c.rpp.desired_linear_velocity=ed("RPP_DESIRED_LINEAR_VEL",.04);
 c.rpp.min_lookahead=ed("RPP_MIN_LOOKAHEAD_DIST",.20);c.rpp.max_lookahead=ed("RPP_MAX_LOOKAHEAD_DIST",.45);
 c.rpp.lookahead_time=ed("RPP_LOOKAHEAD_TIME",1.5);c.rpp.regulated_min_radius=ed("RPP_REGULATED_MIN_RADIUS",.40);
 c.rpp.regulated_min_speed=ed("RPP_REGULATED_MIN_SPEED",.012);
 c.rpp.approach_scaling_distance=ed("RPP_APPROACH_SCALING_DIST",.35);
 c.rpp.min_approach_speed=ed("RPP_MIN_APPROACH_SPEED",.008);
 c.rpp.max_angular_speed=ed("RPP_MAX_ANGULAR_SPEED",.20);
 c.rpp.collision_horizon=ed("RPP_COLLISION_HORIZON",1.5);c.rpp.collision_dt=ed("RPP_COLLISION_DT",.05);
 c.terminal.goal_tolerance=c.goal_tol;c.terminal.yaw_tolerance=c.yaw_tol;
 c.terminal.alignment_release_tolerance=ed("TERMINAL_ALIGNMENT_RELEASE_TOLERANCE",c.goal_tol+.01);
 c.terminal.approach_radius=ed("TERMINAL_APPROACH_RADIUS",.10);
 c.terminal.prealign_radius=ed("TERMINAL_PREALIGN_RADIUS",.35);
 c.terminal.prealign_yaw_tolerance=ed("TERMINAL_PREALIGN_YAW_TOLERANCE",.087);
 c.terminal.prealign_release_yaw=ed("TERMINAL_PREALIGN_RELEASE_YAW",.20);
 c.terminal.rotation_use_rectangular_footprint=true;
 c.terminal.bearing_tolerance=ed("TERMINAL_BEARING_TOLERANCE",.35);
 c.terminal.linear_speed=ed("TERMINAL_LINEAR_SPEED",.012);
 c.terminal.collision_radius=c.costmap.robot_radius+c.costmap.safety_margin;
 c.terminal.footprint_half_length=c.footprint_x;c.terminal.footprint_half_width=c.footprint_y;
 c.terminal.safety_margin=c.costmap.safety_margin;
 c.terminal.use_circular_footprint=c.costmap.use_circular_footprint;
 c.terminal.max_angular_speed=ed("TERMINAL_MAX_ANGULAR_SPEED",.12);
 c.terminal.angular_gain=ed("TERMINAL_ANGULAR_GAIN",.60);
 c.recovery.step_m=ed("RECOVERY_STEP_M",.12);
 c.recovery.speed_mps=ed("RECOVERY_SPEED_MPS",.025);
 c.recovery.minimum_clearance_gain_m=ed("RECOVERY_MIN_CLEARANCE_GAIN_M",.025);
 c.recovery.max_attempts=ei("RECOVERY_MAX_ATTEMPTS",3);
 c.recovery.max_step_ms=ei("RECOVERY_MAX_STEP_MS",8000);
 c.point4_rectangular_path_radius=ed("POINT4_RECTANGULAR_PATH_RADIUS",.45);
 return c;}
int64_t nowms(){return std::chrono::duration_cast<std::chrono::milliseconds>(
 std::chrono::steady_clock::now().time_since_epoch()).count();}
bool readPose(const json&m,Pose2D&p){const json*s=&m;if(m.contains("pose"))s=&m["pose"];
 if(!s->contains("x")||!s->contains("y"))return false;p={s->value("x",0.),s->value("y",0.),
 s->value("theta",s->value("yaw",m.value("theta",m.value("yaw",0.))))};return finite(p);}
std::vector<ObstaclePoint> readScan(const json&m,const Config&c){std::vector<ObstaclePoint>o;
 if(!m.contains("ranges"))return o;double amin=m.value("angle_min",0.),inc=m.value("angle_increment",0.);
 double rmin=m.value("range_min",0.),rmax=std::min(m.value("range_max",c.scan_range),c.scan_range);
 for(size_t i=0;i<m["ranges"].size();i+=std::max(1,c.scan_stride)){if(!m["ranges"][i].is_number())continue;
  double r=m["ranges"][i].get<double>();if(!std::isfinite(r)||r<=rmin||r>rmax)continue;
  double a=amin+inc*i,x=c.lidar_x+r*std::cos(a+c.lidar_yaw),y=c.lidar_y+r*std::sin(a+c.lidar_yaw);
  if(std::abs(x)<=c.footprint_x+c.self_padding&&std::abs(y)<=c.footprint_y+c.self_padding)continue;
  o.push_back({x,y});}return o;}
void send(void*ctx,const char*id,const json&m){auto s=m.dump();dora_send_output(ctx,const_cast<char*>(id),std::strlen(id),s.data(),s.size());}
const char* modeName(const std::string&m){return m.c_str();}
}
int main(){try{
 void*ctx=init_dora_context_from_env();if(!ctx)return 1;Config c=load();PathHandler handler(c.path);
 RppController controller(c.rpp);RollingCostmap costmap(c.costmap);RotationShim shim;
 CostmapConfig recovery_costmap_config=c.costmap;
 recovery_costmap_config.use_circular_footprint=false;
 RollingCostmap recovery_costmap(recovery_costmap_config);
 HolonomicRecovery recovery(c.recovery);
 RotationRecoveryGate recovery_gate(1500);
 TerminalPoseController terminal(c.terminal);
 TerminalPoseConfig point1_terminal_config=c.terminal;
 point1_terminal_config.approach_radius=ed("POINT1_TERMINAL_APPROACH_RADIUS",.24);
 point1_terminal_config.prealign_radius=ed("POINT1_PREALIGN_RADIUS",.35);
 point1_terminal_config.prealign_yaw_tolerance=ed("POINT1_PREALIGN_YAW_TOLERANCE",.087);
 point1_terminal_config.prealign_release_yaw=ed("POINT1_PREALIGN_RELEASE_YAW",.20);
 point1_terminal_config.rotation_use_rectangular_footprint=true;
 TerminalPoseController point1_terminal(point1_terminal_config);
 TerminalPoseConfig path_end_terminal_config=c.terminal;
 path_end_terminal_config.approach_radius=ed("PATH_END_TERMINAL_APPROACH_RADIUS",.15);
 TerminalPoseController path_end_terminal(path_end_terminal_config);
 TerminalPoseConfig point4_terminal_config=c.terminal;
 point4_terminal_config.approach_radius=ed("POINT4_TERMINAL_APPROACH_RADIUS",.15);
 point4_terminal_config.prealign_radius=ed("POINT4_PREALIGN_RADIUS",.45);
 point4_terminal_config.use_circular_footprint=false;
 TerminalPoseController point4_terminal(point4_terminal_config);
 obstacle_memory::TimedObstacleMemory obstacle_memory_cache(c.resolution,c.obstacle_retention_ms);
 Pose2D pose{},goal{};Path2D path;std::vector<ObstaclePoint>obs;Twist2D last{};
 bool have_pose=false,have_goal=false,path_found=false,loc_mode=false,loc_match=true;
 bool point1_tight_goal=false,point4_tight_goal=false;int lost=0,seq=0;std::string active_goal_id;
 int64_t pt=0,pat=0,st=0;
 std::cout<<"Nav2 Regulated Pure Pursuit Dora controller vx="<<c.rpp.desired_linear_velocity
          <<" holonomic_terminal_translation=true collision_footprint="
          <<(c.costmap.use_circular_footprint?"circle":"rectangle")
          <<" collision_radius="<<(c.costmap.robot_radius+c.costmap.safety_margin)
          <<std::endl;
 while(true){void*ev=dora_next_event(ctx);if(!ev)break;auto type=read_dora_event_type(ev);
  if(type==DoraEventType_Stop){send(ctx,"CmdVelTwist",{{"linear",{{"x",0},{"y",0}}},{"angular",{{"z",0}}},{"state","WAITING"}});free_dora_event(ev);break;}
  if(type!=DoraEventType_Input){free_dora_event(ev);continue;}char*ri=nullptr,*rd=nullptr;size_t is=0,ds=0;
  read_dora_input_id(ev,&ri,&is);read_dora_input_data(ev,&rd,&ds);std::string id(ri,is);auto now=nowms();
  try{json m=id=="tick"?json{}:json::parse(std::string(rd,ds));
   if(id=="CorrectedPose"||id=="Pose"||id=="Odometry"){have_pose=readPose(m,pose);loc_mode=m.value("localization_mode",false);
    loc_match=m.value("localization_matched",true);lost=m.value("localization_lost_count",0);pt=now;}
   else if(id=="path"){path_found=m.value("path_found",false);
    path=readPathJson(m,{c.resolution,c.map_height,c.origin_x,c.origin_y});pat=now;}
   else if(id=="GoalPose"){have_goal=readPose(m,goal);
    const auto goal_id=m.value("goal_id",std::string{});
    if(goal_id!=active_goal_id){recovery.reset();recovery_gate.reset();
      terminal.reset();point1_terminal.reset();point4_terminal.reset();
      path_end_terminal.reset();active_goal_id=goal_id;}
    point1_tight_goal=have_goal&&goal_id.rfind("point1-",0)==0;
    point4_tight_goal=have_goal&&goal_id.rfind("point4-",0)==0;
    shim.reset();}
   else if(id=="LaserScan"){obs=readScan(m,c);st=now;
    if(have_pose){std::vector<obstacle_memory::Point2D> world;world.reserve(obs.size());
     const obstacle_memory::Pose2D world_pose{pose.x,pose.y,pose.yaw};
     for(const auto&o:obs){auto p=obstacle_memory::toWorld({o.x,o.y},world_pose);world.push_back(p);}
     obstacle_memory_cache.observe(world,now);}}
  }catch(const std::exception&e){std::cerr<<"parse "<<id<<": "<<e.what()<<std::endl;}
  if(id=="tick"){bool healthy=have_pose&&have_goal&&now-pt<=c.pose_timeout&&now-st<=c.scan_timeout&&(!loc_mode||(loc_match&&lost<12));
   Twist2D cmd{};std::string mode="WAITING",reason="input_timeout";RppResult rr;PathHandlerResult ph;
   bool rotation_blocked_this_tick=false;
   double pe=have_goal?std::hypot(goal.x-pose.x,goal.y-pose.y):0,ye=have_goal?normalizeAngle(goal.yaw-pose.yaw):0;
   double nearest_live_obstacle_m=-1.0,nearest_collision_obstacle_m=-1.0;
   double nearest_collision_obstacle_x=0.0,nearest_collision_obstacle_y=0.0;
   int collision_obstacle_count=0;
   for(const auto&o:obs){double d=std::hypot(o.x,o.y);
    if(nearest_live_obstacle_m<0.0||d<nearest_live_obstacle_m)nearest_live_obstacle_m=d;}
   if(healthy){std::vector<ObstaclePoint> collision_obs;
    const obstacle_memory::Pose2D world_pose{pose.x,pose.y,pose.yaw};
    obstacle_memory_cache.prune(now);
    for(const auto&p:obstacle_memory_cache.active(now)){auto local=obstacle_memory::toLocal(p,world_pose);collision_obs.push_back({local.x,local.y});}
    if(collision_obs.empty())collision_obs=obs;
    collision_obstacle_count=static_cast<int>(collision_obs.size());
    for(const auto&o:collision_obs){double d=std::hypot(o.x,o.y);
     if(nearest_collision_obstacle_m<0.0||d<nearest_collision_obstacle_m){
      nearest_collision_obstacle_m=d;nearest_collision_obstacle_x=o.x;nearest_collision_obstacle_y=o.y;}}
    costmap.reset();costmap.insertScanPoints(collision_obs);
    recovery_costmap.reset();recovery_costmap.insertScanPoints(collision_obs);
    auto& terminal_controller=point4_tight_goal?point4_terminal:
      point1_tight_goal?point1_terminal:terminal;
    auto tr=terminal_controller.compute(pose,goal,collision_obs);
    auto recover=[&](){auto result=recovery.compute(pose,now,costmap,recovery_costmap);
      cmd=result.command;mode=result.active?"RECOVERY_TRANSLATE":"BLOCKED";reason=result.reason;};
    auto recover_rotation=[&](const std::string&blocked_reason){rotation_blocked_this_tick=true;
      if(recovery_gate.update(blocked_reason,now))recover();
      else {cmd={};mode="BLOCKED";reason="rotation_blocked";}};
    if(tr.active&&tr.reached){cmd=tr.command;mode=tr.mode;reason=tr.reason;}
    else if(recovery.active()){auto result=recovery.compute(pose,now,costmap,recovery_costmap);
      cmd=result.command;mode=result.active?"RECOVERY_TRANSLATE":
        result.reason=="recovery_step_complete"?"RECOVERY_PAUSE":"BLOCKED";
      reason=result.reason;}
    else if(tr.active){cmd=tr.command;mode=tr.mode;reason=tr.reason;
      if(!tr.valid&&tr.blocked_rotation)recover_rotation("terminal_rotation_blocked");}
    else if(!path_found){mode="BLOCKED";reason="no_global_path";}
    else if(now-pat<=c.path_timeout){ph=handler.transformAndPrune(path,pose);
     if(!ph.valid){mode="BLOCKED";reason=ph.reason;
      if(pe<=path_end_terminal_config.approach_radius){
       auto end=path_end_terminal.compute(pose,goal,collision_obs);
       if(end.active){cmd=end.command;mode=end.mode;reason=end.reason;
        if(!end.valid&&end.blocked_rotation)recover_rotation("terminal_rotation_blocked");}}}
    else{bool clear=costmap.trajectoryCollisionFree(Trajectory{Pose2D{}});auto rot=shim.compute(ph.local_path,clear);
     if(rot.active){
      if(rot.valid){cmd=rot.command;mode="ROTATE_TO_PATH";reason="rotate_to_path";}
      else {
       if(RotationSweepClear(recovery_costmap,rot.error)){
        cmd=rot.command;cmd.wz=std::copysign(std::clamp(std::abs(rot.error),.05,.20),rot.error);
        mode="ROTATE_TO_PATH";reason="rotate_to_path_rectangular";
       }else recover_rotation("rotation_blocked");}}
     else{rr=controller.compute(ph.local_path,last,costmap);
      bool precise_path=false;
      if(!rr.valid&&rr.reason=="collision_ahead"&&point4_tight_goal&&
         pe<=c.point4_rectangular_path_radius){
       auto precise=controller.compute(ph.local_path,last,recovery_costmap);
       if(precise.valid){rr=precise;precise_path=true;}}
      cmd=rr.command;mode=rr.valid?"FOLLOW_PATH":"BLOCKED";
      reason=precise_path?"rpp_selected_point4_rectangle":rr.reason;
      if(!rr.valid&&rr.reason=="invalid_path"&&
         pe<=path_end_terminal_config.approach_radius){
       auto end=path_end_terminal.compute(pose,goal,collision_obs);
       if(end.active){cmd=end.command;mode=end.mode;reason=end.reason;
        if(!end.valid&&end.blocked_rotation)recover_rotation("terminal_rotation_blocked");}}
      // A blocked predicted arc is a replanning problem, not a reason to
      // back away. Translation recovery is reserved for blocked rotation.
      }}
    }
   }
   if(!rotation_blocked_this_tick&&!recovery.active())recovery_gate.reset();
   last=cmd;
   json status={{"mode",mode},{"reason",reason},{"controller_impl","nav2_regulated_pure_pursuit_port"},
    {"position_error",pe},{"yaw_error",ye},{"path_points",path.size()},{"local_path_points",ph.local_path.size()},
    {"pruned_path_points",ph.pruned_count},{"lookahead_distance",rr.lookahead_distance},{"curvature",rr.curvature},
    {"regulation_factor",rr.regulation_factor},{"collision_free",rr.collision_free},
    {"localization_mode",loc_mode},{"localization_matched",loc_match},{"localization_lost_count",lost},
    {"point4_tight_terminal",point4_tight_goal},
    {"point1_tight_terminal",point1_tight_goal},
    {"recovery_attempts",recovery.attempts()},{"recovery_active",recovery.active()},
    {"nearest_live_obstacle_m",nearest_live_obstacle_m},
    {"nearest_collision_obstacle_m",nearest_collision_obstacle_m},
    {"nearest_collision_obstacle_x",nearest_collision_obstacle_x},
    {"nearest_collision_obstacle_y",nearest_collision_obstacle_y},
    {"collision_obstacle_count",collision_obstacle_count},
    {"scan_age_ms",st>0?now-st:-1},
    {"output",{{"vx",cmd.vx},{"vy",cmd.vy},{"wz",cmd.wz}}}};
   send(ctx,"CmdVelTwist",{{"linear",{{"x",cmd.vx},{"y",cmd.vy},{"z",0}}},{"angular",{{"x",0},{"y",0},{"z",cmd.wz}}},{"state",mode}});
   send(ctx,"LocalPlannerStatus",status);
   if(seq++%5==0)std::cout<<"rpp mode="<<mode<<" reason="<<reason<<" cmd=("<<cmd.vx<<","<<cmd.vy<<","<<cmd.wz<<") pos_err="<<pe
    <<" nearest_live="<<nearest_live_obstacle_m<<" nearest_collision="<<nearest_collision_obstacle_m
    <<" obstacle_xy=("<<nearest_collision_obstacle_x<<","<<nearest_collision_obstacle_y<<")"<<std::endl;
  }free_dora_event(ev);}
 }catch(const std::exception&e){std::cerr<<"RPP controller error: "<<e.what()<<std::endl;return 1;}return 0;}
