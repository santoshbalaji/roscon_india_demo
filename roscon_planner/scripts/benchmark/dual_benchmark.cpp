// One fresh process per seeded trial; production paired-pose IK + OMPL + CHOMP.
#include <roscon_planner/dual_planner.hpp>
#include <roscon_collision/scene_checker.hpp>
#include <ompl/util/RandomNumbers.h>
#include <ompl/util/Console.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <chrono>
#include <iostream>
#include <iomanip>
using Clock = std::chrono::steady_clock;
std::string read(const std::string & p) {std::ifstream f(p); if(!f) throw std::runtime_error(p);return {std::istreambuf_iterator<char>(f), {}};}
int main(int argc, char **argv) {
  if(argc!=9) return 2;
  const std::string dir=argv[1], scenario=argv[2], backend=argv[3], device=argv[4], algorithm=argv[5], optimizer=argv[6];
  const int seed=std::stoi(argv[7]); const double budget=std::stod(argv[8]);
  ompl::RNG::setSeed(seed); ompl::msg::setLogLevel(ompl::msg::LOG_ERROR);
  auto config=YAML::LoadFile(dir+"/scenarios.yaml")[scenario];
  Eigen::VectorXd start(12), goal(12);
  for(int i=0;i<12;++i) {start[i]=config["start"][i].as<double>();goal[i]=config["goal"][i].as<double>();}
  const auto arm=read(dir+"/arm.urdf"),cell=read(dir+"/cell.urdf");
  const auto environment=dir+"/"+config["environment"].as<std::string>();
  roscon_planner::PointToPointSettings settings;settings.collision_device=device;settings.planning_seconds=budget;
  roscon_planner::SurfaceSettings surface;surface.validation_joint_step=.01;
  const auto init=Clock::now();
  roscon_planner::DualPlanner planner(arm,cell,environment,{},settings,surface);
  const double setup=std::chrono::duration<double>(Clock::now()-init).count();
  // Identical deterministic warmup/probe states for every method and seed.
  std::string why;bool endpoints=planner.validState(start,backend,why)&&planner.validState(goal,backend,why);
  auto direct=planner.validate({start,goal},backend);
  roscon_planner::PosePair targets{planner.robot().pose(goal.head(6)),planner.robot().pose(goal.tail(6))};
  const auto begin=Clock::now();auto result=planner.plan(start,targets,backend,algorithm,optimizer);
  const double total=std::chrono::duration<double>(Clock::now()-begin).count();
  bool valid=false,fcl_valid=false;size_t samples=0;double length=0,roughness=0,clearance=0,position_error=0,rotation_error=0;
  if(result.success) {
    auto check=planner.validate(result.path,backend);valid=check.valid;samples=check.checked_states;
    fcl_valid=planner.validate(result.path,"fcl").valid;
    roscon_collision::SceneChecker checker(cell,environment,.06,"cpu");clearance=1e9;
    for(size_t i=0;i<result.path.size();++i) {
      const auto &q=result.path[i];clearance=std::min(clearance,checker.clearance(planner.names,std::vector<double>(q.data(),q.data()+12),"fcl"));
      if(i) length+=(q-result.path[i-1]).norm();
      if(i&&i+1<result.path.size())roughness+=(result.path[i-1]-2*q+result.path[i+1]).squaredNorm();
    }
    for(int a=0;a<2;++a) {
      auto actual=planner.robot().pose(result.path.back().segment(a*6,6));
      position_error=std::max(position_error,(actual.position-targets[a].position).norm());
      rotation_error=std::max(rotation_error,Eigen::AngleAxisd(actual.rotation.transpose()*targets[a].rotation).angle());
    }
  }
  YAML::Emitter out;out<<YAML::BeginMap;
#define FIELD(k,v) out<<YAML::Key<<k<<YAML::Value<<(v)
  FIELD("scenario",scenario);FIELD("backend",backend);FIELD("device",device);FIELD("algorithm",algorithm);FIELD("optimizer",optimizer);FIELD("seed",seed);FIELD("budget_seconds",budget);
  FIELD("setup_seconds",setup);FIELD("endpoints_valid",endpoints);FIELD("direct_valid",direct.valid);FIELD("direct_reason",direct.message);FIELD("success",result.success);FIELD("message",result.message);FIELD("refined",result.refined);
  FIELD("total_seconds",total);FIELD("goal_ik_seconds",result.goal_ik_seconds);FIELD("search_seconds",result.search_seconds);FIELD("simplify_seconds",result.simplify_seconds);FIELD("refinement_seconds",result.refinement_seconds);FIELD("validation_seconds",result.validation_seconds);FIELD("validity_seconds",result.validity_seconds);FIELD("validity_calls",result.validity_calls);FIELD("clearance_seconds",result.clearance_seconds);FIELD("clearance_calls",result.clearance_calls);
  FIELD("post_valid",valid);FIELD("post_fcl_valid",fcl_valid);FIELD("post_samples",samples);FIELD("path_points",result.path.size());FIELD("joint_length",length);FIELD("roughness",roughness);FIELD("min_fcl_waypoint_clearance",clearance);FIELD("max_position_error",position_error);FIELD("max_rotation_error",rotation_error);
  out<<YAML::Key<<"path"<<YAML::Value<<YAML::BeginSeq;
  for(const auto&q:result.path) {out<<YAML::Flow<<YAML::BeginSeq;for(int j=0;j<12;++j)out<<q[j];out<<YAML::EndSeq;}
  out<<YAML::EndSeq<<YAML::EndMap;std::cout<<"\nBENCHMARK_RESULT\n"<<out.c_str()<<std::endl;
  return endpoints && (!result.success || (valid&&fcl_valid&&position_error<.005&&rotation_error<.02)) ? 0:3;
}
