#include <roscon_collision/scene_checker.hpp>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <chrono>
#include <iostream>
std::string read(const std::string &p){std::ifstream f(p);return {std::istreambuf_iterator<char>(f),{}};}
int main(int argc,char**argv){
 if(argc!=5)return 2;
 const std::string dir=argv[1],scenario=argv[2],backend=argv[3],device=argv[4];
 auto c=YAML::LoadFile(dir+"/scenarios.yaml")[scenario];
 roscon_collision::SceneChecker scene(read(dir+"/cell.urdf"),dir+"/"+c["environment"].as<std::string>(),.06,device);
 std::vector<std::string> names;for(int a=1;a<=2;++a)for(int j=1;j<=6;++j)names.push_back("robot_"+std::to_string(a)+"_joint_"+std::to_string(j));
 std::vector<std::vector<double>> states;for(int i=0;i<=200;++i){std::vector<double>q;for(int j=0;j<12;++j)q.push_back((1-i/200.)*c["start"][j].as<double>()+i/200.*c["goal"][j].as<double>());states.push_back(q);}
 std::vector<int>mask;int inter=0,env=0,self=0;
 for(const auto&q:states){auto r=scene.check(names,q,backend);bool cross=false;for(const auto&p:r.pairs)if(p.find("robot_1_")!=std::string::npos&&p.find("robot_2_")!=std::string::npos)cross=true;inter+=cross;env+=r.environment_collision;self+=r.self_collision;mask.push_back((r.self_collision?1:0)+(r.environment_collision?2:0));}
 std::vector<double>times;for(int repeat=0;repeat<5;++repeat){auto t=std::chrono::steady_clock::now();for(const auto&q:states)scene.check(names,q,backend);times.push_back(std::chrono::duration<double>(std::chrono::steady_clock::now()-t).count()/states.size());}
 YAML::Emitter o;o<<YAML::BeginMap<<YAML::Key<<"scenario"<<YAML::Value<<scenario<<YAML::Key<<"backend"<<YAML::Value<<backend<<YAML::Key<<"device"<<YAML::Value<<device<<YAML::Key<<"seconds_per_state"<<YAML::Value<<times<<YAML::Key<<"collision_mask"<<YAML::Value<<mask<<YAML::Key<<"inter_arm_states"<<YAML::Value<<inter<<YAML::Key<<"environment_states"<<YAML::Value<<env<<YAML::Key<<"self_states"<<YAML::Value<<self<<YAML::EndMap;
 std::cout<<o.c_str()<<std::endl;
}
