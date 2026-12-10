// Select the existing model before creating a ROS node. The selected backend
// replaces this process with the original arguments, name and remappings.
#include <ament_index_cpp/get_package_prefix.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_map.hpp>
#include <rcl/remap.h>
#include <rcl_yaml_param_parser/parser.h>
#include <yaml-cpp/yaml.h>
#include "global_planning/robot_model.h"
#include <unistd.h>
#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
std::string backend_model(const std::string & config,const std::string & override_type) {
  if(config.empty()) {throw std::runtime_error("config_dir must be supplied by bringup");}
  const auto document=YAML::LoadFile(config+"/robot.yaml");
  if(!document.IsMap()) {throw std::runtime_error("robot.yaml must contain a mapping");}
  const auto profiles=document["robots"];
  if(!profiles) {
    if(document["model"].as<std::string>()=="differential") {return "pa002";}
    throw std::runtime_error("PA001 requires the company's complete robot profiles");
  }
  const auto profile=global_planning::RobotModel::configuration(document,override_type);
  const auto model=profile["model"].as<std::string>();
  if(model=="ackermann") {return "pa001";}
  if(model=="differential") {return "pa002";}
  throw std::runtime_error("Unknown robot model: "+model);
}

std::map<std::string,rclcpp::Parameter> parameters() {
  const auto context=rclcpp::contexts::get_global_default_context()->get_rcl_context();
  const auto & args=context->global_arguments;auto allocator=rcl_get_default_allocator();
  char * name=nullptr;char * ns=nullptr;
  if(rcl_remap_node_name(nullptr,&args,PLANNING_NODE_NAME,allocator,&name)!=RCL_RET_OK) {
    throw std::runtime_error("Invalid ROS node name remapping");
  }
  const std::string node=name?name:PLANNING_NODE_NAME;
  if(name) {allocator.deallocate(name,allocator.state);}
  if(rcl_remap_node_namespace(nullptr,&args,node.c_str(),allocator,&ns)!=RCL_RET_OK) {
    throw std::runtime_error("Invalid ROS namespace remapping");
  }
  std::string prefix=ns?ns:"/";if(ns) {allocator.deallocate(ns,allocator.state);}
  if(prefix.empty()) {prefix="/";}
  if(prefix.back()!='/') {prefix+='/';}
  const auto fqn=prefix+node;
  rcl_params_t * raw=nullptr;
  if(rcl_arguments_get_param_overrides(&args,&raw)!=RCL_RET_OK) {
    throw std::runtime_error("Invalid ROS parameter overrides");
  }
  std::unique_ptr<rcl_params_t,decltype(&rcl_yaml_node_struct_fini)> owned(raw,rcl_yaml_node_struct_fini);
  std::map<std::string,rclcpp::Parameter> out;
  if(raw) {
    const auto matched=rclcpp::parameter_map_from(raw,fqn.c_str());
    for(const auto & entry:matched) for(const auto & value:entry.second) {out[value.get_name()]=value;}
  }
  return out;
}
}

int main(int argc,char ** argv) {
  try {
    rclcpp::init(argc,argv);
    const auto values=parameters();
    const auto get=[&](const char * key) {
      const auto value=values.find(key);return value==values.end()?std::string{}:value->second.as_string();
    };
    const auto model=backend_model(get("config_dir"),get("robot_type"));
    const std::string public_name=PLANNING_NODE_NAME;
    const auto stem=public_name.substr(0,public_name.size()-5); // remove _node
    const auto path=ament_index_cpp::get_package_prefix(PLANNING_PACKAGE_NAME)+"/lib/"+
      PLANNING_PACKAGE_NAME+"/_"+stem+"_"+model+"_node";
    RCLCPP_INFO(rclcpp::get_logger(PLANNING_NODE_NAME),"Selected %s planning backend",model.c_str());
    rclcpp::shutdown();
    execv(path.c_str(),argv);
    throw std::runtime_error("Cannot execute "+path+": "+std::strerror(errno));
  } catch(const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger(PLANNING_NODE_NAME),"%s",error.what());
    if(rclcpp::ok()) {rclcpp::shutdown();}
    return 1;
  }
}
