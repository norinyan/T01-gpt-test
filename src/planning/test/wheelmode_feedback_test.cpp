// 103 实验回放与停稳边界；纯 C++，不启动 ROS 或连接机器人。
#include "local_planning/feedback_stability.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

using namespace local_planning;
void check(bool condition,const std::string & reason) {
  if(!condition) {throw std::runtime_error(reason);}
}
int main(int argc,char ** argv) {
  check(argc==2,"expected recorded CSV path");
  std::ifstream file(argv[1]);check(bool(file),"recording not found");
  std::string line,name,previous;std::getline(file,line);
  FeedbackStability trend(1.,true),stop(2.,true);
  double sum=0.,sum2=0.,raw=0.,raw2=0.;int count=0,settled=0,cases=0;
  auto finish=[&] {
    if(previous.empty()) {return;}
    if(previous.find("baseline")==0) {check(settled>0,previous+": oscillating wheels never qualify pose standstill");}
    else {
      check(count>20,"insufficient hold samples");
      const double mean=sum/count,sd=std::sqrt(std::max(0.,sum2/count-mean*mean));
      const double wheel_sd=std::sqrt(std::max(0.,raw2/count-std::pow(raw/count,2)));
      const double expected=previous.find("015")!=std::string::npos?.173:.199;
      check(std::abs(mean-expected)<.025,previous+": body progress bias");
      check(sd<.75*wheel_sd,previous+": velocity fluctuations not reduced");
      std::cout<<previous<<" estimated="<<mean<<" sd="<<sd<<" wheel_sd="<<wheel_sd<<'\n';
    }
    ++cases;
  };
  while(std::getline(file,line)) {
    std::replace(line.begin(),line.end(),',',' ');std::istringstream row(line);
    FeedbackSample p;std::string wheel;row>>name>>p.t>>p.x>>p.y>>p.yaw>>wheel;p.wheel=std::stod(wheel);
    if(name!=previous) {
      finish();previous=name;trend.reset();stop.reset();sum=sum2=raw=raw2=0.;count=settled=0;
    }
    trend.add(p,true,true);stop.add(p,true,true);
    const auto motion=trend.summary(),stable=stop.summary();
    if(stable.linear_stable && stable.angular_stable) {++settled;}
    if(p.t>=1. && motion.valid && std::isfinite(p.wheel)) {
      double v=motion.vx*std::cos(motion.yaw)+motion.vy*std::sin(motion.yaw);
      if(motion.wheel_count && std::abs(motion.wheel_mean-v)<=.05) {v+=.15*(motion.wheel_mean-v);}
      sum+=v;sum2+=v*v;raw+=p.wheel;raw2+=p.wheel*p.wheel;++count;
    }
  }
  finish();check(cases==4,"recorded cases missing");
  // Signed creep and yaw wrap must survive smoothing; a fresh-data gap resets qualification.
  for(double direction:{-1.,1.}) {
    trend.reset();stop.reset();
    for(int i=0;i<400;++i) {
      const double t=.02*i;
      const double angle=3.14+.003*std::sin(8*t);
      FeedbackSample p{t,direction*.025*t+.004*std::sin(6*std::acos(-1.)*t),0.,std::atan2(std::sin(angle),std::cos(angle)),0.,0.,.1*std::sin(18*t)};
      trend.add(p,true,true);stop.add(p,true,true);
      check(!stop.summary().linear_stable,"sustained creep mistaken for standstill");
    }
    check(direction*trend.summary().vx>.02,"signed body trend lost");
  }
  stop.add({20.,0.,0.,0.,0.,0.},true,true);check(!stop.summary().valid,"stale window reused");
  stop.add({20.02,0.,0.,0.,0.,0.},false,true);check(!stop.summary().valid,"nonzero command did not clear stop window");
  std::cout<<"4 recorded cases, signed creep and freshness checks passed\n";
}
