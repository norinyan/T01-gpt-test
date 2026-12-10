#pragma once
#include "local_planning/scan.h"
#include <deque>

namespace local_planning {
// Commands are stamped when published. Scheduling lead and actuator delay
// describe different clocks; forecasting must never shift the handover clock.
class CommandHistory {
public:
  void clear() {commands_.clear();}
  void add(double t,Command command) {
    if(!commands_.empty() && t<commands_.back().t) {clear();}
    commands_.push_back({t,{},command});
    while(commands_.size()>1 && commands_[1].t<t-3.) {commands_.pop_front();}
  }
  Command at(double t,Command unknown) const {
    for(auto i=commands_.rbegin();i!=commands_.rend();++i) {
      if(i->t<=t+1e-8) {return i->command;}
    }
    // Missing pre-takeover history is not evidence that the chassis stopped.
    return unknown;
  }
private:
  std::deque<Sample> commands_;
};
} // namespace local_planning
