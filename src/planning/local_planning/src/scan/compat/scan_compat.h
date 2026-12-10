#pragma once
// Private services for the pinned ROS 1 numerical kernels; no ROS graph access.
#include <chrono>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>
using namespace std;
namespace scan_bridge {
inline thread_local std::function<void()> budget_check;
inline thread_local int iteration_limit=100;
inline void checkBudget(){if(budget_check)budget_check();}
class Duration {double value_;public:explicit Duration(double v):value_(v){}double toSec()const{return value_;}};
class Time {double value_{0};public:Time()=default;explicit Time(double v):value_(v){}
 static Time now(){checkBudget();return Time(std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count());}
 double toSec()const{return value_;}friend Duration operator-(Time a,Time b){return Duration(a.value_-b.value_);}};
class NodeHandle {std::map<std::string,double> parameters_;public:
 explicit NodeHandle(std::map<std::string,double> p):parameters_(std::move(p)){}
 template<class T>void param(const std::string& k,T& value,T fallback){auto i=parameters_.find(k);value=i==parameters_.end()?fallback:static_cast<T>(i->second);}};
inline bool ok(){checkBudget();return true;}
}
#define ROS_ERROR(...) do{std::fprintf(stderr,"SCAN upstream: ");std::fprintf(stderr,__VA_ARGS__);std::fprintf(stderr,"\n");}while(0)
#define ROS_WARN(...) do{std::fprintf(stderr,"SCAN upstream: ");std::fprintf(stderr,__VA_ARGS__);std::fprintf(stderr,"\n");}while(0)
#define ROS_INFO(...) do{}while(0)
