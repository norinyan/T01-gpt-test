#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <vector>

namespace local_planning {
struct FeedbackSample {double t{},x{},y{},yaw{},v{},w{},wheel{NAN};};
struct FeedbackSummary {
  bool valid{},linear_stable{},angular_stable{};
  std::size_t count{};
  double duration{},x{},y{},yaw{},xy_radius_p95{},yaw_radius_p95{};
  double drift_speed{},yaw_drift_rate{},xy_residual_rms{},yaw_residual_rms{};
  double vx{},vy{},v_mean{},wheel_mean{},wheel_min{},wheel_max{},wheel_stddev{};
  std::size_t wheel_count{};
};

// Shared by terminal qualification and the read-only probe. Inputs must already
// refer to one physical frame. Motion evidence gates the window; scatter is
// reported as scatter, never subtracted from the error to a navigation goal.
class FeedbackStability {
public:
  explicit FeedbackStability(double window=1.5,bool pose_only=false):window_(window),pose_only_(pose_only) {}
  void reset() {samples_.clear();cached_={};cached_at_=-1.;}
  void add(const FeedbackSample & p,bool linear_stopped,bool angular_stopped) {
    if(!std::isfinite(p.t+p.x+p.y+p.yaw+p.v+p.w)) {reset();return;}
    if(!samples_.empty() && (p.t<=samples_.back().p.t || p.t-samples_.back().p.t>.10)) {reset();}
    if(!linear_stopped) {reset();return;}
    samples_.push_back({p,angular_stopped});
    while(samples_.size()>1 && (p.t-samples_.front().p.t>window_ || samples_.size()>4096)) {samples_.pop_front();}
  }
  FeedbackSummary summary() const {
    if(samples_.empty()) {return {};}
    const double now=samples_.back().p.t;
    if(cached_at_>=0. && now-cached_at_<.02) {return cached_;}
    auto full=compute(samples_.front().p.t),recent=compute(now-(pose_only_?1.:.5));
    // Use correlated-sample scatter conservatively: do not claim a tiny
    // confidence interval just because localization publishes at high rate.
    auto no_drift=[&](const FeedbackSummary & s) {
      return s.valid && s.drift_speed*s.duration<=.01*s.duration+3*std::max(s.xy_residual_rms,full.xy_residual_rms);
    };
    full.linear_stable=no_drift(full) && no_drift(recent);
    bool quiet=true;
    for(const auto & p:samples_) {quiet=quiet && p.angular_stopped && std::abs(p.p.w)<.01;}
    full.angular_stable=full.valid && recent.valid && quiet &&
      std::abs(full.yaw_drift_rate)*full.duration<=.01*full.duration+3*full.yaw_residual_rms &&
      std::abs(recent.yaw_drift_rate)*recent.duration<=.01*recent.duration+3*std::max(recent.yaw_residual_rms,full.yaw_residual_rms);
    if(pose_only_) {
      // Balancing wheels/instantaneous twist may oscillate at rest. A fixed
      // drift bound must still reject sustained creep, even with large noise.
      full.linear_stable=full.duration>=1.8 && recent.valid && full.drift_speed<=.005 &&
        recent.drift_speed<=.005 && full.xy_radius_p95<=.035 && recent.xy_radius_p95<=.035;
      full.angular_stable=full.duration>=1.8 && recent.valid &&
        std::abs(full.yaw_drift_rate)<=.01 && std::abs(recent.yaw_drift_rate)<=.01 &&
        full.yaw_radius_p95<=.02 && recent.yaw_radius_p95<=.02;
    }
    cached_at_=now;cached_=full;return full;
  }
  FeedbackSummary recent(double window) const {
    return samples_.empty()?FeedbackSummary{}:compute(samples_.back().p.t-window);
  }
private:
  struct Entry {FeedbackSample p;bool angular_stopped;};
  static double wrap(double a) {return std::atan2(std::sin(a),std::cos(a));}
  static double quantile(std::vector<double> v,double fraction) {
    if(v.empty()) {return 0.;}
    const auto index=std::size_t(std::floor(fraction*(v.size()-1)));
    std::nth_element(v.begin(),v.begin()+index,v.end());return v[index];
  }
  FeedbackSummary compute(double since) const {
    FeedbackSummary s;std::vector<double> times,xs,ys,angles;
    double last=0.,angle=0.,origin=0.;
    for(const auto & entry:samples_) {
      const auto & p=entry.p;if(p.t<since) {continue;}
      if(times.empty()) {origin=p.t;angle=p.yaw;}else {angle+=wrap(p.yaw-last);}
      last=p.yaw;times.push_back(p.t-origin);xs.push_back(p.x);ys.push_back(p.y);angles.push_back(angle);
      s.v_mean+=p.v;
      if(std::isfinite(p.wheel)) {
        if(s.wheel_count++==0) {s.wheel_min=s.wheel_max=p.wheel;}
        s.wheel_min=std::min(s.wheel_min,p.wheel);s.wheel_max=std::max(s.wheel_max,p.wheel);
        s.wheel_mean+=p.wheel;s.wheel_stddev+=p.wheel*p.wheel;
      }
    }
    s.count=times.size();if(s.count<2) {return s;}
    s.duration=times.back();s.valid=s.duration>=.3-1e-6;
    s.x=quantile(xs,.5);s.y=quantile(ys,.5);s.yaw=wrap(quantile(angles,.5));
    std::vector<double> radii,errors;
    double sum_t=0.,sum_tt=0.,sum_x=0.,sum_y=0.,sum_a=0.,sum_tx=0.,sum_ty=0.,sum_ta=0.;
    for(std::size_t i=0;i<s.count;++i) {
      const double t=times[i];sum_t+=t;sum_tt+=t*t;
      sum_x+=xs[i];sum_y+=ys[i];sum_a+=angles[i];sum_tx+=t*xs[i];sum_ty+=t*ys[i];sum_ta+=t*angles[i];
      radii.push_back(std::hypot(xs[i]-s.x,ys[i]-s.y));errors.push_back(std::abs(wrap(angles[i]-s.yaw)));
    }
    s.xy_radius_p95=quantile(radii,.95);s.yaw_radius_p95=quantile(errors,.95);
    const double n=double(s.count),denominator=n*sum_tt-sum_t*sum_t;
    s.v_mean/=n;
    if(denominator<=1e-12) {s.valid=false;return s;}
    const double vx=(n*sum_tx-sum_t*sum_x)/denominator,vy=(n*sum_ty-sum_t*sum_y)/denominator;
    s.vx=vx;s.vy=vy;s.drift_speed=std::hypot(vx,vy);s.yaw_drift_rate=(n*sum_ta-sum_t*sum_a)/denominator;
    if(s.wheel_count) {
      s.wheel_mean/=s.wheel_count;
      s.wheel_stddev=std::sqrt(std::max(0.,s.wheel_stddev/s.wheel_count-s.wheel_mean*s.wheel_mean));
    }
    const double x0=(sum_x-vx*sum_t)/n,y0=(sum_y-vy*sum_t)/n,a0=(sum_a-s.yaw_drift_rate*sum_t)/n;
    for(std::size_t i=0;i<s.count;++i) {
      const double dx=xs[i]-x0-vx*times[i],dy=ys[i]-y0-vy*times[i],da=angles[i]-a0-s.yaw_drift_rate*times[i];
      s.xy_residual_rms+=dx*dx+dy*dy;s.yaw_residual_rms+=da*da;
    }
    s.xy_residual_rms=std::sqrt(s.xy_residual_rms/n);s.yaw_residual_rms=std::sqrt(s.yaw_residual_rms/n);return s;
  }
  std::deque<Entry> samples_;
  mutable FeedbackSummary cached_;
  mutable double cached_at_{-1.};
  double window_;bool pose_only_;
};
} // namespace local_planning
