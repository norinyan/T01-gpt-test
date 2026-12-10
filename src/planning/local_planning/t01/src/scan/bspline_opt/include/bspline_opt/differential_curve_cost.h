#pragma once
#include <Eigen/Core>
#include <array>
#include <cmath>

namespace scan_reference {
// Differential-drive moving-curve costs. No minimum radius or wheel steering
// exists here: omega and angular acceleration have independent SI limits.
// Standstill orientation segments are represented outside this XY spline.
struct DifferentialCurveCost {
  double max_speed{},acceleration{},deceleration{},lateral_acceleration{};
  double max_yaw_rate{},angular_acceleration{},angular_deceleration{};
  double evaluate(const Eigen::MatrixXd & q,double knot,Eigen::MatrixXd & gradient) const {
    double cost=0.;
    const double inv=1/knot,inv2=inv*inv;
    const std::array<double,4> dj{{-1,3,-3,1}};
    struct AngularSample {
      double time{},omega{};
      int span{};
      std::array<double,4> dv{},da{};
      Eigen::Vector2d gv=Eigen::Vector2d::Zero(),ga=Eigen::Vector2d::Zero();
    } previous;
    bool have_previous=false;
    for(int span=0;span+3<q.cols();++span) {
      const Eigen::Vector2d origin=q.col(span+1).head<2>();
      const Eigen::Vector2d left=q.col(span).head<2>()-origin,right=q.col(span+2).head<2>()-origin,next=q.col(span+3).head<2>()-origin;
      const Eigen::Vector2d first=.5*(right-left),second0=left+right,third=-left-3*right+next;
      for(int sample=0;sample<=6;++sample) {
        const double u=sample/6.;
        const std::array<double,4> dv{{-.5*(1-u)*(1-u),1.5*u*u-2*u,-1.5*u*u+u+.5,.5*u*u}};
        const std::array<double,4> da{{1-u,3*u-2,1-3*u,u}};
        const Eigen::Vector2d v=first+u*(second0+.5*u*third),a=second0+u*third,j=third;
        const double n=v.squaredNorm();
        if(n<1e-12) {continue;}
        const double speed=std::sqrt(n),dot=v.dot(a),cross=v.x()*a.y()-v.y()*a.x();
        auto add=[&](double value,double bound,const Eigen::Vector2d & gv,const Eigen::Vector2d & ga,const Eigen::Vector2d & gj) {
          if(bound<=0 || std::abs(value)<=bound) {return;}
          const double error=std::abs(value)-bound,scale=2*error*std::copysign(1.,value);
          cost+=error*error;
          for(int k=0;k<4;++k) {gradient.col(span+k).head<2>()+=scale*(dv[k]*gv+da[k]*ga+dj[k]*gj);}
        };
        add(speed*inv,max_speed,v/speed*inv,Eigen::Vector2d::Zero(),Eigen::Vector2d::Zero());
        const double longitudinal=dot/speed*inv2;
        add(longitudinal,longitudinal>=0?acceleration:deceleration,
          (a/speed-dot*v/(n*speed))*inv2,v/speed*inv2,Eigen::Vector2d::Zero());
        const Eigen::Vector2d cv(a.y(),-a.x()),ca(-v.y(),v.x());
        add(cross/speed*inv2,lateral_acceleration,
          (cv/speed-cross*v/(n*speed))*inv2,ca/speed*inv2,Eigen::Vector2d::Zero());
        const double omega=cross/n*inv;
        const Eigen::Vector2d omega_gv=(cv/n-2*cross*v/(n*n))*inv,omega_ga=ca/n*inv;
        add(omega,max_yaw_rate,omega_gv,omega_ga,Eigen::Vector2d::Zero());
        const double h=v.x()*j.y()-v.y()*j.x();
        const double alpha=(h/n-2*cross*dot/(n*n))*inv2;
        const Eigen::Vector2d gv=(Eigen::Vector2d(j.y(),-j.x())/n-2*h*v/(n*n)
          -2*(cv*dot+cross*a)/(n*n)+8*cross*dot*v/(n*n*n))*inv2;
        const Eigen::Vector2d ga=-2*(ca*dot+cross*v)/(n*n)*inv2;
        const Eigen::Vector2d gj=ca/n*inv2;
        // Decreasing |omega| uses the braking bound; increasing it uses the
        // acceleration bound. At zero the new direction must accelerate.
        add(alpha,omega*alpha<0.?angular_deceleration:angular_acceleration,gv,ga,gj);
        const double time=(span+u)*knot;
        if(have_previous && time>previous.time+1e-12 && previous.omega*omega<0. &&
          angular_acceleration>0. && angular_deceleration>0.) {
          // A sampled sign reversal must have enough time to brake the old
          // rotation to zero, then accelerate in the new direction.
          const double required=std::abs(previous.omega)/angular_deceleration+
            std::abs(omega)/angular_acceleration;
          const double error=required-(time-previous.time);
          if(error>0.) {
            cost+=error*error;
            const double before=2*error*std::copysign(1.,previous.omega)/angular_deceleration;
            const double after=2*error*std::copysign(1.,omega)/angular_acceleration;
            for(int k=0;k<4;++k) {
              gradient.col(previous.span+k).head<2>()+=before*(previous.dv[k]*previous.gv+previous.da[k]*previous.ga);
              gradient.col(span+k).head<2>()+=after*(dv[k]*omega_gv+da[k]*omega_ga);
            }
          }
        }
        previous={time,omega,span,dv,da,omega_gv,omega_ga};have_previous=true;
      }
    }
    return cost;
  }
};
} // namespace scan_reference
