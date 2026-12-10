#pragma once
#include <Eigen/Core>
#include <array>
#include <cmath>

namespace scan_reference {
// Optional vehicle costs on the same cubic spline optimized by SCAN.
struct AckermannCurveCost {
  double wheelbase{0}, minimum_radius{0}, steering_rate{0};
  // Optional temporal limits. Knot intervals are seconds: speed is the 3D
  // norm; longitudinal/lateral accelerations use the vehicle's XY frame.
  double max_speed{0}, acceleration{0}, deceleration{0}, lateral_acceleration{0};
  double evaluate(const Eigen::MatrixXd& q,double knot,Eigen::MatrixXd& gradient)const {
    if(minimum_radius<=0)return 0.;
    // 曲率是软约束，L-BFGS 收敛后仍可能略超目标；目标取硬上限的 97%（原 99.5%），
    // 留出余量，使结果落在 allocate_time 的硬检查（1/最小转弯半径）以内。实车 2026-11-11 曾超出 0.2%～3%。
    double cost=0.;const double bound=.97/minimum_radius,rate=.99*steering_rate;
    const double inverse_knot2=1/(knot*knot);
    const std::array<double,4> dj{{-1,3,-3,1}};
    for(int segment=0;segment+3<q.cols();++segment){
      // Differentiate the cubic once per span in local coordinates. Its
      // third derivative is constant; the first two are polynomials in u.
      const Eigen::Vector3d origin=q.col(segment+1);
      const Eigen::Vector3d left=q.col(segment)-origin,right=q.col(segment+2)-origin,next=q.col(segment+3)-origin;
      const Eigen::Vector3d first=.5*(right-left),second0=left+right,third=-left-3*right+next;
      for(int sample=0;sample<=8;++sample){
        const double u=sample*.125;
        const std::array<double,4> dv{{-.5*(1-u)*(1-u),1.5*u*u-2*u,-1.5*u*u+u+.5,.5*u*u}};
        const std::array<double,4> da{{1-u,3*u-2,1-3*u,u}};
        const Eigen::Vector3d derivative=first+u*(second0+.5*u*third),second=second0+u*third;
        const double norm=derivative.norm();
        if(max_speed>0&&norm>max_speed*knot){
          const double excess=norm/knot-max_speed;
          cost+=excess*excess;
          for(int k=0;k<4;++k)gradient.col(segment+k)+=2*excess*dv[k]*derivative/(norm*knot);
        }
        const Eigen::Vector2d v=derivative.head<2>(),a=second.head<2>();
        const double speed2=v.squaredNorm();
        if(speed2<1e-12)continue;
        const double speed=std::sqrt(speed2),dot=v.dot(a),normal=v.x()*a.y()-v.y()*a.x();
        const double longitudinal=dot/speed*inverse_knot2;
        double longitudinal_excess=0;
        if(acceleration>0&&longitudinal>acceleration)longitudinal_excess=longitudinal-acceleration;
        else if(deceleration>0&&longitudinal< -deceleration)longitudinal_excess=longitudinal+deceleration;
        if(longitudinal_excess!=0){
          const Eigen::Vector2d d_v=(a/speed-dot*v/(speed2*speed))*inverse_knot2;
          const Eigen::Vector2d d_a=v/speed*inverse_knot2;
          cost+=longitudinal_excess*longitudinal_excess;
          for(int k=0;k<4;++k)gradient.col(segment+k).head<2>()+=2*longitudinal_excess*(dv[k]*d_v+da[k]*d_a);
        }
        const double lateral=normal/speed*inverse_knot2;
        if(lateral_acceleration>0&&std::abs(lateral)>lateral_acceleration){
          const double excess=std::abs(lateral)-lateral_acceleration;
          const Eigen::Vector2d d_v=(Eigen::Vector2d(a.y(),-a.x())/speed-normal*v/(speed2*speed))*inverse_knot2;
          const Eigen::Vector2d d_a(-v.y()/speed*inverse_knot2,v.x()/speed*inverse_knot2);
          cost+=excess*excess;
          for(int k=0;k<4;++k)gradient.col(segment+k).head<2>()+=2*excess*std::copysign(1.,lateral)*(dv[k]*d_v+da[k]*d_a);
        }
        // Exact curvature above the standstill threshold. A fixed additive
        // speed bias would hide sharp bends at small temporal derivatives.
        const double denominator=speed2*speed,cross=v.x()*a.y()-v.y()*a.x(),curvature=cross/denominator;
        const double excess=std::abs(curvature)-bound;
        const Eigen::Vector2d jerk=third.head<2>();
        const double cross_jerk=v.x()*jerk.y()-v.y()*jerk.x(),denominator5=denominator*speed2;
        const double curvature_derivative=rate>0?cross_jerk/denominator-3*cross*dot/denominator5:0.;
        const double steering_denominator=1+wheelbase*wheelbase*curvature*curvature;
        const double change=rate>0?wheelbase*curvature_derivative/(steering_denominator*knot):0.;
        const double violation=rate>0?std::abs(change)-rate:0.;
        // An inactive hinge contributes neither cost nor gradient. Avoid
        // constructing curvature Jacobians for the common feasible samples.
        if(excess<=0&&violation<=0)continue;
        const Eigen::Vector2d dk_v=Eigen::Vector2d(a.y(),-a.x())/denominator-3*cross*v/(denominator*speed2);
        const Eigen::Vector2d dk_a(-v.y()/denominator,v.x()/denominator);
        Eigen::Matrix<double,2,4> dk;
        for(int k=0;k<4;++k)dk.col(k)=dv[k]*dk_v+da[k]*dk_a;
        if(excess>0){cost+=excess*excess;for(int k=0;k<4;++k)gradient.col(segment+k).head<2>()+=2*excess*std::copysign(1.,curvature)*dk.col(k);}
        if(violation>0){
          // Differentiate the same cubic analytically. Adjacent steering
          // angle differences can miss the rate peak inside a span.
          const double denominator7=denominator5*speed2;
          const Eigen::Vector2d dg_v=Eigen::Vector2d(jerk.y(),-jerk.x())/denominator-3*cross_jerk*v/denominator5
            -3*(Eigen::Vector2d(a.y(),-a.x())*dot+cross*a)/denominator5+15*cross*dot*v/denominator7;
          const Eigen::Vector2d dg_a=-3*(Eigen::Vector2d(-v.y(),v.x())*dot+cross*v)/denominator5;
          const Eigen::Vector2d dg_j(-v.y()/denominator,v.x()/denominator);
          const double direct=wheelbase/(steering_denominator*knot);
          const double curvature_term=2*wheelbase*wheelbase*wheelbase*curvature*curvature_derivative/(steering_denominator*steering_denominator*knot);
          cost+=violation*violation;
          for(int k=0;k<4;++k)gradient.col(segment+k).head<2>()+=2*violation*std::copysign(1.,change)
            *(direct*(dv[k]*dg_v+da[k]*dg_a+dj[k]*dg_j)-curvature_term*dk.col(k));
        }
      }
    }
    return cost;
  }
};
} // namespace scan_reference
