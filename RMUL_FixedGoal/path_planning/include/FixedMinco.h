#pragma once
#include "traj_optmizer.hpp"

// All planning quantities here use cells and seconds (10 cells/m).
namespace fixed_trial {
using V = Eigen::Vector2d;
using Samples = std::vector<TrajOpt::Sample>;
constexpr double vmax=5.0, amax=7.0;

// Solve the minimum-jerk interpolation problem through collision-aware anchors.
// Stretch time and re-solve with the SAME boundary derivatives, never clip a
// velocity independently of position. Check extrema over each complete piece.
inline Samples fit(const std::vector<V>& anchors, V velocity, V acceleration) {
    int n=int(anchors.size())-1;
    if(n<1 || velocity.norm()>vmax+.001 || acceleration.norm()>amax+.001) return {};
    Eigen::Matrix<double,2,3> head,tail;
    head<<anchors.front(),velocity,acceleration;
    tail.setZero();
    tail.col(0)=anchors.back();
    Eigen::Matrix2Xd inside(2,n-1);
    Eigen::VectorXd times(n);
    for(int j=0;j<n;++j) {
        if(j) inside.col(j-1)=anchors[j];
        double d=(anchors[j+1]-anchors[j]).norm();
        times[j]=std::max(.45,d/4.2);
        if(j==0 || j==n-1) times[j]+=.42;
    }
    minco::MINCO_S3NU<2> solver;
    solver.setConditions(head,tail,n);
    for(int iter=0;iter<7;++iter) {
        solver.setParameters(inside,times);
        Trajectory<5> poly;
        solver.getTrajectory(poly);
        double factor=1;
        for(int j=0;j<n;++j) {
            if(!poly[j].getCoeffMat().allFinite()) return {};
            factor=std::max({factor,poly[j].getMaxVelRate()/vmax,
                             std::sqrt(poly[j].getMaxAccRate()/amax)});
        }
        if(factor>1.00001) {
            times*=factor*1.025;
            if(times.sum()>120) return {};
            continue;
        }
        int count=int(std::ceil(times.sum()/.035));
        Samples result;
        for(int i=0;i<=count;++i) {
            double t=times.sum()*i/count;
            result.push_back({poly.getPos(t),poly.getVel(t),t});
        }
        return result;
    }
    return {};
}

// Round a visible polyline by pulling corners into adjacent segments.
// Shorter spans constrain overshoot near inner walls.
template<class Valid>
Samples roundRoute(const std::vector<V>& p,V v,V a,Valid valid) {
    if(p.size()<2) return {};
    for(double span:{8.,5.,3.}) {
        std::vector<V> knots{p.front()};
        for(size_t i=1;i<p.size();++i) {
            V d=p[i]-p[i-1];
            int parts=std::max(1,int(std::ceil(d.norm()/span)));
            for(int j=1;j<=parts;++j) {
                V point=p[i-1]+d*(double(j)/parts);
                if(j==parts && i+1<p.size()) {
                    V next=p[i+1]-p[i];
                    point+=.10*(next/std::max(1.,std::ceil(next.norm()/span))-d/parts);
                }
                if((point-knots.back()).norm()>.05) knots.push_back(point);
            }
        }
        knots.back()=p.back();
        auto result=fit(knots,v,a);
        if(!result.empty() && valid(result)) return result;
    }
    return {};
}
}
