#pragma once
#include "World.hpp"

namespace pelagic {
// Simulation seconds. All envelopes reach zero with zero slope before wrap.
struct Tide {
    double migration, storm, sleep, shadow, chorus;
};
inline Tide tideAt(double time) {
    double t=std::fmod(time,540.);
    auto front=[&](double start,double rise,double end) {
        return smooth(start,start+rise,t)*(1.-smooth(end-rise,end,t));
    };
    return {front(0,38,144),front(138,45,278),front(325,48,466),
            front(226,44,344),front(24,22,103)+front(448,26,535)};
}

// Divert the streamline around a soft obstacle. The transverse displacement
// vanishes smoothly downstream, so separated lanes rejoin their own crest.
inline Vec3 diversion(Vec3 gap,Vec3 axis,double radius,Vec3 side) {
    double r2=dot(gap,gap)/(radius*radius);
    if(r2>=6.25) return {};
    Vec3 transverse=gap-axis*dot(axis,gap)+side*(.14*radius);
    return transverse*((1.-smooth(.16,6.25,r2))*radius/
                       std::sqrt(dot(transverse,transverse)+.06*radius*radius));
}
}
