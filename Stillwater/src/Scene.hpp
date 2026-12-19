#pragma once
#include "Water.hpp"
#include <simd/simd.h>

namespace still {
using F=simd_float4;
inline F pack(V v,double w=0){return {float(v.x),float(v.y),float(v.z),float(w)};}
struct Camera {
    F right,top,look,eye;
    F water,depth,deep,bright,contrast;
};
struct Palette {
    V deep,water,bright,contrast;
};
struct Bell {
    F pos,u,n,v,flex,ink,edge,code;
};
struct Filament { F start,end,ink; };
struct Form {
    std::vector<F> grid;
    std::vector<unsigned> triangles;
    explicit Form(int detail);
};
struct Scene {
    Camera camera;
    std::vector<Bell> bells[3];
    std::vector<F> guides;
    std::vector<Filament> filaments;
    void build(const World&,const Input&,int width,int height);
private:
    double fraction,now;
    View view;
    V focalPoint;
    bool nerves;
    double visibility(V p,double r)const;
    void line(V a,V b,double radius,V ink,double light);
    void showPool(const Pool&,const Creature&,V origin,Basis axes,double scale,double alpha,bool aboard,const Palette&);
    void animal(const Creature&,V origin,Basis axes,double scale,double alpha,int kind,const Palette&);
};
}
