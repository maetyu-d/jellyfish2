#include "Medusa.hpp"
#include <cstdio>
using namespace pelagic;

int main() {
    for(int shape=0;shape<shapeCount;++shape) {
        for(bool host:{false,true}) for(auto lod:{Detail::distant,Detail::middle,Detail::close}) {
            const auto& mesh=medusaMesh(shape,lod,host);
            if(mesh.indices.empty()) return 1;
            for(auto i:mesh.indices) if(i>=mesh.vertices.size()) return 2;
            for(const auto& v:mesh.vertices) {
                if(v.position.w!=int(Tissue::bell) && v.position.w!=int(Tissue::water)) return 3;
                if(host && v.position.w==int(Tissue::water) &&
                   std::hypot(v.position.x,v.position.y)<.23) return 8;
                if(!std::isfinite(simd_length(v.normal.xyz))) return 4;
            }
        }
        // Track the skin for several complete strokes, including phase
        // wraps. Bound acceleration in rest radii per display second squared.
        for(int k=0;k<12;++k) {
            Vec3 previous{}, velocity{};
            for(int frame=0;frame<1800;++frame) {
                double t=frame*.72/60.;
                auto pose=swimPose(t*.87+shape,t*.7+shape);
                auto point=bellContact(shape,tau*k/12.,.2+.32*(k%5),pose,{});
                auto next=(point-previous)*60.;
                if(frame>1 && !(length(next-velocity)*60.<.13)) {
                    std::fprintf(stderr,"Abrupt skin motion on shape %d at frame %d\n",shape,frame);
                    return 9;
                }
                previous=point;
                velocity=next;
            }
        }
        // The host aperture must still surround the navigation axis
        // through both the slow shape change and the faster contraction.
        const auto& mesh=medusaMesh(shape,Detail::middle,true);
        for(int frame=0;frame<180;++frame) {
            auto pose=swimPose(frame*.21,frame*.35);
            auto seam=bellContact(shape,0,.73,pose,{})-bellContact(shape,tau,.73,pose,{});
            if(!(length(seam)<1.e-5)) return 5;
            double winding=0;
            Vec3 last{};
            for(const auto& v:mesh.vertices) {
                if(v.position.w!=int(Tissue::bell) || v.coord.y!=2.f) continue;
                float u=optics::sectionIndex(v);
                int i=std::min(int(u),sectionCount-2);
                Vec3 p=unpack(optics::skin(v,pose[i],pose[i+1],u-i,{}).p);
                p.z=0;
                if(!(length(p)>.035)) return 6;
                if(length(last)>0) winding+=std::atan2(cross(last,p).z,dot(last,p));
                last=p;
            }
            if(std::abs(winding-tau)>1.e-4) return 7;
        }
    }
}
