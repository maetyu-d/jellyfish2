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
                if(!std::isfinite(simd_length(v.normal.xyz))) return 4;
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
