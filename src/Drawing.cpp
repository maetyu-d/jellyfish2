#include "Game.hpp"
#include <stdexcept>

namespace pelagic {
Context bitmap(int width,int height) {
    auto space=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    Context ctx(CGBitmapContextCreate(nullptr,width,height,8,0,space,
                 kCGImageAlphaPremultipliedFirst | kCGBitmapByteOrder32Little));
    CGColorSpaceRelease(space);
    if(!ctx) throw std::runtime_error("Could not allocate the drawing surface");
    return ctx;
}
Image snapshot(CGContextRef ctx) { return Image(CGBitmapContextCreateImage(ctx),CGImageRelease); }

namespace {
struct Light { Float4 sum; float density, playerDensity=0; };
struct Point { Float3 p; Light light; simd_float2 uv; };
struct Projected { simd_float2 pos; Light light; float invZ; simd_float2 uvOverZ; };
using Backdrop=optics::SkyLayers;
Light scatter(Float3 colour,float alpha,float z) {
    alpha=std::clamp(alpha,0.f,.996f);
    float w=alpha*(.35f+.65f*alpha)*std::clamp(1.f/(.24f+.14f*z*z),.075f,4.f);
    return {{colour.x*w,colour.y*w,colour.z*w,w},-std::log1p(-alpha)};
}
Light blend(Light a,Light b,float t) {
    return {a.sum+(b.sum-a.sum)*t,a.density+(b.density-a.density)*t};
}

class Raster {
public:
    Raster(int width,int height,const Frame& frame,std::vector<Light>& pixels,std::vector<Backdrop>& skies)
        : w(width),h(height),f(frame),image(pixels),background(skies) { image.assign(size_t(w)*h,Light{}); }

    void draw(const Medusa& a) {
        const float nearZ=float(f.nearPlane);
        Detail detail=a.detail==Detail::close?Detail::middle:Detail::distant;
        const auto& mesh=medusaMesh(a.shape,a.interior>0 ? a.detail : detail,a.passage);
        const auto& pose=f.poses[a.poseIndex];
        Float3 centre=pack(a.centre).xyz, fog=pack(f.fog).xyz;
        simd_float3x3 axes={pack(a.axes[0]).xyz,pack(a.axes[1]).xyz,pack(a.axes[2]).xyz};
        points.clear();
        points.reserve(mesh.vertices.size());
        for(const auto& v:mesh.vertices) {
            float height=optics::sectionIndex(v);
            int k=std::min(int(height),sectionCount-2);
            auto skin=optics::skin(v,pose[k],pose[k+1],height-k,a.flex,a.organ,a.core);
            Float3 p=centre+simd_mul(axes,skin.p)*float(a.scale);
            if (int(v.position.w)==int(Tissue::tentacle)) {
                float pixelSize=std::max(p.z,0.f)/float(a.scale*f.focal);
                p+=simd_mul(axes,skin.n)*float(a.scale)*optics::filamentExpansion(pixelSize,v.coord.y);
            }
            auto gel=optics::shade(simd_mul(axes,skin.n),-p,pack(f.light).xyz,v.coord,int(v.position.w),bellLobes(a.shape),a.drift,
                                   pack(a.colour.water).xyz,pack(a.colour.bright).xyz,pack(a.colour.contrast).xyz,float(a.worldPhase),float(a.observation),float(a.interior),a.foreground,{0.f,0.f});
            float depth=simd_length(p);
            float fogRange=depth*(1.f+float(a.interior)*(1.f/float(a.scale)-1.f));
            float clarity=1.f/(1.f+.085f*fogRange*fogRange);
            float nearTissue=optics::ease(.09f,.55f,depth/float(a.scale));
            float alpha=gel.w*nearTissue*optics::ease(1.08f,8.f,depth/nearZ)*(.20f+.80f*clarity);
            auto light=scatter(optics::blend(fog,gel.xyz,clarity),alpha,depth);
            float proximity=std::clamp(14.f*nearZ/std::max(depth,nearZ),.035f,1.f);
            points.push_back({p,{light.sum*(float(a.opacity)*proximity),light.density*float(a.opacity)},v.coord.xy});
        }
        for(size_t i=0;i<mesh.indices.size();i+=3) {
            int tissue=int(mesh.vertices[mesh.indices[i]].position.w);
            Point tri[]={points[mesh.indices[i]],points[mesh.indices[i+1]],points[mesh.indices[i+2]]};
            clippedTriangle(tri,&a,tissue);
        }
    }

    void currents() {
        for(size_t i=0;i<f.currents.size();i+=3) {
            Point tri[3];
            for(unsigned k=0;k<3;++k) {
                const auto& v=f.currents[i+k];
                tri[k]={v.positionPhase.xyz,{v.tintAcross,0},{v.tintAcross.w,v.positionPhase.w}};
            }
            clippedTriangle(tri,nullptr,-1);
        }
    }

    void drawSkies() {
        background.assign(size_t(w)*h,Backdrop{});
        float focalX=float(f.focal*w/f.width),focalY=float(f.focal*h/f.height);
        if(f.skies.empty()) return;
        for(int y=0;y<h;++y) for(int x=0;x<w;++x) {
            simd_float2 uv={(x+.5f)/w,(y+.5f)/h};
            unsigned tile=unsigned(uv.y*f.skyRows)*f.skyColumns+unsigned(uv.x*f.skyColumns);
            simd_float2 ndc=(uv*2.f-1.f)*simd_float2{1,-1};
            Float3 ray={(x+.5f-w*.5f)/focalX,(h*.5f-y-.5f)/focalY,1.f};
            background[size_t(y)*w+x]=optics::resolveSky(f.skies.data(),f.skyIndices.data(),f.skyTiles[tile],
                                                        ndc,ray,1.f/focalY);
        }
    }

    void resolve(CGContextRef ctx) const {
        // Detach any image retained by the presentation layer before writing its successor.
        CGContextClearRect(ctx,CGRectMake(0,0,w,h));
        auto* bytes=static_cast<uint8_t*>(CGBitmapContextGetData(ctx));
        size_t stride=CGBitmapContextGetBytesPerRow(ctx);
        auto centre=pack(f.waterCentre).xyz,edge=pack(f.waterEdge).xyz;
        for(int y=0;y<h;++y) {
            uint8_t* row=bytes+stride*y;
            for(int x=0;x<w;++x) {
                const Light& pixel=image[size_t(y)*w+x];
                float dx=x+.5f-w*.5f,dy=y+.5f-h*.5f;
                float r=std::min(1.f,std::sqrt(dx*dx+dy*dy)/(std::max(w,h)*.72f));
                auto water=optics::blend(centre,edge,r);
                auto sky=background[size_t(y)*w+x].colour;
                water=sky.xyz+water*(1.f-sky.w);
                auto colour=optics::blend(water,pixel.sum.xyz/std::max(pixel.sum.w,.00001f),
                                          1.f-std::exp(-pixel.density));
                for(int i=0;i<3;++i) row[4*x+i]=uint8_t(255*optics::sat(colour[2-i])+.5f);
                row[4*x+3]=255;
            }
        }
        // Use logical pixel coordinates even on a reduced resolution bitmap.
        float sx=float(f.width/w),sy=float(f.height/h);
        for(size_t index=0;index<f.signals.size();++index) {
            const auto& trace=f.signals[index];
            float margin=optics::traceMargin(trace);
            auto lo=simd_min(trace.a.xy,trace.b.xy)-margin;
            auto hi=simd_max(trace.a.xy,trace.b.xy)+margin;
            int x0=std::max(0,int(lo.x/sx)),x1=std::min(w,int(hi.x/sx)+1);
            int y0=std::max(0,int(lo.y/sy)),y1=std::min(h,int(hi.y/sy)+1);
            for(int y=y0;y<y1;++y) for(int x=x0;x<x1;++x) {
                const auto& sky=background[size_t(y)*w+x];
                const auto& pixel=image[size_t(y)*w+x];
                simd_float2 veil{};
                if(index<f.residentSignals) veil={pixel.density,pixel.playerDensity};
                auto ink=optics::traceLight(trace,{(x+.5f)*sx,(y+.5f)*sy},sky.distance,sky.weight,veil);
                auto* dst=bytes+stride*y+4*x;
                for(int i=0;i<3;++i)
                    dst[i]=uint8_t(std::min(255.f,255*ink[2-i]+(1.f-ink.w)*dst[i]+.5f));
            }
        }
    }
private:
    void clippedTriangle(const Point (&tri)[3],const Medusa* swimmer,int tissue) {
        const float nearZ=float(f.nearPlane);
        auto vertex=[&](Point q) {
            auto p=project(q);
            if(!swimmer) p.light.sum*=p.invZ;
            return p;
        };
        if(tri[0].p.z>=nearZ && tri[1].p.z>=nearZ && tri[2].p.z>=nearZ) {
            triangle(vertex(tri[0]),vertex(tri[1]),vertex(tri[2]),swimmer,tissue);
            return;
        }
        Projected clipped[4];
        int count=0;
        for(int j=0;j<3;++j) {
            Point x=tri[j],y=tri[(j+1)%3];
            bool front=x.p.z>=nearZ;
            if(front) clipped[count++]=vertex(x);
            if(front!=(y.p.z>=nearZ)) {
                float t=(nearZ-x.p.z)/(y.p.z-x.p.z);
                Point hit{x.p+(y.p-x.p)*t,blend(x.light,y.light,t),x.uv+(y.uv-x.uv)*t};
                hit.p.z=nearZ;
                clipped[count++]=vertex(hit);
            }
        }
        for(int j=2;j<count;++j) triangle(clipped[0],clipped[j-1],clipped[j],swimmer,tissue);
    }
    Projected project(Point q) const {
        float z=float(f.focal)/q.p.z;
        return {{float(w*.5+z*q.p.x*w/f.width),float(h*.5-z*q.p.y*h/f.height)},q.light,1.f/q.p.z,q.uv/q.p.z};
    }
    static float cross2(simd_float2 a,simd_float2 b) {return a.x*b.y-a.y*b.x;}
    void triangle(Projected a,Projected b,Projected c,const Medusa* swimmer=nullptr,int tissue=-1) {
        float area=cross2(b.pos-a.pos,c.pos-a.pos);
        if(std::abs(area)<1.e-6f) return;
        simd_float2 lo=simd_min(a.pos,simd_min(b.pos,c.pos)),hi=simd_max(a.pos,simd_max(b.pos,c.pos));
        if(hi.x<0||hi.y<0||lo.x>=w||lo.y>=h) return;
        int x0=int(std::clamp(lo.x,0.f,float(w-1))),x1=int(std::clamp(hi.x,0.f,float(w-1)));
        int y0=int(std::clamp(lo.y,0.f,float(h-1))),y1=int(std::clamp(hi.y,0.f,float(h-1)));
        simd_float2 ab=(b.pos-a.pos)/area,ac=(c.pos-a.pos)/area;
        // Perspective-correct UV gradients give the CPU material the same
        // pixel-sized filter as the fragment shader, including clipped faces.
        auto ub=b.uvOverZ-a.uvOverZ,uc=c.uvOverZ-a.uvOverZ;
        auto duDx=ub*ac.y-uc*ab.y,duDy=uc*ab.x-ub*ac.x;
        float zb=b.invZ-a.invZ,zc=c.invZ-a.invZ;
        float dzDx=zb*ac.y-zc*ab.y,dzDy=zc*ab.x-zb*ac.x;
        float interior=swimmer && tissue!=int(Tissue::water) ? float(swimmer->interior) : 0.f;
        float lobes=swimmer?float(bellLobes(swimmer->shape)):0.f;
        for(int y=y0;y<=y1;++y) {
            simd_float2 offset=simd_float2{float(x0)+.5f,float(y)+.5f}-a.pos;
            float u=cross2(offset,ac),v=cross2(ab,offset);
            for(int x=x0;x<=x1;++x,u+=ac.y,v-=ab.y) {
                float t=1.f-u-v;
                if(t<0||u<0||v<0) continue;
                auto& dst=image[size_t(y)*w+x];
                auto& sky=background[size_t(y)*w+x];
                float z=1.f/(t*a.invZ+u*b.invZ+v*c.invZ);
                float dx=float((x+.5-w*.5)*f.width/(w*f.focal));
                float dy=float((y+.5-h*.5)*f.height/(h*f.focal));
                float range=z*std::sqrt(1.f+dx*dx+dy*dy);
                float visibility=interior>0 ? optics::membraneTransmission(range,sky.distance,sky.weight,sky.owner,swimmer->wallOwner,interior)
                                            : optics::skyTransmission(range,sky.distance,sky.weight);
                if(visibility<=0.f) continue;
                auto light=a.light.sum*t+b.light.sum*u+c.light.sum*v;
                auto uv=(a.uvOverZ+ub*u+uc*v)*z;
                auto footprint=(simd_abs(duDx-uv*dzDx)+simd_abs(duDy-uv*dzDy))*z;
                if(!swimmer) {
                    sky.colour.xyz+=light.xyz*(z*visibility*optics::currentGlow(uv,footprint));
                    continue;
                }
                float relief=optics::surfaceRelief(uv,footprint,tissue,lobes,float(swimmer->worldPhase));
                light.xyz*=relief;
                dst.sum+=light*visibility;
                float density=(a.light.density*t+b.light.density*u+c.light.density*v)*visibility;
                dst.density+=density;
                if(swimmer->foreground) dst.playerDensity+=density;
            }
        }
    }
    int w,h;
    const Frame& f;
    std::vector<Light>& image;
    std::vector<Backdrop>& background;
    std::vector<Point> points;
};
}

void paintBitmap(CGContextRef ctx,const Frame& f) {
    thread_local std::vector<Light> pixels;
    thread_local std::vector<Backdrop> background;
    Raster raster(int(CGBitmapContextGetWidth(ctx)),int(CGBitmapContextGetHeight(ctx)),f,pixels,background);
    raster.drawSkies();
    for(const auto& a:f.animals) raster.draw(a);
    raster.currents();
    raster.resolve(ctx);
}
} // namespace pelagic
