#ifndef PELAGIC_JELLY_OPTICS_H
#define PELAGIC_JELLY_OPTICS_H
#ifdef __METAL_VERSION__
#include <metal_stdlib>
namespace optics {
using namespace metal;
using WallOwners=uchar4;
inline float3 direction(float3 v) { return v*rsqrt(max(dot(v,v),1e-12f)); }
#else
#include <algorithm>
#include <cmath>
#include <simd/simd.h>
namespace optics {
using WallOwners=simd_uchar4;
using float2=simd_float2;
using float3=simd_float3;
using float4=simd_float4;
using std::abs; using std::sin; using std::cos; using std::pow; using std::exp;
using std::min; using std::max; using std::floor; using std::sqrt;
inline float3 direction(float3 v) { return v/std::sqrt(std::max(simd_dot(v,v),1e-12f)); }
inline float dot(float3 a,float3 b) { return simd_dot(a,b); }
#endif

struct Vertex { float4 position,normal,coord; };
struct Section { float4 radial,current; };
enum : int { sectionCount=36 };
#ifdef __METAL_VERSION__
#define PELAGIC_CONST constant
#else
#define PELAGIC_CONST constexpr
#endif
PELAGIC_CONST float sectionBottom=-3.32f, sectionTop=.82f;
PELAGIC_CONST float sectionRate=(sectionCount-1)/(sectionTop-sectionBottom);
#undef PELAGIC_CONST
inline float sat(float x) { return min(1.f,max(0.f,x)); }
inline float ease(float a,float b,float x) { float t=sat((x-a)/(b-a)); return t*t*(3.f-2.f*t); }
inline float3 blend(float3 a,float3 b,float t) { return a+(b-a)*t; }
// Light scattered by one narrow sheet of moving water. Filter fine strands
// to their average energy when a pixel spans several of them.
inline float currentGlow(float2 uv,float2 footprint) {
    const float angle=6.2831853f*uv.y;
    float x=uv.x, twist=.23f*sin(angle);
    float core=x-.15f*sin(angle+1.f);
    float edge=1.f-ease(.64f,1.f,abs(x));
    float width=.091f+min(.65f,footprint.x+.8f*footprint.y)*.45f;
    float a=core/width,b=(core-.38f-twist)/width,c=(core+.41f-.5f*twist)/width;
    float fibres=(exp(-a*a)+.63f*exp(-b*b)+.48f*exp(-c*c))*(.091f/width);
    // The short leading edge and longer trailing light reveal the flow direction.
    float cycle=uv.y-floor(uv.y+.5f);
    float crest=exp(-abs(cycle)*(cycle>0.f?31.f:8.f));
    float resolved=1.f-ease(.12f,.55f,footprint.y);
    float detail=fibres*(.48f+1.85f*crest);
    return edge*(.14f*(1.f-x*x)+resolved*detail+(1.f-resolved)*.18f);
}
struct Skin { float3 p,n; };

// Tentacles store a longitudinal sampling offset in normal.w. The
// offset vanishes at the joint and never changes the rest position.
inline float sectionIndex(Vertex v) {
    float lag=v.position.w==5.f ? v.normal.w : 0.f;
    return min(float(sectionCount-1),max(0.f,(v.position.z-lag-sectionBottom)*sectionRate));
}

inline Skin skin(Vertex v, Section a, Section b,float t,float4 flex,float4 organ={},float4 core={}) {
    float4 m=a.radial+(b.radial-a.radial)*t, w=a.current+(b.current-a.current)*t;
    float4 dm=(b.radial-a.radial)*sectionRate, dw=(b.current-a.current)*sectionRate;
    float x=v.position.x,y=v.position.y,z=v.position.z;
    float u=v.coord.z,vv=v.coord.w;
    float3 p={m.x*x-m.y*y+m.z+u*w.y+vv*w.z,
              m.y*x+m.x*y+m.w+.75f*(vv*w.y-u*w.z), z+w.x};
    if(v.position.w==6.f && v.coord.y>=4.f) {
        float az=v.normal.w;
        float4 shift=organ+(core-organ)*(.5f+.5f*sin(az));
        p+=float3{shift.x,shift.y,shift.z};
        p+=float3{.050f*sin(w.w+az),.042f*cos(1.24f*w.w+az),.063f*sin(.78f*w.w-az)};
    }
    // Four independently driven sectors pull the nearest margin in and up.
    // Apply the same deformation to the lip, strand roots and nerve contacts.
    float sx=x>0.f?flex.x:flex.y, sy=y>0.f?flex.z:flex.w;
    float pull=(sx*x*x+sy*y*y)*(1.f-ease(.32f,1.38f,-z));
    p.xy*=1.f-pull;
    p.z+=.32f*pull;
    float2 dz={dm.x*x-dm.y*y+dm.z+u*dw.y+vv*dw.z,
               dm.y*x+dm.x*y+dm.w+.75f*(vv*dw.y-u*dw.z)};
    float r2=m.x*m.x+m.y*m.y;
    float nx=(m.x*v.normal.x-m.y*v.normal.y)/r2, ny=(m.y*v.normal.x+m.x*v.normal.y)/r2;
    float nz=(v.normal.z-dz.x*nx-dz.y*ny)/max(.2f,1.f+dw.x);
    float tilt=2.f*(p.x*nx+p.y*ny-.32f*nz);
    // Three volume-preserving shears carry the skin, inner layers and
    // sensory contacts together. Apply each inverse transpose to the normal.
    float3 n={nx+tilt*sx*x,ny+tilt*sy*y,nz};
    float phase=w.w;
    float angle=3.25f*p.y+2.2f*p.z+phase;
    p.x+=.175f*sin(angle);
    n.yz-=float2{3.25f,2.2f}*(.175f*cos(angle)*n.x);
    angle=3.15f*p.z-2.35f*p.x-.83f*phase;
    p.y+=.155f*sin(angle);
    n.zx-=float2{3.15f,-2.35f}*(.155f*cos(angle)*n.y);
    angle=3.35f*p.x+2.05f*p.y+.67f*phase;
    p.z+=.14f*sin(angle);
    n.xy-=float2{3.35f,2.05f}*(.14f*cos(angle)*n.z);
    // A travelling pressure ridge with a soft depression behind it.
    // The two transverse shears have unit determinant, preserving volume.
    angle=4.5f*p.y-2.85f*p.z-.74f*phase;
    float ridge=sin(angle);
    p.x+=.055f*ridge*(.72f+.28f*ridge*ridge);
    n.yz-=float2{4.5f,-2.85f}*(.055f*(.72f+.84f*ridge*ridge)*cos(angle)*n.x);
    angle=4.1f*p.x+2.7f*p.y-1.19f*phase;
    p.z+=.058f*cos(angle);
    n.xy+=float2{4.1f,2.7f}*(.058f*sin(angle)*n.z);
    return {p,direction(n)};
}

// Preserve coverage on narrow filaments at small screen sizes. Cap the
// correction in body units so distant tentacles still taper to a point.
inline float filamentExpansion(float pixelSize,float along) {
    return min(.018f,.38f*pixelSize)*ease(0.f,.14f,along)*(1.f-along);
}

// The light source is fixed in each bell's local coordinates.
inline float3 waterLightAxis(float phase) {
    return float3{.68f*cos(phase),.68f*sin(phase),.733f};
}

// Sample the same moving band in the water and at a swimmer's position.
inline float lightBand(float3 p,float phase,float clock) {
    float bend=sin(3.1f*p.x+1.8f*p.z+phase+.6f*sin(2.7f*p.y-clock*.27f));
    float crossing=sin(6.5f*p.y+2.3f*p.z+1.45f*bend-clock*.32f);
    return exp(-5.f*crossing*crossing);
}

// A pocket of sky occupies the back of the bell's water volume. The rect
// bounds the draw in NDC. The three axis vectors transform an eye ray into
// bell space, with inverse water radii in their fourth components.
struct BellSky {
    float4 rect, axes[3], eye, planet, light, night, pearl, water;
    float nearClip, minDistance, scale;
    unsigned owner;
};
inline float starNoise(unsigned x) {
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu;
    return float(x >> 8)*(1.f/16777216.f);
}
// Continuous noise in bell-space direction coordinates keeps cloud edges
// continuous across the six faces used by the star catalogue.
inline float cloudNoise(float3 p,unsigned seed) {
    float3 cell={floor(p.x),floor(p.y),floor(p.z)};
    float3 u=p-cell;
    u=u*u*(3.f-2.f*u);
    unsigned key=seed+unsigned(int(cell.x))*1597334677u+
                      unsigned(int(cell.y))*3812015801u+unsigned(int(cell.z))*2798796415u;
    float layers[2];
    for(unsigned z=0;z<2;++z) {
        unsigned k=key+z*2798796415u;
        float a=starNoise(k),b=starNoise(k+1597334677u);
        float c=starNoise(k+3812015801u),d=starNoise(k+3812015801u+1597334677u);
        float bottom=a+(b-a)*u.x,top=c+(d-c)*u.x;
        layers[z]=bottom+(top-bottom)*u.y;
    }
    return layers[0]+(layers[1]-layers[0])*u.z;
}
// A jittered atlas on the six faces of the sky. Each star and its entire
// filter footprint fit inside one cell, including at face boundaries.
inline float3 starLayer(float2 grid,unsigned face,unsigned seed,float footprint) {
    float ix=floor(grid.x), iy=floor(grid.y);
    unsigned key=seed ^ (face*73856093u+unsigned(ix)*19349663u+unsigned(iy)*83492791u);
    float rank=starNoise(key);
    if(rank<.43f) return float3{0,0,0};
    float x=grid.x-ix-.30f-.40f*starNoise(key+1u);
    float y=grid.y-iy-.30f-.40f*starNoise(key+2u);
    float r=.018f+.038f*rank*rank;
    r+=min(.058f,footprint*1.8f)*ease(.86f,1.f,rank);
    float blur=min(.19f,footprint*6.f), width=r*r+blur*blur;
    float d=x*x+y*y;
    float core=exp(-d/width)*(r*r/width);
    float bloom=.085f*rank*exp(-d/(width+.004f));
    // Rare double stars have a fainter, close companion. Merge their
    // light smoothly when the projected separation falls below a pixel.
    if(rank>.965f) {
        float angle=6.283185f*starNoise(key+4u);
        float2 companion=float2{x,y}-.15f*float2{cos(angle),sin(angle)};
        float pairWidth=.38f*r*r+blur*blur;
        core+=.40f*exp(-(companion.x*companion.x+companion.y*companion.y)/pairWidth)
              *(.38f*r*r/pairWidth);
    }
    return blend(float3{.58f,.80f,1.f},float3{1.f,.85f,.62f},starNoise(key+3u))*
           ((core+bloom)*(.42f+1.30f*rank*rank));
}

inline float3 starlight(float3 sky,unsigned seed,float footprint) {
    float3 a={abs(sky.x),abs(sky.y),abs(sky.z)};
    float2 uv;
    unsigned face;
    if(a.x>=a.y && a.x>=a.z) { uv=sky.yz/a.x; face=sky.x>0?0:1; }
    else if(a.y>=a.z) { uv=sky.xz/a.y; face=sky.y>0?2:3; }
    else { uv=sky.xy/a.z; face=sky.z>0?4:5; }
    float2 grid=(uv+1.f)*8.f;
    float3 stars=starLayer(grid,face,seed,footprint);
    // Keep the original constellation. A fainter octave resolves between
    // its stars, fading before the finer cells fall below the pixel footprint.
    float visible=1.f-ease(.012f,.052f,footprint);
    if(visible>0.f) stars+=.31f*visible*starLayer(2.f*grid,face,seed^0x6d934au,2.f*footprint);
    float dust=1.f-ease(.006f,.026f,footprint);
    if(dust>0.f) stars+=.17f*dust*starLayer(4.f*grid,face,seed^0x538d12u,4.f*footprint);
    return stars;
}

struct SkyHit {
    float3 ray, address;
    float distance, coverage, thickness;
};
inline SkyHit intersectSky(BellSky s,float3 viewDirection) {
    float3 ray={dot(viewDirection,s.axes[0].xyz),dot(viewDirection,s.axes[1].xyz),dot(viewDirection,s.axes[2].xyz)};
    float3 invRadius={s.axes[0].w,s.axes[1].w,s.axes[2].w};
    float3 o=s.eye.xyz*invRadius, d=ray*invRadius;
    float invD=1.f/dot(d,d), t=-dot(o,d)*invD;
    float3 closest=o+t*d;
    float chord=1.f-dot(closest,closest);
    if(chord<=0.f) return {};
    float halfChord=sqrt(chord*invD), farHit=t+halfChord;
    float cover=ease(0.f,.17f,chord)*s.eye.w*ease(0.f,s.nearClip,farHit);
    if(cover<=0.f) return {};
    return {ray,closest+d*halfChord,farHit*s.scale,cover,min(farHit,2.f*halfChord)};
}

inline float3 skyEnvironment(BellSky s,SkyHit hit,float pixelAngle) {
    float3 ray=hit.ray,sky=hit.address;
    float farHit=hit.distance/s.scale;
    float3 o=s.eye.xyz*float3{s.axes[0].w,s.axes[1].w,s.axes[2].w};
    // As the viewer enters, the sky surrounds them. Angular sampling gives
    // distant stars much less parallax than the swimmers in the same water.
    float outside=ease(.82f,1.85f,sqrt(dot(o,o)));
    sky=direction(blend(ray,sky,.06f+.94f*outside));
    float footprint=max(.0005f,pixelAngle*(1.f+outside*(farHit-1.f)));
    float haze=dot(sky,s.light.xyz);
    float veil=1.f-abs(sky.z+.24f*sin(3.f*sky.x+s.light.w));
    float3 colour=s.night.xyz*(.70f+.37f*haze*haze+.63f*veil*veil);
    // A distant stellar cloud has bright knots separated by a dust lane.
    // Its direction shares the stars' parallax; the planet passes in front.
    unsigned seed=unsigned(s.night.w);
    float3 cloudPos=sky*4.7f+s.light.xyz;
    float cloud=cloudNoise(cloudPos,seed);
    float fine=1.f-ease(.02f,.10f,footprint);
    float knots=fine>0.f?fine*(cloudNoise(cloudPos*3.6f,seed^0xa7983bu)-.5f):0.f;
    float latitude=dot(sky,s.light.xyz)*.74f+.32f*sky.y+.40f*(cloud-.5f);
    float bank=exp(-8.f*latitude*latitude);
    float dustLane=latitude+.10f*(cloud-.5f)+.08f*knots;
    float dust=exp(-165.f*dustLane*dustLane)*(.30f+.65f*cloud);
    float front=dustLane+.11f+.14f*knots;
    float wisp=exp(-270.f*front*front)*fine*(.5f+knots);
    float emission=bank*(1.f-.78f*dust)*ease(.18f,.88f,cloud+.34f*knots)+.43f*wisp;
    colour=colour*(1.f-.38f*dust)+blend(s.water.xyz,s.pearl.xyz,.32f+.28f*cloud)*(.46f*emission);
    if(s.water.w>=0.f) {
        // Resolve the finer shafts with eight depth samples. Below their
        // screen-space cutoff the original four samples cover the broad light.
        float3 segment=ray*hit.thickness*float3{s.axes[0].w,s.axes[1].w,s.axes[2].w};
        float fine=1.f-ease(.025f,.10f,footprint);
        float finest=1.f-ease(.0125f,.05f,footprint);
        float beams=0.f;
        for(unsigned i=0;i<4;++i) {
            float3 p=(hit.address-segment*((float(i)+.5f)*.25f))*.65f;
            float shaft=lightBand(p,s.light.w,s.water.w);
            if(fine>0.f) shaft+=.42f*fine*(lightBand(2.f*p,s.light.w+.77f,s.water.w)-.25f);
            if(finest>0.f) {
                float3 halfStep=segment*(.65f*.0625f);
                float strands=lightBand(4.f*(p-halfStep),s.light.w+1.61f,s.water.w)
                             +lightBand(4.f*(p+halfStep),s.light.w+1.61f,s.water.w);
                shaft+=.125f*finest*(strands-.50f);
            }
            beams+=.25f*max(0.f,shaft);
        }
        float path=1.f-exp(-1.8f*hit.thickness);
        colour+=path*(s.water.xyz*(.20f+.55f*beams)+s.pearl.xyz*(.09f*beams));
    }
    if(s.owner!=0u) {
        // Sunlight enters the deep water from one side. Raised, softly
        // lit layers wrap around the far wall in the local frame of the bell.
        float3 p=hit.address;
        float sweep=.5f+.5f*sin(6.f*p.y+3.f*p.x+1.2f*sin(4.f*p.z+s.light.w));
        float lightSide=.5f+.5f*dot(p,s.light.xyz);
        float3 mist=blend(s.water.xyz,s.pearl.xyz,.04f+.12f*lightSide);
        float horizon=ease(.18f,.96f,1.f-abs(p.y+.19f*sin(3.f*p.x)));
        float slurry=.5f+.5f*sin(7.f*p.z+4.f*p.x+2.8f*sweep);
        float edgelight=1.f-abs(dot(hit.ray,direction(p*float3{s.axes[0].w,s.axes[1].w,s.axes[2].w})));
        float alabaster=.15f+.21f*sweep+.19f*slurry+.25f*edgelight;
        float3 opal=blend(s.night.xyz,mist,alabaster);
        colour+=opal*(.22f+.18f*sweep+.31f*horizon+.21f*edgelight);

    }
    colour+=(s.owner!=0u?.37f:1.f)*(.78f+.96f*emission-.32f*dust)*starlight(sky,unsigned(s.night.w),footprint);
    return colour;
}

inline float3 skyColour(BellSky s,SkyHit hit,float pixelAngle) {
    // The planet has a fixed address in this world. For a passage the
    // optical distance increases smoothly as the swimmer crosses its mouth.
    float3 ray=hit.ray, disk={0.f,0.f,0.f}, atmosphere={0.f,0.f,0.f};
    float coverage=0.f;
    float3 toPlanet=s.planet.xyz-s.eye.xyz;
    float along=dot(toPlanet,ray);
    if(along>0.f) {
        float3 miss=ray*along-toPlanet;
        float radius=s.planet.w, r=sqrt(dot(miss,miss))/radius;
        float aa=min(.42f,max(.003f,pixelAngle*along/radius));
        if(r<1.13f+aa) {
            float3 n=direction(miss/radius-ray*sqrt(max(0.f,1.f-r*r)));
            float sun=dot(n,s.light.xyz);
            float day=ease(-.23f,.76f,sun);
            float latitude=n.z+.19f*n.x+.09f*sin(4.f*n.y+s.light.w);
            float belt=19.f*latitude+1.8f*sin(5.f*latitude+s.light.w);
            float band=.5f+.5f*sin(belt);
            float limb=sqrt(max(.001f,1.f-r*r));
            float resolved=1.f-ease(.6f,3.f,38.f*aa/limb);
            band+=.20f*resolved*cos(2.f*belt+1.3f*sin(8.f*n.x-6.f*n.y));
            float fineBelts=1.f-ease(.6f,3.f,76.f*aa/limb);
            band+=.13f*fineBelts*cos(4.f*belt+1.7f*sin(12.f*n.x+7.f*n.y+s.light.w));
            disk=blend(s.night.xyz*1.8f,s.pearl.xyz,(.12f+.88f*day)*(.61f+.36f*band));
            if(s.owner!=0u) disk=blend(disk,s.pearl.xyz,.10f*(1.f-day));
            float rim=exp(-10.f*abs(1.f-r))*(.28f+.72f*ease(-.42f,.72f,sun));
            coverage=1.f-ease(1.f-aa,1.f+aa,r);
            atmosphere=s.pearl.xyz*rim*(1.f-ease(1.f,1.13f+aa,r));
            // Deep inside the disc no sky passes through. Only the filtered
            // limb needs both the planet and the full water/stellar field.
            if(coverage>=1.f) return disk+atmosphere;
        }
    }
    return blend(skyEnvironment(s,hit,pixelAngle),disk,coverage)+atmosphere;
}

struct SkyTile { unsigned start,count; };
struct SkyLayers { float4 colour, distance, weight; WallOwners owner; };
#ifdef __METAL_VERSION__
#define PELAGIC_BUFFER const device
#else
#define PELAGIC_BUFFER const
#endif
// Tile lists are sorted by a conservative distance bound. Only the actual
// intersection can determine which far wall is first on this particular ray.
inline SkyLayers resolveSky(PELAGIC_BUFFER BellSky* skies,PELAGIC_BUFFER unsigned* indices,
                            SkyTile tile,float2 ndc,float3 viewRay,float pixelAngle) {
    SkyLayers result{};
    float3 ray=direction(viewRay);
    float previous=0.f,remaining=1.f;
    unsigned previousIndex=0;
    for(unsigned layer=0;layer<tile.count && remaining>.0005f;++layer) {
        // Only search again if another eligible wall was found or the
        // sorted distance bound left part of the tile unexamined.
        bool more=false;
        unsigned selected=0;
        SkyHit nearest{};
        for(unsigned i=0;i<tile.count;++i) {
            unsigned index=indices[tile.start+i];
            PELAGIC_BUFFER BellSky& s=skies[index];
            if(nearest.coverage>0.f && s.minDistance>nearest.distance) { more=true; break; }
            if(ndc.x<s.rect.x || ndc.y<s.rect.y || ndc.x>s.rect.z || ndc.y>s.rect.w) continue;
            SkyHit hit=intersectSky(s,ray);
            if(hit.coverage<=0.f || hit.distance<previous ||
               (hit.distance==previous && index<=previousIndex)) continue;
            more |= nearest.coverage>0.f;
            if(nearest.coverage==0.f || hit.distance<nearest.distance ||
               (hit.distance==nearest.distance && index<selected)) { nearest=hit; selected=index; }
        }
        if(nearest.coverage==0.f) break;
        float weight=remaining*nearest.coverage;
        result.colour.xyz+=weight*skyColour(skies[selected],nearest,pixelAngle);
        // Store the first three wall depths exactly. A heavily overlapped
        // translucent rim uses a coverage-weighted fourth depth for tissue.
        unsigned slot=min(layer,3u);
        // A merged tail can only represent ownership if every hit agrees.
        if(layer<=3u) result.owner[slot]=skies[selected].owner;
        else if(result.owner[slot]!=skies[selected].owner) result.owner[slot]=0;
        result.distance[slot]+=weight*nearest.distance;
        result.weight[slot]+=weight;
        remaining*=1.f-nearest.coverage;
        previous=nearest.distance;
        if(!more) break;
        previousIndex=selected;
    }
    for(unsigned k=0;k<4;++k) if(result.weight[k]>0.f) result.distance[k]/=result.weight[k];
    result.colour.w=1.f-remaining;
    return result;
}
#undef PELAGIC_BUFFER

inline float skyTransmission(float range,float4 walls,float4 weights) {
    float blocked=0.f;
    for(unsigned i=0;i<4;++i)
        blocked+=weights[i]*ease(.988f,1.012f,range/max(.000001f,walls[i]));
    return sat(1.f-blocked);
}

// Screen-space hairlines. Endpoints carry projected xy and camera range.
// a.w is the pen radius, b.w the aperture radius for a hollow contact.
struct Trace { float4 a,b,ink; };
inline float traceMargin(Trace trace) { return trace.a.w+trace.b.w+4.f; }
inline float4 traceLight(Trace trace,float2 pixel,float4 walls,float4 weights,float2 density) {
    float2 axis=trace.b.xy-trace.a.xy, from=pixel-trace.a.xy;
    float t=sat((from.x*axis.x+from.y*axis.y)/max(.0001f,axis.x*axis.x+axis.y*axis.y));
    float2 delta=from-axis*t;
    float gap=abs(sqrt(delta.x*delta.x+delta.y*delta.y)-trace.b.w)-trace.a.w;
    float range=trace.a.z+t*(trace.b.z-trace.a.z);
    float opacity=trace.ink.w*skyTransmission(range,walls,weights)*exp(-.15f*density.x-density.y);
    // A cool, narrow shadow keeps the filament legible across pearl gel.
    float core=sat(.5f-gap);
    float shadow=.30f*sat(1.36f-gap)*(1.f-core);
    float glow=(.07f+.25f*ease(.7f,1.7f,trace.a.w))*(1.f-ease(0.f,4.f,gap));
    float3 rgb=trace.ink.xyz*(core+glow)+float3{.015f,.05f,.14f}*shadow;
    return float4{rgb.x,rgb.y,rgb.z,core+shadow}*opacity;
}

// A bell's own pocket of water lies inside its skin. From the inside that
// pocket transmits the skin, while nearer colonies still occlude it normally.
inline float membraneTransmission(float range,float4 walls,float4 weights,
                                  WallOwners owners,unsigned shell,float interior) {
    for(unsigned i=0;i<4;++i) if(owners[i]==shell) weights[i]*=1.f-interior;
    return skyTransmission(range,walls,weights);
}

// Detail is attached to the material coordinates of each deforming surface.
// The phase footprint is in radians per pixel. Fade each wave to its mean
// before its period becomes smaller than two pixels.
inline float filteredWave(float phase,float span) {
    return (1.f-ease(1.2f,3.141593f,span))*cos(phase);
}
// Split each resolved ridge into finer strands. The offset varies slowly
// over the material and each scale has its own minification cutoff.
inline float strandWave(float phase,float span,float offset) {
    return filteredWave(phase,span)+.55f*filteredWave(2.f*phase+offset,2.f*span);
}
inline float surfaceRelief(float2 uv,float2 footprint,int tissue,float lobes,float phase) {
    const float a=uv.x,t=uv.y;
    float span=46.f*(footprint.x+footprint.y);
    if(span>=3.141593f || (tissue==6 && t>=6.f)) return 1.f;
    float latitude=1.5707963f*(tissue==6 ? 2.f*(t>1.5f?t-2.f:t):t);
    float x=sin(latitude)*cos(a), y=sin(latitude)*sin(a), z=cos(latitude);
    float swirl=sin(4.f*x+3.f*y+phase)+cos(5.f*z-2.f*x);
    float fold=17.f*z+8.f*y+3.f*swirl;
    return 1.f+.09f*strandWave(fold,span,swirl);
}

// Straight RGB and optical opacity. The gel transmits most light through its
// face and scatters more towards the silhouette. Canals lie in the bell skin.
inline float4 shade(float3 n,float3 eye,float3 light,float4 uv,int tissue,float lobes,float clock,
                    float3 body,float3 bright,float3 accent,float worldPhase,float observation,float interior,bool foreground,float2 footprint,bool passage=false) {
    n=direction(n); eye=direction(eye);
    if(tissue==6) {
        if(!passage && uv.y>=6.f) {
            // Three moving fronts traverse the loop without a phase seam.
            float pulse=.5f+.5f*cos(6.283185f*(3.f/13.f)*uv.x-clock*1.38f+worldPhase);
            float light=pulse*pulse*pulse*pulse;
            float3 tint=blend(float3{.14f,.65f,.71f},float3{.52f,.94f,.84f},light);
            return {tint.x,tint.y,tint.z,(.24f+.32f*light)*(1.f-ease(.12f,.65f,footprint.y))};
        }
        if(!passage && uv.y>=4.f) {
            float rim=1.f-sat(abs(dot(n,eye)));
            float glint=pow(sat(abs(dot(n,direction(light+eye)))),28.f);
            float3 tint=blend(accent,bright,.34f+.56f*glint);
            return {tint.x,tint.y,tint.z,.045f+.50f*rim*rim+.29f*glint};
        }
        bool inner=uv.y>1.5f;
        float latitude=(uv.y-(inner?2.f:0.f)-.5f)*3.14159265f;
        float3 address={cos(latitude)*cos(uv.x),cos(latitude)*sin(uv.x),sin(latitude)};
        float sun=dot(address,waterLightAxis(worldPhase));
        float facing=dot(n,eye), chord=abs(facing);
        // Looking through the near water, the deeper contour carries drifting
        // curtains of light. The far wall supplies a darker silhouette field.
        float veil=sin(4.f*address.x+2.f*address.z+worldPhase+
                       1.2f*sin(3.f*address.y-clock*.12f));
        float folds=abs(sin(6.f*address.y+2.f*veil+clock*.09f));
        float shaft=exp(-8.f*folds*folds)*ease(-.45f,.88f,sun);
        if(observation!=0.f) {
            float3 local=address*float3{.70f,.70f,.40f}*(inner?.72f:1.f)+float3{0.f,0.f,.18f};
            float beams=lightBand(local,worldPhase,clock);
            shaft+=observation*(beams*(.45f+.55f*sat(sun+.5f))-shaft);
        }
        float halo=exp(-5.f*(1.f-sun)), core=exp(-57.f*(1.f-sun));
        float3 deep=body*(.15f+.21f*sat(.5f+.5f*address.z));
        float3 colour=blend(deep,bright,sat(.08f+.42f*halo+.42f*core));
        colour=blend(colour,accent,.22f*shaft);
        if(inner) colour=blend(body*.57f,bright,.17f+.53f*shaft+.22f*halo);
        float back=1.f-ease(-.12f,.15f,facing);
        float density=inner ? .055f+.22f*shaft : .07f+back*(.23f+.17f*halo);
        density*=1.f+observation*(back*.45f-(1.f-back)*.45f);
        colour=blend(colour,bright,inner?.20f*observation*shaft:0.f);
        // Branches split at different depths on the two floating skins.
        float fork=.36f*ease(-.45f,.58f,address.z);
        float vein=abs(sin(5.f*address.x+2.f*veil+.6f*sin(7.f*address.z-clock*.16f)));
        float width=.037f+4.f*(footprint.x+footprint.y);
        float branch=(vein-fork)/width;
        float network=(exp(-vein*vein/(width*width))+.65f*exp(-branch*branch))*(.037f/width);
        colour=blend(colour,bright,.58f*network);
        float alpha=1.f-exp(-density*chord-.28f*network);
        return {colour.x,colour.y,colour.z,alpha};
    }
    float latitude=uv.y*1.5707963f;
    float x=sin(latitude)*cos(uv.x),y=sin(latitude)*sin(uv.x),z=cos(latitude);
    float eddy=sin(4.f*x+3.f*y+worldPhase+.24f*clock)+cos(5.f*z-2.f*x-.19f*clock);
    float field=sin(6.f*z+3.f*y+2.1f*eddy)+.52f*cos(8.f*x-2.f*y+eddy);
    float lineWidth=.11f+5.f*(footprint.x+footprint.y);
    float vein=exp(-field*field/(lineWidth*lineWidth))*(.11f/lineWidth);
    float edge=1.f-sat(abs(dot(n,eye))), rim=edge*edge;
    float diffuse=.5f+.5f*dot(n,light);
    float spec=pow(sat(abs(dot(n,direction(light+eye)))),22.f);
    float3 gel=blend(body,accent,.15f+.11f*sin(field+clock*.13f));
    float3 col=blend(gel,bright,sat(.18f*diffuse+.48f*rim+.28f*vein+.36f*spec));
    // Wrapped backlight through the gel, weighted by local optical path.
    float backlight=sat(.5f-.5f*dot(light,eye));
    float thickness=.2f+.8f*abs(dot(n,eye));
    float3 transmitted=bright*float3{exp(-.82f*thickness),exp(-1.18f*thickness),exp(-.93f*thickness)};
    col*=.71f+.22f*diffuse+.07f*eddy;
    col+=transmitted*(.08f+.24f*backlight+.17f*rim);
    float alpha=(foreground?.19f:.13f)+.52f*rim+.14f*vein+.18f*spec+.16f*interior;
    alpha*=1.f-.30f*observation*(1.f-edge);
    return {col.x,col.y,col.z,sat(alpha)};
}
} // namespace optics
#endif
