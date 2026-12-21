#pragma once

#include "World.hpp"
#include "JellyOptics.h"

namespace pelagic {
using Float4=simd_float4;
using Float3=simd_float3;
enum class Tissue { bell, underside, lip, gonad, arm, tentacle, water };
enum class Detail { distant, middle, close };

// position.w selects the tissue. coord.xy are the surface coordinates and
// coord.zw carry two drag weights that vanish at a strand's attachment.
using SurfaceVertex=optics::Vertex;
struct SurfaceMesh {
    std::vector<SurfaceVertex> vertices;
    std::vector<uint32_t> indices;
};
constexpr int shapeCount=8;
const SurfaceMesh& medusaMesh(int shape,Detail detail,bool passage=false);
int bellLobes(int shape);
double bellRestWidth(int shape);

// Cross sections run along the swimming axis. All tissues use the same
// sections, so the canals, arms and tentacle roots stay attached to the bell.
using optics::sectionCount;
using optics::sectionTop;
using optics::sectionBottom;
using SwimPose=std::array<optics::Section,sectionCount>;
Vec3 bellContact(int shape,double angle,double latitude,const SwimPose& pose,Float4 flex);
struct BellStroke {
    double muscle, rim, speed, travel, gel;
};
inline double contractionPhase(double stroke) { return wrap(stroke+1.25,tau); }
BellStroke bellStroke(double phase);
double residentStrokeLift(double stroke);
SwimPose swimPose(double stroke,double drift,bool resident=false);
struct Medusa {
    Vec3 centre;
    std::array<Vec3,3> axes;
    double scale, opacity, stroke, drift;
    int shape;
    Detail detail;
    LayerPalette colour;
    bool passage=false;
    double worldPhase=0, observation=0;
    Vec3 midBend{}, tipBend{};
    unsigned wallOwner=0;
    double interior=0;
    bool foreground=false;
    size_t poseIndex=0;
    Vec3 longBend{};
    Float4 flex{};
    Vec3 attention{}, drive{};
    double received=0, emitted=0, chorus=0, antennaResponse=0;
    double passAge=10, answerAge=10, answerAngle=0;
    Float4 organ{}, core{};
    SwimPose pose() const;
};

inline Float4 pack(Vec3 p,double w=0) {return {float(p.x),float(p.y),float(p.z),float(w)};}
inline Vec3 unpack(Float3 p) {return {p.x,p.y,p.z};}
} // namespace pelagic
