#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <vector>

namespace pelagic {
constexpr double pi = 3.14159265358979323846;
constexpr double tau = 2 * pi;
constexpr double passageRestRim=.83;
constexpr double openingDepth=.80;
// Axial position and radius of the open inner lip, in passage-node units.
constexpr double mouthHeight=-.20, mouthRadius=.43;

struct Vec3 { double x = 0, y = 0, z = 0; };
// All nested waters share one buoyancy direction in world space.
constexpr Vec3 waterUp{0,-1,0};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
inline Vec3 operator*(Vec3 a, double s) { return {a.x*s, a.y*s, a.z*s}; }
inline double dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) { return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }
inline double length(Vec3 a) { return std::sqrt(dot(a,a)); }
inline Vec3 unit(Vec3 a) { double n = length(a); return n ? a*(1/n) : a; }
inline Vec3 horizontal(Vec3 v) { return v-waterUp*dot(v,waterUp); }
inline std::array<Vec3,3> bellFrame(Vec3 crown,Vec3 meridian) {
    Vec3 x=unit(meridian-crown*dot(meridian,crown));
    return {x,cross(crown,x),crown};
}
inline double mix(double a, double b, double t) { return a + (b-a)*t; }
inline Vec3 mix(Vec3 a, Vec3 b, double t) { return a + (b-a)*t; }
inline double smooth(double a, double b, double x) {
    double u = std::clamp((x-a)/(b-a), 0.0, 1.0);
    return u*u*(3-2*u);
}
inline double wrap(double x, double period) { return x - std::floor(x/period)*period; }

using Level = std::int64_t;
using Seed = std::uint32_t;
Seed hash(Seed x);
double randomUnit(Seed x);
Seed mainSeed(Level id);
// Normalised RGB values in the order used by Pelagic Orbits.
struct LayerPalette { Vec3 deep, water, bright, contrast; };
const LayerPalette& layerPalette(Level id);
LayerPalette paletteAtDepth(double depth);

struct Nerve;
struct Node {
    Level id; // Absolute nesting depth, shared by all members of this generation.
    Vec3 position;
    double scale;
    Seed seed;
    bool main;
    double observation=0;
    double waterLight=1;
    // Resident pose in the moving frame of its host colony.
    std::array<Vec3,3> swimAxes{};
    double stroke=0;
    Vec3 midBend{},tipBend{};
    bool openingColony=false;
    Nerve* nerve=nullptr;
};
struct Child { Vec3 offset; double ratio; unsigned shoal=0; };
struct Route { Vec3 centre, tangent, widthAxis, normal; double scale, swimmerSize; };
struct BellMouth { Vec3 centre, axis, entry; };

class World {
public:
    void centreOn(Level id);
    const Node& level(Level id) const;
    const BellMouth& mouth(Level id) const;
    double waterLevel(Vec3 eye, Level swimmerLayer) const;
    Route routeAt(double depth) const;
    double trailingDepth(double depth,double swimmerLengths) const;
    const std::vector<Child>& layout(const Node& parent);
    static double largestResidentRatio(const Node& parent);
    static Node child(const Node& parent, const Child& local, unsigned index);
private:
    void stageResidents(const Node& host,int count,std::vector<Child>& layout) const;
    Level origin_ = 0;
    std::array<Node, 37> levels_{};
    std::array<BellMouth, 37> mouths_{};
    std::unordered_map<std::uint64_t, std::vector<Child>> layouts_;
    std::deque<std::uint64_t> insertionOrder_;
};
} // namespace pelagic
