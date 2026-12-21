#pragma once

#include "Drawing.hpp"
#include "Medusa.hpp"
#include "Nerves.hpp"
#include <optional>
#include <functional>

namespace pelagic {
constexpr double driftSpeed = .35/3;
struct Controls {
    double speed = driftSpeed, fieldOfView = 84;
    bool left=false, right=false, up=false, down=false;
    double yaw = 0, pitch = 0;
    bool fixedDetail=false, analogue=true, vivid=false;
    bool paused = false, steeringBank = false, showCurrents = true, showSignals = true, avatar = true;
    void look(double dx, double dy) {
        yaw = std::remainder(yaw+dx,tau);
        pitch = std::clamp(pitch+dy,-1.22,1.22);
    }
};

struct CurrentVertex {
    Float4 positionPhase, tintAcross;
};

struct PulseLight { Float4 centreRadius, radiance; };
struct Frame {
    std::vector<PulseLight> pulses;
    double width=0, height=0, focal=0, nearPlane=.025;
    double waterTime=0, openWater=0;
    bool analogue=true, vivid=false;
    unsigned feedbackEpoch=0;
    Float4 tide{};
    Float4 giants[2]{}, horizon[3]{};
    double shadow=0;
    Vec3 upInView{};
    Vec3 light, waterCentre, waterEdge, fog;  // Normalised RGB for this camera depth.
    std::vector<Medusa> animals;
    std::vector<SwimPose> poses;
    std::vector<optics::BellSky> skies;
    unsigned skyColumns=0, skyRows=0;
    std::vector<optics::SkyTile> skyTiles;
    std::vector<unsigned> skyIndices;
    std::vector<CurrentVertex> currents;
    std::vector<optics::Trace> signals;
    size_t residentSignals=0;
    void traceBell(const Medusa& animal,double opacity);
    void binSkies();
};
void paintBitmap(CGContextRef ctx, const Frame& frame);

// Travel in the local current frame, in swimmer radii.
struct PathOffset {
    Vec3 position{},velocity{};
    void follow(Vec3 target,double elapsed);
};

class Game {
public:
    Controls controls;
    void reset();
    bool lookIsSettling() const {
        return std::abs(std::remainder(controls.yaw-yaw_,tau))>1.e-5 || std::abs(controls.pitch-pitch_)>1.e-5 ||
               std::abs(yawVelocity_)+std::abs(pitchVelocity_)>1.e-4;
    }
    // An empty draw callback advances the same simulation without building draw lists.
    void render(double width, double height, double elapsed,
                const std::function<void(const Frame&)>& draw);
private:
    struct Camera {
        Vec3 eye, right, up, forward;
        double scale, width, height, focal, nearPlane;
        void look(double yaw,double pitch,double orbitRadius,double bank);
        Vec3 transform(Vec3 p) const;
        CGPoint project(Vec3 p) const;
        bool visible(Vec3 centre, double radius) const;
    } camera_{};
    World world_;
    NervousSystem nerves_;
    Frame frame_;
    std::array<Vec3,3> horizon_{};
    // View-dependent poses for signal endpoints. Rebuilt on every draw,
    // including camera moves while the simulation clock is paused.
    std::unordered_map<const Nerve*,size_t> signalBells_;
    double depth_=openingDepth, time_=0, currentSpeed_=driftSpeed;
    double yaw_=0, pitch_=0, avatarBlend_=1;
    double bank_=0, yawVelocity_=0, pitchVelocity_=0, viewVelocity_=0;
    PathOffset pathOffset_;
    struct Mote { Vec3 point,velocity; };
    std::array<Mote,1500> motes_;
    void suspendedMatter(double dt);
    Vec3 focus_,focusVelocity_,push_,pushVelocity_;
    double zoom_=1,zoomVelocity_=0;
    Vec3 aimVelocity_, tracking_, trackingVelocity_;
    Route route_{};
    double waterLevel_=0;
    Vec3 body_, railBody_, railEye_, steerLean_, steering_, steeringVelocity_;
    double swimStroke_=0;
    struct Wake {
        static constexpr int knots=15;
        static constexpr double spacing=.18;
        std::array<Vec3,knots> p{},v{};
        Wake() { for(int j=0;j<knots;++j) p[j].z=-spacing*j; }
        void advance(Vec3 flow,Vec3 shear,double dt);
    } wake_;
    Vec3 bellAim_, midTrail_, tipTrail_, longTrail_, tailDrive_;
    struct Residents { std::array<Node,50> nodes; unsigned count=0; };
    std::array<Residents,8> railColonies_{};
    std::array<Node,8> hosts_{};
    Node avatar_{};
    Residents symbionts_{};
    Level firstColony_=0;
    struct Visit { Level layer; Seed seed; double start; Vec3 steering; double lastAimed; std::optional<double> released; };
    std::optional<Visit> lingering_;
    double lingerWeight_=0, nextVisit_=0;
    void populate(const Node& node,Residents& residents);
    void senseResidents(const Node& host,Residents& residents,Node* visitor=nullptr);
    void traceTransmissions(bool insidePlayer);
    void traceScent(const Node& host,double opacity);
    Vec3 playerFlow(double delay) const;
    void playerColony();
    void steer(double elapsed,double dt,const Camera& sight);
    double lod_=170, lodTarget_=170, frameAverage_=16.7, workAverage_=10, tuneTime_=0;
    unsigned tuneFrames_=0;

    void update(double dt);
    void tune(double interval, double work);
    using CurrentEdge = std::array<CurrentVertex,2>;
    CurrentEdge currentEdge(Vec3 centre,Vec3 tangent,double width,Vec3 light,double phase) const;
    void currentSegment(const CurrentEdge& a,const CurrentEdge& b);
    void bellCurrent(const Node& node,const std::array<Vec3,3>& axes,const LayerPalette& palette,
                     double opacity,double apparent);
    void animal(const Node& node,double scale,int shape,const LayerPalette& colour,
                double phase,double opacity,Detail detail,double observation=0);
    void jelly(const Node& node, double lineageFade);
    Vec3 playerCentre() const;
    void player();
    static constexpr int currentRows=160;
    struct CurrentCourse {
        std::array<Route,currentRows+1> route;
        std::array<double,currentRows+1> travel;
    };
    std::array<CurrentCourse,4> waterways_{};
    std::optional<Level> waterwayOrigin_;
    struct CurrentLane { double wave, side, lift, sideVelocity, liftVelocity; };
    static CurrentLane currentLane(double depth,double time,int lane);
    void ribbon();
    bool buildDrawLists_=true;
    void colonies();
    void visit(const Node& node, double lineageFade);
    void children(const Node& node, double lineageFade);
};
} // namespace pelagic
