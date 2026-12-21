#pragma once
#include "World.hpp"

namespace pelagic {

// Directions are in world axes. Displacements and velocities use the
// individual's own radius so that changing the world origin is harmless.
struct Nerve {
    // Positions, radii and velocities in units of the host's bell.
    struct Scent {
        Vec3 origin, drift;
        double radius, born;
        Seed owner;
        Vec3 at(double time) const {return origin+drift*(time-born);}
    };
    std::vector<Scent> trail;
    double lastDeposit=-10, rhythm=0;
    Vec3 scentPull{};
    struct Contact { Seed seed=0; double familiarity=0; };
    std::array<Contact,4> contacts{};
    double boldness=0, preferredLight=0, habituation=0;
    Vec3 attentionTarget{}, attentionLoad{}, attention{};
    double antennaLoad=0, antennaResponse=0;
    Vec3 intent{}, delayed{}, motor{}, velocity{}, displacement{};
    Vec3 receivedFrom{}, innerDirection{};
    double excitation=0, received=0, emitted=0, innerActivity=0;
    Vec3 organLoad{}, organLag{}, coreLoad{}, coreLag{};
    Vec3 pressureTarget{}, pressureLoad{}, compression{};
    double pulseLoad=0, pulseStrain=0;
    double entrainment=0, disturbance=0, sleep=0;
    double muscleLoad=0;
    double pressure=0, hesitation=0, phaseShift=0, naturalRate=0, tempo=1;
    double lastFire=-10, previousPhase=-1, relayAt=0, discharge=0;
    double visitorProximity=0, lastColony=-1;
    // One prominent relay per colony. A swimmer may carry it once before
    // the last receiver conducts the impulse into the host's bell.
    double nextCascade=0, lastCarried=-10;
    double answerAt=-10, answerAngle=0;
    bool carrying=false;
    bool inPlayer=false;
    bool resident=false;
    unsigned relayHops=0;
    // Transient positions are refreshed before delivering/drawing a wave.
    double lastSeen=-1, radius=0;
    Vec3 position{};
    double recognise(Seed other,double dt);
};

struct Transmission {
    Nerve *source,*target;
    double start,duration,energy;
    unsigned hops;
    Nerve* host=nullptr;
    bool delivered=false;
};

class NervousSystem {
public:
    void begin(double time);
    Nerve& bind(Node& node);
    // An optional visitor participates in this colony as a peer.
    void sense(const Node* host,Node* members,unsigned count,Vec3 light,Vec3 current,
               double swirl,Node* visitor=nullptr);
    void finish();
    const std::vector<Transmission>& waves() const {return waves_;}
    bool sampling() const {return sampleDt_>0;}
private:
    std::unordered_map<uint64_t,Nerve> minds_;
    std::vector<Nerve*> active_;
    std::vector<Transmission> waves_;
    double now_=0, dt_=0, sampled_=0, sampleDt_=0, pruneAt_=4;
};
} // namespace pelagic
