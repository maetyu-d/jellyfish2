#include "Nerves.hpp"
#include "Ecology.hpp"
#include "Medusa.hpp"

namespace pelagic {
namespace {
Vec3 limited(Vec3 v) {
    double n2=dot(v,v);
    return n2>1. ? v*(1./std::sqrt(n2)) : v;
}
double response(double rate,double dt) { return -std::expm1(-rate*dt); }
}
double Nerve::recognise(Seed other,double dt) {
    auto* weakest=&contacts.front();
    for(auto& contact:contacts) {
        if(contact.seed==other) {
            contact.familiarity=mix(contact.familiarity,1.,response(.24,dt));
            return contact.familiarity;
        }
        if(contact.familiarity<weakest->familiarity) weakest=&contact;
    }
    if(weakest->familiarity<.20) *weakest={other,.015};
    return 0.;
}

void NervousSystem::begin(double time) {
    dt_=time-now_;
    now_=time;
    active_.clear();
    // Sample the water at a lower rate, then integrate the nerves and muscles
    // on every physics frame. Each pulse has its own continuous flight time.
    sampleDt_=now_-sampled_>=.05-1.e-8 ? now_-sampled_ : 0.;
    if(sampleDt_>0) sampled_=now_;
    if(now_>=pruneAt_) {
        // Keep endpoints well beyond the flight and fading trail of a wave
        // so a swimmer remembers its neighbours across a turn of the camera.
        for(auto i=minds_.begin();i!=minds_.end();) {
            if(now_-i->second.lastSeen>35.) i=minds_.erase(i);
            else ++i;
        }
        pruneAt_=now_+4.;
    }
}

Nerve& NervousSystem::bind(Node& node) {
    uint64_t key=(uint64_t(node.id)<<32)|node.seed;
    auto [it,fresh]=minds_.try_emplace(key);
    Nerve& mind=it->second;
    node.nerve=&mind;
    if(fresh) {
        // Distribute plume sampling across frames for large colonies.
        mind.lastDeposit=now_-.35*randomUnit(node.seed^0xfb31u);
        mind.boldness=randomUnit(node.seed^0x914f18u);
        mind.preferredLight=.86+.46*randomUnit(node.seed^0x6aa69u);
    }
    if(now_-mind.lastSeen>.3) {
        // Reacquire a swimmer without replaying an old firing or a missed beat.
        mind.previousPhase=-1;
        mind.relayAt=mind.received=mind.emitted=mind.discharge=0;
        mind.carrying=false;
        mind.answerAt=-10;
        mind.innerActivity=0;
        mind.innerDirection={};
        mind.rhythm=0;
        mind.scentPull={};
    }
    if(mind.lastSeen!=now_) active_.push_back(&mind);
    mind.lastSeen=now_;
    mind.position=node.position;
    mind.radius=node.scale;
    return mind;
}

void NervousSystem::sense(const Node* host,Node* members,unsigned count,Vec3 light,Vec3 current,
                          double swirl,Node* visitor) {
    if(!sampling()) return;
    Nerve* parent=host?host->nerve:nullptr;
    double hostSize=host?host->scale:0.;
    double compression=host?bellStroke(host->stroke).rim:0.;
    double chorus=0;
    const Tide tide=tideAt(now_);
    Vec3 polarity{};
    unsigned total=count+(visitor?1:0);
    auto member=[&](unsigned i)->Node& {return i<count?members[i]:*visitor;};
    // Sample the water before adding fresh scent, independently of member order.
    // Host-relative positions survive rebasing as the player descends.
    bool deposit=parent && now_-parent->lastDeposit>=.35-1.e-8;
    if(deposit) {
        auto& trail=parent->trail;
        trail.erase(std::remove_if(trail.begin(),trail.end(),[&](const Nerve::Scent& s){
            return now_-s.born>=4.;
        }),trail.end());
        parent->lastDeposit=now_;
        for(unsigned i=0;i<total;++i) {
            Node& animal=member(i);
            Vec3 p=(animal.position-host->position)*(1./hostSize);
            double radius=animal.nerve->radius/hostSize;
            Vec3 eddy=cross(host->swimAxes[2],p)*swirl;
            Vec3 drift=(limited(current+eddy)*.52-waterUp*.34)*radius;
            trail.push_back({p,drift,radius,now_,animal.seed});
        }
    }
    Vec3 axis=host?host->swimAxes[0]:Vec3{1,0,0};
    for(unsigned i=0;i<total;++i) {
        Node& animal=member(i);
        auto& mind=*animal.nerve;
        const double radius=mind.radius;
        Vec3 offset=host ? (animal.position-host->position)*(1./hostSize) : Vec3{};
        Vec3 toLight=light-offset;
        Vec3 flow=current;
        if(host) flow=flow+cross(host->swimAxes[2],offset)*swirl;
        const auto& basis=animal.swimAxes;
        Vec3 drag=basis[0]*animal.tipBend.x+basis[1]*animal.tipBend.y;
        flow=limited(flow+drag*2.6);
        double brightness=animal.waterLight;
        double preference=std::clamp((mind.preferredLight-brightness)*3.,-1.,1.);
        Vec3 senses=unit(toLight)*(.24+.22*std::abs(preference))-flow*.58;
        Vec3 wish=unit(toLight)*(.42*preference)-flow*(.22+.26*mind.boldness);
        if(deposit) {
            Vec3 gradient{};
            for(const auto& s:parent->trail) {
                if(s.owner==animal.seed || s.born==now_) continue;
                double age=now_-s.born;
                Vec3 gap=s.at(now_)-offset;
                double reach=2.*radius/hostSize+(2.+age*.65)*s.radius;
                double d2=dot(gap,gap);
                if(d2>=reach*reach) continue;
                double concentration=(1.-age*.25)*(1.-d2/(reach*reach));
                gradient=gradient+gap*(concentration*concentration/reach);
            }
            mind.scentPull=limited(gradient*1.7);
        }
        senses=senses+mind.scentPull*.72;
        wish=wish+mind.scentPull*(.28+.32*mind.boldness);
        double coupling=0,weights=0;
        Vec3 load{};
        double retention=std::exp(-sampleDt_/48.);
        for(auto& contact:mind.contacts) contact.familiarity*=retention;
        double pressure=.12+.24*dot(flow,flow)+.22*compression-.28*dot(offset,waterUp);
        double surprise=0,visitorNear=0;
        // Two local paths per discharge. A lead relay can use one of them
        // to cross the colony instead of echoing between adjacent swimmers.
        struct Path { Nerve* peer=nullptr; double range=1.; };
        Path paths[2],onward;
        double best=0;
        for(unsigned j=0;j<total;++j) {
            if(i==j) continue;
            const Node& other=member(j);
            auto& peer=*other.nerve;
            Vec3 gap=other.position-animal.position;
            double span=radius+peer.radius;
            double reach=std::max(6.*span,hostSize*(host && host->main?.082:.38));
            double d2=dot(gap,gap);
            if(d2>=reach*reach || d2<1.e-24) continue;
            double distance=std::sqrt(d2), range=distance/reach;
            Vec3 toward=gap*(1./distance);
            // Phase coupling with a signed spatial lag. Neighbours settle
            // into a travelling beat across the host rather than one instant.
            double w=(1.-range)*(1.-range);
            double lag=host?dot(gap,axis)/hostSize*(host->main?15.:2.8):0.;
            coupling+=w*std::sin(other.stroke-animal.stroke+std::clamp(lag,-1.2,1.2));
            weights+=w;
            double near=1.-smooth(.85,4.2,distance/span);
            if(&other==visitor) visitorNear=near;
            double contact=1.-smooth(.88,1.72,distance/span);
            if(near>0.) {
                double known=mind.recognise(other.seed,sampleDt_*near);
                double novelty=(1.-known)*(1.-.68*mind.habituation);
                double alarm=near*novelty*(1.-.65*mind.boldness);
                double curiosity=(.13+.62*mind.boldness+.44*known)*near;
                double wake=near*std::max(0.,bellStroke(other.stroke).speed);
                pressure+=.29*contact+.18*wake;
                load=load+toward*(contact+.38*wake);
                surprise=std::max(surprise,alarm);
                senses=senses+toward*(near*(.38+.54*novelty)+.42*wake);
                wish=wish+toward*(curiosity-1.18*alarm-1.68*contact-.36*wake);
            }
            if(range<paths[0].range) {paths[1]=paths[0]; paths[0]={&peer,range};}
            else if(range<paths[1].range) paths[1]={&peer,range};
            // Prefer a fresh neighbour over sending the pulse straight back.
            // A visitor can initiate an exchange but may leave mid-flight.
            if(parent && &other!=visitor && !peer.carrying && now_-peer.lastCarried>3.8 &&
               now_-peer.lastFire>.55) {
                // Prefer a well-separated neighbour across the bell, with
                // enough energy left to relay. This is camera independent.
                double axial=dot(toward,host->swimAxes[2]);
                double score=range*(1.-.82*range)*(1.-.85*axial*axial);
                if(score>best) {best=score; onward={&peer,range};}
            }
        }
        // A new arrival provokes a short pause and a response. Hysteresis
        // prevents a hovering visitor from continuously restarting the reflex.
        if(visitorNear>.16 && mind.visitorProximity<=.08 && mind.relayAt==0 && !mind.carrying) {
            mind.relayAt=now_+.20+.34*(1.-mind.boldness);
            mind.relayHops=0;
        }
        if(visitorNear>.16 || visitorNear<.08) mind.visitorProximity=visitorNear;
        if(visitor && visitorNear>.08 && paths[0].peer!=visitor->nerve && paths[1].peer!=visitor->nerve)
            paths[1]={visitor->nerve,1.-.82*visitorNear};
        double influence=host ? (&animal==visitor?.11:.47) : .08;
        mind.rhythm=mix(mind.rhythm,influence*coupling/std::max(.30,weights),response(2.6,sampleDt_));
        mind.pressureTarget=limited(load);
        if(host && &animal!=visitor) {
            // The host sets a common beat. Integrate frequency correction
            // instead of interpolating wrapped angles at the phase seam.
            double strength=tide.chorus*(.85+.15*parent->innerActivity);
            double beat=.92*now_+tau*randomUnit(host->seed)-.48*dot(offset,axis);
            mind.entrainment=strength*std::sin(beat-animal.stroke);
            mind.sleep=tide.sleep;
        }
        mind.pressure=std::clamp(pressure,0.,1.);
        mind.preferredLight=mix(mind.preferredLight,brightness,response(.034,sampleDt_));
        mind.habituation=mix(mind.habituation,std::max(mind.received,surprise),
                             response(mind.received>.12?.85:.11,sampleDt_));
        mind.hesitation=mix(mind.hesitation,surprise,response(4.,sampleDt_));
        double sensitivity=1.-.66*mind.habituation;
        Vec3 electric=mind.receivedFrom*(mind.received*sensitivity);
        Vec3 inner=mind.innerDirection*mind.innerActivity;
        double parentPulse=parent ? parent->emitted : 0.;
        // The host's contraction compresses the surrounding water. A returning
        // volley from one side of its colony also biases its next stroke.
        mind.attentionTarget=limited(senses+electric*1.6+inner+waterUp*(.42*mind.pressure));
        mind.intent=limited(wish+electric*(1.5*mind.boldness-.84)+inner*.92+
                             waterUp*(.39*mind.pressure)+unit(offset)*(.36*parentPulse));
        double phase=contractionPhase(animal.stroke);
        bool contracting=mind.previousPhase>=0 && mind.previousPhase<.94 && phase>=.94;
        mind.previousPhase=phase;
        bool reply=mind.relayAt>0 && now_>=mind.relayAt;
        if(reply) mind.relayAt=0;
        if(((contracting && !mind.carrying) || reply) && now_-mind.lastFire>1.18) {
            double energy=reply ? .82 : .56+.29*mind.boldness+.15*mind.pressure;
            mind.discharge=energy;
            mind.lastFire=now_;
            unsigned hops=reply?mind.relayHops:0;
            bool lead=parent && (mind.carrying || (hops==0 && now_>=parent->nextCascade && onward.peer));
            if(lead) {
                if(!mind.carrying) mind.lastCarried=now_;
                mind.carrying=false;
                parent->nextCascade=now_+4.6;
                if(hops>=3 || !onward.peer) {
                    // The last swimmer excites the membrane above it. Store
                    // the bearing in the host frame so the contact turns with it.
                    const auto& axes=host->swimAxes;
                    parent->answerAngle=std::atan2(dot(offset,axes[1]),dot(offset,axes[0]));
                    waves_.push_back({&mind,parent,now_,.54,energy,hops,parent});
                    parent->nextCascade=now_+2.45;
                } else {
                    // Reserve the next receiver until the impulse lands.
                    // This is one of the two local transmissions, not a copy.
                    onward.peer->carrying=true;
                    onward.peer->relayAt=0;
                    if(paths[0].peer!=onward.peer) paths[1]=onward;
                }
            }
            for(auto& path:paths) if(path.peer) {
                bool carrier=lead && hops<3 && path.peer==onward.peer;
                double duration=lead?.50+.36*path.range:.16+.74*path.range;
                waves_.push_back({&mind,path.peer,now_,duration,
                                  energy*(1.-.62*path.range),hops,carrier?parent:nullptr});
            }
        }
        double activity=.40*bellStroke(animal.stroke).muscle+.34*mind.emitted+
                        .44*mind.received+.23*mind.innerActivity;
        chorus+=activity;
        polarity=polarity+unit(offset)*activity;
    }
    if(parent && total) {
        double blend=response(3.4,sampleDt_);
        parent->innerActivity=mix(parent->innerActivity,std::min(1.,2.5*chorus/total),blend);
        parent->innerDirection=mix(parent->innerDirection,limited(polarity*(3./std::sqrt(double(total)))),blend);
    }
}

void NervousSystem::finish() {
    if(dt_<=0) return;
    for(auto& wave:waves_) {
        if(wave.delivered || now_<wave.start+wave.duration) continue;
        wave.delivered=true;
        auto& target=*wave.target;
        if(target.lastSeen!=now_ || wave.source->lastSeen!=now_ ||
           (wave.host && wave.host->lastSeen!=now_)) {
            if(wave.host && wave.host!=&target) target.carrying=false;
            wave.host=nullptr;
            continue;
        }
        if(wave.host==&target) {
            target.answerAt=now_;
            continue;
        }
        Vec3 direction=unit(wave.source->position-target.position);
        target.pulseLoad=std::min(1.,target.pulseLoad+.64*wave.energy);
        target.receivedFrom=unit(target.receivedFrom*target.received+direction*wave.energy);
        target.received=std::min(1.,target.received+.88*wave.energy);
        double threshold=.35+.23*target.habituation-.12*target.boldness;
        if(wave.host) {
            target.lastCarried=now_;
            target.carrying=true;
            target.relayAt=std::max(target.lastFire+1.19,now_+.20+.11*(1.-target.boldness));
            target.relayHops=wave.hops+1;
            continue;
        }
        if(!target.carrying && wave.hops<3 && target.relayAt==0 && now_-target.lastFire>1.05 && wave.energy>threshold) {
            target.relayAt=now_+.17+.23*(1.-target.boldness);
            target.relayHops=wave.hops+1;
        }
    }
    waves_.erase(std::remove_if(waves_.begin(),waves_.end(),[&](const Transmission& wave) {
        return wave.delivered && (!wave.host || now_>=wave.start+wave.duration+1.65);
    }),waves_.end());
    const double conduction=response(6.2,dt_), muscle=response(4.6,dt_);
    const double excitation=response(5.,dt_), decay=std::exp(-dt_*2.75);
    for(Nerve* mind:active_) {
        auto& m=*mind;
        // Two leaky stages model conduction to the nerve ring and the
        // slower myoepithelium. Inertia carries the body beyond each jet.
        if(m.lastColony!=now_) m.innerActivity*=decay;
        m.delayed=mix(m.delayed,m.intent,conduction);
        m.motor=mix(m.motor,m.delayed,muscle);
        m.excitation=mix(m.excitation,std::min(1.,m.received+.46*m.innerActivity+.22*m.pressure),excitation);
        double age=now_-m.lastFire;
        m.emitted=m.discharge*smooth(0.,.13,age)*std::exp(-3.8*std::max(0.,age-.13));
        m.muscleLoad=mix(m.muscleLoad,m.emitted,response(3.1,dt_));
        double pace=1.+.33*m.excitation+.14*m.innerActivity-.58*m.hesitation+m.rhythm;
        // A sensory sample changes the load, never the skin directly.
        // Exact two-stage relaxation for a held load keeps the initial
        // slope continuous even when the display batches simulation steps.
        auto relax=[&](auto target,auto& load,auto& strain,double rate) {
            double t=rate*dt_, decay=std::exp(-t);
            strain=target+((strain-target)+(load-target)*t)*decay;
            load=target+(load-target)*decay;
        };
        // The sensor stalks flex over several samples. A pulse can still
        // trigger a relay immediately without snapping the antenna open.
        relax(m.attentionTarget,m.attentionLoad,m.attention,3.6);
        relax(m.received,m.antennaLoad,m.antennaResponse,4.2);
        relax(m.pressureTarget,m.pressureLoad,m.compression,2.25);
        // Suspended tissue follows pressure and propulsion at different rates.
        Vec3 force=m.motor*(-.19)+m.compression*(-.25)-m.velocity*.15;
        force=force*(1./std::hypot(1.,length(force)/.14));
        relax(force,m.organLoad,m.organLag,2.1);
        relax(force,m.coreLoad,m.coreLag,.88);
        relax(m.pulseLoad,m.pulseStrain,m.disturbance,3.2);
        m.pulseLoad*=std::exp(-dt_*.38);
        pace=std::clamp(pace,.60,1.35)+.42*m.entrainment-.095*m.disturbance;
        pace=mix(pace,.19,m.sleep);
        m.tempo=mix(m.tempo,std::clamp(pace,.18,1.48),response(1.45,dt_));
        m.phaseShift=std::remainder(m.phaseShift+dt_*(m.tempo-1.)*m.naturalRate,tau);
        Vec3 target=m.motor*(.85+.54*m.boldness);
        // Keep signal timing intact. A resident's body takes longer to
        // follow its motor response, even during an intense relay.
        double responseRate=m.resident?.42:1.;
        double motionDt=dt_*responseRate;
        m.velocity=m.velocity+((target-m.displacement)*3.4-m.velocity*3.1)*motionDt;
        m.velocity=m.velocity+m.motor*(m.emitted*motionDt*2.9);
        // Smoothly approach 0.15 bell radii per second without clipping.
        double drag=m.resident?std::hypot(1.,length(m.velocity)*responseRate/.15):1.;
        m.displacement=limited(m.displacement+m.velocity*(motionDt/drag));
        m.received*=decay;
    }
}
} // namespace pelagic
