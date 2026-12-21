#include "Ecology.hpp"
#include "Game.hpp"
#include <chrono>

namespace pelagic {
constexpr double bodyBound=3.65; // Includes the extended, swaying tentacle tips.

Vec3 Game::Camera::transform(Vec3 p) const {
    Vec3 d=(p-eye)*(1/scale);
    return {dot(d,right),dot(d,up),dot(d,forward)};
}
CGPoint Game::Camera::project(Vec3 p) const {
    return {width*.5+focal*p.x/p.z,height*.5-focal*p.y/p.z};
}
bool Game::Camera::visible(Vec3 p,double r) const {
    double tx=width/(2*focal), ty=height/(2*focal);
    return p.z+r>=nearPlane && std::abs(p.x)<=tx*p.z+std::hypot(1.,tx)*r
           && std::abs(p.y)<=ty*p.z+std::hypot(1.,ty)*r;
}

void Game::Camera::look(double yaw,double pitch,double orbitRadius,double bank) {
    Vec3 initial=forward;
    Vec3 flat=horizontal(forward);
    Vec3 level=length(flat)>1.e-8 ? unit(flat) : Vec3{0,0,1};
    Vec3 side=unit(cross(waterUp,level));
    Vec3 heading=level*std::cos(yaw)+side*std::sin(yaw);
    double elevation=std::asin(std::clamp(dot(forward,waterUp),-1.,1.));
    // Leave a horizon even when the current climbs through a mouth.
    elevation=std::clamp(elevation+pitch,-1.48,1.48);
    forward=heading*std::cos(elevation)+waterUp*std::sin(elevation);
    right=unit(cross(waterUp,heading));
    up=cross(forward,right);
    right=right*std::cos(bank)+up*std::sin(bank);
    up=cross(forward,right);
    eye=eye+(initial-forward)*orbitRadius;
}

// Exact critically damped response for a held target, as in Stillwater.
// Keep velocity across input changes, including reversals and release.
template<class T> static void followTarget(T& p,T& v,T target,double rate,double dt) {
    double decay=std::exp(-rate*dt);
    T difference=p-target, impulse=v+difference*rate;
    p=target+(difference+impulse*dt)*decay;
    v=(v-impulse*(rate*dt))*decay;
}

void PathOffset::follow(Vec3 target,double elapsed) {
    // A grazing contact can change the permitted travel by several radii
    // in one frame. Bound acceleration and speed after all clearance tests.
    int steps=std::max(1,int(std::ceil(elapsed*120.)));
    double h=elapsed/steps;
    for(int i=0;i<steps;++i) {
        Vec3 acceleration=(target-position)*36.-velocity*12.;
        Vec3 next=velocity+acceleration*(h/std::max(1.,length(acceleration)/4.));
        next=next*(1./std::max(1.,length(next)/1.65));
        position=position+(velocity+next)*(.5*h);
        velocity=next;
    }
}

void Game::reset() {
    ++frame_.feedbackEpoch;
    horizon_={};
    pathOffset_={};
    for(unsigned i=0;i<motes_.size();++i)
        motes_[i]={{14*randomUnit(i*3+1)-7,14*randomUnit(i*3+2)-7,14*randomUnit(i*3+3)-7},{}};
    focus_=focusVelocity_=push_=pushVelocity_={};
    zoom_=1; zoomVelocity_=0;
    yawVelocity_=pitchVelocity_=viewVelocity_=0;
    aimVelocity_=tracking_=trackingVelocity_={};
    nerves_={};
    avatar_={};
    lingering_.reset();
    lingerWeight_=nextVisit_=0;
    steerLean_=steering_=steeringVelocity_={};
    bellAim_=midTrail_=tipTrail_=longTrail_=tailDrive_={};
    swimStroke_=0;
    wake_={};
    controls.left=controls.right=controls.up=controls.down=false;
    depth_=openingDepth;
    time_=0;
    bank_=0;
    yaw_=pitch_=controls.yaw=controls.pitch=0;
    currentSpeed_=controls.speed;
}

void Game::update(double elapsed) {
    // One slower clock for advection, water, neural relays and elastic motion.
    // Mouse look and steering response stay on the display clock.
    double dt=elapsed*.72;
    auto ease=[dt](double rate){return -std::expm1(-dt*rate);};
    bool paused=controls.paused;
    if (!paused) {
        currentSpeed_=mix(currentSpeed_,controls.speed,ease(3.2));
        time_+=dt;
        if (lingering_) {
            auto& visit=*lingering_;
            bool held=(controls.left!=controls.right || controls.up!=controls.down);
            if (!visit.released && (!held || time_-visit.lastAimed>.75))
                visit.released=time_;
            double sample=visit.released.value_or(time_);
            double departure=1.-smooth(0.,2.,time_-sample);
            lingerWeight_=smooth(0,1.15,sample-visit.start)*departure;
            if (departure==0) {
                lingering_.reset();
                nextVisit_=time_+2.;
            }
        }
        // Give the swimmer time to watch the colonies through the first
        // membranes. The current gradually picks up beyond their home waters.
        double current=mix(.10,1.,smooth(openingDepth+.09,.95,depth_));
        // A short surge after contraction, followed by a longer glide.
        double propulsion=1.+.055*bellStroke(swimStroke_).speed;
        depth_+=dt*currentSpeed_*current*propulsion*mix(1.,.012,lingerWeight_)/11;
    }
    lod_=mix(lod_,controls.fixedDetail?170.:lodTarget_,paused?1:ease(.20));
    // Both axes settle to 95% in about 0.6 seconds.
    constexpr double lookRate=8.;
    followTarget(yaw_,yawVelocity_,yaw_+std::remainder(controls.yaw-yaw_,tau),lookRate,elapsed);
    yaw_=std::remainder(yaw_,tau);
    followTarget(pitch_,pitchVelocity_,controls.pitch,lookRate,elapsed);
    if(paused) {
        avatarBlend_=controls.avatar?1.:0.;
        viewVelocity_=0;
    } else followTarget(avatarBlend_,viewVelocity_,controls.avatar?1.:0.,4.,elapsed);

    Level n=static_cast<Level>(std::floor(depth_));
    nerves_.begin(time_);
    world_.centreOn(n);
    route_=world_.routeAt(depth_);
    camera_.scale=route_.scale;
    camera_.nearPlane=.20*route_.swimmerSize/route_.scale;
    auto acrossMouth=[this](double station,Vec3 offset) {
        Level layer=static_cast<Level>(std::floor(station));
        Vec3 axis=unit(mix(world_.mouth(layer).axis,world_.mouth(layer+1).axis,
                           smooth(0,1,station-layer)));
        return offset-axis*dot(offset,axis);
    };
    Vec3 rise=acrossMouth(depth_,route_.normal)*route_.swimmerSize;
    body_=route_.centre+rise*.49;
    Vec3 baseEye=body_+rise*.09;
    const double fraction=depth_-n;
    Vec3 towardMouth=unit(world_.mouth(n+1).entry-route_.centre);
    double sightline=.82*smooth(0,.23,fraction)*(1-smooth(.72,1,fraction));
    Vec3 lookAhead=unit(mix(route_.tangent,towardMouth,sightline));
    // Frame the swimmer against the next habitat. Both targets are world
    // positions, so the dome slides behind the nearer arms as the rail bends.
    Vec3 toHabitat=unit(world_.level(n+1).position-body_);
    double approach=smooth(.10,.35,fraction)*(1.-smooth(.86,.99,fraction));
    Vec3 chaseDirection=unit(mix(lookAhead,toHabitat,approach));
    chaseDirection=unit(chaseDirection+waterUp*(.38*approach));
    double follow=4.18;
    double station=world_.trailingDepth(depth_,follow);
    Route chase=world_.routeAt(station);
    Vec3 railLens=chase.centre-acrossMouth(station,chase.normal)*(.48*chase.swimmerSize);
    Vec3 framedLens=body_-chaseDirection*(follow*route_.swimmerSize);
    // At the entrance the eye travels through the same aperture as the body.
    Vec3 chaseEye=mix(railLens,framedLens,approach);
    // Move alongside the swimmer on steep climbs so the lens can see its
    // profile and has a steady horizontal bearing through the turn.
    double climb=dot(unit(playerCentre()-chaseEye),waterUp);
    chaseEye.z-=1.65*route_.swimmerSize*smooth(.57,.96,climb);
    camera_.eye=mix(baseEye,chaseEye,avatarBlend_);
    waterLevel_=world_.waterLevel(camera_.eye,n);
    Vec3 lookBack=unit(playerCentre()-chaseEye);
    Vec3 look=unit(mix(lookAhead,lookBack,avatarBlend_));
    double targetBank=controls.steeringBank ? .09*steering_.x : 0.;
    bank_=mix(bank_,targetBank,paused?1.:ease(4));
    camera_.right=unit(cross(waterUp,look));
    camera_.up=cross(look,camera_.right);
    camera_.forward=look;
    camera_.focal=camera_.height*.5/std::tan(controls.fieldOfView*pi/360);
    railBody_=body_;
    railEye_=camera_.eye;
    Camera sight=camera_;
    sight.look(yaw_,pitch_,length(playerCentre()-sight.eye)*avatarBlend_,bank_);
    steer(paused?0.:elapsed,paused?0.:dt,sight);
    // The player belongs to the current passage and carries its own shoal.
    // Its lineage stays the same when the coordinate system is rebased.
    avatar_={-0x40000000,body_,route_.swimmerSize/bellRestWidth(7),0x5eed53u,false};
    avatar_.openingColony=true;
    auto& pilot=nerves_.bind(avatar_);
    avatar_.stroke=swimStroke_;
    Vec3 crown=unit(waterUp+horizontal(route_.tangent)*.26+horizontal(steerLean_)*.40+
                    horizontal(pilot.motor)*.13);
    avatar_.swimAxes=bellFrame(crown,{1,0,0});
    avatar_.tipBend=playerFlow(0.);
    if(!paused && dt>0.) {
        Vec3 shear=playerFlow(1.12)-avatar_.tipBend;
        int steps=std::max(1,int(std::ceil(dt*120.)));
        for(int i=0;i<steps;++i) wake_.advance(avatar_.tipBend,shear,dt/steps);
    }
    populate(avatar_,symbionts_);
    senseResidents(avatar_,symbionts_);
    for(size_t k=0;k<hosts_.size();++k)
        senseResidents(hosts_[k],railColonies_[k],hosts_[k].id==n?&avatar_:nullptr);
    nerves_.sense(nullptr,hosts_.data(),unsigned(hosts_.size()),waterUp,route_.tangent*.28,0.);
    // Orbit the swimmer in chase view. In first person the lens turns in place.
    camera_.look(yaw_,pitch_,length(playerCentre()-camera_.eye)*avatarBlend_,bank_);
    waterLevel_=world_.waterLevel(camera_.eye,n);
}

static double hostTide(const Node& node,double time) {
    const double rate=mix(.044,.076,randomUnit(node.seed^0x38ab27u));
    const double phase=tau*randomUnit(node.seed^0x2a7e31u);
    return (node.main?.014:.040)*std::sin(phase+time*rate);
}
// Limit apparent size to a fraction of the host so a distant shoal still
// reads as individual inhabitants inside one bell.
constexpr double maxExteriorResident=.115;
constexpr double maxNestedResident=.25;
constexpr double residentPixelCutoff=1.15;

void Game::populate(const Node& node,Residents& residents) {
    node.nerve->lastColony=time_;
    // A descendant may evict a cached local layout, so materialise this generation first.
    // The water in a passage follows the current while its host leans.
    // Always seed that layout at rest, even after a cache eviction.
    const Node& water=node.main?world_.level(node.id):node;
    const auto& layout=world_.layout(water);
    residents.count=0;
    Vec3 eye=(node.position-railEye_)*(1/node.scale);
    double outside=smooth(.34,.92,length(eye));
    if (node.main) {
        const auto& mouth=world_.mouth(node.id);
        double approach=dot(mouth.centre-railEye_,mouth.axis)/node.scale;
        outside=smooth(-.05,.48,approach);
    }
    double observation=node.observation*.65;
    if (lingering_ && !node.main && node.id==lingering_->layer && node.seed==lingering_->seed)
        observation=lingerWeight_;
    outside=mix(outside,1.,observation);
    double hostPixels=camera_.focal/std::max(.01,length(eye));
    int shape=node.main?int((node.id%8+8)%8):int(node.seed%8);
    double phaseOfBell=shape*2.399963+randomUnit(node.seed)*tau;
    const auto& axes=node.swimAxes;
    Vec3 lamp=unpack(optics::waterLightAxis(float(phaseOfBell)));
    // A bell's water travels with its centre, tilt and stroke. A slow eddy
    // turns the local water around its crown axis, strongest near the rim.
    const double eddy=hostTide(node,time_);
    // Average the local water velocity over progressively longer intervals
    // down the strand. Use host coordinates so rebasing cannot kick the tips.
    const double midFlow=(eddy-hostTide(node,time_-.42))/.42;
    const double tipFlow=(eddy-hostTide(node,time_-1.15))/1.15;
    const Vec3 waterCentre=node.main?water.position:
        node.position+axes[2]*(node.scale*residentStrokeLift(node.stroke));
    const auto tide=tideAt(time_);
    for (unsigned i=node.main?1:0; i<layout.size(); ++i) {
        Node resident=World::child(node,layout[i],i);
        auto& nerve=nerves_.bind(resident);
        // The neural field uses native spacings, independent of optical
        // magnification and the position of the camera.
        bool aboard=&node==&avatar_;
        nerve.resident=true;
        nerve.inPlayer=aboard;
        if(aboard) resident.scale*=2.05;
        nerve.radius=resident.scale;
        // Seen through a whole bell, its gel magnifies the small swimmers.
        // Resolve back to native scale as the eye enters their water.
        resident.observation=observation;
        double variation=randomUnit(resident.seed);
        double footprint=(6.+4.*variation)/hostPixels;
        double readable=node.scale*std::clamp(footprint,.046+.036*variation,maxExteriorResident);
        // A few larger residents remain distinguishable as hosts in their
        // own right. Reveal the rest as their native sizes become legible.
        if (!node.main) {
            double rank=i<3 ? .21+.04*variation : .058+.020*variation;
            double lens=std::min(.15,(9.+4.*variation)/hostPixels);
            readable=node.scale*mix(rank,std::max(rank,lens),observation);
        }
        if(!aboard) resident.scale=mix(resident.scale,std::max(resident.scale,readable),outside);
        // A contraction propels the swimmer along its loop; the bell aims
        // just ahead, while successive tentacle sections follow its wake.
        double tempo=.87*(.86+.29*variation), rate=.38+.18*variation, seedAngle=variation*tau;
        const bool openingBasin=node.main && node.id==0;

        nerve.naturalRate=tempo;
        resident.stroke=time_*tempo+seedAngle+nerve.phaseShift;
        double bearing=seedAngle, coursePhase=seedAngle;
        bool crossing=node.main && node.id%6==0 && i==3;
        if (crossing) {
            // The high swimmer sweeps across the basin while the current
            // passes underneath. Its heading and wake use the same wide arc.
            bearing=.16;
            coursePhase=0.;
            rate=.34;
        } else if (unsigned shoal=layout[i].shoal) {
            // Neighbours share a slow turn around their individual homes.
            // Individual stroke clocks still propel each bell and its wake.
            double shared=randomUnit(node.seed^(shoal*0x85ebca6bu));
            bearing=tau*shared+.42*(variation-.5);
            coursePhase=bearing+.52*(randomUnit(resident.seed^0x72abu)-.5);
            rate=.34+.13*shared;
        }
        // One slow orbit for the whole shoal, independent of bell cadence.
        rate*=openingBasin?.08:node.main?.21:.15;
        auto course=[&](double delay) {
            // Speed rises on contraction, then falls gradually to a cruising
            // speed. Even during refill the swimmer keeps making headway.
            double surge=.16*bellStroke(resident.stroke+delay*tempo).travel;
            return coursePhase+rate*(time_+delay+surge/tempo);
        };
        auto inHost=[&](Vec3 v) {
            return node.main?v:axes[0]*v.x+axes[1]*v.y+axes[2]*v.z;
        };
        double bank=(node.main?.65:.16)*std::sin(bearing);
        Vec3 across=inHost({std::cos(bearing),std::sin(bearing),0});
        Vec3 along=inHost({-std::sin(bearing)*std::cos(bank),std::cos(bearing)*std::cos(bank),std::sin(bank)});
        // A small third harmonic flattens the sides of the loop, giving the
        // bell a straighter glide between rounded turns. Use its derivative
        // for the leading bell and for both samples of the trailing wake.
        constexpr double shoulder=.10;
        auto heading=[&](double delay) {
            double a=course(delay);
            Vec3 velocity=across*(-std::sin(a)+3*shoulder*std::sin(3*a))
                         +along*(.72*(std::cos(a)+3*shoulder*std::cos(3*a)));
            double effort=1.+.09*bellStroke(resident.stroke+delay*tempo).speed;
            return unit(waterUp+horizontal(velocity)*((node.main?.32:.20)*effort));
        };
        // A fixed meridian keeps the colony inside a bell from spinning
        // as its host leans into successive legs of the swimming loop.
        Vec3 meridian=Vec3{1,0,0}*std::cos(bearing)+cross(waterUp,{1,0,0})*std::sin(bearing);
        Vec3 z=unit(heading(.16)+horizontal(nerve.motor)*.23);
        resident.swimAxes=bellFrame(z,meridian);
        const auto& x=resident.swimAxes[0];
        const auto& y=resident.swimAxes[1];
        auto wake=[&](double delay,double reach) {
            Vec3 past=heading(-delay);
            return Vec3{-reach*dot(past,x),-reach*dot(past,y),0};
        };
        resident.midBend=wake(.45,.50);
        resident.tipBend=mix(wake(.91,.89),wake(1.42,.89),.55);
        double a=course(0);
        Vec3 loop=across*(std::cos(a)-shoulder*std::cos(3*a))
                 +along*(.72*(std::sin(a)+shoulder*std::sin(3*a)));
        // Distances are fractions of this host. The magnification used to
        // reveal small swimmers on approach must not enlarge their orbits.
        double excursion=std::min(node.main?.040:.026,.60*layout[i].ratio);
        if(openingBasin) excursion=std::min(.012,.38*layout[i].ratio);
        else if(crossing) excursion=std::min(.021,1.1*layout[i].ratio);
        Vec3 home=inHost(layout[i].offset)*(1.-1.3*excursion);
        Vec3 tangent=cross(axes[2],home);
        // A small eddy in a giant host can sweep a tiny swimmer many
        // body lengths. Limit its reach using the native bell radius.
        double sweep=length(tangent)*(node.main?.014:.040)/layout[i].ratio;
        tangent=tangent*(1./std::hypot(1.,sweep/.65));
        double wave=.5+.5*std::sin(.095*time_-5.*dot(home,axes[0]));
        Vec3 shoal=axes[0]*std::cos(.052*time_)+axes[1]*std::sin(.052*time_);
        Vec3 offset=home+tangent*eddy+loop*(excursion*(1.-.83*tide.sleep))
                    +shoal*(tide.migration*excursion*(1.+wave));
        Vec3 localFlow{dot(tangent,x),dot(tangent,y),0};
        double scaleRatio=std::min(28.,node.scale/nerve.radius);
        resident.midBend=resident.midBend+localFlow*(midFlow*scaleRatio*.65);
        resident.tipBend=resident.tipBend+localFlow*(tipFlow*scaleRatio*1.35);
        double excursionLimit=std::min(nerve.radius*.91,node.scale*.038);
        resident.position=waterCentre+offset*(node.scale*(node.main?1.:.83))+nerve.displacement*excursionLimit;
        nerve.position=resident.position;
        Vec3 relative=(resident.position-node.position)*(1/node.scale);
        Vec3 local{dot(relative,axes[0]),dot(relative,axes[1]),dot(relative,axes[2])};
        double glow=1-smooth(.08,.94,length(local-lamp*.47));
        double illumination=.82+.48*glow;
        if (observation>0) {
            double band=optics::lightBand(pack(local).xyz,float(phaseOfBell),float(time_*.70+phaseOfBell));
            illumination=mix(illumination,.58+.52*glow+.88*band,observation);
        }
        resident.waterLight=illumination*(1.+.56*wave*tide.migration-.48*tide.sleep);
        residents.nodes[residents.count++]=resident;
    }
    // A bud stays attached through the first part of growth. Its stable
    // identity survives rebasing and it remains a resident after release.
    if(node.main && node.id%3==0 && residents.count && residents.count<residents.nodes.size()) {
        double age=depth_-node.id;
        double growth=smooth(.81,.94,age);
        if(growth<.002) return;
        const Node& parent=residents.nodes[0];
        Node bud=World::child(node,{{},.01},51);
        bud.scale=parent.scale*.43*growth;
        bud.swimAxes=parent.swimAxes;
        bud.position=parent.position+parent.swimAxes[0]*
            (parent.scale*(.72+.88*growth+.75*smooth(.90,1.24,age)));
        auto& brain=nerves_.bind(bud);
        brain.radius=parent.nerve->radius*.43*growth;
        brain.naturalRate=.94;
        brain.resident=true;
        bud.stroke=time_*.94+brain.phaseShift;
        bud.waterLight=parent.waterLight;
        residents.nodes[residents.count++]=bud;
    }
}
void Game::senseResidents(const Node& host,Residents& residents,Node* visitor) {
    if(!nerves_.sampling()) return;
    int shape=host.main?int((host.id%8+8)%8):int(host.seed%8);
    double phase=shape*2.399963+randomUnit(host.seed)*tau;
    Vec3 lamp=unpack(optics::waterLightAxis(float(phase)));
    const auto& axes=host.swimAxes;
    Vec3 light=(axes[0]*lamp.x+axes[1]*lamp.y+axes[2]*lamp.z)*.47;
    double swirl=(hostTide(host,time_)-hostTide(host,time_-.42))/.42;
    Vec3 flow=host.main?world_.routeAt(host.id).tangent*.23:axes[2]*(-.32*bellStroke(host.stroke).speed);
    if(visitor) {
        Vec3 local=(visitor->position-host.position)*(1./host.scale);
        visitor->waterLight=.82+.48*(1.-smooth(.08,.94,length(local-light)));
    }
    nerves_.sense(&host,residents.nodes.data(),residents.count,light,flow,swirl*85.,visitor);
}
void Game::children(const Node& node,double fade) {
    Residents local;
    const Residents* colony=&local;
    if (node.main) colony=&railColonies_.at(node.id-firstColony_);
    else {
        populate(node,local);
        senseResidents(node,local);
    }
    if(buildDrawLists_ && controls.showSignals) traceScent(node,fade);
    for (unsigned i=0;i<colony->count;++i) visit(colony->nodes[i],fade);
}

void Game::steer(double elapsed,double dt,const Camera& sight) {
    Vec3 input{double(controls.right)-controls.left,double(controls.up)-controls.down,0};
    if (length(input)>1) input=unit(input);
    bool steeringHeld=length(input)>0;
    // Read the keys in screen space, but keep the spring and its velocity
    // in the current's frame so turning the mouse cannot move the swimmer.
    Vec3 wish=sight.right*input.x+sight.up*input.y;
    input={dot(wish,route_.widthAxis),dot(wish,route_.normal),0};
    if (!steeringHeld && lingering_) input=lingering_->steering*lingerWeight_;
    // The bell leads the turn. Substep the changing thrust so a slow
    // frame does not turn a reversal into a sudden sideways jump.
    int steps=std::max(1,int(std::ceil(elapsed*120.)));
    double step=dt/steps, responseStep=elapsed/steps;
    double tempo=avatar_.nerve?avatar_.nerve->tempo:1.;
    for(int i=0;i<steps;++i) {
        followTarget(bellAim_,aimVelocity_,input,2.05,responseStep);
        followTarget(steering_,steeringVelocity_,bellAim_,1.65,responseStep);
        swimStroke_=wrap(swimStroke_+step*.87*(.91+.095*length(bellAim_))*tempo,tau);
    }
    Vec3 direction=route_.widthAxis*steering_.x+route_.normal*steering_.y;
    if(avatar_.nerve) {
        Vec3 reflex=avatar_.nerve->displacement;
        direction=direction+(reflex-route_.tangent*dot(reflex,route_.tangent))*(.095*(1.-length(steering_)));
    }
    steerLean_=route_.widthAxis*bellAim_.x+route_.normal*bellAim_.y;
    double bend=std::abs(depth_-std::round(depth_));
    double reach=std::min(.095*route_.scale,4.*route_.swimmerSize)
                 *mix(.12,1.,smooth(.02,.18,bend));
    double travel=reach*length(direction);
    direction=unit(direction);
    // A large habitat can fill the view from several body lengths outside
    // its membrane. Recognise a sustained steer towards it from that water.
    auto viewingRoom=[&](const Node& fish) {
        return fish.openingColony ? std::max(0.,1.7*fish.scale-3.*route_.swimmerSize) : 0.;
    };
    Node candidate{};
    double best=1.e30;
    const Node* companion=nullptr;
    firstColony_=static_cast<Level>(std::floor(depth_))-4;
    for (size_t k=0;k<railColonies_.size();++k) {
        auto& colony=railColonies_[k];
        auto& host=hosts_[k];
        host=world_.level(firstColony_+k);
        auto& mind=nerves_.bind(host);
        double phase=int((host.id%8+8)%8)*2.399963+randomUnit(host.seed)*tau;
        // The great bells lean into their colony's turn. Pivot at the
        // entrance so the current still runs through the open mouth.
        const auto& mouth=world_.mouth(host.id);
        Vec3 axis=unit(mouth.axis+mind.displacement*.095);
        double angle=.42*std::sin(phase);
        host.swimAxes=bellFrame(axis,{std::cos(angle),std::sin(angle),0});
        host.position=mouth.centre-axis*(mouthHeight*host.scale);
        mind.position=host.position;
        mind.naturalRate=.54+.09*std::sin(phase);
        host.stroke=time_*mind.naturalRate+phase+mind.phaseShift;
        populate(host,colony);
        for (unsigned i=0;i<colony.count;++i) {
            Node& fish=colony.nodes[i];
            double clearance=1.22*fish.scale+1.95*route_.swimmerSize;
            Vec3 gap=fish.position-railBody_;
            double distance=length(gap);
            // Residents crossing the current give the on-rails swimmer room.
            // Move the host before drawing its descendants, carrying its colony with it.
            if (distance<clearance) {
                gap=(distance>1.e-12?unit(gap):route_.widthAxis)*clearance;
                fish.position=railBody_+gap;
                fish.nerve->position=fish.position;
            }
            if (lingering_ && fish.id==lingering_->layer && fish.seed==lingering_->seed)
                companion=&fish;
            // Select a visible neighbour in the direction of the player's
            // steering, measuring proximity to its bell rather than its centre.
            if (steeringHeld && !lingering_ && dt>0 && time_>=nextVisit_ &&
                length(steering_)>.28 && fish.id>=waterLevel_-.3 && fish.id<waterLevel_+2.1) {
                Vec3 view=sight.transform(fish.position);
                Vec3 side=gap-route_.tangent*dot(gap,route_.tangent);
                double alignment=dot(unit(side),direction);
                double margin=length(gap-direction*travel)-clearance;
                double range=1.8*reach+.55*fish.scale+route_.swimmerSize+viewingRoom(fish);
                if (alignment>.48 && margin<range && view.z>camera_.nearPlane &&
                    sight.visible(view,fish.scale/camera_.scale) &&
                    camera_.focal*fish.scale/(camera_.scale*view.z)>7.) {
                    double score=margin/range+.55*(1.-alignment);
                    if (score<best) { best=score; candidate=fish; }
                }
            }
            double along=dot(gap,direction);
            double perpendicular2=dot(gap,gap)-along*along;
            if (along>0 && perpendicular2<clearance*clearance) {
                double contact=along-std::sqrt(clearance*clearance-perpendicular2);
                travel=std::min(travel,std::max(0.,contact));
            }
        }
    }
    Vec3 target=direction*(travel/route_.swimmerSize);
    pathOffset_.follow({dot(target,route_.widthAxis),dot(target,route_.normal),0},elapsed);
    Vec3 lateral=pathOffset_.position;
    Vec3 offset=(route_.widthAxis*lateral.x+route_.normal*lateral.y)*route_.swimmerSize;
    // While the player coasts, let a crossing neighbour yield the remaining
    // clearance instead of projecting the player instantly back onto the rail.
    for(auto& group:railColonies_) for(unsigned i=0;i<group.count;++i) {
        auto& fish=group.nodes[i];
        Vec3 gap=fish.position-(railBody_+offset);
        double distance=length(gap);
        double clearance=1.22*fish.scale+1.95*route_.swimmerSize;
        if(distance<clearance) {
            fish.position=railBody_+offset+(distance>1.e-12?unit(gap):route_.widthAxis)*clearance;
            fish.nerve->position=fish.position;
        }
    }
    body_=railBody_+offset;
    // Track actual travel after clearance checks, in body lengths in the
    // current's frame. This history survives a change of world origin.
    Vec3 previousDrive=tailDrive_;
    tailDrive_={dot(offset,route_.widthAxis)/route_.swimmerSize+.36*dot(steerLean_,route_.widthAxis),
                dot(offset,route_.normal)/route_.swimmerSize+.36*dot(steerLean_,route_.normal),0};
    // Propagate the actual displacement down the wake, interpolating
    // between frames so the tips keep drifting while the bell turns.
    double midResponse=-std::expm1(-5.2*step);
    double longResponse=-std::expm1(-5.5*step);
    double tipResponse=-std::expm1(-2.85*step);
    for(int i=0;i<steps;++i) {
        Vec3 drive=mix(previousDrive,tailDrive_,(i+.5)/steps);
        Vec3 mid=mix(midTrail_,drive,midResponse);
        Vec3 tip=mix(tipTrail_,(midTrail_+mid)*.5,tipResponse);
        longTrail_=mix(longTrail_,(tipTrail_+tip)*.5,longResponse);
        tipTrail_=tip;
        midTrail_=mid;
    }
    // Track only lateral displacement, measured in bell radii. World
    // coordinates change scale at each passage and cannot be smoothed directly.
    followTarget(tracking_,trackingVelocity_,lateral,3.3,elapsed);
    Vec3 lag=tracking_-lateral;
    lag=lag*(avatarBlend_/(1.+length(lag)/.32));
    camera_.eye=railEye_+offset+(route_.widthAxis*lag.x+route_.normal*lag.y)*route_.swimmerSize;
    if (best<1.e30) {
        lingering_=Visit{candidate.id,candidate.seed,time_,steering_,time_,std::nullopt};
    }
    if (companion && steeringHeld && !lingering_->released && dt>0) {
        Vec3 gap=companion->position-railBody_;
        Vec3 side=gap-route_.tangent*dot(gap,route_.tangent);
        Vec3 lateralWish=route_.widthAxis*input.x+route_.normal*input.y;
        double range=1.22*companion->scale+3.*route_.swimmerSize+3.*reach+viewingRoom(*companion);
        if (length(gap)<range && dot(unit(side),unit(lateralWish))>.20) {
            lingering_->lastAimed=time_;
            lingering_->steering=steering_;
        }
    }
    Vec3 focusTarget{},pushTarget{};
    double zoomTarget=1.;
    if (companion && lingerWeight_>0) {
        Vec3 toBell=companion->position-camera_.eye;
        double distance=length(toBell);
        Vec3 aim=unit(toBell);
        double sample=lingering_->released.value_or(time_);
        double closeUp=smooth(0,1.5,sample-lingering_->start)*(1-smooth(0.,2.,time_-sample));
        // Leave space for the pulse and near clip plane. A modest lens
        // change still reveals the colony when the eye is already close.
        double room=std::max(0.,distance-1.65*companion->scale-camera_.nearPlane*camera_.scale);
        double push=std::min({.26*distance,room,2.*route_.swimmerSize});
        pushTarget=aim*(push*closeUp/route_.swimmerSize);
        double radiusPixels=camera_.focal*companion->scale/std::max(distance-push*closeUp,companion->scale);
        double magnification=std::clamp(.15*camera_.height/radiusPixels,1.17,2.45);
        zoomTarget=mix(1.,magnification,closeUp);
        double weight=.78*lingerWeight_*smooth(0,.45,dot(aim,camera_.forward));
        focusTarget=(aim-camera_.forward)*weight;
    }
    // A neighbour can leave the active colony before its visit expires.
    // Ease every lens adjustment back to neutral even when the target is gone.
    followTarget(focus_,focusVelocity_,focusTarget,6.,elapsed);
    followTarget(push_,pushVelocity_,pushTarget,6.,elapsed);
    followTarget(zoom_,zoomVelocity_,zoomTarget,6.,elapsed);
    camera_.eye=camera_.eye+push_*((1.-avatarBlend_)*route_.swimmerSize);
    camera_.focal*=zoom_;
    Vec3 previous=camera_.forward;
    camera_.forward=unit(previous+focus_);
    camera_.right=unit(cross(camera_.up,camera_.forward));
    camera_.up=cross(camera_.forward,camera_.right);
    double radius=length(playerCentre()-camera_.eye)*avatarBlend_;
    camera_.eye=camera_.eye+(previous-camera_.forward*zoom_)*radius;
}
void Game::visit(const Node& node,double fade) {
    Vec3 p=camera_.transform(node.position);
    double rad=node.scale/camera_.scale, dist=length(p);
    if (!camera_.visible(p,rad*bodyBound)) return;
    if (buildDrawLists_ && camera_.focal*rad/std::max(camera_.nearPlane,dist)>residentPixelCutoff) jelly(node,fade);
    if (camera_.focal*rad*maxNestedResident/std::max(camera_.nearPlane,dist-rad)>residentPixelCutoff) children(node,fade);
}
void Game::colonies() {
    Level n=static_cast<Level>(std::floor(depth_));
    for (Level i=n-4; i<waterLevel_+2.5; ++i) {
        const Node& node=hosts_.at(i-firstColony_);
        Vec3 p=camera_.transform(node.position);
        double rad=node.scale/camera_.scale;
        if (buildDrawLists_ && camera_.visible(p,rad*bodyBound)) jelly(node,1);
        // A resident displaced around the current can extend beyond the
        // host silhouette. Cull these cached residents on their own bounds.
        double fade=smooth(-3.8,-2.8,i-depth_);
        if (fade>0 && camera_.focal*rad*std::max(maxExteriorResident,World::largestResidentRatio(node))/std::max(camera_.nearPlane,length(p)-rad)>residentPixelCutoff)
            children(node,fade*(1-smooth(1.,2.5,i-waterLevel_)));
    }
}
// A shared edge keeps adjoining ribbon segments continuous as the camera orbits.
Game::CurrentEdge Game::currentEdge(Vec3 centre,Vec3 tangent,double width,Vec3 light,double phase) const {
    Vec3 p=camera_.transform(centre);
    Vec3 t{dot(tangent,camera_.right),dot(tangent,camera_.up),dot(tangent,camera_.forward)};
    Vec3 side=unit(cross(t,p));
    double radius=width/camera_.scale;
    double pixel=std::max(p.z,camera_.nearPlane)/camera_.focal;
    double spread=std::max(radius,.85*pixel);
    // Fade a ribbon as it approaches the eye, before a single luminous
    // crest can cover the entire view.
    double closeFade=smooth(3.,10.,length(p)/spread);
    light=light*(closeFade*radius/spread*smooth(camera_.nearPlane,4*camera_.nearPlane,length(p)));
    return {{{pack(p-side*spread,phase),pack(light,-1)}, {pack(p+side*spread,phase),pack(light,1)}}};
}

void Game::currentSegment(const CurrentEdge& a,const CurrentEdge& b) {
    Vec3 left=unpack(a[0].positionPhase.xyz),right=unpack(b[1].positionPhase.xyz);
    Vec3 middle=(left+right)*.5;
    double bound=.5*length(left-right)+length(unpack(a[1].positionPhase.xyz)-left)
                                       +length(unpack(b[0].positionPhase.xyz)-right);
    if(!camera_.visible(middle,bound)) return;
    frame_.currents.insert(frame_.currents.end(),{a[0],a[1],b[0],b[0],a[1],b[1]});
}

Game::CurrentLane Game::currentLane(double depth,double time,int lane) {
    double wave=tau*wrap(depth,1.)+lane*1.31;
    double side=2.*wave+time*.14, lift=wave-time*.10;
    return {wave,(lane-2)*.66+.19*std::sin(side),-.86+.35*std::cos(lift),
            .19*.14*std::cos(side),.35*.10*std::sin(lift)};
}

// Advect marine snow in a volume moving with the path. Body units
// keep the flow continuous across changes of habitat scale and origin.
void Game::suspendedMatter(double dt) {
    double storm=tideAt(time_).storm;
    Vec3 drift=pathOffset_.velocity;
    double size=route_.swimmerSize;
    Vec3 centre=route_.widthAxis*pathOffset_.position.x+route_.normal*pathOffset_.position.y;
    Vec3 motion=route_.widthAxis*drift.x+route_.normal*drift.y+route_.tangent*.46;
    double jet=bellStroke(swimStroke_).speed;
    // Only neighbours intersecting the local volume can displace its snow.
    struct Swimmer { Vec3 p,axis; double radius,stroke; };
    std::array<Swimmer,400> nearby;
    unsigned count=0;
    for(const auto& group:railColonies_) for(unsigned k=0;k<group.count;++k) {
        const auto& fish=group.nodes[k];
        Vec3 p=(fish.position-railBody_)*(1./size);
        double radius=fish.scale/size;
        if(radius>.12 && radius<4. && length(p)<7.+2.*radius)
            nearby[count++]={p,fish.swimAxes[2],radius,bellStroke(fish.stroke).speed};
    }
    for(unsigned i=0;i<motes_.size();++i) {
        auto& m=motes_[i];
        Vec3 d=m.point-centre;
        double r=length(d);
        Vec3 outward=unit(d);
        double wake=dot(d,route_.tangent);
        Vec3 radial=d-route_.tangent*wake;
        double eddy=std::exp(-.74*dot(radial,radial))*smooth(-4.,-.9,wake)*(1.-smooth(-.8,.35,wake));
        Vec3 flow=route_.tangent*(-.46)+Vec3{.11*std::sin(m.point.y+time_*.21),
            .09*std::cos(m.point.z*.7-time_*.15),.07*std::sin(m.point.x-time_*.12)};
        flow=flow+cross(route_.tangent,radial)*(.11*storm)+route_.normal*(.32*storm);
        flow=flow+outward*((.56+.22*jet+dot(motion,outward))*(1.-smooth(.86,1.85,r)))
             +cross(route_.tangent,radial)*(.48*eddy)+motion*(.49*eddy);
        for(unsigned k=0;k<count;++k) {
            const auto& fish=nearby[k];
            Vec3 delta=m.point-fish.p;
            if(dot(delta,delta)>4.*fish.radius*fish.radius) continue;
            double influence=1.-smooth(.65,2.,length(delta)/fish.radius);
            Vec3 normal=unit(delta);
            double inward=std::min(0.,dot(flow,normal));
            flow=flow+(normal*(.22-inward)+fish.axis*(.24*fish.stroke)
                +cross(fish.axis,normal)*.32)*influence;
        }
        m.velocity=mix(m.velocity,flow,-std::expm1(-2.6*dt));
        m.point=m.point+m.velocity*dt;
        for(auto c:{&m.point.x,&m.point.y,&m.point.z}) *c-=14.*std::round(*c/14.);
        if(!buildDrawLists_) continue;
        double fade=1.-smooth(4.8,6.9,length(m.point));
        if(fade<=0) continue;
        Vec3 p=camera_.transform(railBody_+m.point*size);
        double z=p.z*camera_.scale/size;
        if(z<.35 || !camera_.visible(p,0)) continue;
        auto point=camera_.project(p);
        double grain=randomUnit(i+8772);
        double opacity=fade*smooth(.35,1.4,z)*(.18+.42*grain)*smooth(.65,1.,r);
        Vec3 q{point.x,point.y,length(p)};
        double radius=std::clamp((.46+1.08*grain)*frame_.height/900.*3./z,.34,2.1);
        // Nearby swimmers reveal suspended grains in their own colours.
        Vec3 tint{.55,.70,.78};
        double light=0.;
        for(const auto& emitter:frame_.pulses) {
            Vec3 d=p-unpack(emitter.centreRadius.xyz);
            double r2=emitter.centreRadius.w*emitter.centreRadius.w;
            double energy=emitter.radiance.w*(1.-smooth(0.,6.*r2,dot(d,d)));
            tint=mix(tint,unpack(emitter.radiance.xyz),std::min(1.,energy*2.));
            light+=energy;
        }
        opacity*=1.+1.35*storm;
        opacity*=.80-.40*frame_.openWater+.88*std::min(1.,light);
        frame_.signals.push_back({pack(q,radius),pack(q),pack(tint,opacity)});
    }
}

void Game::ribbon() {
    // Sample absolute stations so crests travel through layer joins and keep
    // their place in the water when the swimmer steers off the route.
    constexpr int lanes=5;
    const Level first=Level(std::floor((depth_-.45)*currentRows)), last=Level(std::ceil((depth_+1.8)*currentRows));
    Level origin=Level(std::floor(depth_));
    if(waterwayOrigin_!=origin) {
        // World coordinates rebase at integer depths. Measure each course in
        // swimmer lengths so a crest stays readable even in the enormous opening basin.
        for(int slot=0;slot<4;++slot) {
            auto& course=waterways_[slot];
            Level level=origin-1+slot;
            course.travel[0]=0.;
            for(int j=0;j<=currentRows;++j) {
                auto& next=course.route[j];
                next=world_.routeAt(level+double(j)/currentRows);
                if(j) {
                    const auto& prev=course.route[j-1];
                    course.travel[j]=course.travel[j-1]+.37*length(next.centre-prev.centre)/
                                                          (.5*(next.swimmerSize+prev.swimmerSize));
                }
            }
            // Complete a whole number of crests at each join. Both adjacent
            // courses then agree on the phase without storing an endless history.
            double cycles=course.travel.back();
            double factor=std::max(1.,std::round(cycles))/cycles;
            for(double& travel:course.travel) travel*=factor;
        }
        waterwayOrigin_=origin;
    }
    std::array<CurrentEdge,lanes> previous;
    double base=0.;
    for(Level row=first;row<=last;++row) {
        double d=double(row)/currentRows, along=d-depth_;
        Level layer=Level(std::floor(d));
        const auto& course=waterways_[layer-origin+1];
        int index=int(row-layer*currentRows);
        if(row!=first && index==0) base+=waterways_[layer-origin].travel.back();
        const Route& route=course.route[index];
        double lip=std::floor(d+.5);
        const auto palette=paletteAtDepth(lip-1+smooth(-.08,.08,d-lip));
        double fade=smooth(-.45,-.31,along)*(1.-smooth(1.2,1.8,along));
        // Share a conservative broad phase across the five streamlines.
        std::array<const Node*,400> obstacles;
        unsigned obstacleCount=0;
        for(const auto& group:railColonies_) for(unsigned j=0;j<group.count;++j) {
            const Node& fish=group.nodes[j];
            Vec3 gap=route.centre-fish.position;
            double reach=2.5*fish.scale+8.*route.swimmerSize;
            if(dot(gap,gap)<reach*reach) obstacles[obstacleCount++]=&fish;
        }
        for(int lane=0;lane<lanes;++lane) {
            auto stream=currentLane(d,time_,lane);
            Vec3 p=route.centre+(route.widthAxis*stream.side+route.normal*stream.lift)*route.swimmerSize;
            Vec3 deflection{};
            Vec3 side=route.widthAxis*(lane%2?1.:-1.);
            auto divert=[&](const Node& fish) {
                Vec3 gap=p-fish.position;
                double radius=fish.scale;
                if(dot(gap,gap)<6.25*radius*radius)
                    deflection=deflection+diversion(gap,route.tangent,radius,side);
            };
            divert(avatar_);
            for(unsigned j=0;j<obstacleCount;++j) divert(*obstacles[j]);
            p=p+deflection*(route.swimmerSize/std::hypot(route.swimmerSize,length(deflection)));
            Vec3 tint=mix(palette.bright,palette.contrast,.19+.14*std::sin(stream.wave));
            tint=mix(tint,{.88,.98,1.},.36);
            double phase=base+course.travel[index]+wrap(-time_*.22+lane*.37,1.);
            auto edge=currentEdge(p,route.tangent,route.swimmerSize*.17,tint*(.72*fade),phase);
            if(row!=first) currentSegment(previous[lane],edge);
            previous[lane]=edge;
        }
    }
}

void Game::bellCurrent(const Node& node,const std::array<Vec3,3>& axes,const LayerPalette& palette,
                       double opacity,double apparent) {
    double intensity=opacity*smooth(13.,49.,apparent);
    if(intensity<.002) return;
    double origin=tau*randomUnit(node.seed^0xb46du), tide=hostTide(node,time_);
    double level=node.main?0.:residentStrokeLift(node.stroke);
    // Short arcs of suspended light sit at different depths inside the bell.
    // Their angular displacement is the same tide sampled by the residents.
    for(int lane=0;lane<3;++lane) {
        double bearing=origin+lane*2.26;
        double radius=.32+.073*lane, sweep=2.25+.18*lane;
        CurrentEdge previous;
        constexpr int steps=22;
        for(int i=0;i<=steps;++i) {
            double u=double(i)/steps, angle=bearing+sweep*u;
            double c=std::cos(angle),s=std::sin(angle);
            Vec3 radial=axes[0]*c+axes[1]*s, tangent=axes[1]*c-axes[0]*s;
            double height=.055+.052*lane+.038*std::sin(angle-bearing);
            Vec3 p=node.position+((radial+tangent*tide)*radius+axes[2]*(level+height))*node.scale;
            Vec3 direction=(tangent-radial*tide)*radius+axes[2]*(.038*std::cos(angle-bearing));
            double ends=smooth(0.,.20,u)*(1.-smooth(.72,1.,u));
            Vec3 tint=mix(mix(palette.bright,palette.contrast,.31),{.86,.95,1.},.27);
            auto edge=currentEdge(p,direction,node.scale*.022,tint*(.66*intensity*ends),
                                  (angle-tide)*1.9+lane*.43);
            if(i) currentSegment(previous,edge);
            previous=edge;
        }
    }
}

void Game::tune(double interval,double work) {
    if (controls.paused || interval>=.5) return;
    frameAverage_=mix(frameAverage_,interval*1000,.12);
    workAverage_=mix(workAverage_,work,.12);
    tuneTime_+=interval;
    ++tuneFrames_;
    if (tuneFrames_>24 && tuneTime_>2.2) {
        if (workAverage_>13 || frameAverage_>24) lodTarget_=std::min(300.,lodTarget_+18);
        else if (workAverage_<6 && frameAverage_<18) lodTarget_=std::max(125.,lodTarget_-10);
        tuneFrames_=0;
        tuneTime_=0;
    }
}

void Frame::binSkies() {
    skyColumns=std::max(1u,unsigned(std::ceil(width/32)));
    skyRows=std::max(1u,unsigned(std::ceil(height/32)));
    skyTiles.assign(skyColumns*skyRows,{});
    std::stable_sort(skies.begin(),skies.end(),[](const auto& a,const auto& b) {
        return a.minDistance<b.minDistance;
    });
    auto tilesFor=[&](const optics::BellSky& sky,auto visit) {
        auto column=[&](float ndc){return std::min(skyColumns-1,unsigned((1.f+ndc)*.5f*skyColumns));};
        auto row=[&](float ndc){return std::min(skyRows-1,unsigned((1.f-ndc)*.5f*skyRows));};
        for(unsigned y=row(sky.rect.w);y<=row(sky.rect.y);++y)
            for(unsigned x=column(sky.rect.x);x<=column(sky.rect.z);++x)
                visit(skyTiles[y*skyColumns+x]);
    };
    for(const auto& sky:skies) tilesFor(sky,[](auto& tile){ ++tile.count; });
    unsigned count=0;
    for(auto& tile:skyTiles) {
        tile.start=count;
        count+=tile.count;
        tile.count=0;
    }
    skyIndices.resize(count);
    for(unsigned i=0;i<skies.size();++i)
        tilesFor(skies[i],[&](auto& tile){ skyIndices[tile.start+tile.count++]=i; });
}

void Game::render(double width,double height,double elapsed,
                  const std::function<void(const Frame&)>& draw) {
    auto start=std::chrono::steady_clock::now();
    buildDrawLists_=bool(draw);
    frame_.width=camera_.width=width;
    frame_.height=camera_.height=height;
    update(std::clamp(elapsed,0.,.075));
    frame_.waterTime=time_;
    frame_.analogue=controls.analogue;
    frame_.vivid=controls.vivid;
    // Let the mid-channel darken gradually between successive habitats.
    double transit=depth_-std::floor(depth_);
    frame_.openWater=smooth(.06,.34,transit)*(1.-smooth(.62,.89,transit));
    // Project the same current that bends the avatar into image coordinates.
    Vec3 bend=playerFlow(0.);
    Vec3 tide=avatar_.swimAxes[0]*bend.x+avatar_.swimAxes[1]*bend.y;
    frame_.tide=pack({dot(tide,camera_.right),-dot(tide,camera_.up),dot(tide,camera_.forward)});
    for(int k=0;k<2;++k) {
        const Node& host=hosts_[5+k];
        frame_.giants[k]=pack(camera_.transform(host.position),host.scale/camera_.scale);
    }
    // A fixed offshore bearing survives the world rebasing at each mouth.
    if(length(horizon_[2])<.5) horizon_={camera_.right,camera_.up,camera_.forward};
    for(int k=0;k<3;++k) {
        Vec3 v=horizon_[k];
        frame_.horizon[k]=pack({dot(v,camera_.right),dot(v,camera_.up),dot(v,camera_.forward)});
    }
    frame_.shadow=tideAt(time_).shadow;
    frame_.upInView={dot(waterUp,camera_.right),dot(waterUp,camera_.up),dot(waterUp,camera_.forward)};
    frame_.focal=camera_.focal;
    frame_.nearPlane=camera_.nearPlane;
    const Vec3 sun=unit({-.44,.64,-.63});
    frame_.light={dot(sun,camera_.right),dot(sun,camera_.up),dot(sun,camera_.forward)};
    const auto water=paletteAtDepth(waterLevel_);
    frame_.waterEdge=water.deep;
    frame_.waterCentre=mix(water.deep,water.water,.26);
    frame_.fog=mix(water.deep,water.water,.08);
    frame_.animals.clear();
    frame_.poses.clear();
    frame_.skies.clear();
    frame_.currents.clear();
    frame_.signals.clear();
    frame_.pulses.clear();
    signalBells_.clear();
    colonies();
    // Keep nearby hosts' colonies active behind the viewer as well. Their
    // metabolism must continue to influence the host when we look away.
    for(const auto& colony:railColonies_) for(unsigned i=0;i<colony.count;++i) {
        const Node& host=colony.nodes[i];
        if(host.nerve->lastColony==time_ || length(host.position-body_)>15.*host.nerve->radius) continue;
        Residents local;
        populate(host,local);
        senseResidents(host,local);
    }
    if(buildDrawLists_ && controls.showSignals) traceTransmissions(false);
    suspendedMatter(controls.paused?0.:std::clamp(elapsed,0.,.075)*.72);
    if(!buildDrawLists_) {
        nerves_.finish();
        return;
    }
    frame_.residentSignals=frame_.signals.size();
    if (controls.showCurrents) ribbon();
    playerColony();
    player();
    if(controls.showSignals && avatarBlend_>.004) traceTransmissions(true);
    nerves_.finish();
    frame_.binSkies();
    draw(frame_);
    double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    if(!controls.fixedDetail) tune(elapsed,ms);
}
} // namespace pelagic
