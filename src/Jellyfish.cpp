#include "Game.hpp"

namespace pelagic {
namespace {
// Submit one sky per individual, independently of the membrane's LOD crossfade.
void addBellSky(Frame& frame,const Medusa& a,Seed seed,double opacity,bool litWater=false) {
    double pixels=frame.focal*a.scale/std::max(frame.nearPlane,length(a.centre));
    opacity*=smooth(3.,10.,pixels);
    if(opacity<.002) return;
    double width=bellRestWidth(a.shape);
    double bottom=mouthHeight*width/passageRestRim, top=.55+.08*std::sin(a.shape*1.83);
    double mid=(bottom+top)*.5;
    // Sample the same stroke that skins the water, leaving room for its
    // uneven margin as it contracts.
    const auto& pose=frame.poses[a.poseIndex];
    auto atHeight=[&](double z) {
        double index=(z-sectionBottom)*optics::sectionRate;
        int i=int(index);
        return pose[i].current.x+float(index-i)*(pose[i+1].current.x-pose[i].current.x);
    };
    const auto ring=pose[int((mid-sectionBottom)*optics::sectionRate)].radial;
    double radial=.82*width*std::hypot(ring.x,ring.y);
    double axial=(top-bottom+atHeight(top)-atHeight(bottom))*.47;
    Vec3 centre=a.centre+a.axes[2]*(a.scale*(mid+atHeight(mid)));
    double extent=a.scale*std::max(radial,axial), near=centre.z-extent, far=centre.z+extent;
    if(far<frame.nearPlane) return;
    optics::BellSky sky{};
    sky.rect={-1,-1,1,1};
    if(near>frame.nearPlane) {
        auto bounds=[&](double x,double screen) {
            double lo=x-extent,hi=x+extent, lens=2*frame.focal/screen;
            return std::pair<double,double>{std::max(-1.,lens*lo/(lo<0?near:far)),
                                             std::min(1.,lens*hi/(hi>0?near:far))};
        };
        auto x=bounds(centre.x,frame.width),y=bounds(centre.y,frame.height);
        if(x.first>=x.second || y.first>=y.second) return;
        sky.rect={float(x.first),float(y.first),float(x.second),float(y.second)};
    }
    // Bound the projected ellipsoid by its tangent rays. The enclosing sphere
    // above also handles projections that cross the camera plane.
    double radii[]={a.scale*radial,a.scale*radial,a.scale*axial};
    Vec3 z{a.axes[0].z*radii[0],a.axes[1].z*radii[1],a.axes[2].z*radii[2]};
    double zz=dot(z,z);
    if(centre.z>std::sqrt(zz)+frame.nearPlane) {
        double denominator=centre.z*centre.z-zz;
        auto tangentBounds=[&](Vec3 axis,double position,double screen) {
            double mid=position*centre.z-dot(axis,z);
            double spread=std::sqrt(std::max(0.,mid*mid-denominator*(position*position-dot(axis,axis))));
            double factor=(2*frame.focal/screen)/denominator;
            double guard=2./screen;
            return std::pair<double,double>{(mid-spread)*factor-guard,(mid+spread)*factor+guard};
        };
        auto x=tangentBounds({a.axes[0].x*radii[0],a.axes[1].x*radii[1],a.axes[2].x*radii[2]},centre.x,frame.width);
        auto y=tangentBounds({a.axes[0].y*radii[0],a.axes[1].y*radii[1],a.axes[2].y*radii[2]},centre.y,frame.height);
        sky.rect={std::max(sky.rect.x,float(x.first)),std::max(sky.rect.y,float(y.first)),
                  std::min(sky.rect.z,float(x.second)),std::min(sky.rect.w,float(y.second))};
        if(sky.rect.x>=sky.rect.z || sky.rect.y>=sky.rect.w) return;
    }
    for(int i=0;i<3;++i) {
        sky.axes[i]=pack(a.axes[i],1./(i==2?axial:radial));
        sky.eye[i]=float(-dot(centre,a.axes[i])/a.scale);
    }
    sky.eye.w=float(opacity);
    double angle=randomUnit(seed^0xc84bu)*tau;
    double orbit=.82*width*mix(.42,.58,randomUnit(seed^0xefedu));
    double altitude=axial*mix(-.22,.30,randomUnit(seed^0x8a87u));
    if(a.passage) {
        // Compress forward parallax smoothly beyond the entrance. This puts a
        // floor on the apparent distance without a jump at the membrane.
        double advance=sky.eye.z+.90;
        altitude+=.5*(advance+std::hypot(advance,.18));
    }
    sky.planet=pack({orbit*std::cos(angle),orbit*std::sin(angle),altitude},
                    .82*width*mix(.23,.31,randomUnit(seed^0x92bdu)));
    double bearing=angle+2.3;
    sky.light=pack(unit({std::cos(bearing),std::sin(bearing),-.52}),bearing);
    auto palette=a.colour;
    sky.night=pack(mix(palette.deep*.8,palette.water,.14),seed&0xffffffu);
    sky.water=pack(palette.water,litWater?a.drift:-1.);
    sky.pearl=pack(mix(palette.bright,Vec3{.90,.91,1.},.57),a.interior);
    sky.nearClip=float(frame.nearPlane/a.scale);
    // When swimming inside a host, its inscribed sphere also gives a
    // lower bound on exit distance. Look for closer nested skies first.
    double distance=length(centre);
    double inner=a.scale*std::min(radial,axial);
    sky.minDistance=float(std::max({0.,distance-extent,inner-distance})*.99999);
    sky.scale=float(a.scale);
    sky.owner=a.wallOwner;
    frame.skies.push_back(sky);
}
} // namespace
void Game::animal(const Node& node,double scale,int shape,const LayerPalette& colour,
                  double phase,double opacity,Detail detail,double observation) {
    const auto& basis=node.swimAxes;
    const Nerve& nerve=*node.nerve;
    Medusa animal{camera_.transform(node.position),{},scale/camera_.scale,opacity,
                  node.stroke,time_*.70+phase,shape,detail,colour,node.main,phase,observation};
    for (int i=0;i<3;++i)
        animal.axes[i]={dot(basis[i],camera_.right),dot(basis[i],camera_.up),dot(basis[i],camera_.forward)};
    auto local=[&](Vec3 v) {return Vec3{dot(v,basis[0]),dot(v,basis[1]),0};};
    animal.attention=local(nerve.attention);
    animal.drive=local(nerve.motor+(&node==&avatar_?steerLean_:Vec3{}));
    auto tissue=[&](Vec3 v) {
        return pack({dot(v,basis[0]),dot(v,basis[1]),dot(v,basis[2])});
    };
    animal.organ=tissue(nerve.organLag);
    animal.core=tissue(nerve.coreLag);
    animal.received=nerve.received;
    animal.antennaResponse=nerve.antennaResponse;
    animal.emitted=nerve.emitted;
    animal.chorus=nerve.innerActivity;
    animal.passAge=time_-nerve.lastCarried;
    animal.answerAge=time_-nerve.answerAt;
    animal.answerAngle=nerve.answerAngle;
    // A short, local squeeze follows conduction to the membrane, then
    // relaxes back into the ordinary stroke. It also runs with traces hidden.
    double answer=smooth(.04,.68,animal.answerAge)*(1.-smooth(.68,1.85,animal.answerAge));
    Vec3 sector{std::cos(nerve.answerAngle),std::sin(nerve.answerAngle),0};
    // A directional motor command advances one muscle bank and delays the
    // opposite bank. Their differential pull persists into elastic recoil.
    double muscle=bellStroke(node.stroke).muscle;
    for(int k=0;k<4;++k) {
        double bias=(k<2?animal.drive.x:animal.drive.y)*(k%2?-1.:1.);
        double regional=bellStroke(node.stroke+.47*bias).muscle;
        double pull=.14*(regional-muscle)+.12*bias*(.34+.66*muscle)
                   +.060*nerve.muscleLoad+.032*nerve.excitation;
        double squeeze=dot(nerve.compression,node.swimAxes[k/2])*(k%2?-1.:1.);
        pull+=.105*squeeze+.045*nerve.disturbance;
        double alignment=(k<2?sector.x:sector.y)*(k%2?-1.:1.);
        pull+=answer*(.024+.094*std::max(0.,alignment));
        animal.flex[k]=float(std::clamp(pull,-.10,.23)*(node.main?.46:1.));
    }
    // Keep the pigment stable during handoffs. The local flex carries the response.
    if(controls.showSignals) {
        auto [it,fresh]=signalBells_.try_emplace(&nerve,frame_.animals.size());
        if(!fresh && opacity>frame_.animals[it->second].opacity) it->second=frame_.animals.size();
    }
    frame_.animals.push_back(animal);
}

void Game::jelly(const Node& node,double lineageFade) {
    Vec3 p=camera_.transform(node.position);
    double r=node.scale/camera_.scale, dist=length(p), delta=node.id-depth_;
    double apparent=camera_.focal*r/std::max(camera_.nearPlane,dist);
    double ahead=node.id-waterLevel_;
    // A glimpse of the following chamber through the open velum gives the
    // swimmer a fixed point beyond the moving foreground lip.
    double fade=lineageFade*smooth(-3.8,-2.8,delta)*(node.main?1-smooth(1.,2.5,ahead):1.)*smooth(1.0,3.5,apparent);
    if (fade<=0) return;
    fade*=mix(.075,.99,smooth(-1.5,-.12,delta));
    if (node.main) fade*=mix(.35,1.,smooth(-.22,.66,ahead));
    LayerPalette pigment=layerPalette(node.id);
    if (!node.main) {
        double distant=1-smooth(5.,21.,apparent);
        pigment.water=mix(pigment.water,pigment.bright,.78*distant);
        pigment.water=pigment.water*node.waterLight;
        pigment.bright=mix(pigment.bright,Vec3{1,.98,.94},.12+.22*smooth(.85,1.30,node.waterLight));
    }
    int shape=node.main?static_cast<int>((node.id%8+8)%8):static_cast<int>(node.seed%8);
    double phase=shape*2.399963+randomUnit(node.seed)*tau;
    double size=std::max(apparent,lod_*.64*(1-smooth(2.2,3.6,dist/r)));
    double middle=smooth(16.,26.,size), close=smooth(lod_*.42,lod_*.60,size);
    if (!node.main) {
        middle=smooth(mix(12.,5.,node.observation),mix(22.,12.,node.observation),size);
        close=smooth(mix(lod_*.42,25.,node.observation),mix(lod_*.60,42.,node.observation),size);
    }
    const auto& axes=node.swimAxes;
    // Normalise the different bell morphologies to the reference's resting width.
    double modelSize=node.main ? node.scale*passageRestRim/bellRestWidth(shape) : node.scale;
    double observation=node.observation;
    if (!node.main && lingering_ && node.id==lingering_->layer && node.seed==lingering_->seed)
        observation=lingerWeight_;
    // Fade the inner face in as the current carries the eye across the lip.
    double interior=node.main ? (1.-smooth(.05,1.,std::abs(ahead)))*(1.-smooth(.85,1.32,dist/r)) : 0.;
    fade=mix(fade,lineageFade,interior);
    size_t first=frame_.animals.size();
    auto submit=[&](Detail detail,double coverage) {
        if(coverage<=.0001) return;
        animal(node,modelSize,shape,pigment,phase,fade*coverage,detail,observation);
        auto& swimmer=frame_.animals.back();
        // Only adjacent passage levels coexist in the draw list.
        swimmer.wallOwner=node.main ? 1+static_cast<unsigned>(node.id & 15) : 0;
        swimmer.interior=interior;
        swimmer.poseIndex=frame_.poses.size();
        if (node.main) {
            // Passage bells trail in the flow entering their mouths.
            Vec3 current=world_.routeAt(node.id).tangent;
            Vec3 flow{dot(current,axes[0]),dot(current,axes[1]),0};
            swimmer.midBend=flow*.06;
            swimmer.tipBend=flow*.16;
        } else {
            swimmer.midBend=node.midBend;
            swimmer.tipBend=node.tipBend;
        }
    };
    submit(Detail::distant,1-middle);
    submit(Detail::middle,middle*(1-close));
    submit(Detail::close,close);
    if(frame_.animals.size()>first) {
        if(controls.showCurrents) bellCurrent(node,axes,pigment,fade,apparent);
        frame_.poses.push_back(frame_.animals[first].pose());
        if(controls.showSignals) frame_.traceBell(frame_.animals[first],fade);
        addBellSky(frame_,frame_.animals[first],node.seed,lineageFade*smooth(-2.4,-.95,delta)*
                   (node.main?1.-smooth(1.,2.5,ahead):1.),node.openingColony || node.main);
    }
}

Vec3 Game::playerCentre() const {
    return body_;
}

void Game::playerColony() {
    if(avatarBlend_<.004) return;
    if(controls.showSignals) traceScent(avatar_,avatarBlend_);
    constexpr LayerPalette opal{{.08,.06,.16},{.12,.22,.41},{.74,.90,1.},{.26,.79,.84}};
    for(unsigned i=0;i<symbionts_.count;++i) {
        const auto& node=symbionts_.nodes[i];
        double phase=tau*randomUnit(node.seed);
        double opacity=avatarBlend_*.82;
        animal(node,node.scale,node.seed%shapeCount,opal,phase,opacity,Detail::middle);
        auto& resident=frame_.animals.back();
        resident.midBend=node.midBend;
        resident.tipBend=node.tipBend;
        resident.poseIndex=frame_.poses.size();
        frame_.poses.push_back(resident.pose());
        if(controls.showSignals) frame_.traceBell(resident,opacity);
    }
}

// Stillwater's constrained filament in local bell units. Share its bend
// across Pelagic's skin sections while retaining each strand's own drag.
void Game::Wake::advance(Vec3 flow,Vec3 shear,double dt) {
    auto last=p;

    for(int j=1;j<knots;++j){
        double s=double(j)/(knots-1);
        Vec3 ambient=(flow+shear*s)*(.78+.66*s);
        Vec3 accel=(ambient-v[j])*2.2+Vec3{0,0,-.79};
        if(j<knots-1) accel=accel+(last[j-1]+last[j+1]-last[j]*2.)*9.;
        v[j]=v[j]+accel*dt;
        p[j]=p[j]+v[j]*dt;
    }
    for(int pass=0;pass<4;++pass){
        for(int k=1;k<knots;++k){
            int j=(pass%2)?knots-k:k;
            Vec3 d=p[j]-p[j-1];
            Vec3 delta=d*(1.-spacing/std::max(length(d),1.e-8));
            if(j>1) p[j-1]=p[j-1]+delta*.5;
            p[j]=p[j]+delta*(j==1?-1.:-.5);
        }
    }
    for(int j=1;j<knots;++j) v[j]=(p[j]-last[j])*(std::exp(-.36*dt)/dt);
}

void Game::player() {
    if (avatarBlend_<.004) return;
    const auto& axes=avatar_.swimAxes;
    const auto& x=axes[0];
    const auto& y=axes[1];
    constexpr LayerPalette pearl{{.12,.10,.14},{.92,.66,.64},{1,.94,.89},{.66,.71,.92}};
    animal(avatar_,avatar_.scale,7,pearl,0,avatarBlend_,Detail::close);
    Medusa& swimmer=frame_.animals.back();
    swimmer.foreground=true;
    auto localBend=[&](Vec3 history) {
        Vec3 lag=history-tailDrive_;
        Vec3 world=route_.widthAxis*lag.x+route_.normal*lag.y;
        Vec3 local{dot(world,x),dot(world,y),0};
        return local*(.68/(1.+length(local)));
    };
    swimmer.midBend=localBend(midTrail_);
    swimmer.tipBend=localBend(tipTrail_);
    swimmer.longBend=localBend(longTrail_);
    swimmer.poseIndex=frame_.poses.size();
    frame_.poses.push_back(swimmer.pose());
    auto& pose=frame_.poses.back();
    for(int i=0;i<sectionCount;++i) {
        double depth=-(sectionBottom+i/optics::sectionRate)-.34;
        double index=std::clamp(depth/Wake::spacing,0.,double(Wake::knots-1));
        int k=std::min(int(index),Wake::knots-2);
        Vec3 offset=mix(wake_.p[k],wake_.p[k+1],index-k);
        offset.z+=Wake::spacing*index;
        offset=offset*smooth(0.,.45,depth);
        pose[i].radial.z+=offset.x;
        pose[i].radial.w+=offset.y;
        pose[i].current.x+=offset.z;
    }
    if(controls.showSignals) frame_.traceBell(swimmer,avatarBlend_);
}

// Both sensors and tentacles sample the same five lanes, even in first person.
Vec3 Game::playerFlow(double delay) const {
    Vec3 offset=(body_-route_.centre)*(1./route_.swimmerSize);
    double across=dot(offset,route_.widthAxis);
    double height=dot(offset,route_.normal);
    double time=time_-delay;
    Vec3 flow=route_.tangent*.07;
    for(int lane=0;lane<5;++lane) {
        auto stream=currentLane(depth_,time,lane);
        double dx=across-stream.side, dy=height-.85-stream.lift;
        double weight=1./(1.+2.*dx*dx+dy*dy);
        flow=flow+(route_.tangent*.055+route_.widthAxis*(2.8*stream.sideVelocity)
                   +route_.normal*(2.6*stream.liftVelocity))*weight;
    }
    return {dot(flow,avatar_.swimAxes[0]),dot(flow,avatar_.swimAxes[1]),0};
}
} // namespace pelagic
