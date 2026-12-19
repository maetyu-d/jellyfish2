#include "Medusa.hpp"

namespace pelagic {
double bellRestWidth(int shape) { return .82+.035*std::cos(shape); }
int bellLobes(int shape) {
    constexpr int counts[]={12,10,14,9,13,11,8,12};
    return counts[shape];
}
namespace {
Vec3 polar(double r,double a,double z) {return {r*std::cos(a),r*std::sin(a),z};}
struct Sample { Vec3 p; double u,v; Vec3 drag{}; double flutter=0; };

// Parametric grids share vertices along a surface. Normals come from the
// derivatives of the underlying curve, independent of the tessellation.
template<class Surface>
void grid(SurfaceMesh& mesh,Tissue tissue,int slices,int rows,Surface surface) {
    uint32_t first=static_cast<uint32_t>(mesh.vertices.size());
    for(int j=0;j<=rows;++j) for(int i=0;i<=slices;++i) {
        double u=double(i)/slices, v=double(j)/rows;
        // Evaluate normals just inside collapsed poles and tapered tips.
        double inner=std::clamp(v,.0002,.9998);
        Vec3 du=surface(u+.0001,inner).p-surface(u-.0001,inner).p;
        Vec3 dv=surface(u,inner+.0001).p-surface(u,inner-.0001).p;
        Vec3 n=unit(cross(du,dv));
        const auto point=surface(u,v);
        mesh.vertices.push_back({pack(point.p,int(tissue)),pack(n,point.flutter),
            {float(point.u),float(point.v),float(point.drag.x),float(point.drag.y)}});
        if(i==slices || j==rows) continue;
        uint32_t a=first+j*(slices+1)+i, b=a+slices+1;
        mesh.indices.insert(mesh.indices.end(),{a,a+1,b,a+1,b+1,b});
    }
}

// A continuous, asymmetric radial field. Cartesian coordinates make both
// poles and the longitudinal seam independent of the sampling direction.
struct Anatomy {
    double phase,width;
    explicit Anatomy(int form):phase(form*2.399963),width(bellRestWidth(form)) {}
    Vec3 surface(double a,double t) const {
        double theta=t*pi*.5;
        Vec3 d=polar(std::sin(theta),a,std::cos(theta));
        double r=1.+.145*std::sin(4.3*d.x+2.8*d.y+phase)*std::cos(3.7*d.z-phase)
                   +.115*std::cos(4.6*d.y-2.2*d.z+phase)
                   +.085*std::sin(5.2*d.z+3.1*d.x-phase);
        return {width*r*d.x,width*r*d.y,.63*r*d.z};
    }
};

SurfaceMesh buildMesh(int shape,Detail detail,bool passage) {
    Anatomy a(shape);
    int rings=detail==Detail::close?48:detail==Detail::middle?18:7;
    int slices=detail==Detail::close?160:detail==Detail::middle?64:24;
    SurfaceMesh mesh;
    // Keep one uninterrupted skin. The lower hemisphere of a passage
    // turns back into the navigable opening around the current.
    grid(mesh,Tissue::bell,slices,2*rings,[&](double u,double v) {
        double angle=u*tau, t=2.*v;
        Vec3 p=a.surface(angle,t);
        if(passage && t>1.) {
            double q=t-1.;
            Vec3 throat=polar(mouthRadius*a.width/passageRestRim,angle,mouthHeight*a.width/passageRestRim);
            p=mix(a.surface(angle,1.+.42*q),throat,smooth(0.,1.,q));
        }
        return Sample{p,angle,t};
    });
    for(double fraction:{.48,.69}) {
        grid(mesh,Tissue::water,slices/2,rings,[&](double u,double v) {
            Vec3 p=a.surface(u*tau,2.*v)*fraction;
            return Sample{p,u*tau,v+(fraction<.6?2.:0.)};
        });
    }
    return mesh;
}
} // namespace

Vec3 bellContact(int shape,double angle,double t,const SwimPose& pose,Float4 flex) {
    Vec3 p=Anatomy(shape).surface(angle,t);
    SurfaceVertex v{pack(p),pack(unit(p)),{}};
    float section=optics::sectionIndex(v);
    int k=std::min(int(section),sectionCount-2);
    return unpack(optics::skin(v,pose[k],pose[k+1],section-k,flex).p);
}

const SurfaceMesh& medusaMesh(int shape,Detail detail,bool passage) {
    static std::array<std::array<SurfaceMesh,3>,shapeCount*2> meshes;
    auto& mesh=meshes.at(shape+(passage?shapeCount:0)).at(int(detail));
    if(mesh.vertices.empty()) mesh=buildMesh(shape,detail,passage);
    return mesh;
}

namespace {
struct Angle {
    double sine,cosine;
    explicit Angle(double v=0) : sine(std::sin(v)), cosine(std::cos(v)) {}
    double sinPlus(const Angle& b) const { return sine*b.cosine+cosine*b.sine; }
    double cosPlus(const Angle& b) const { return cosine*b.cosine-sine*b.sine; }
};
struct RestSection {
    double z,skirt,tail,bend;
    Angle turn,wake,crossWake,flutter;
};
const auto restSections=[] {
    std::array<RestSection,sectionCount> sections;
    for(int i=0;i<sectionCount;++i) {
        double z=mix(sectionBottom,sectionTop,double(i)/(sectionCount-1));
        double tail=std::clamp((-.22-z)/2.45,0.,1.);
        sections[i]={z,1-smooth(-.25,.62,z),tail,smooth(.32,2.52,-(sectionBottom+i/optics::sectionRate)),
                     Angle(-3.2*tail),Angle(-3.5*tail),Angle(-3*tail),Angle(3.7*z)};
    }
    return sections;
}();

// Integrate one repeatable stroke in phase units. Sharing the settled cycle
// lets a distant swimmer enter view with its elastic history already intact.
constexpr int cycleSamples=256;
constexpr double phaseStep=tau/cycleSamples;
const auto cycle=[] {
    std::array<BellStroke,cycleSamples> samples{};
    double muscle=0, muscleVelocity=0, rim=0, rimVelocity=0, speed=0, volume=1;
    double gel=0, gelVelocity=0;
    for(int i=0;i<cycleSamples*5;++i) {
        int k=i%cycleSamples;
        double phase=k*phaseStep;
        // Stillwater's three damped modes, sampled at its resting cadence.
        // The neural clock can vary without resetting the material phase.
        double dt=phaseStep/.87;
        auto advance=[dt](double& x,double& v,double target,double w,double damping) {
            v+=(w*w*(target-x)-2*damping*w*v)*dt;
            x+=v*dt;
        };
        double drive=.5+.5*std::cos(phase-.85);
        advance(muscle,muscleVelocity,drive*(.36+.64*drive),3.75,1.);
        advance(rim,rimVelocity,muscle,2.83,.84);
        advance(gel,gelVelocity,rim,2.12,.85);
        // Approximate subumbrellar volume as a tapered chamber. Only the
        // expelled water supplies thrust. Drag carries speed into refill.
        double radius=1.-.186*rim+.032*(rim-gel);
        double nextVolume=radius*radius*(1.+.084*gel+.036*rim);
        double jet=std::max(0.,(volume-nextVolume)/phaseStep);
        volume=nextVolume;
        speed+=(jet*jet-1.25*speed)*phaseStep;
        samples[k]={muscle,rim,speed,0.,gel};
    }
    double mean=0,peak=0;
    for(auto& v:samples) { mean+=v.speed/cycleSamples; peak=std::max(peak,v.speed); }
    // Remove the mean before integrating so each orbit closes without drift.
    double travel=0;
    for(auto& v:samples) {
        v.speed=(v.speed-mean)/(peak-mean);
        v.travel=travel;
        travel+=phaseStep*v.speed;
    }
    // Spread a jet over the gel's relaxation time. Filter the whole
    // periodic cycle once, including the wake and its integrated travel,
    // so there is no discontinuity at refill or frame-rate dependent lag.
    auto relaxed=samples;
    for(int k=0;k<cycleSamples;++k) {
        BellStroke sum{};
        double total=0;
        for(int j=-64;j<=64;++j) {
            double x=j*phaseStep/.40;
            double w=std::exp(-.5*x*x);
            const auto& s=samples[(k+j+cycleSamples)%cycleSamples];
            sum.muscle+=w*s.muscle;
            sum.rim+=w*s.rim;
            sum.speed+=w*s.speed;
            sum.travel+=w*s.travel;
            sum.gel+=w*s.gel;
            total+=w;
        }
        relaxed[k]={sum.muscle/total,sum.rim/total,sum.speed/total,sum.travel/total,sum.gel/total};
    }
    return relaxed;
}();
} // namespace

BellStroke bellStroke(double phase) {
    double index=contractionPhase(phase)/phaseStep;
    int k=int(index);
    const auto& a=cycle[k%cycleSamples];
    const auto& b=cycle[(k+1)%cycleSamples];
    double t=index-k;
    return {mix(a.muscle,b.muscle,t),mix(a.rim,b.rim,t),mix(a.speed,b.speed,t),mix(a.travel,b.travel,t),mix(a.gel,b.gel,t)};
}

double residentStrokeLift(double stroke) {
    return .042*bellStroke(stroke).travel;
}

SwimPose swimPose(double stroke,double drift,bool resident) {
    SwimPose pose;
    const Angle tide(drift), crossTide(.83*drift);
    auto beat=bellStroke(stroke);
    double strokeLift=(resident?.042:.12)*beat.travel;
    for(int i=0;i<sectionCount;++i) {
        const auto& section=restSections[i];
        double skirt=section.skirt, tail=section.tail;
        double phase=stroke-.64*skirt-2.8*tail;
        // The shoulder draws in first. The trailing margin rolls inward
        // and flares past rest on release, while the crown rises under load.
        double margin=smooth(.52,1.,skirt);
        double squeeze=mix(beat.muscle,beat.rim,margin);
        double radius=1.-(.058+.128*margin)*squeeze;
        // Let the dome swell sideways on compression and rise on recoil.
        double strain=beat.rim-beat.gel;
        radius+=.032*strain*margin;
        double lift=strokeLift+(1.-skirt)*(.036*beat.rim+.084*beat.gel)
                    -.044*strain*(1.-skirt)
                    +.055*margin*(1.-tail)*(beat.rim-beat.muscle);
        // The rim moves first. Water drag delays and attenuates the
        // contraction along the fringe, leaving the tips spread on thrust.
        double free=section.bend;
        auto wake=tail>0 ? bellStroke(stroke-2.14*tail) : beat;
        radius+=free*(.224*(beat.rim-wake.rim)+.095*wake.rim);
        lift=mix(lift,(resident?.042:.12)*wake.travel-.038*wake.speed,free);
        double driftStrength=1.-.32*wake.speed;
        double turn=tail*.31*tide.sinPlus(section.turn)*driftStrength;
        double drag=tail*tail*driftStrength;
        double x=drag*.24*tide.sinPlus(section.wake);
        double y=drag*.21*crossTide.cosPlus(section.crossWake);
        // Each strand carries its own radial drag weights. The jet pulls
        // these inward during ejection and releases them on the refill.
        double inward=.065*std::sin(phase)-.043*wake.speed;
        double sideways=.072*std::cos(phase)*driftStrength;
        pose[i]={{float(radius*std::cos(turn)),float(radius*std::sin(turn)),float(x),float(y)},
                 {float(lift),float(inward),float(sideways),
                  float(drift*.39)}};
    }
    return pose;
}

SwimPose Medusa::pose() const {
    auto sections=swimPose(stroke,drift,!passage && !foreground);
    if (foreground || dot(midBend,midBend)+dot(tipBend,tipBend)>0) {
        for (int i=0;i<sectionCount;++i) {
            double t=restSections[i].bend;
            Vec3 bend=mix(midBend,tipBend,t)*t;
            if(foreground) {
                double reach=smooth(1.45,2.66,-restSections[i].z);
                bend=mix(bend,longBend,reach);
            }
            sections[i].radial.z+=float(bend.x);
            sections[i].radial.w+=float(bend.y);
        }
    }
    if (passage) {
        // Hold the entrance in the navigation plane while the lip contracts
        // radially and the rest of the bell continues its swimming stroke.
        double z=mouthHeight*bellRestWidth(shape)/passageRestRim;
        double sample=(z-sectionBottom)*optics::sectionRate;
        int i=int(sample);
        float lift=float(mix(sections[i].current.x,sections[i+1].current.x,sample-i));
        for (auto& section:sections) section.current.x-=lift;
    }
    return sections;
}
} // namespace pelagic
