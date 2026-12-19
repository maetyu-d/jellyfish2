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

struct Anatomy {
    int lobes;
    double phase,width,height;
    explicit Anatomy(int form) : lobes(bellLobes(form)),phase(form*2.399963),
        width(bellRestWidth(form)),height(.68+.08*std::sin(form*1.83)) {}
    double ripple(double angle,double t) const {
        return .021*std::sin(t*pi)*t*std::cos(lobes*angle+phase);
    }
    Vec3 bell(double a,double t) const {
        double theta=t*(1.695+.025*std::sin(phase));
        double s=std::sin(theta),edge=t*t*t;
        double lobe=std::cos(lobes*a+phase+.16*std::sin(3*a));
        double r=width*s*(1+.034*edge*lobe+.023*s*s*std::sin(3*a+phase));
        r+=width*.010*edge*std::cos(2*lobes*a+phase);
        double z=-.11+height*std::cos(theta)+edge*(.047*lobe+.019*std::sin(3*a+phase));
        // Raised sectors in the gel catch a travelling highlight as the bell
        // contracts. Their height vanishes at the pole and the attached rim.
        double envelope=std::sin(pi*t);
        double fold=std::cos(lobes*a+phase+.48*std::sin(5*t+2*a));
        double relief=.008*envelope*envelope*(fold+.20*fold*fold);
        return polar(r+relief*s,a,z+relief*std::cos(theta));
    }
};

template<class Centre,class Radius>
void tube(SurfaceMesh& mesh,Tissue tissue,int sides,int steps,Centre centre,Radius radius) {
    // The curve's tangents steer circular cross-sections along each filament.
    grid(mesh,tissue,sides,steps,[&](double u,double v) {
        Vec3 p=centre(v), tangent=unit(centre(v+.0002)-centre(v-.0002));
        Vec3 x=unit(cross(tangent,{0,0,1})),y=cross(tangent,x);
        double a=u*tau, r=radius(v);
        return Sample{p+(x*std::cos(a)+y*std::sin(a))*r,u,v};
    });
}

// The lower half of the marginal ring opens into each tentacle. Its
// perimeter is also the first section of the strand, with separate UVs
// for the rim and the filament but identical positions and skin weights.
void growFringe(SurfaceMesh& mesh,const Anatomy& a,Detail detail,bool passage,int slices) {
    bool fine=detail==Detail::close, far=detail==Detail::distant;
    int sides=fine?8:4, steps=fine?80:far?5:19;
    int jointRows=fine?3:far?1:2;
    int openingRows=fine?2:1;
    int full=passage?24:40, middle=passage?16:24;
    int count=fine?full:far?middle/2:middle;
    auto strandAt=[&](int k) {
        int slot=fine?k:int(std::round(double(far?2*k:k)*full/middle));
        return int(std::round(60.*slot/full))%60;
    };
    auto angleAt=[&](int k) {
        int strand=strandAt((k+count)%count);
        double angle=tau*strand/60.+.034*std::sin(1.9*strand+a.phase);
        return angle+(k<0?-tau:k>=count?tau:0.);
    };
    auto halfSpan=[&](int k) {
        double gap=std::min(angleAt(k)-angleAt(k-1),angleAt(k+1)-angleAt(k));
        return std::min(.045,.27*gap);
    };
    struct RimPoint { Vec3 p,n; };
    auto rim=[&](double angle,double phi) {
        Vec3 tangent=unit(a.bell(angle+.0001,1)-a.bell(angle-.0001,1));
        Vec3 down=unit(cross(tangent,polar(1,angle,0)));
        Vec3 radial=cross(down,tangent);
        Vec3 n=radial*std::cos(phi)+down*std::sin(phi);
        double radius=(passage?.007:.010)+.0025*std::cos(angle*a.lobes+a.phase);
        // Follow the actual polygonal bell edge at this LOD.
        double sample=angle*slices/tau,lo=std::floor(sample),step=tau/slices;
        Vec3 margin=mix(a.bell(lo*step,1),a.bell((lo+1)*step,1),sample-lo);
        return RimPoint{margin+n*radius,n};
    };
    auto lip=[&](double left,double right,bool open) {
        double sectors=(right-left)*slices/tau;
        int rows=open?openingRows:fine?2*std::max(1,int(std::ceil(sectors/2))):
                                       std::max(1,int(std::ceil(sectors)));
        grid(mesh,Tissue::lip,open?sides/2:sides,rows,[&](double u,double v) {
            double angle=mix(left,right,v),phi=open?pi*(1+u):tau*u;
            return Sample{rim(angle,phi).p,phi/tau,angle/tau};
        });
    };
    for(int k=0;k<count;++k) {
        double angle=angleAt(k),span=halfSpan(k);
        int next=(k+1)%count;
        lip(angle-span,angle+span,true);
        lip(angle+span,angleAt(k+1)-halfSpan(next),false);

        int strand=strandAt(k);
        double seed=a.phase+.5*strand*2.39996;
        double reach=.5+.5*std::sin(seed);
        double len=passage?.54+.67*reach:a.width*(2.32+.82*reach);
        // Stable strand properties survive changes in mesh resolution.
        // Long filaments sample farther down the trailing wave. Small
        // differences in compliance keep neighbours from moving in lockstep.
        double lag=.15*reach+.035*std::cos(3.7*strand+a.phase);
        double compliance=.83+.22*reach+.14*std::sin(4.13*strand+a.phase);
        double bias=.48*std::cos(2.73*strand-a.phase);
        Vec3 origin=rim(angle,pi*.5).p;
        Vec3 radial=polar(1,angle,0),along=polar(1,angle+pi/2,0);
        Vec3 exit=unit(a.bell(angle,1)-a.bell(angle,.98));
        auto centre=[&](double t) {
            double free=smooth(0,.20,t),sway=(.13*t+.045*t*t)*free;
            return origin+Vec3{0,0,-len*t}+(exit+Vec3{0,0,1})*(len*t*(1-free))
                       +radial*((passage?.68:-.24)*t*t+sway*std::sin(6.5*t+seed))
                       +along*(sway*std::sin(5.3*t-seed));
        };
        struct Edge { Vec3 offset,normal; double lateral,outward; };
        std::vector<Edge> edge;
        auto addEdge=[&](double lateral,double phi) {
            auto point=rim(angle+lateral*span,phi);
            double outward=std::cos(phi),r=std::hypot(lateral,outward);
            edge.push_back({point.p-origin,point.n,lateral/r,outward/r});
        };
        // Walk both longitudinal edges and the two semicircular ends of
        // the opening, in the same subdivisions used by the lip patches.
        addEdge(-1,0);
        if(openingRows==2) addEdge(0,0);
        for(int j=0;j<sides/2;++j) addEdge(1,tau*j/sides);
        addEdge(1,pi);
        if(openingRows==2) addEdge(0,pi);
        for(int j=sides/2;j>0;--j) addEdge(-1,tau*j/sides);

        unsigned segments=unsigned(edge.size()),first=uint32_t(mesh.vertices.size());
        for(int row=0;row<=steps+jointRows;++row) {
            double t=row<jointRows ? .09*row/jointRows : .09+.91*(row-jointRows)/steps;
            double release=smooth(0,.12,len*t);
            Vec3 p=centre(t), tangent=unit(centre(t+.0002)-centre(t-.0002));
            Vec3 out=unit(cross(tangent,along)),side=cross(out,tangent);
            double radius=(strand%2?.62:1.)*(far?.011:.0053)*(1-.85*t)
                          *std::sqrt(std::max(0.,1.-t))*(.88+.12*std::cos(8*t+seed));
            double freedom=t*t*release;
            Vec3 drag=polar(freedom*compliance,angle+bias*t,0);
            for(unsigned j=0;j<=segments;++j) {
                const Edge& e=edge[j%segments];
                Vec3 n=side*e.lateral+out*e.outward;
                Vec3 pos=p+mix(e.offset,n*radius,release);
                mesh.vertices.push_back({pack(pos,int(Tissue::tentacle)),pack(unit(mix(e.normal,n,release)),lag*freedom),
                    {float(j)/segments,float(t),float(drag.x),float(drag.y)}});
                if(j==segments || row==steps+jointRows) continue;
                uint32_t i=first+row*(segments+1)+j,b=i+segments+1;
                mesh.indices.insert(mesh.indices.end(),{i,b,i+1,i+1,b,b+1});
            }
        }
    }
}

SurfaceMesh buildMesh(int shape,Detail detail,bool passage) {
    const bool fine=detail==Detail::close, far=detail==Detail::distant;
    Anatomy a(shape);
    // Keep the lobe pattern and analytic surface normals at every distance.
    // Most of the opening school projects to only a handful of pixels.
    int rings=fine?32:far?4:10;
    int slices=a.lobes*(fine?24:far?2:5);
    SurfaceMesh mesh;
    grid(mesh,Tissue::bell,slices,rings,[&](double u,double t) {
        return Sample{a.bell(u*tau,t),u*tau,t,{},a.ripple(u*tau,t)};
    });
    // Nested density contours accumulate optical depth through the bell.
    // Their soft edges overlap, and the same skinning as the membrane keeps
    // the water tucked inside the dome throughout its stroke.
    for (double fraction : {.72,1.0}) {
        grid(mesh,Tissue::water,fine?96:far?14:36,fine?18:far?5:11,[&](double u,double v) {
            double latitude=(v-.5)*pi;
            double r=.86*a.width*fraction*std::cos(latitude);
            double bottom=mouthHeight*a.width/passageRestRim;
            double top=-.13+a.height;
            double z=(top+bottom)*.5+(top-bottom)*.5*fraction*std::sin(latitude);
            return Sample{polar(r,u*tau,z),u*tau,v+(fraction<1.?2.:0.)};
        });
    }
    // In a passage bell the velum folds back around a scalloped opening.
    // The lumen is empty geometry all the way through its inner lip.
    auto throat=[&](double angle) {
        double fluting=1+.055*std::cos(a.lobes*angle+a.phase)+.025*std::sin(3*angle+a.phase);
        return polar(mouthRadius*a.width/passageRestRim*fluting,angle,mouthHeight*a.width/passageRestRim);
    };
    auto underside=[&](double angle,double t) {
        Vec3 rim=a.bell(angle,1);
        if (passage) {
            Vec3 p=mix(throat(angle),rim,t);
            p.z+=.14*std::sin(pi*t);
            return p;
        }
        return Vec3{rim.x*t,rim.y*t,rim.z+.37*(1-t*t)};
    };
    grid(mesh,Tissue::underside,slices,fine?9:far?2:5,[&](double u,double t) {
        return Sample{underside(u*tau,t),u*tau,t};
    });
    if (passage)
        tube(mesh,Tissue::lip,fine?9:far?4:6,slices,[&](double t){return throat(t*tau);},
             [&](double t){return .008+.002*std::cos(a.lobes*tau*t+a.phase);});
    growFringe(mesh,a,detail,passage,slices);

    for(int k=0;k<4;++k) {
        double az=(k+.5)*tau/4+.24*std::sin(a.phase);
        // The passage bell carries its horseshoes on the folded velum,
        // leaving open water above the swimmer once the lip passes behind.
        tube(mesh,Tissue::gonad,fine?9:far?4:6,fine?64:far?8:25,[&](double t) {
            double angle=mix(-2.69,2.69,t);
            Vec3 radial=polar(1,az,0),across=polar(1,az+pi/2,0);
            return radial*((passage?.62:.31)+(passage?.073:.175)*std::cos(angle))
                +across*((passage?.085:.145)*std::sin(angle))
                +Vec3{0,0,(passage?-.11:.20)+.028*std::cos(angle)};
        },[&](double t){return (passage?.60:1.)*(.023+.022*std::sin(pi*t))*std::sqrt(smooth(0,.09,std::min(t,1-t)));});

        // Each oral arm is a single frilled sheet, rooted under the bell.
        grid(mesh,Tissue::arm,fine?12:far?2:5,fine?136:far?12:32,[&](double u,double t) {
            double side=2*u-1, envelope=std::sin(std::clamp(t,0.,1.)*pi);
            double turn=az+.74*std::sin(6.3*t+a.phase*.22)+(passage?.45:4.8)*t;
            double r=(passage?.55+.20*t:.18)+.055*std::sin(7*t+k);
            double len=(passage?.94:2.15)+.14*std::cos(k*2.1+a.phase);
            double width=(.066+.12*envelope)*(1-.60*t)*std::sqrt(std::max(0.,1-t));
            double crease=26*t+side*2.0+k;
            double fold=(std::sin(crease)+.23*std::sin(2*crease))*side*side;
            Vec3 c=polar(r,turn,.12-len*t);
            Vec3 right=polar(1,turn+.75*std::sin(t*7+az),0);
            Vec3 normal={-right.y,right.x,0};
            Vec3 p=c+right*(side*width)+normal*(fold*width*.66);
            // Let the whole width of the oral arm emerge from the curved
            // underside. On passage bells its foot sits outside the lumen.
            Vec3 foot=underside(az+side*(passage?.15:.47),passage?.40:.22);
            double free=smooth(0,.21,t);
            p=mix(foot+Vec3{0,0,.008-len*t},p,free);
            double flutter=.047*side*side*envelope*std::sin(21*t+2.6*side+k);
            return Sample{p,u,t,polar(t*t*free*.78,az,0),flutter*free};
        });
    }
    return mesh;
}
} // namespace

// Project contacts through the same sections as the mesh, independently of
// its changing tessellation. Only the tiny flutter offset needs the normal.
Vec3 bellContact(int shape,double angle,double t,const SwimPose& pose,Float4 flex) {
    Anatomy a(shape);
    double theta=t*(1.695+.025*std::sin(a.phase));
    Vec3 normal=polar(std::sin(theta),angle,std::cos(theta));
    SurfaceVertex v{pack(a.bell(angle,t)),pack(normal,a.ripple(angle,t)),{}};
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
    const Angle tide(drift), crossTide(.83*drift), ripple(2.15*drift);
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
                  float(ripple.sinPlus(section.flutter))}};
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
