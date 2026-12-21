#include "Game.hpp"

namespace pelagic {
namespace {
constexpr double answerLatitude=.67;
constexpr Vec3 currentInk{.035,.72,.77}, answerInk{.86,.50,.10};
}
void Frame::traceBell(const Medusa& bell,double opacity) {
    // A single circuit per pose survives crossfades between mesh resolutions.
    double range=length(bell.centre);
    double pixels=focal*bell.scale/std::max(range,nearPlane);
    opacity*=smooth(8.,30.,pixels);
    if(!bell.foreground) opacity*=1.-smooth(.34,.74,pixels/height);
    if(opacity<.01 || bell.centre.z<=nearPlane) return;
    // The antennae occupy a smaller volume than the trailing tentacles
    // used for scene culling. Omit the circuit if only a tail is in view.
    double radius=1.35*bell.scale;
    double distance=bell.centre.z+radius;
    if(std::abs(bell.centre.x)>radius+distance*width/(2*focal) ||
       std::abs(bell.centre.y)>radius+distance*height/(2*focal)) return;
    const auto& pose=poses[bell.poseIndex];
    const auto beat=bellStroke(bell.stroke);
    const double detail=smooth(28.,72.,pixels), fine=smooth(56.,130.,pixels);
    const double pen=std::clamp(height/900.,.85,1.8);
    const double bead=pen*mix(.55,1.,fine);
    const Vec3 sense=currentInk, motor=answerInk;
    const Vec3 eye=unit(bell.centre)*-1.;
    const double axial=std::abs(dot(eye,bell.axes[2]));
    const double phase=contractionPhase(bell.stroke);
    const double meridian=.22*std::sin(bell.worldPhase)+.16;
    auto position=[&](Vec3 local) {
        Vec3 p=bell.centre+(bell.axes[0]*local.x+bell.axes[1]*local.y+bell.axes[2]*local.z)*bell.scale;
        double perspective=focal/std::max(nearPlane,p.z);
        return Vec3{width*.5+p.x*perspective,height*.5-p.y*perspective,p.z<nearPlane?0.:length(p)};
    };
    auto contact=[&](double angle,double t) {
        return position(bellContact(bell.shape,angle,t,pose,bell.flex));
    };
    auto draw=[&](Vec3 a,Vec3 b,Vec3 colour,double alpha,double radius,double aperture=0.) {
        if(a.z<=0 || b.z<=0 || alpha*opacity<.005) return;
        double margin=radius+aperture+4.;
        if(std::max(a.x,b.x)<-margin || std::min(a.x,b.x)>width+margin ||
           std::max(a.y,b.y)<-margin || std::min(a.y,b.y)>height+margin) return;
        signals.push_back({pack(a,radius),pack(b,aperture),pack(colour,opacity*alpha)});
    };
    auto line=[&](Vec3 a,Vec3 b,Vec3 colour,double alpha) {
        draw(a,b,colour,alpha,.56*pen);
    };
    auto pulse=[&](Vec3 p,Vec3 colour,double alpha) {
        draw(p,p,colour,.78*alpha,2.22*bead);
    };
    auto travellingPulse=[&](auto path,double u,Vec3 colour,double strength) {
        if(u<=0. || u>=1.) return;
        double light=strength*smooth(0.,.09,u)*(1.-smooth(.92,1.,u));
        Vec3 point=path(u);
        draw(path(std::max(0.,u-.055)),point,colour,.64*light,1.12*bead);
        pulse(point,colour,light);
    };
    // A relay lights the receiving swimmer itself for one short breath.
    // Follow the scalloped rim in 3D, including in a side-on view.
    if(bell.passAge>=0 && bell.passAge<.85) {
        double t=bell.passAge;
        double light=smooth(0.,.12,t)*(1.-smooth(.26,.85,t));
        double latitude=.40+.52*smooth(0.,.55,t);
        int steps=std::clamp(int(pixels*.78),16,60);
        Vec3 last=contact(0,latitude);
        for(int k=1;k<=steps;++k) {
            double a=k*tau/steps;
            Vec3 next=contact(a,latitude);
            double front=dot(eye,bell.axes[0]*std::cos(a)+bell.axes[1]*std::sin(a));
            draw(last,next,currentInk,light*(.34+.56*smooth(-.68,.48,front)),pen*.85);
            last=next;
        }
    }
    // The return impulse lands on the moving membrane and forks into
    // two fine fronts. They run down to the lip as this sector contracts.
    double age=bell.answerAge;
    if(age>=0 && age<1.30 && pixels>16.) {
        double bearing=bell.answerAngle;
        double visibility=smooth(16.,52.,pixels);
        double response=visibility*smooth(0.,.15,age)*(1.-smooth(.48,1.29,age));
        Vec3 origin=contact(bearing,answerLatitude);
        pulse(origin,answerInk,response*(1.-smooth(.07,.48,age)));
        for(int side:{-1,1}) {
            auto front=[&](double t) {
                double travel=smooth(0.,.53,t);
                return contact(bearing+side*(.32*travel+1.86*smooth(.30,1.26,t)),
                               mix(answerLatitude,.955,travel));
            };
            Vec3 head=front(age),last=head;
            for(int k=1;k<=18 && age>.026*(k-1);++k) {
                double t=double(k)/19.;
                Vec3 next=front(std::max(0.,age-.026*k));
                draw(last,next,answerInk,response*(1.-t),pen*(1.24-.68*t));
                last=next;
            }
            pulse(head,answerInk,response*smooth(.03,.24,age));
        }
    }
    // Alternate sensory and motor pathways around the crown. The far side
    // shows faintly through the gel when the swimmer turns broadside.
    for(int i=0;i<8;++i) {
        double angle=i*tau/8+meridian;
        bool sensor=i%2==0;
        Vec3 radial{std::cos(angle),std::sin(angle),0};
        Vec3 normal=bell.axes[0]*radial.x+bell.axes[1]*radial.y;
        double facing=.12+.88*smooth(-.52,.38,dot(eye,normal)+.91*axial);
        double attention=dot(bell.attention,radial);
        double input=std::clamp(.32+.76*attention+.42*bell.antennaResponse,0.,1.);
        double effort=dot(bell.drive,radial);
        double drive=std::clamp(.82*beat.muscle+.48*effort+.42*bell.emitted,0.,1.);
        double activity=sensor?input:drive;
        double light=facing*(.40+.58*activity);
        Vec3 colour=sensor?sense:motor;
        double received=wrap(phase+.14*std::sin(angle),pi)/pi;
        // At shoal distance resolve the moving contacts as pinpoints.
        if(detail<1.) {
            double t=sensor?.80-.54*received:.66+.3*beat.rim;
            double fade=sensor?std::sin(pi*received):1.;
            pulse(contact(angle,t),colour,light*fade*(1.-detail));
            if(detail==0.) continue;
        }
        facing*=detail;
        light*=detail;
        // A sensory packet arrives before the squeeze. The return impulse
        // travels from the nerve ring to the marginal muscle as it tightens.
        double progress=sensor ? (received-.22)/.78 : phase/.96;
        auto route=[&](double u) {
            double bend=.13*smooth(.32,.50,u)-.07*smooth(.67,.92,u);
            return contact(angle+(sensor?1.:-1.)*bend,mix(.16,sensor?.73:.65,u));
        };
        Vec3 start=route(0),last=start;
        if(fine>0.) {
            Vec3 previous=contact(angle-.25,.16);
            for(int k=1;k<=6;++k) {
                Vec3 next=contact(angle-.25+k/12.,.16);
                line(previous,next,colour,light*fine*.85);
                previous=next;
            }
            draw(start,start,colour,light*fine,(1.65+1.75*bell.chorus)*bead);
        }
        int steps=std::clamp(int(pixels/10),6,24);
        for(int k=1;k<=steps;++k) {
            Vec3 next=route(double(k)/steps);
            line(last,next,colour,light*(.52+.48*fine));
            last=next;
        }
        travellingPulse([&](double u){return route(sensor?1.-u:u);},
                        progress,colour,facing*(.72+.28*activity));
        if(sensor) {
            // The antenna bends towards the incoming flow. Its open arcs
            // sample a wider patch of water on the upstream side.
            double az=angle+.06;
            Vec3 root=bellContact(bell.shape,az,.73,pose,bell.flex);
            Vec3 side{-std::sin(az),std::cos(az),0};
            // Bend relative to the actual membrane contact. Rebuilding
            // the tip from the bell centre made the stalk slide sideways
            // as the gel sheared beneath its root.
            Vec3 outward{std::cos(az),std::sin(az),0.};
            double bend=.095*std::tanh(dot(bell.attention,side));
            double reach=.16+.075*input;
            auto field=[&](double u,double offset) {
                double extension=u*reach;
                Vec3 arc{std::cos(az+offset)-outward.x,std::sin(az+offset)-outward.y,0};
                return position(root+outward*extension+side*(bend*u*u)+
                                arc*(.82+extension)+Vec3{0,0,.46*extension});
            };
            Vec3 tip=field(1.,0);
            Vec3 joint=last;
            for(int k=1;k<=4;++k) {
                Vec3 next=field(k*.25,0);
                line(joint,next,sense,light*.84);
                joint=next;
            }
            travellingPulse([&](double u){return field(1.-u,0);},received/.22,sense,light);
            draw(last,last,sense,light,1.65*bead);
            draw(last,last,sense,facing*fine*.92,.66*pen,6.*bead);
            pulse(tip,sense,facing*(.62+.38*input));
            double echo=bell.antennaResponse*std::max(0.,attention);
            draw(tip,tip,sense,.55*facing*echo,.58*pen,(4.+12.*(1.-echo))*bead);
            double scan=std::sin(phase+angle);
            double span=.115+.105*input;
            for(int sign : {-1,1}) {
                Vec3 previous=field(1.,sign*.022);
                constexpr int samples=5;
                for(int j=1;j<=samples;++j) {
                    double u=double(j)/samples;
                    Vec3 next=field(1.,sign*mix(.022,span,u));
                    line(previous,next,sense,light*(1.-.65*u));
                    previous=next;
                }
                if(fine>0.) {
                    for(int j=1;j<=7;++j) {
                        double bearing=sign*j/7.;
                        double response=1.-smooth(0.,.6,std::abs(bearing-scan));
                        double extent=(j==7?.08:.03)+.07*response;
                        line(field(1.11,bearing*span),field(1.11+extent,bearing*span),sense,
                             facing*fine*(.33+.62*response));
                    }
                }
            }
        } else {
            // Paired motor terminals follow the scalloped lip. Rim tension
            // peaks a little after the muscle signal reaches the fork.
            double tension=std::clamp(beat.rim+.35*effort+.55*bell.emitted,0.,1.);
            draw(last,last,motor,light,1.6*bead);
            for(int sign : {-1,1}) {
                auto branch=[&](double u) {
                    return contact(angle-.06+sign*.18*smooth(0.,.82,u),.65+.31*u);
                };
                Vec3 previous=last;
                int samples=steps/2;
                for(int j=1;j<=samples;++j) {
                    Vec3 next=branch(double(j)/samples);
                    line(previous,next,motor,light*(.58+.42*fine));
                    previous=next;
                }
                travellingPulse(branch,(phase-.92)/.65,motor,facing);
                pulse(previous,motor,facing*(.38+.62*tension));
                draw(previous,previous,motor,facing*fine*(.22+.66*tension),.53*pen,(4.+3.*tension)*bead);
                int rimSteps=std::max(2,steps/4);
                for(int j=1;j<=rimSteps;++j) {
                    Vec3 next=contact(angle-.06+sign*(.18+.135*j/rimSteps),.96);
                    draw(previous,next,motor,facing*(.37+.58*tension),pen*(.65+.51*tension));
                    previous=next;
                }
            }
        }
    }
}

void Game::traceScent(const Node& host,double opacity) {
    const auto& trail=host.nerve->trail;
    if(trail.empty() || opacity<.01) return;
    Vec3 centre=camera_.transform(host.position);
    double scale=host.scale/camera_.scale;
    if(!host.main && camera_.focal*scale<60.*centre.z) return;
    double pen=std::clamp(camera_.height/900.,.85,1.8);
    for(const auto& s:trail) {
        double age=time_-s.born;
        if(age<=0 || age>=4.) continue;
        Vec3 p=camera_.transform(host.position+s.at(time_)*host.scale);
        if(p.z<=camera_.nearPlane) continue;
        double pixels=camera_.focal*scale*s.radius/p.z;
        double alpha=.22*opacity*smooth(3.,17.,pixels)*(1.-smooth(160.,400.,pixels))
                     *smooth(0.,.44,age)*(1.-smooth(.5,4.,age));
        if(alpha<.01) continue;
        auto a=camera_.project(p);
        if(a.x< -24 || a.y< -24 || a.x>camera_.width+24 || a.y>camera_.height+24) continue;
        Vec3 q=camera_.transform(host.position+s.at(time_-.25)*host.scale);
        if(q.z<=camera_.nearPlane) continue;
        auto b=camera_.project(q);
        frame_.signals.push_back({pack({a.x,a.y,length(p)},pen*(.84+.12*age)),
                                  pack({b.x,b.y,length(q)}),pack({.17,.68,.54},alpha)});
    }
}

void Game::traceTransmissions(bool insidePlayer) {
    const double pen=std::clamp(camera_.height/900.,.85,1.8);
    const double near=camera_.nearPlane;
    for(const auto& wave:nerves_.waves()) {
        const auto& source=*wave.source;
        const auto& target=*wave.target;
        if(source.inPlayer!=insidePlayer) continue;
        if(source.lastSeen!=time_ || target.lastSeen!=time_) continue;
        const bool lead=wave.host!=nullptr, returning=wave.host==&target;
        double age=time_-wave.start, elapsed=age-wave.duration;
        if(age<0 || (!lead && elapsed>=0)) continue;
        double u=std::min(1.,age/wave.duration);
        Vec3 a=camera_.transform(source.position),b=camera_.transform(target.position);
        double ra=source.radius/camera_.scale,rb=target.radius/camera_.scale;
        // Match the visible size of magnified residents. The signal follows
        // the same pose and local deformation as the receiving host's skin.
        if(lead) {
            auto from=signalBells_.find(&source),to=signalBells_.find(&target);
            if(from!=signalBells_.end()) ra=frame_.animals[from->second].scale;
            if(to!=signalBells_.end()) rb=frame_.animals[to->second].scale;
            if(returning) {
                if(to==signalBells_.end()) continue;
                const auto& host=frame_.animals[to->second];
                Vec3 hit=bellContact(host.shape,host.answerAngle,answerLatitude,
                                     frame_.poses[host.poseIndex],host.flex);
                b=host.centre+(host.axes[0]*hit.x+host.axes[1]*hit.y+host.axes[2]*hit.z)*rb;
            }
        }
        if(a.z<near || b.z<near) continue;
        double size=camera_.focal*std::min(ra/a.z,rb/b.z);
        double strength=lead?smooth(1.8,10.,size):smooth(4.,17.,size);
        strength*=1.-smooth(.36,.70,size/frame_.height);
        double span=length(b-a);
        if(strength<.01 || span<=0) continue;
        Vec3 direction=unit(b-a);
        double inset=lead?.22:.63;
        a=a+direction*std::min(.25*span,inset*ra);
        if(!returning) b=b-direction*std::min(.25*span,inset*rb);
        Vec3 bow=cross(direction,frame_.light)*std::min(span*(lead?.115:.066),.42*std::min(a.z,b.z));
        auto point=[&](double t) {
            Vec3 p=mix(a,b,t)+bow*(4.*t*(1.-t));
            auto xy=camera_.project(p);
            return Vec3{xy.x,xy.y,length(p)};
        };
        Vec3 start=point(0.),end=point(1.);
        double extent=std::hypot(end.x-start.x,end.y-start.y);
        strength*=smooth(2.,13.,extent)*(1.-smooth(.95,1.65,extent/frame_.width));
        if(strength<.01) continue;
        if(insidePlayer) strength*=avatarBlend_;
        // Keep the head and a fading sample of its wake in camera space.
        for(double lag : {0.,.19}) {
            double phase=std::max(0.,u-lag);
            double power=strength*wave.energy*smooth(0.,.14,phase)*(lag>0?.35:1.);
            power*=lead?std::exp(-2.7*std::max(0.,elapsed)): .45*(1.-smooth(.78,1.,u));
            // Keep reflected light local, even when a large host sends
            // a signal past the lens. The fine travelling trace is independent.
            Vec3 centre=mix(a,b,phase)+bow*(4.*phase*(1.-phase));
            double radius=1.45*std::min(ra,rb);
            double projected=radius*camera_.focal/(centre.z*frame_.height);
            power*=.42*(1.-smooth(.045,.14,projected));
            if(power>.003) frame_.pulses.push_back({
                pack(centre,radius),pack(returning?answerInk:currentInk,power)});
        }
        Vec3 head=point(u);
        auto mark=[&](Vec3 p,Vec3 q,Vec3 tint,double amount,double r,double aperture=0.) {
            double margin=r+aperture+4.;
            if(amount*strength<.01 || std::max(p.x,q.x)<-margin || std::min(p.x,q.x)>frame_.width+margin ||
               std::max(p.y,q.y)<-margin || std::min(p.y,q.y)>frame_.height+margin) return;
            frame_.signals.push_back({pack(p,r),pack(q,aperture),pack(tint,amount*strength)});
        };
        if(!lead) {
            // Background exchanges stay small so the relay can be followed.
            double light=(.24+.30*wave.energy)*smooth(0.,.09,u)*(1.-smooth(.87,1.,u));
            Vec3 tint=mix(answerInk,currentInk,smooth(.14,.65,u));
            mark(point(std::max(0.,u-.11)),head,tint,.58*light,.67*pen);
            mark(head,head,tint,light,1.82*pen);
            continue;
        }
        // A tapering afterimage keeps the preceding hop visible across the
        // brief conduction delay. No connection is drawn ahead of the pulse.
        double detail=smooth(8.,65.,extent/pen);
        double bead=pen*mix(.62,1.,detail);
        Vec3 tint=returning?mix(currentInk,answerInk,smooth(.14,.84,u)):currentInk;
        auto flare=[&](Vec3 p,double t,Vec3 colour) {
            if(t<0 || t>.58) return;
            double light=smooth(0.,.14,t)*(1.-smooth(.14,.58,t));
            double radius=bead*(3.5+13.*smooth(0.,.64,t));
            mark(p,p,colour,.88*light,.85*bead,radius);
            mark(p,p,colour,.58*light,2.75*bead);
        };
        flare(start,age,currentInk);
        if(!returning) flare(end,elapsed,currentInk);
        int steps=std::clamp(int(extent/7.),7,24);
        Vec3 previous=head;
        for(int i=1;i<=steps;++i) {
            double t=u*(1.-double(i)/steps);
            double lag=age-t*wave.duration;
            double filament=.53*(1.-smooth(.14,1.68,lag));
            double tip=1.-smooth(0.,.19,lag);
            Vec3 next=point(t);
            mark(previous,next,tint,filament+.50*tip,bead*(.80+.58*tip));
            previous=next;
        }
        double shine=smooth(0.,.18,u)*(1.-smooth(-.12,.04,elapsed));
        if(shine<=0) continue;
        Vec3 d=head-point(std::max(0.,u-.05));
        Vec3 along=unit({d.x,d.y,0}), across{-along.y,along.x,0};
        double crest=detail*std::sin(pi*u);
        double width=bead*(4.+5.*crest);
        for(int side:{-1,1}) {
            Vec3 last=head;
            for(int k=1;k<=4;++k) {
                double t=.25*k;
                Vec3 next=head+(across*(side*t)-along*(.60*t*t))*width;
                mark(last,next,tint,crest*(.92-.62*t),.75*bead);
                last=next;
            }
        }
        mark(head,head,tint,.82*shine,2.84*bead);
    }
}
} // namespace pelagic
