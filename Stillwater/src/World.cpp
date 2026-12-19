#include "Water.hpp"

namespace still {
Layer::Layer(int i):index(i){
    uint32_t key=uint32_t(i)*987371u+80229;
    canopy.setup(key,stream*2.7+rise*3.8,36,.40+.05*rand01(key),false);
    group.fish.resize(residents);
    struct Anchor {V p;double size;};
    // A navigable middle channel, with two banks of inhabited bells.
    constexpr Anchor places[residents]={
        {{-4.18,1.45,-3.18},.98},{{4.85,.18,-4.60},1.16},
        {{2.96,-1.56,-2.15},.38},{{-2.68,-1.50,-1.67},.36},
        {{2.83,2.78,-3.34},.60},{{-1.91,2.82,-5.9},.53},
        {{-6.45,1.20,-7.90},.65},{{-4.30,-2.90,-5.75},.54},
        {{4.05,-1.57,-6.32},.46},{{-2.61,.65,-8.80},.61},
        {{2.86,1.72,-8.50},.73},{{-4.36,2.60,4.45},.84},
        {{4.65,.87,3.65},.95},{{1.48,-2.20,6.60},.59}
    };
    double f=factor(0,baseDepth);
    for(int k=0;k<residents;++k){
        uint32_t id=key+881*k+1;
        V p=places[k].p;
        if(i%2) p.x=-p.x;
        p.y+=.62*(rand01(id+1)-.5);
        group.fish[k].setup(id,(p-origin(f))/f,places[k].size/f,.86+.29*rand01(id+2),true);
        if(k<2) inner[k].seedCells(key+9091+k*710);
    }
}
World::World(){
    pilot.setup(1984,{},.74,1.,true);
    nursery.seedCells(7351);
    fov.p=Input{}.fov; speed.p=1;
    // Pre-roll drag, tension and the motor state before the first image.
    Input rest;rest.travel=0;speed.p=0;
    for(int i=0;i<360;++i) tick(rest);
    speed.p=1;
}
void World::tick(const Input& in){
    previousDepth=depth;
    clock+=step;
    double t=clock;
    double aimX=in.x*cos(yaw.p);
    V target=soft({aimX*1.6,in.y*1.6,in.x*sin(yaw.p)*1.6});
    helm.follow(target,2.05,step);
    // Linger beside a neighbour while steering towards it. The lens keeps
    // its distance and never locks the mouse during the encounter.
    double interest=0;
    if(in.x || in.y) for(auto& entry:layers){
        double f=factor(entry.first,depth);
        for(auto& j:entry.second.group.fish){
            V q=origin(f)+j.now.centre*f-pilot.pos;
            double w=fade(.24,.68,dot(unit(q),target))*(1.-fade(2.5,6.,norm(q)));
            interest=std::max(interest,w);
        }
    }
    lingering=mix(lingering,interest,blend(.83,step));
    speed.follow(in.travel,1.65,step);
    depth+=step*speed.p*(1.-.93*lingering)/108.;
    int active=int(std::floor(depth));
    for(auto it=layers.begin();it!=layers.end();)
        if(it->first<active-1 || it->first>active+2) it=layers.erase(it); else ++it;
    V water=tide(pilot.pos,t);
    for(int i=active-1;i<=active+2;++i){
        auto& layer=layers.try_emplace(i,i).first->second;
        auto& group=layer.group;
        auto& canopy=layer.canopy;
        double f=factor(i,depth);
        bool aboard=i==active;
        V save=pilot.pos;
        double size=pilot.radius;
        if(aboard){pilot.pos=(save-origin(f))/f;pilot.radius=size/f;}
        for(int k=0;k<2;++k){
            auto& resident=group.fish[k];
            layer.inner[k].update(t,step,resident,tide(resident.pos,t));
            resident.inside=layer.inner[k].strength;
            resident.inward=layer.inner[k].bias;
        }
        group.update(t,step,canopy,water,aboard?&pilot:nullptr);
        if(aboard){pilot.pos=save;pilot.radius=size;}
        canopy.beat.tick(canopy.natural+.14*group.strength,step);
        canopy.intention.follow(group.bias,1.5,step);
        canopy.pose(canopy.home,stream,water*.19,{},t,step);
    }
    nursery.update(t,step,pilot,water);
    pilot.beat.tick(.91+.15*pilot.synchrony+.16*nursery.strength+.095*norm(helm.p),step);
    V desired=helm.p*2.15+water*.89+nursery.bias*.24+pilot.intention.p*.23;
    pilot.body.follow(desired,1.65,step);
    pilot.pose(pilot.body.p,unit({-.045,1,-.175}),water-stream*(speed.p*.18),
               helm.p*.50+nursery.bias*.15,t,step);
    tracking.follow(pilot.pos,3.3,step);
}
void World::advance(const Input& in,double seconds){
    double dt=std::clamp(seconds,0.,.10);
    yaw.follow(yaw.p+std::remainder(in.yaw-yaw.p,tau),15.,dt);
    pitch.follow(in.pitch,15.,dt);
    first.follow(in.first?1.:0.,4.,dt);
    roll.follow(in.bank?.066*helm.p.x:0.,2.7,dt);
    fov.follow(in.fov,5.,dt);
    if(in.pause) return;
    debt+=dt;
    while(debt>=step){tick(in);debt-=step;}
}
View World::camera()const{
    // Pelagic looks up the current from just below the swimmer.
    double elevation=viewElevation(first.p);
    double a=yaw.p,b=std::clamp(elevation+pitch.p,-1.49,1.49);
    V gaze{sin(a)*cos(b),sin(b),-cos(a)*cos(b)};
    V right=unit(cross(gaze,up)),top=cross(right,gaze);
    V lateral=right*cos(roll.p)+top*sin(roll.p);
    V vertical=cross(lateral,gaze);
    double w=first.p;
    V follow=tracking.p+tracking.v*(debt-step);
    V eye=follow-gaze*(2.27*pilot.radius*(1.-w));
    return {eye,lateral,vertical,gaze,.5/std::tan(fov.p*pi/360.),1.-fade(0.,.72,w)};
}
} // namespace still
