#include "Scene.hpp"
#include <iostream>
#include <cstdlib>
using namespace still;

void require(bool ok,const char* why){
    if(!ok){std::cerr<<why<<"\n";std::exit(1);}
}
int main(){
    World w;
    Scene scene; Input control;
    {
        World other;
        for(int i=0;i<360;++i)w.advance(control,1./60);
        for(int i=0;i<180;++i)other.advance(control,1./30);
        require(norm(w.player().centre-other.player().centre)<1.e-7,"Bell trajectory depends on refresh rate");
        require(norm(w.pilot.strands[3].p[14]-other.pilot.strands[3].p[14])<1.e-7,"Tail trajectory depends on refresh rate");
    }
    control.pause=true;
    double when=w.time();
    V eye=w.camera().eye;
    control.yaw=2.25;
    for(int i=0;i<40;++i)w.advance(control,1./60);
    require(w.time()==when && norm(w.camera().eye-eye)>2.,"Paused orbit should only move the camera");
    control.nerves=false;control.lines=false;
    scene.build(w,control,1920,1080);
    require(scene.filaments.empty(),"Hidden trails or sensory traces still present");
    control={};
    control.travel=5;
    double maxStretch=0,maxSpeed=0,maxAcceleration=0,maxDome=0,maxRim=0;
    V last=w.pilot.strands[2].p[14],lastVelocity;
    int calls=0;
    double lastAnswer=w.pilot.received;
    for(int k=0;k<7200;++k){
        double t=k*step;
        control.x=t>2 && t<5?1:t>5 && t<9?-1:0;
        control.y=t>4 && t<6?-1:0;
        control.first=t>12 && t<20;
        control.yaw=std::remainder(2.25+t*.20,tau);
        control.pitch=.71*sin(.28*t);
        w.advance(control,step);
        require(w.layers.size()==4,"Layer window is not bounded");
        require(w.pilot.beat.signal>0,"Stroke reversed");
        auto& c=w.pilot;
        if(c.received!=lastAnswer){lastAnswer=c.received;++calls;}
        auto& strand=c.strands[2];
        V p=strand.p[14],velocity=(p-last)/step;
        maxSpeed=std::max(maxSpeed,norm(velocity));
        if(k)maxAcceleration=std::max(maxAcceleration,norm(velocity-lastVelocity)/step);
        lastVelocity=velocity;last=p;
        maxDome=std::max(maxDome,std::abs(c.now.height-c.old.height)/step);
        maxRim=std::max(maxRim,std::abs(c.now.width-c.old.width)/step);
        for(auto& line:c.strands)for(int j=1;j<knots;++j){
            double len=norm(line.p[j]-line.p[j-1]);
            require(std::isfinite(len),"Fringe became unstable");
            maxStretch=std::max(maxStretch,len);
        }
        if(k%30==0){
            scene.build(w,control,1680,1050);
            require(scene.guides.size()%(chains*knots)==0,"Missing tentacle guide");
            for(auto& level:scene.bells)for(auto& b:level){
                require(std::isfinite(b.pos.x+b.pos.y+b.pos.z+b.pos.w),"Invalid position");
                require(b.code.y<0 || size_t(b.code.y+chains*knots)<=scene.guides.size(),"Invalid guide offset");
            }
        }
    }
    std::cout<<"depth "<<w.depth<<", host responses "<<calls<<", highest speeds (radii/s) dome "
        <<maxDome<<" rim "<<maxRim<<" tip "<<maxSpeed<<", peak tip acceleration "<<maxAcceleration
        <<", longest segment "<<maxStretch<<"\n";
    require(w.depth>2.6 && calls>=4,"Expected repeated passages and relays");
    require(maxStretch<.30 && maxSpeed<3 && maxAcceleration<12,"Nonphysical tip response during turns");
    require(maxRim<.32 && maxDome<.20,"Unnaturally sharp bell motion");
    require(w.nursery.drops.size()<100 && w.nursery.links.size()<6,"Unbounded signal history");
}
