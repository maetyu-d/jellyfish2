#include "Water.hpp"

namespace still {
V tide(V p,double t){
    // Divergence-free shears. A slow swell carries shorter eddies.
    return {.23*sin(.125*t+.21*p.y+.12*p.z)+.092*cos(.29*t-.41*p.z),
            .09*sin(.19*t+.16*p.x-.15*p.z)+.056*cos(.25*t+.49*p.x),
            .13*cos(.158*t+.24*p.x-.18*p.y)+.061*sin(.37*t+.46*p.y)};
}

void Beat::tick(double rate,double dt){
    // Neural timing drives a muscle, then a compliant rim, then the heavier
    // mesoglea. Neither a received pulse nor a phase crossing sets a pose.
    signal=mix(signal,rate,blend(.94,dt));
    phase+=.87*signal*dt;
    double drive=.5+.5*sin(phase);
    // Spread the squeeze across more of the cycle. The dome keeps rising
    // through the start of refill, carrying the weight of the enclosed water.
    muscle.advance(drive*(.36+.64*drive),3.75,1.,dt);
    rim.advance(muscle.x,2.83,.84,dt);
    dome.advance(rim.x,2.12,.85,dt);
}
Motion Motion::interpolate(const Motion& b,double k)const {
    return {mix(centre,b.centre,k),orient(mix(basis.n,b.basis.n,k)),
        mix(width,b.width,k),mix(height,b.height,k),mix(bendX,b.bendX,k),
        mix(bendZ,b.bendZ,k),mix(phase,b.phase,k),mix(activity,b.activity,k),mix(reply,b.reply,k)};
}
void Thread::start(V root,V outward,double len){
    for(int j=0;j<knots;++j){
        double s=double(j)/(knots-1);
        p[j]=root-up*(s*len)+outward*(.13*sin(pi*s));
        v[j]={};
    }
}
void Thread::stepInWater(V root,V down,V outward,V flow,V shear,double len,double dt){
    // Inextensible filaments are solved in body lengths in the translating,
    // non-rotating frame. A change of heading moves only the attachment.
    auto last=p;
    p[0]=root;
    double rest=len/(knots-1);
    for(int j=1;j<knots;++j){
        double s=double(j)/(knots-1);
        V ambient=(flow+shear*s)*(.78+.66*s)+outward*(.092-.15*s);
        V accel=(ambient-v[j])*2.2+down*.79;
        if(j<knots-1) accel+=(last[j-1]+last[j+1]-last[j]*2.)*9.;
        v[j]+=accel*dt;
        p[j]+=v[j]*dt;
    }
    for(int pass=0;pass<4;++pass){
        for(int k=1;k<knots;++k){
            int j=(pass%2)?knots-k:k;
            V d=p[j]-p[j-1];
            V delta=d*(1.-rest/std::max(norm(d),1.e-8));
            if(j>1) p[j-1]+=delta*.5;
            p[j]+=delta*(j==1?-1.:-.5);
        }
    }
    for(int j=1;j<knots;++j) v[j]=(p[j]-last[j])*(.997/dt);
}

void Creature::setup(uint32_t key,V at,double size,double rate,bool threads){
    seed=key; home=pos=at; radius=size; guided=threads; trait=rand01(key+38);
    natural=rate;
    beat.phase=tau*rand01(key+25);
    beat.signal=rate;
    now.centre=old.centre=pos;
}
void Creature::pose(V base,V axis,V flow,V steering,double time,double dt){
    old=now;
    V velocity=(base-pos)/dt;
    pos=base;
    // Directional, delayed host response, with a long release.
    double age=time-received;
    answer.advance(fade(0.,.62,age)*(1.-fade(.62,1.96,age)),3.4,.94,dt);
    V push{cos(bearing),0,sin(bearing)};
    V slope=soft(flow*.48+intention.p*.61+steering*.86+push*(answer.x*.14));
    lean.follow(slope,1.76,dt);
    auto basis=orient(axis+lean.p);
    now.centre=pos+basis.n*(radius*beat.lift());
    now.basis=basis;
    now.width=beat.breadth()-.031*answer.x;
    now.height=(beat.height()+.023*answer.x)*(.79+.25*trait);
    now.phase=beat.phase;
    V bend=mix(lean.p,slope,.25);
    now.bendX=dot(bend,basis.u)*.074+answer.x*push.x*.042;
    now.bendZ=dot(bend,basis.v)*.074+answer.x*push.z*.042;
    now.activity=beat.muscle.x;
    now.reply=answer.x;
    if(!ready) old=now;
    if(guided){
        // The pocket of water below the bell takes time to reverse.
        V relative=flow*.94-soft(velocity/std::max(.22,radius))*.61;
        if(!ready)wake.p=relative;
        wake.follow(relative,3.0,dt);
        V shear=tide(base-up*(radius*3.),time)-tide(base,time);
        for(int i=0;i<chains;++i){
            double a=tau*i/chains;
            V outward=basis.u*cos(a)+basis.v*sin(a);
            V root=outward*now.width-basis.n*.12;
            auto& line=strands[i];
            double len=3.22+.16*cos(3*a);
            if(!ready) line.start(root,outward,len);
            before[i]=line.p;
            V eddy=wake.p+outward*(.134*sin(.43*time+2*a)+.089*cos(.27*time+5*a));
            line.stepInWater(root,up*(-1),outward,eddy,shear,len,dt);
        }
    }
    ready=true;
}

void Pool::seedCells(uint32_t seed){
    tiny=true;
    fish.resize(cells);
    for(int j=0;j<cells;++j){
        double a=tau*j/cells+rand01(seed)*tau;
        double d=.28+.21*rand01(seed+j+9);
        fish[j].setup(seed+37*j,{d*cos(a),.12+.22*rand01(seed+j),d*sin(a)},
                      .050+.027*rand01(seed-j),.94+.25*rand01(seed+48*j),false);
    }
}
void Pool::update(double t,double dt,Creature& host,V flow,Creature *guest){
    const int n=int(fish.size()), count=n+(guest?1:0);
    auto member=[&](int i)->Creature&{return i<n?fish[i]:*guest;};
    if(t>=deposit){
        deposit=t+.32;
        drops.erase(std::remove_if(drops.begin(),drops.end(),[&](const Drop& w){
            return t-w.born>4.2;
        }),drops.end());
        for(int i=0;i<count;++i){
            auto& a=member(i);
            drops.push_back({a.pos,(flow*.52-up*.33)*a.radius,t,a.radius,i});
        }
    }
    // Sampling is slower than motion. Every command is integrated through
    // the same damped motor system, including steering towards chemical wakes.
    if(t>=sense){
        sense=t+.10;
        double sum=0;
        V collective{};
        for(int i=0;i<count;++i){
            auto& a=member(i);
            V follow{},toward{};
            double weight=0,coupling=0,close=0;
            for(int j=0;j<count;++j) if(i!=j){
                const auto& b=member(j);
                V d=b.pos-a.pos;
                double r=norm(d)/(a.radius+b.radius);
                double w=1.-fade(1.,tiny?6.:4.5,r);
                if(w<=0) continue;
                double delay=std::clamp(.22*d.x/(a.radius+b.radius),-.9,.9);
                coupling+=sin(b.beat.phase-a.beat.phase+delay)*w;
                weight+=w;
                toward+=unit(d)*(w*(.34*a.trait+.27*a.known-.2*a.shy-1.35*(1.-fade(.9,1.74,r))));
                if(j==n || i==n) close=std::max(close,w);
            }
            for(const auto& w:drops) if(w.owner!=i){
                double age=t-w.born;
                if(age<=0 || age>=4.) continue;
                V d=w.p+w.velocity*age-a.pos;
                double s=(a.radius+w.radius)*(1.75+.39*age);
                double ratio=dot(d,d)/(s*s);
                if(ratio<1) follow+=d*((1.-ratio)*(1.-age*.25)/s);
            }
            a.known+=.018*close*(1-a.known)-.002*(1.-close)*a.known;
            a.shy=mix(a.shy,close*(1.-a.known)*(1.-a.trait),.18);
            a.scent=soft(follow*.84);
            a.synchrony=coupling/std::max(.75,weight);
            V water=tiny?flow:tide(a.pos,t);
            double light=.5+.5*sin(.16*a.pos.y+.18*a.pos.x+.043*t);
            double pressure=dot(water,water)+.28*host.beat.rim.x;
            a.attention=soft(toward+a.scent*.5-water*.62+up*(.16*(a.trait-light)+.18*pressure));
            double energy=a.beat.muscle.x+.52*exp(-2*std::max(0.,t-a.flashed));
            sum+=energy;
            collective+=soft(a.pos)*energy;
        }
        strength=sum/count;
        bias=collective/count;
    }
    // A contraction starts a local relay. Each new receiver waits before
    // passing it on, then the last cell bends the nearest host sector.
    for(auto& w:links) if(!w.arrived && t>=w.at+w.duration){
        w.arrived=true;
        if(w.b<0){
            auto p=fish[w.a].pos;
            host.received=t;
            host.bearing=std::atan2(p.z,p.x);
            nextCall=t+2.8; pending=-1;
        } else {
            fish[w.b].flashed=t;
            pending=w.b; relay=t+.34; visited|=1u<<w.b;
        }
    }
    links.erase(std::remove_if(links.begin(),links.end(),[&](auto& w){
        return t-w.at>w.duration+1.28;
    }),links.end());
    if(t>=nextCall && pending==-1){
        for(int j=0;j<n;++j) if(fish[j].beat.muscle.x>.53 && fish[j].beat.muscle.v>0){
            pending=j;visited=1u<<j;hops=0;relay=t+.10;fish[j].flashed=t;
            nextCall=t+20.;break;
        }
    }
    if(pending>=0 && t>=relay){
        int to=-1;
        double best=1.e9;
        if(hops<3) for(int j=0;j<n;++j) if(!(visited&(1u<<j))){
            double r=norm(fish[j].pos-fish[pending].pos);
            double score=std::abs(r-(tiny?.55:3.2));
            if(score<best){best=score;to=j;}
        }
        links.push_back({pending,to,t,to<0?.85:.92});
        pending=-2;++hops;
    }
    for(int i=0;i<count;++i){
        auto& a=member(i);
        a.intention.follow(a.attention+a.inward*.36,2.2,dt);
        if(i==n) continue;
        double echo=exp(-1.6*std::max(0.,t-a.flashed));
        double tempo=a.natural+.31*a.synchrony-.12*a.shy+.075*echo+.045*host.beat.muscle.x+.13*a.inside;
        a.beat.tick(tempo,dt);
        V water=tiny?flow:tide(a.home,t);
        double angle=.13*t+tau*a.trait;
        V loop{cos(angle),.78*sin(.87*angle),.58*sin(angle)};
        V offset=water*.93+loop*.48+a.intention.p*.63;
        a.body.follow(offset,1.04,dt);
        V slant=unit(up+V{.24*cos(a.seed*.53),0,.36*sin(a.seed*.47)});
        a.pose(a.home+a.body.p*a.radius,slant,water,{},t,dt);
    }
}
} // namespace still
