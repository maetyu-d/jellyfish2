#include "Scene.hpp"

namespace still {
// Parametric surface charts. Geometry is skinned from the live water state
// on the GPU. Thin filaments are expanded in screen space for subpixel AA.
Form::Form(int d){
    auto sheet=[&](int around,int length,int tissue,int index){
        unsigned base=unsigned(grid.size());
        for(int j=0;j<=length;++j) for(int i=0;i<=around;++i){
            grid.push_back(F{float(i)/around,float(j)/length,float(tissue),float(index)});
            if(i && j){
                unsigned a=base+j*(around+1)+i,b=a-around-1;
                triangles.insert(triangles.end(),{a-1,b-1,a,a,b-1,b});
            }
        }
    };
    int meridians=d==2?160:d?80:36;
    sheet(meridians,d==2?44:d?23:10,0,0);
    sheet(meridians,1,1,0);
    for(int k=0;k<4;++k){
        sheet(d==2?10:5,d==2?48:d?24:12,2,k);
        sheet(d==2?14:d?8:3,d==2?108:d?56:15,3,k);
    }
    int fringe=d==2?44:d?28:12;
    for(int k=0;k<fringe;++k) sheet(1,d==2?52:d?30:13,4,k+100*fringe);
}

namespace {
constexpr V cyan{.22,.97,.95}, amber{1.,.62,.24};
// Pelagic's six habitats and the two pigments carried by the player.
constexpr Palette pearl{{.12,.10,.14},{.92,.66,.64},{1.,.94,.89},{.66,.71,.92}};
constexpr Palette opal{{.08,.06,.16},{.12,.22,.41},{.74,.90,1.},{.26,.79,.84}};
const Palette& habitat(int index){
    static constexpr Palette colours[]={
        {{.020,.003,.057},{.274,.024,.630},{.68,.24,1.00},{.96,.17,.53}}, // Lantern Basin
        {{.046,.012,.002},{.650,.245,.019},{1.00,.69,.10},{1.00,.29,.038}}, // Amber Garden
        {{.004,.008,.057},{.033,.118,.770},{.26,.52,1.00},{.34,.21,1.00}}, // Cobalt Gloam
        {{.014,.043,.003},{.196,.530,.024},{.68,1.00,.17},{.37,.84,.035}}, // Viridian Fold
        {{.051,.002,.018},{.700,.027,.139},{1.00,.21,.37},{.91,.04,.33}}, // Carmine Deep
        {{.002,.033,.044},{.026,.510,.610},{.27,1.00,.95},{.17,.67,1.00}}  // Whirlpool
    };
    constexpr int count=sizeof(colours)/sizeof(colours[0]);
    return colours[(index%count+count)%count];
}
Palette waterAt(double depth){
    int i=int(std::floor(depth));
    const auto& a=habitat(i);
    const auto& b=habitat(i+1);
    double t=fade(.57,1.,depth-i);
    return {mix(a.deep,b.deep,t),mix(a.water,b.water,t),
            mix(a.bright,b.bright,t),mix(a.contrast,b.contrast,t)};
}
// Compensate for the display curve when accumulating translucent tissue.
V pigment(V colour){
    return {colour.x*colour.x,colour.y*colour.y,colour.z*colour.z};
}
}

void Scene::line(V a,V b,double r,V colour,double light){
    light*=fade(.12,1.05,std::min(dot(a-view.eye,view.look),dot(b-view.eye,view.look)));
    if(light<.002) return;
    filaments.push_back({pack(a,r),pack(b),pack(colour,light)});
}
double Scene::visibility(V p,double r)const{
    // Dissolve a neighbour into the haze when it is directly behind the
    // translucent player, or between the lens and the player. The same
    // soft mask applies to its residents, independent of their own size.
    if(view.avatar<.01)return 1.;
    V ray=p-view.eye;
    double z=dot(ray,view.look);
    V centre=focalPoint-view.eye;
    double ratio=std::max(.0,z)/std::max(1.,dot(centre,view.look));
    V gap=ray-centre*ratio;
    double x=dot(gap,view.right), y=dot(gap,view.top);
    y-=std::clamp(y,-1.04*ratio,.12*ratio);
    double separation=std::hypot(x,y)/(.74*ratio+r);
    return 1.-.90*view.avatar*(1.-fade(.25,1.22,separation));
}
void Scene::animal(const Creature& j,V o,Basis axes,double s,double alpha,int kind,const Palette& palette){
    if(alpha<.002) return;
    Motion m=j.old.interpolate(j.now,fraction);
    V p=o+axes.place(m.centre)*s;
    double r=s*j.radius;
    V offset=p-view.eye;
    double z=dot(offset,view.look);
    if(z < -4.5*r) return;
    double bound=4.5*r;
    if(std::abs(dot(offset,view.right))>bound+(z+bound)*camera.right.w/(2*view.focal) ||
       std::abs(dot(offset,view.top))>bound+(z+bound)/(2*view.focal)) return;
    double extent=r*view.focal/std::max(.01,norm(offset));
    double pixels=extent*camera.eye.w;
    if(kind==1){
        // Let the membrane dissolve into the water when passing through it.
        alpha*=1.-fade(1.72,3.12,r/std::max(.01,norm(offset)));
    } else {
        alpha*=fade(.45,3.,pixels)*(1.-fade(.32,.86,extent));
        if(kind==0)alpha*=visibility(p,r);
    }
    if(alpha<.002) return;
    Basis frame{axes.place(m.basis.u),axes.place(m.basis.n),axes.place(m.basis.v)};
    int detail=kind==2 || kind==1?2:j.guided?1:0;
    int start=-1;
    if(j.guided){
        start=int(guides.size());
        for(int c=0;c<chains;++c) for(int k=0;k<knots;++k){
            V point=mix(j.before[c][k],j.strands[c].p[k],fraction);
            guides.push_back(pack(m.basis.local(point)));
        }
    }
    V tint=pigment(palette.water), edge=pigment(palette.bright);
    if(kind==0) tint=tint*(.78+.48*rand01(j.seed+109));
    if(kind==3) tint=mix(tint,pigment(palette.contrast),.7);
    double age=now-j.flashed;
    double pass=fade(0.,.22,age)*(1.-fade(.22,1.18,age));
    bells[detail].push_back({pack(p,r),pack(frame.u,m.width),pack(frame.n,m.height),
           pack(frame.v,std::remainder(m.phase,tau)),F{float(m.bendX),float(m.bendZ),float(m.activity),float(m.reply)},
           pack(tint,alpha),pack(edge,nerves?pass:0),
           F{float(tau*rand01(j.seed)),float(start),float(kind),float(j.bearing)}});
    if(!nerves || pixels<26 || extent>.72) return;
    double sense=alpha*fade(26.,100.,pixels)*(1.-fade(.42,.72,extent));
    // Subtle calyces sweep from receptor to muscle. They live in the bell's
    // frame, so turning the camera cannot change their phase.
    for(int k=0;k<8;++k){
        double a=tau*k/8+.4;
        V dir=frame.u*cos(a)+frame.v*sin(a);
        double front=fade(-.65,.56,dot(dir,unit(view.eye-p)));
        double activation=std::clamp(.54+dot(j.attention,dir)*.45,0.,1.);
        double strength=sense*(.22+.78*front);
        V col=k%2?amber:cyan;
        auto at=[&](double t){
            double theta=.33+1.15*t;
            double radius=m.width*sin(theta);
            return p+(dir*radius+frame.n*(m.height*cos(theta)))*r;
        };
        double progress=.5+.5*sin(m.phase-.26*k);
        if(k%2) progress=1.-progress;
        for(int i=0;i<10;++i)
            line(at(i*.10),at((i+1)*.10),.53,col,strength*(.15+.21*activation));
        auto q=at(progress);
        line(q,q,1.34,col,.65*strength);
        if(!(k%2)){
            V end=at(1.), probe=end+(dir+frame.n*.45)*(.145*r*activation);
            line(end,probe,.52,cyan,.29*strength);
            line(probe,probe,1.18,cyan,.52*strength);
        }
    }
    // A received volley splits and runs in both directions around the
    // scalloped lip. Follow the same material coordinates as the mesh.
    double elapsed=now-j.received;
    if(elapsed>0 && elapsed<1.86){
        auto front=[&](double t,int sign){
            double latitude=.71+.27*fade(.0,.85,t);
            double a=j.bearing+sign*(.24*fade(0.,.6,t)+1.86*fade(.42,1.85,t));
            double fold=sin(12.*a+tau*rand01(j.seed)+.31*sin(3.*a+m.phase));
            double outer=latitude*latitude*latitude;
            double lean=m.bendX*cos(a)+m.bendZ*sin(a);
            double radial=m.width*sin(1.695*latitude)*(1.+outer*(.034*fold+.012*cos(24.*a+tau*rand01(j.seed)))
                          +.032*latitude*sin(3.*a+tau*rand01(j.seed)-m.phase)-lean*latitude);
            double y=m.height*cos(1.695*latitude)+outer*(.067*fold+.021*cos(6.*a-m.phase)+.84*lean);
            return p+frame.place({radial*cos(a),y,radial*sin(a)})*r;
        };
        double light=sense*fade(0.,.24,elapsed)*(1.-fade(1.04,1.86,elapsed));
        for(int sign:{-1,1}){
            V a=front(elapsed,sign);
            line(a,a,1.93,amber,.73*light);
            for(int i=1;i<=18 && elapsed>.032*(i-1);++i){
                V b=front(std::max(0.,elapsed-.032*i),sign);
                line(a,b,.98,amber,light*(.62-.033*i));a=b;
            }
        }
    }
}

void Scene::showPool(const Pool& group,const Creature& host,V o,Basis axes,double scale,double alpha,bool aboard,const Palette& palette){
    if(alpha<.004) return;
    auto world=[&](V a){return o+axes.place(a)*scale;};
    auto point=[&](int i){
        const auto& j=group.fish[i];
        return world(j.old.interpolate(j.now,fraction).centre);
    };
    for(auto& j:group.fish) animal(j,o,axes,scale,alpha,group.tiny?3:0,palette);
    if(!nerves) return;
    double intensity=alpha*(aboard?1.:group.tiny?.55:.54);
    for(auto& d:group.drops){
        double age=now-d.born;
        double fadeOut=fade(.02,.66,age)*(1.-fade(.6,4.,age));
        V a=d.p+d.velocity*age;
        line(world(a),world(a-d.velocity*.31),.65,{.15,.8,.52},.14*fadeOut*intensity);
    }
    for(auto& l:group.links){
        double age=now-l.at;
        if(age<=0) continue;
        V p=point(l.a),q;
        if(l.b>=0) q=point(l.b);
        else {
            V d=group.fish[l.a].pos;
            double angle=std::atan2(d.z,d.x);
            auto m=host.old.interpolate(host.now,fraction);
            V radial{cos(angle)*m.width*.92,m.height*.36,sin(angle)*m.width*.92};
            q=world(group.tiny?radial:m.centre+m.basis.place(radial)*host.radius);
        }
        V arc=cross(q-p,axes.v)*.115;
        auto at=[&](double t){return mix(p,q,t)+arc*(4*t*(1.-t));};
        double u=std::min(1.,age/l.duration);
        double light=intensity*fade(0.,.18,age)*(1.-fade(.0,1.18,age-l.duration));
        for(int k=0;k<14;++k){
            double a=u*k/14.,b=u*(k+1)/14.;
            V col=l.b<0?mix(cyan,amber,b):cyan;
            line(at(a),at(b),.68,col,light*(.21+.36*b));
        }
        double glow=light*(1.-fade(.78,1.09,age/l.duration));
        line(at(u),at(u),2.24,l.b<0?mix(cyan,amber,u):cyan,glow*.95);
    }
}

void Scene::build(const World& w,const Input& input,int width,int height){
    for(auto& b:bells)b.clear();
    guides.clear();filaments.clear();
    view=w.camera();fraction=w.fraction();now=w.time();nerves=input.nerves;
    double depth=w.station();
    Motion player=w.player();
    focalPoint=player.centre;
    double aspect=double(width)/height;
    auto sea=waterAt(depth);
    camera={pack(view.right,aspect),pack(view.top,view.focal),pack(view.look,now),
            pack(view.eye,height),pack(sea.water,depth),pack(stream,input.lines?1:0),
            pack(sea.deep),pack(sea.bright),pack(sea.contrast)};
    for(auto& entry:w.layers){
        double f=factor(entry.first,depth);
        double relative=entry.first-depth;
        double alpha=fade(-1.42,-.54,relative)*(1.-fade(.96,1.86,relative));
        auto& h=entry.second;
        V o=origin(f);
        // Pigment belongs to the animal even while the surrounding water changes.
        animal(h.canopy,o,{},f,alpha,1,habitat(entry.first));
        showPool(h.group,h.canopy,o,{},f,alpha,false,habitat(entry.first+2));
        for(int k=0;k<2;++k){
            const auto& j=h.group.fish[k];
            auto m=j.old.interpolate(j.now,fraction);
            V centre=o+m.centre*f;
            showPool(h.inner[k],j,centre,m.basis,j.radius*f,alpha*visibility(centre,j.radius*f),false,habitat(entry.first+3));
        }
    }
    animal(w.pilot,{}, {},1.,view.avatar,2,pearl);
    showPool(w.nursery,w.pilot,player.centre,player.basis,w.pilot.radius,view.avatar,true,opal);

    if(input.lines){
        V glint=mix(sea.bright,sea.contrast,.38);
        // Banks of faint suspended fibres, swept by the same water as the
        // bells. A phase gradient carries small glints through the current.
        for(int j=0;j<14;++j){
            V last{};
            for(int k=0;k<=96;++k){
                double d=k*.37-9.;
                double a=d*.215+j*.091+(j>=7?pi:0)+now*.058+.14*sin(.63*d-.19*now+j*.075);
                V p=stream*d+(side*cos(a)+rise*sin(a))*(1.78+.065*(j%7)+.15*sin(d*.69-now*.23));
                p+=tide(p,now)*1.7;
                double g=.5+.5*cos(1.12*d-now*.56+j*.24);
                double strength=fade(-8.,0.,d)*(1.-fade(6.,25.,d));
                if(k){
                    line(last,p,1.+1.25*g,glint,strength*(.032+.23*g*g*g*g));
                    line(last,p,6.+5.*g,sea.bright,strength*.056*g*g);
                }
                last=p;
            }
        }
    }
}
} // namespace still
