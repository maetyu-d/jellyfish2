#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <vector>

namespace still {
using std::sin;
using std::cos;
using std::exp;
constexpr double pi=3.14159265358979323846, tau=2*pi;
constexpr double step=1./120.;
struct V {
    double x=0,y=0,z=0;
    V operator+(V b)const{return {x+b.x,y+b.y,z+b.z};}
    V operator-(V b)const{return {x-b.x,y-b.y,z-b.z};}
    V operator*(double k)const{return {x*k,y*k,z*k};}
    V operator/(double k)const{return *this*(1./k);}
    V& operator+=(V b){return *this=*this+b;}
};
inline double dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline V cross(V a,V b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline double norm(V a){return std::sqrt(dot(a,a));}
inline V unit(V v){return v/std::max(norm(v),1.e-10);}
inline V soft(V v){return v/std::sqrt(1+dot(v,v));}
template<class T> T mix(T a,T b,double t){return a+(b-a)*t;}
inline double fade(double a,double b,double t){
    double s=std::clamp((t-a)/(b-a),0.,1.);return s*s*(3-2*s);
}
inline double blend(double rate,double dt){return -std::expm1(-rate*dt);}
inline double rand01(uint32_t a){
    a^=a>>16;a*=0x7feb352du;a^=a>>15;a*=0x846ca68bu;a^=a>>16;
    return a/4294967296.;
}
constexpr V up{0,1,0},side{1,0,0},back{0,0,1};
const V stream=unit({0,.46,-1}), rise=cross(side,stream);
struct Basis {
    V u=side,n=up,v=back;
    V place(V p)const{return u*p.x+n*p.y+v*p.z;}
    V local(V p)const{return {dot(p,u),dot(p,n),dot(p,v)};}
};
inline Basis orient(V crown){V n=unit(crown),u=unit(cross(n,back));return {u,n,cross(u,n)};}
// Exact step of a critically damped spring for a held target.
template<class T> struct Spring {
    T p{},v{};
    void follow(T target,double w,double dt){
        double decay=exp(-w*dt);
        T diff=p-target, c=v+diff*w;
        p=target+(diff+c*dt)*decay;
        v=(v-c*(dt*w))*decay;
    }
};
struct Mode {
    double x=0,v=0;
    void advance(double goal,double w,double damping,double dt){
        v+=((goal-x)*w*w-2*damping*w*v)*dt;
        x+=v*dt;
    }
};
struct Beat {
    double phase=0,signal=0;
    Mode muscle,rim,dome;
    void tick(double rate,double dt);
    double breadth()const{return 1.-.186*rim.x+.032*(rim.x-dome.x);}
    double height()const{return .88+.084*dome.x+.036*rim.x;}
    double lift()const{return .115*(.53*rim.x+.47*dome.x);}
};
// One continuous underwater vector field for advection and drag.
V tide(V p,double t);
constexpr int chains=10, knots=15, residents=14, cells=7;
struct Thread {
    std::array<V,knots> p{},v{};
    void start(V root,V outward,double len);
    void stepInWater(V root,V down,V outward,V flow,V shear,double len,double dt);
};
struct Motion {
    V centre;
    Basis basis;
    double width=1,height=.88,bendX=0,bendZ=0;
    double phase=0,activity=0,reply=0;
    Motion interpolate(const Motion&,double)const;
};
struct Creature {
    uint32_t seed=0;
    V home, pos, attention, scent, inward;
    double inside=0;
    double radius=1,trait=.5,known=0,shy=0, natural=1, synchrony=0;
    Beat beat;
    Mode answer;
    Spring<V> intention, body, lean, wake;
    Motion old,now;
    std::array<Thread,chains> strands;
    std::array<std::array<V,knots>,chains> before;
    bool guided=false,ready=false;
    double received=-100, flashed=-100, bearing=0;
    void setup(uint32_t,V,double,double,bool);
    void pose(V base,V axis,V flow,V steering,double time,double dt);
};
struct Drop {V p,velocity;double born,radius; int owner;};
struct Pulse {
    int a,b;
    double at,duration;
    bool arrived=false;
};
struct Pool {
    std::vector<Creature> fish;
    std::vector<Drop> drops;
    std::vector<Pulse> links;
    double deposit=0, sense=0, nextCall=0, strength=0;
    V bias;
    int pending=-1,hops=0;
    uint32_t visited=0;
    double relay=0;
    bool tiny=false;
    void update(double t,double dt,Creature& host,V flow,Creature *guest=nullptr);
    void seedCells(uint32_t seed);
};
struct Layer {
    int index;
    Creature canopy;
    Pool group;
    std::array<Pool,2> inner;
    explicit Layer(int);
};
inline double viewElevation(double first){
    return std::atan2(stream.y+.38*(1.-first),-stream.z);
}
struct Input {
    double yaw=0,pitch=0,travel=1,fov=76;
    int x=0,y=0;
    bool pause=false,first=false,bank=false,lines=true,nerves=true;
    void tilt(double delta){
        double base=viewElevation(first);
        pitch=std::clamp(pitch+delta,-1.49-base,1.49-base);
    }
};
constexpr double horizon=30., baseDepth=.28;
inline double factor(double level,double depth){return exp(.68*(depth-level));}
inline V origin(double f){return stream*(horizon*(1.-f));}
struct View {V eye, right,top,look; double focal,avatar;};
struct World {
    std::map<int,Layer> layers;
    Creature pilot;
    Pool nursery;
    Spring<V> helm, tracking;
    Spring<double> yaw,pitch,first,roll,fov,speed;
    double clock=0, debt=0, depth=baseDepth,previousDepth=baseDepth;
    double lingering=0;
    World();
    void tick(const Input&);
    void advance(const Input&,double seconds);
    double fraction()const{return debt/step;}
    double station()const{return mix(previousDepth,depth,fraction());}
    double time()const{return clock-step+debt;}
    Motion player()const{return pilot.old.interpolate(pilot.now,fraction());}
    View camera()const;
};
} // namespace still
