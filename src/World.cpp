#include "World.hpp"

namespace pelagic {
Seed hash(Seed x) {
    x = (x ^ (x >> 16)) * 0x7feb352du;
    x = (x ^ (x >> 15)) * 0x846ca68bu;
    return x ^ (x >> 16);
}
double randomUnit(Seed x) { return hash(x) / 4294967296.0; }
Seed mainSeed(Level id) { return hash(static_cast<Seed>(id) + 0x37b11au); }
namespace {
// Sea.cpp's enclosing sky has unit width. Its five passage meshes have a
// resting rim radius of .83 times their model size (Sea.metal, bellWidth).
struct Habitat { double rim, swimmerScale; };
constexpr std::array<Habitat,6> habitats{{
    {3200,1}, {300,.73}, {119,.55}, {48,.50}, {20,.46}, {8,.46}
}};
constexpr double playerSize=2.65, branchMax=1./20;
int layerIndex(Level id) {
    constexpr Level count=habitats.size();
    return int((id%count+count)%count);
}
double passageRatio(Level id) {
    int i=layerIndex(id);
    // Continue through the Whirlpool using the last real passage interval.
    if (i==5) return habitats[5].rim/habitats[4].rim;
    return habitats[i+1].rim/habitats[i].rim;
}
double residentRatio(const Node& parent,unsigned slot) {
    double u=randomUnit(parent.seed ^ ((slot+1)*0x85ebca6bu));
    if (!parent.main) return mix(1./30,branchMax,u);
    if (parent.id==0) {
        // A few neighbours are large enough to be inhabited landmarks.
        // Stage them with real volume and stand-off distance in basin units.
        constexpr double hosts[]={.023,.018,.013};
        return slot>=1 && slot<=3 ? hosts[slot-1] : mix(.0020,.0055,u);
    }
    int layer=layerIndex(parent.id);
    const auto& home=habitats[layer];
    double size=(.84+1.45*u)*home.swimmerScale;
    if (layer==0) {
        // Skip the passage animal (index 3) in the basin's population.
        unsigned i=slot<=3 ? slot-1 : slot;
        constexpr double giants[]{4.14,4.75,8.65};
        if (i<3) size=giants[i];
        else if (i>=10 && (((i-10)/2)%3==2 || (i%5==0 && ((i-10)/2)%3==0)))
            size=.39+.44*u;
        else if (i<18) size=(i-4)%3==0 ? .44+.31*u : 1.16+.87*u;
        else size=.85+2.50*u*u;
    }
    return size*passageRestRim/home.rim;
}
}

double World::largestResidentRatio(const Node& parent) {
    if (!parent.main) return branchMax;
    if (parent.id==0) return residentRatio(parent,1);
    auto i=layerIndex(parent.id);
    const auto& home=habitats[i];
    return (i==0 ? 8.65 : 2.29*home.swimmerScale)*passageRestRim/home.rim;
}
const LayerPalette& layerPalette(Level id) {
    // maetyu-d/jellyfish, src/Sea.cpp: enclosingPalette, then innerPalettes.
    static constexpr std::array<LayerPalette,6> palettes{{
        {{.020,.003,.057}, {.274,.024,.630}, {.68,.24,1.00}, {.96,.17,.53}}, // Lantern Basin
        {{.046,.012,.002}, {.650,.245,.019}, {1.00,.69,.10}, {1.00,.29,.038}}, // Amber Garden
        {{.004,.008,.057}, {.033,.118,.770}, {.26,.52,1.00}, {.34,.21,1.00}}, // Cobalt Gloam
        {{.014,.043,.003}, {.196,.530,.024}, {.68,1.00,.17}, {.37,.84,.035}}, // Viridian Fold
        {{.051,.002,.018}, {.700,.027,.139}, {1.00,.21,.37}, {.91,.04,.33}}, // Carmine Deep
        {{.002,.033,.044}, {.026,.510,.610}, {.27,1.00,.95}, {.17,.67,1.00}}  // Whirlpool
    }};
    return palettes[layerIndex(id)];
}

LayerPalette paletteAtDepth(double depth) {
    Level layer=static_cast<Level>(std::floor(depth));
    const auto& a=layerPalette(layer);
    const auto& b=layerPalette(layer+1);
    double t=depth-layer;
    return {mix(a.deep,b.deep,t),mix(a.water,b.water,t),
            mix(a.bright,b.bright,t),mix(a.contrast,b.contrast,t)};
}

static Vec3 firstPosition(Seed seed) {
    double angle = randomUnit(seed ^ 0x8413u)*tau;
    double r = .12*std::sqrt(randomUnit(seed ^ 0x71e53u));
    return {r*std::cos(angle), r*std::sin(angle), .28+.12*randomUnit(seed ^ 0x36c21u)};
}
// The nested chambers rise through the water. Rotate their placement and
// their approach curves together so that each current still crosses its lip.
static Vec3 chamberVector(Vec3 local) {
    constexpr Vec3 axis{0,-.96,.28};
    return Vec3{local.x,0,0}+Vec3{0,.28,.96}*local.y+axis*local.z;
}
static Vec3 passagePosition(Level id) {
    // Leave headroom inside the parent's dome as the inner bells get wider.
    Vec3 offset=firstPosition(mainSeed(id))*(1-passageRatio(id));
    return id==0 ? offset : chamberVector(offset);
}

void World::centreOn(Level id) {
    if (id == origin_ && levels_[4].scale>0) return;
    origin_ = id;
    levels_[4] = {id, {}, 1, mainSeed(id), true};
    for (int i=5; i<37; ++i) {
        const Node& p = levels_[i-1];
        levels_[i] = {p.id+1, p.position+passagePosition(p.id)*p.scale,
                      p.scale*passageRatio(p.id), mainSeed(p.id+1), true};
    }
    for (int i=3; i>=0; --i) {
        const Node& c = levels_[i+1];
        Seed seed = mainSeed(c.id-1);
        double s = c.scale/passageRatio(c.id-1);
        levels_[i] = {c.id-1, c.position-passagePosition(c.id-1)*s, s, seed, true};
    }
    for (size_t i=0; i<levels_.size(); ++i) {
        const auto& node=levels_[i];
        double bearing=tau*randomUnit(node.seed ^ 0x630e0u);
        double lean=.18+.22*randomUnit(node.seed ^ 0xb9921u);
        Vec3 axis=unit(waterUp+Vec3{lean*.54*std::cos(bearing),0,.35+.12*std::sin(bearing)});
        // The amber animal presents its broad flank to the opening reach.
        // Its mouth and the Hermite current turn together under the skirt.
        if(node.id==1) axis=unit({-.15,-.98,.20});
        Vec3 centre=node.position+axis*(mouthHeight*node.scale);
        Vec3 flank=unit(cross({0,0,1},axis));
        // Skim one side of the opening. The near rim sweeps past the lens
        // while the opposite side and the chamber beyond stay in view.
        const auto& home=habitats[layerIndex(node.id)];
        double swimmerRadius=playerSize*home.swimmerScale*passageRestRim/home.rim;
        double offset=.28*mouthRadius*(1-.80*smooth(.04,.12,swimmerRadius));
        mouths_[i]={centre,axis,centre+flank*(offset*node.scale)};
    }
}

const Node& World::level(Level id) const { return levels_.at(id-origin_+4); }
const BellMouth& World::mouth(Level id) const { return mouths_.at(id-origin_+4); }

double World::waterLevel(Vec3 eye,Level swimmerLayer) const {
    // The chase camera can still be outside after the swimmer has crossed.
    for (Level i=swimmerLayer-1; i<=swimmerLayer+1; ++i) {
        const auto& gate=mouth(i);
        double distance=dot(eye-gate.centre,gate.axis)/level(i).scale;
        if (distance<.085) return double(i-1)+smooth(-.065,.085,distance);
    }
    return double(swimmerLayer+1);
}

Route World::routeAt(double depth) const {
    Level i = static_cast<Level>(std::floor(depth));
    double u = depth-i, u2 = u*u, u3 = u2*u;
    auto logStep = [](Level id) { return std::log(passageRatio(id)); };
    double prev = logStep(i-1), step = logStep(i), next = logStep(i+1);
    double a = 2*prev*step/(prev+step), b = 2*step*next/(step+next);
    // Hermite interpolation in log scale matches both scale and velocity at a join.
    double logScale = (u3-2*u2+u)*a + (-2*u3+3*u2)*step + (u3-u2)*b;
    double s = level(i).scale*std::exp(logScale);
    // Join the physical openings with a flowing curve. The same axial
    // velocity is used on either side of each lip, including across cycles.
    const auto& from=mouth(i);
    const auto& to=mouth(i+1);
    Vec3 chord=to.entry-from.entry;
    Vec3 leave=from.axis*(.61*level(i).scale), enter=to.axis*(.61*level(i+1).scale);
    Vec3 centre=from.entry+chord*(3*u2-2*u3)+leave*(u3-2*u2+u)+enter*(u3-u2);
    Vec3 velocity=chord*(6*u-6*u2)+leave*(3*u2-4*u+1)+enter*(3*u2-2*u);
    // Bow off centre in open water, then straighten to enter the next bell.
    double angle=wrap(double(i),8)*pi*.75+u*pi*.70;
    Vec3 outward{std::cos(angle),std::sin(angle),0}, across{-outward.y,outward.x,0};
    if(i!=0) {
        outward=chamberVector(outward);
        across=chamberVector(across);
    }
    if(i==1) {
        // Keep this bend on the inner side of the tilted amber skirt.
        // Both the offset and its derivative are in the mouth's frame.
        outward=outward-from.axis*dot(outward,from.axis)+from.axis*.35;
        across=across-from.axis*dot(across,from.axis);
    }
    double bow=1.60*level(i).scale*u2*(1-u)*(1-u);
    centre=centre+outward*bow;
    velocity=velocity+outward*(3.20*level(i).scale*u*(1-u)*(1-2*u))+across*(pi*.70*bow);
    if(i==0) {
        // Approach the first dome broadside, then let the current curl
        // under the skirt. Match the velocity at both ends and at the bend.
        const Node& amber=level(1);
        Vec3 bend=amber.position+Vec3{.04,.30,-.84}*amber.scale;
        Vec3 drift=unit(to.entry-bend)*(.49*level(i).scale);
        bool arriving=u<openingDepth;
        double begin=arriving?0.:openingDepth, span=arriving?openingDepth:1.-openingDepth;
        double t=(u-begin)/span, t2=t*t;
        Vec3 a=arriving?from.entry:bend, b=arriving?bend:to.entry;
        Vec3 m=arriving?leave:drift, n=arriving?drift:enter;
        centre=a+(b-a)*(t2*(3.-2.*t))+m*(span*t*(1.-t)*(1.-t))+n*(span*t2*(t-1.));
        velocity=(b-a)*(6.*t*(1.-t)/span)+m*(1.-4.*t+3.*t2)+n*(3.*t2-2.*t);
    }
    // Carry the lateral axis through a vertical climb without reversing it
    // when the tangent passes through the buoyancy direction.
    Vec3 t=unit(velocity), w=unit(Vec3{-1,0,0}+t*t.x);
    const auto& home=habitats[layerIndex(i)];
    const auto& dest=habitats[layerIndex(i+1)];
    double swimmerScale=mix(home.swimmerScale,dest.swimmerScale,u);
    if (layerIndex(i)==5) {
        // The next basin has a new unit length. Shrink continuously across
        // the seam so neither the swimmer nor its chase camera jumps.
        double nextUnit=passageRatio(i)*home.rim/dest.rim;
        swimmerScale=home.swimmerScale*std::pow(nextUnit*dest.swimmerScale/home.swimmerScale,smooth(0,1,u));
    }
    double swimmer=level(i).scale*passageRestRim/home.rim*playerSize*swimmerScale;
    return {centre, t, w, cross(t,w), s, swimmer};
}

double World::trailingDepth(double depth,double swimmerLengths) const {
    // Measure along the same current in local swimmer lengths. Following
    // its bends carries the chase eye through the same hole as the body.
    Route front=routeAt(depth);
    constexpr double step=1./48;
    double station=depth;
    while (station>depth-2) {
        Route back=routeAt(station-step);
        double span=2*length(front.centre-back.centre)/(front.swimmerSize+back.swimmerSize);
        if (span>=swimmerLengths) return station-step*swimmerLengths/span;
        swimmerLengths-=span;
        front=back;
        station-=step;
    }
    return station;
}

void World::stageResidents(const Node& host,int count,std::vector<Child>& layout) const {
    const int layer=layerIndex(host.id);
    bool full=false;
    auto place=[&](double station,double across,double above,unsigned shoal=0) {
        if(full || int(layout.size())>=count) return;
        Route route=routeAt(double(host.id)+station);
        // Measure lateral spacing in swimmer lengths. In the tightest bells
        // the whole group still has to fit under the dome.
        double span=std::min(route.swimmerSize,.030*host.scale);
        double ratio=residentRatio(host,unsigned(layout.size()));
        span=std::max(span,.38*ratio*host.scale);
        Vec3 lateral=(route.widthAxis*across+route.normal*above)*(span/host.scale);
        Vec3 centre=(route.centre-host.position)*(1./host.scale);
        for(double spread:{1.,1.25,1.55}) {
            Vec3 offset=centre+lateral*spread;
            bool crowded=std::any_of(layout.begin()+1,layout.end(),[&](const Child& other) {
                return length(offset-other.offset)<1.35*(ratio+other.ratio);
            });
            if(!crowded && std::hypot(offset.x,offset.y)+ratio<.68) {
                layout.push_back({offset,ratio,shoal});
                return;
            }
        }
        // Use the regular packing pass for the remaining swimmers when
        // their native bells are too large to share the planned banks.
        full=true;
    };
    if(host.id==0) {
        // Flank the approach to amber with two foreground habitats and an
        // upper, more distant bell. Leave a clear channel between the banks.
        place(openingDepth+.035,-5.2,3.2);
        place(openingDepth+.072,5.7,-1.1);
        place(openingDepth+.108,1.8,9.0);
        for(unsigned band=0;band<3;++band) {
            for(unsigned member=0;member<3;++member) for(unsigned bank=0;bank<2;++bank) {
                double side=bank?1.:-1.;
                double station=openingDepth+.055+.042*band+.009*member+.006*bank;
                place(station,side*(8.+2.5*member+1.5*band),
                      side*(2.+2.5*std::cos(member*2.4+band)),1+2*band+bank);
            }
        }
    } else if(layer==0) {
        // Large silhouettes at the first bend, individuals along the banks,
        // then paired shoals at increasing distances on the amber approach.
        place(.1802,-12.,3.9);
        place(.188,13.,.3);
        place(.202,-4.7,21.5);
        for(unsigned i=0;i<6;++i) {
            double side=i%2 ? -1.:1.;
            place(.196+.117*i,side*(4.3+3.*randomUnit(host.seed+i)),3.*std::sin(1.7*i+.8));
        }
        constexpr double laterStations[]={.464,.776};
        const double swimmerRatio=routeAt(double(host.id)+.18).swimmerSize/host.scale;
        const unsigned members=std::clamp((count-10)/6,1,4);
        for(unsigned band=0;band<3;++band) for(unsigned member=0;member<members;++member) {
            for(unsigned bank=0;bank<2;++bank) {
                double side=bank ? 1.:-1.;
                double jitter=randomUnit(host.seed^unsigned(layout.size()));
                double station,across,above;
                if(band==0) {
                    // Stage the opening fans in swimmer lengths. The smallest
                    // members patrol closer, between the larger silhouettes.
                    double lengths=residentRatio(host,unsigned(layout.size()))/swimmerRatio;
                    station=.178+lengths*(.013+.002*member);
                    across=side*(3.8+lengths*8.5+member*.55);
                    above=(bank?2.2:.3)+lengths*(bank?5.5:-1.4)+1.7*std::sin(member*2.3);
                } else {
                    station=laterStations[band-1]+(.008+.018*band)*bank+(.003+.002*band)*member+.001*jitter;
                    across=side*(5.8+1.4*member+2.1*band+2.4*jitter);
                    above=side*(1.8+band)+2.7*std::sin(member*2.2+band)+jitter;
                }
                place(station,across,above,1+2*band+bank);
            }
        }
        // Looser pairs link the denser shoals and lead up to the amber lip.
        for(double station:{.238,.35,.59,.90}) {
            place(station,-4.8,2.6);
            place(station+.012,6.4,-2.1);
        }
    } else if(layer==3) {
        // Two distinct gatherings in the green water, with open current
        // between them and individual swimmers spread through the wider bell.
        for(unsigned member=0;member<3;++member) for(unsigned bank=0;bank<2;++bank) {
            double side=bank ? 1.:-1.;
            place((bank?.67:.30)+.042*member,side*(3.6+1.3*member),
                  side*1.3+2.6*std::sin(member*2.4),bank+1);
        }
    } else {
        double bearing=randomUnit(host.seed)*tau;
        for(unsigned i=0;i<6;++i) {
            double angle=bearing+i*2.4;
            double spread=3.8+2.8*randomUnit(host.seed+i);
            place(.16+.118*i,spread*std::cos(angle),.68*spread*std::sin(angle));
        }
    }
}

const std::vector<Child>& World::layout(const Node& parent) {
    Seed seed=parent.seed;
    auto key=(std::uint64_t(seed)<<3) | (parent.main ? layerIndex(parent.id)+1 : (parent.openingColony ? 7 : 0));
    auto found = layouts_.find(key);
    if (found != layouts_.end()) return found->second;
    Child first=parent.main ? Child{passagePosition(parent.id),passageRatio(parent.id)}
                            : Child{firstPosition(seed),residentRatio(parent,0)};
    std::vector<Child> result{first};
    int count=10+hash(seed ^ 0x12d8a53u)%(parent.openingColony?9:41);
    result.reserve(count);
    Seed state = hash(seed ^ 0x639af73u);
    auto next = [&] { state += 0x9e3779b9u; return randomUnit(state); };
    // Reserve room for the magnified silhouettes inside the opening hosts.
    auto spacingRadius=[&](double native,size_t slot) {
        return parent.openingColony ? std::max(native,slot<3?.21:.065) : native;
    };
    std::array<Vec3,3> axes{};
    if(parent.main) axes=bellFrame(mouth(parent.id).axis,{1,0,0});
    auto placement=[&](Vec3 p) { return parent.main ? axes[0]*p.x+axes[1]*p.y+axes[2]*p.z : p; };
    auto fits = [&](Vec3 p, double q) {
        double z = (p.z+.24)/.91;
        if ((p.x*p.x+p.y*p.y)/(.69*.69)+z*z >= 1 || p.z < -.10 || p.z > .59) return false;
        p=placement(p);
        for (size_t i=0;i<result.size();++i) {
            const auto& other=result[i];
            Vec3 d = p-other.offset;
            double gap=1.16*(spacingRadius(q,result.size())+spacingRadius(other.ratio,i));
            if (dot(d,d) <= gap*gap) return false;
        }
        return true;
    };
    if(parent.main) stageResidents(parent,count,result);
    for (int j=static_cast<int>(result.size()); j<count; ++j) {
        double q = residentRatio(parent,j);
        bool placed = false;
        auto place = [&](Vec3 p) {
            if (fits(p,q)) { result.push_back({placement(p),q}); placed = true; }
        };
        for (int attempt=0; attempt<3000 && !placed; ++attempt)
            place({(next()-.5)*1.38,(next()-.5)*1.38,-.10+.69*next()});
        for (double z=-.08; !placed && z<=.57; z+=.065)
            for (double y=-.66; !placed && y<=.66; y+=.065)
                for (double x=-.66; !placed && x<=.66; x+=.065) place({x,y,z});
        // The smallest chambers can fill before the whole shoal fits. Keep
        // each resident at its native size and leave room around the passage.
        if (!placed) break;
    }
    if (layouts_.size() >= 2048) {
        layouts_.erase(insertionOrder_.front());
        insertionOrder_.pop_front();
    }
    insertionOrder_.push_back(key);
    return layouts_.emplace(key,std::move(result)).first->second;
}

Node World::child(const Node& p, const Child& local, unsigned index) {
    bool main = p.main && index == 0;
    Seed seed = main ? mainSeed(p.id+1) : hash(p.seed ^ ((index+1)*0x9e3779b9u));
    Node child{p.id+1, p.position+local.offset*p.scale, p.scale*local.ratio, seed, main};
    child.openingColony=p.openingColony || (p.main && p.id==0 && !main);
    return child;
}
} // namespace pelagic
