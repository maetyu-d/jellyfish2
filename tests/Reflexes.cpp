#include "Ecology.hpp"
#include "Game.hpp"
#include <cstdio>
#include <cstring>
#include <memory>
#include <cstdlib>

using namespace pelagic;

static void check(bool condition,const char* message) {
    if(!condition) {
        std::fprintf(stderr,"%s\n",message);
        std::exit(1);
    }
}

int main() {
    // Graphics switches must also work while paused without resetting the tide.
    {
        auto game=std::make_unique<Game>();
        game->reset();
        check(!game->controls.vivid && game->controls.analogue,"Default to Natural with feedback");
        game->controls.paused=true;
        unsigned epoch=0;
        for(bool tape:{true,false}) for(bool vivid:{false,true,false}) {
            game->controls.vivid=vivid;
            game->controls.analogue=tape;
            game->render(1280,720,.05,[&](const Frame& frame) {
                if(!epoch) epoch=frame.feedbackEpoch;
                check(frame.vivid==vivid && frame.analogue==tape,"Independent graphics toggles");
                check(frame.waterTime==0 && frame.feedbackEpoch==epoch,"Keep the paused scene intact");
            });
        }
    }
    // A skipped draw must still advance the colony and its elastic history.
    auto simulate=[](bool skip) {
        auto game=std::make_unique<Game>();
        game->reset();
        game->controls.fixedDetail=true;
        game->controls.right=true;
        for(int i=0;i<12;++i) {
            if(skip && i%3!=2) game->render(1920,1080,1./15,{});
            else game->render(1920,1080,1./15,[](const Frame&){});
        }
        std::vector<SwimPose> result;
        game->render(1920,1080,1./15,[&](const Frame& f){result=f.poses;});
        return result;
    };
    auto reference=simulate(false), batched=simulate(true);
    check(!reference.empty() && reference.size()==batched.size() &&
          !std::memcmp(reference.data(),batched.data(),reference.size()*sizeof(SwimPose)),
          "Skipping intermediate draw lists changed the visible membrane poses");

    check(tideAt(60).migration==1 && tideAt(60).chorus==1 &&
          tideAt(210).storm==1 && tideAt(285).shadow==1 && tideAt(390).sleep==1,
          "Each stage of the tide should reach full strength");
    check(tideAt(540).chorus==0 && tideAt(540).migration==0,"Quiet cycle seam");
    Vec3 along{0,0,1}, right{1,0,0};
    auto left=diversion({-.4,0,0},along,1,right*(-1));
    check(left.x<0 && length(left+diversion({.4,0,0},along,1,right))<1.e-8 &&
          length(diversion({.4,0,3},along,1,right))==0,"Split flow must reunite");
    // Simulate full reach, a sudden loss of clearance, and a release
    // during a reversal. Include one delayed frame on each return.
    for(int fps:{24,30,60,120}) {
        PathOffset path;
        for(Vec3 target:{Vec3{4,0,0},Vec3{},Vec3{-2,2,0},Vec3{}}) {
            int frames=target.y>0 ? fps/2 : fps*5;
            for(int i=0;i<frames;++i) {
                auto before=path;
                double dt=i==3?.075:1./fps;
                path.follow(target,dt);
                check(length(path.position-before.position)<=1.651*dt,"Path return jumped");
                check(length(path.velocity-before.velocity)<=4.001*dt,"Abrupt velocity change");
            }
            if(length(target)==0)
                check(length(path.position)+length(path.velocity)<.001,"Return did not settle");
        }
    }
    for(int fps:{30,60,120}) {
        NervousSystem pool;
        Node swimmer{1,{},.05,17,false};
        Vec3 previous{};
        for(int i=1;i<=fps;++i) {
            pool.begin(double(i)/fps);
            auto& mind=pool.bind(swimmer);
            mind.resident=true;
            if(i==1) mind.velocity={3,0,0};
            pool.finish();
            check(length(mind.displacement-previous)<=.150001/fps,
                  "A sudden impulse should not launch a resident across the colony");
            previous=mind.displacement;
        }
        check(previous.x>.01,"A resident should still glide after an impulse");
    }
    // Opposing samples must turn the antenna through the intervening
    // angles even at low frame rates. A paused frame must hold its pose.
    NervousSystem sensors;
    Node probe{1,{},.1,27,false};
    for(int i=1;i<=60;++i) {
        sensors.begin(.05*i);
        auto& n=sensors.bind(probe);
        n.attentionTarget={i<=30?1.:-1.,0,0};
        if(i==31) n.received=1.;
        sensors.finish();
        if(i==31) {
            check(n.attention.x>.90 && n.antennaResponse>0 && n.antennaResponse<.03,
                  "An abrupt reversal and pulse must ease into the sensor arms");
            auto held=n.attention;
            sensors.begin(.05*i);
            sensors.bind(probe);
            sensors.finish();
            check(length(held-n.attention)==0,"Pausing must hold the antenna pose");
        }
    }
    check(probe.nerve->attention.x<-.9,"The sensor must settle on the new direction");

    NervousSystem nerves;
    Node host{0,{},1.,11,true};
    host.swimAxes=bellFrame(waterUp,{1,0,0});
    Node shoal[]={{1,{.10,0,0},.05,21,false},
                  {1,{.25,0,0},.05,22,false},
                  {1,{.10,-.35,0},.05,23,false}};
    for(auto& node:shoal) node.stroke=-1.2;
    auto advance=[&](int tick) {
        double time=tick*.05;
        nerves.begin(time);
        nerves.bind(host).lastColony=time;
        for(auto& node:shoal) nerves.bind(node);
        nerves.sense(&host,shoal,3,waterUp,{0,0,.35},0.);
        nerves.sense(nullptr,&host,1,waterUp,{},0.);
        nerves.finish();
    };

    advance(1);
    const Nerve& neighbour=*shoal[1].nerve;
    check(length(neighbour.intent)>.01 && length(neighbour.motor)<.1*length(neighbour.intent),
          "The motor should lag behind sensory input");
    check(nerves.waves().empty(),"Initialising a swimmer should not cause a discharge");
    shoal[0].stroke=-.24;
    advance(2);
    check(nerves.waves().size()==2,"One contraction should send two local pulses");
    const auto first=nerves.waves().front();
    check(first.host==host.nerve && first.target==&neighbour,"The closer swimmer should carry the first pulse");
    int tick=3;
    while(tick*.05<first.start+first.duration) {
        advance(tick++);
        check(neighbour.received==0,"A pulse arrived before its flight time");
    }
    const double baseline=neighbour.excitation;
    advance(tick++);
    check(neighbour.received>0 && neighbour.excitation>baseline,"A pulse should excite the closer neighbour");
    check(neighbour.pulseLoad>0 && neighbour.disturbance>0 &&
          neighbour.disturbance<.02*neighbour.pulseLoad,
          "The membrane must ease into a new pulse without a one-frame squeeze");
    check(shoal[2].nerve->received==0,"The farther neighbour should still be waiting");
    check(neighbour.relayAt>first.start+first.duration,"Relays should have a conduction delay");
    check(host.nerve->innerActivity>0 && host.nerve->motor.x>0,"An active colony should bias its host's turn");

    bool relayed=false;
    double due=0,answered=0;
    // Allow the original pulse, three relays, and their conduction delays.
    constexpr int endTick=120;
    for(;tick<=endTick;++tick) {
        advance(tick);
        for(const auto& wave:nerves.waves()) {
            check(wave.hops<=3,"Relays exceeded their hop limit");
            if(wave.host!=host.nerve) continue;
            if(wave.source==&neighbour && wave.hops==1 && wave.target==shoal[2].nerve) relayed=true;
            if(wave.target==host.nerve) {
                check(relayed && wave.source==shoal[2].nerve,"Only the last receiver should signal the membrane");
                due=wave.start+wave.duration;
            }
        }
        if(host.nerve->answerAt>=0) {
            check(due>0 && host.nerve->answerAt>=due && host.nerve->answerAt<due+.051,
                  "The host should react when the return pulse lands");
            if(answered==0) answered=host.nerve->answerAt;
            check(host.nerve->answerAt==answered,"A fading trail must not trigger a second reaction");
        }
    }
    check(relayed && answered>0 && nerves.waves().empty(),"A single contraction should relay, reach the host and settle");
    check(neighbour.contacts[0].familiarity>.25 && neighbour.habituation>0,
          "Repeated contact should form a memory");
    double known=neighbour.contacts[0].familiarity;
    advance(endTick);
    check(neighbour.contacts[0].familiarity==known,"A paused clock must freeze learning");

    NervousSystem water;
    Node basin{0,{},1.,41,false};
    basin.swimAxes=bellFrame(waterUp,{1,0,0});
    Node pair[]={{1,{},.05,42,false},{1,{.12,0,0},.05,43,false}};
    auto swim=[&](int i,unsigned count) {
        water.begin(i*.05);
        water.bind(basin);
        for(unsigned k=0;k<count;++k) {
            auto& n=water.bind(pair[k]);
            n.naturalRate=1.7;
            pair[k].stroke=i*.05*1.7+n.phaseShift+(k?1.:0.);
        }
        water.sense(&basin,pair,count,waterUp,{},0.);
        water.finish();
    };
    for(int i=1;i<=160;++i) swim(i,2);
    check(pair[0].nerve->compression.x>0 && pair[1].nerve->compression.x<0,
          "Contact should compress opposing sides of both bells");
    double lag=pair[0].stroke-pair[1].stroke;
    check(lag>.05 && lag<.75,"Neighbours should settle into a staggered beat");
    for(int i=161;i<=170;++i) swim(i,1);
    check(pair[0].nerve->scentPull.x>0,"The departed neighbour should leave a detectable trail");
    for(int i=171;i<=270;++i) swim(i,1);
    check(length(pair[0].nerve->scentPull)==0,"Old scent must disperse and self scent must be ignored");
    for(int i=271;i<=7800;++i) swim(i,2);
    check(pair[0].nerve->tempo<.23,"Dormant colony should breathe slowly");
    for(int i=7801;i<=10800;++i) swim(i,2);
    check(pair[0].nerve->tempo>.5,"Colony should wake after the front passes");
}
