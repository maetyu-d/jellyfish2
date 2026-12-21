// JellyOptics.h is prepended by the native renderer and is also used by the CPU renderer.
using namespace metal;

struct PulseLight { float4 centreRadius, radiance; };
struct View {
    float4 lens; // projection x/y, logical width/height
    float4 fog, centre, edge;
    uint4 tiles; // sky grid dimensions, number of traces behind the player
    float4 sun,up; // sun.w carries the simulation clock.
    uint4 counts; // casters, pulses, visibility pass, vivid look
    float4 casters[8], emission[8];
    PulseLight pulses[8];
    float4 giants[2];
};
struct Animal {
    float4 originScale, axes[3], body, bright, accent;
    float4 state; // opacity, lobe count, wave phase
    float4 flex;
    optics::Section sections[optics::sectionCount];
    float4 response,organ,core;
};
struct Surface {
    float4 position [[position]];
    float3 eyePosition,normal;
    float2 uv;
    uint animal [[flat]];
    uint tissue [[flat]];
    half4 lighting;
    half2 bend;
};
vertex Surface medusaVertex(uint i [[vertex_id]],uint instance [[instance_id]],
                            const device uint* visible [[buffer(3)]],
                            const device optics::Vertex* vertices [[buffer(0)]],
                            const device Animal* animals [[buffer(1)]],constant View& view [[buffer(2)]]) {
    uint id=view.counts.z?visible[instance]:instance;
    optics::Vertex v=vertices[i];
    const device Animal& a=animals[id];
    float section=optics::sectionIndex(v);
    int k=min(int(section),optics::sectionCount-2);
    auto skin=optics::skin(v,a.sections[k],a.sections[k+1],section-k,a.flex,a.organ,a.core);
    float3x3 axes(a.axes[0].xyz,a.axes[1].xyz,a.axes[2].xyz);
    float3 p=a.originScale.xyz+axes*skin.p*a.originScale.w;
    if (uint(v.position.w)==5u) {
        float pixelSize=max(p.z,0.f)/(a.originScale.w*.5f*view.lens.y*view.lens.w);
        p+=axes*skin.n*(a.originScale.w*optics::filamentExpansion(pixelSize,v.coord.y));
    }
    // Broad light fields vary slowly across the membrane. Interpolate them
    // across triangles instead of tracing every overlapping fragment.
    float2 displacement=0.;
    float mass=0.;
    float3 illumination=0.;
    if(uint(v.position.w)==0u && p.z>0.) {
        float3 ray=normalize(p);
        float3 n=optics::direction(axes*skin.n);
        float incidence=-dot(n,ray);
        float radius=a.originScale.w;
        float3 offset=(p-a.originScale.xyz)/radius;
        // Integrate folded layers along the chord in the moving body frame.
        float3x3 local=transpose(axes);
        float chord=2.*abs(dot(offset,ray));
        float3 path;
        // March front to back on both faces. Optical lengths are in bell radii.
        float3 start=skin.p+min(0.,-2.*dot(offset,ray))*(local*ray);
        path=local*ray*chord;
        float3 sunLocal=local*view.sun.xyz;
        float stepSize=min(chord,2.)/6.;
        float transmission=1., radiance=0.;
        float phase=view.sun.w*.23+a.state.w;
        for(int j=0;j<6;++j) {
            float3 q=start+path*((j+.5)/6.);
            float fold=sin(4.*q.x+phase)+cos(5.*q.y-phase*.7)+sin(4.*q.z+q.y*2.+phase*.37);
            float radial=saturate(1.-dot(q,q));
            float layer=exp(-3.*fold*fold)*radial;
            mass+=layer;
            float forward=dot(q,sunLocal);
            float sunPath=max(0.,sqrt(radial+forward*forward)-forward);
            float pass=exp(-stepSize*(.24*radial+2.35*layer));
            radiance+=transmission*(1.-pass)*exp(-1.24*sunPath);
            transmission*=pass;
        }
        mass*=min(chord,2.)/6.;
        // Project the exit point of the refracted chord. Weight both faces
        // smoothly so grazing folds cannot cause a discontinuous change.
        float3 inside=refract(ray,incidence<0.?-n:n,1./(1.018+.047*mass+.013*min(chord,2.)));
        float3 exitPoint=p+inside*(radius*chord);
        float2 delta=(exitPoint.xy-ray.xy*exitPoint.z/max(.01,ray.z))/max(view.fog.w,exitPoint.z);
        displacement=clamp(delta*view.lens.xy*float2(.5,-.5),-.035,.035)
                     *abs(incidence)*(incidence>0.?1.:-.32);
        // Follow the sunward ray through neighbouring soft silhouettes.
        float shade=0.,focus=0.;
        for(uint j=0;j<view.counts.x;++j) {
            float4 c=view.casters[j];
            float3 d=(c.xyz-p)/c.w;
            float z=dot(d,view.sun.xyz);
            if(z<=0. || z>10. || all(c.xyz==a.originScale.xyz)) continue;
            float3 lateral=d-z*view.sun.xyz;
            // Beyond two radii both the shadow and the focused ring
            // are below the precision of the accumulated half colour.
            if(dot(lateral,lateral)>4.) continue;
            float r=length(lateral);
            float fade=smoothstep(0.,.65,z)*(1.-smoothstep(2.,10.,z));
            shade+=fade*(1.-smoothstep(.28,1.3,r));
            float ring=r-.63+.18*sin(5.*dot(lateral,view.up.xyz)+.27*view.sun.w+z);
            focus+=fade*exp(-36.*ring*ring);
        }
        illumination=-.26*saturate(shade);
        illumination+=(1.-.75*saturate(shade))*radiance*(.72*a.bright.rgb+.35*a.accent.rgb)
                      -a.body.rgb*.19*(1.-transmission);
        illumination+=float3(.25,.61,.65)*saturate(focus)*(.55+mass);
        float3 glow=0.;
        for(uint j=0;j<view.counts.y;++j) {
            PulseLight pulse=view.pulses[j];
            float3 d=(pulse.centreRadius.xyz-p)/pulse.centreRadius.w;
            if(dot(d,d)>25.) continue;
            glow+=pulse.radiance.rgb*pulse.radiance.w*exp(-dot(d,d));
        }
        illumination+=(.78+mass)*glow/(1.+glow);

    }
    return {float4(p.xy*view.lens.xy,view.fog.w,p.z),p,axes*skin.n,v.coord.xy,id,uint(v.position.w),
            half4(half3(illumination),half(mass)),half2(displacement)};
}

// Weighted colour and optical depth accumulate independently. Both near and
// far membranes contribute, including when the camera is inside a bell.
// Track the player's optical depth separately so the colony's own
// translucent tissue doesn't obscure the circuitry on its surface.
struct Scatter { half4 light [[color(0)]]; half4 density [[color(1)]]; half4 skin [[color(2)]]; };
Scatter scatter(float3 colour,float alpha,float z) {
    alpha=clamp(alpha,0.f,.996f);
    float weight=alpha*(.35f+.65f*alpha)*clamp(1.f/(.24f+.14f*z*z),.075f,4.f);
    return {half4(float4(colour*weight,weight)),half4(-log(1.f-alpha),0,0,0),half4(0)};
}
// Material coordinates keep the channels attached even as the host folds.
// A second network on the submerged layer moves behind the outer one.
inline float threadProfile(float distance, float width, float footprint) {
    float w=width+footprint;
    float q=distance/w;
    return exp(-q*q)*(width/w);
}
inline float4 hostLace(float2 uv,float2 pixel,float clock,float seed,float4 reply,bool inner) {
    float a=uv.x, t=uv.y;
    if(t<=.06 || t>=2.) return 0.;
    float drift=.16*clock;
    float warp=.22*sin(3.*a+5.*t+seed)+.11*cos(5.*a-6.*t-drift);
    float lane=6.*a+2.1*t+seed+warp+1.55*sin(3.3*t+2.*a+seed);
    float span=6.*pixel.x+5.*pixel.y;
    float coverage=smoothstep(.06,.38,t)*(1.-smoothstep(1.8,2.,t));
    float trunk=abs(sin(lane));
    float split=.44+.28*sin(7.*t+warp+seed);
    float main=threadProfile(trunk,.046,span);
    float fork=threadProfile(trunk-split,.028,span)*smoothstep(.20,.60,t);
    float capillary=threadProfile(trunk-split-.145*sin(13.*t+2.*a),.014,span);
    float network=main+.62*fork+.36*capillary;
    float halo=threadProfile(trunk,.19,span)+.41*threadProfile(trunk-split,.12,span);
    float pearls=threadProfile(trunk,.105,span)*threadProfile(sin(18.*t+warp+seed),.19,18.*pixel.y);
    // A reply spreads from the actual contact on the material, then fades.
    float wave=0.;
    if(reply.x>0. && reply.x<1.85) {
        float arc=2.*sin(.5*(a-reply.y));
        float distance=length(float2(arc,1.45*(t-.67)));
        wave=threadProfile(distance-reply.x*1.18,.21,span)*smoothstep(0.,.22,reply.x)
              *(1.-smoothstep(1.05,1.85,reply.x));
    }
    float tide=.5+.5*cos(10.*t+warp-1.4*clock);
    float glow=network*(.40+.29*tide+.65*wave)+pearls*(.41+.3*tide)
              +halo*(.07+.09*tide+.34*wave);
    float3 tint=mix(float3(.84,.46,.19),float3(1.,.79,.48),saturate(.21+.72*wave+.22*reply.z));
    return float4(tint,coverage*glow*(inner?.61:1.));
}

// Ordinary residents never use the enclosing membrane or player lighting.
template<bool ordinaryResident,int material,bool passage=false,class AnimalPointer>
inline Scatter lightMedusa(Surface in,AnimalPointer animal,constant View& view,texture2d<float,access::read> wall,
                           texture2d<half,access::read> weights,texture2d<uint,access::read> owners) {
    uint tissue=material<0?in.tissue:uint(material);
    uint2 pixel=uint2(in.position.xy);
    float2 footprint=fwidth(in.uv);
    float range=length(in.eyePosition);
    float localRange=range/animal->originScale.w;
    float clipRange=range/view.fog.w;
    // Both fades below are exactly zero this close to the lens. A nearby
    // membrane can cover the screen several times within that dead zone.
    if(localRange<=.09f || clipRange<=1.08f) { discard_fragment(); return {}; }
    float interior=ordinaryResident?0.f:animal->bright.w;
    float4 depths=wall.read(pixel);
    float transmission=1.f;
    // resolveSky stores hits nearest first. In front of the first fade
    // interval even the most opaque wall contributes zero attenuation.
    if(depths.x>0.f && range>.988f*depths.x) {
        float4 coverage=float4(weights.read(pixel));
        transmission=interior>0.f && tissue!=6u
            ? optics::membraneTransmission(range,depths,coverage,uchar4(owners.read(pixel)),uint(animal->accent.w),interior)
            : optics::skyTransmission(range,depths,coverage);
    }
    half visibility=half(animal->state.x*transmission);
    if(visibility<=0.h) { discard_fragment(); return {}; }
    bool foreground=!passage && !ordinaryResident && animal->axes[0].w>0.f;
    float4 gel=optics::shade(in.normal,-in.eyePosition,view.sun.xyz,float4(in.uv,0,0),tissue,animal->state.y,animal->state.z,
                             animal->body.rgb,animal->bright.rgb,animal->accent.rgb,animal->state.w,animal->body.w,interior,foreground,footprint,passage);
    gel.rgb*=optics::surfaceRelief(in.uv.xy,footprint,tissue,animal->state.y,animal->state.w);
    // Broad reflections from the surface and narrow caustics on the folds.
    // Use the reflected world direction so light slides across a moving skin.
    if(tissue==0u) {
        float3 n=optics::direction(in.normal);
        float3 ray=in.eyePosition/range;
        float3 reflection=reflect(ray,n);
        float up=dot(reflection,view.up.xyz);
        float side=dot(reflection,normalize(cross(view.up.xyz,view.sun.xyz)));
        float wave=up-.54+.12*sin(side*6.+view.sun.w*.17);
        float roughness=.09+min(.3,footprint.x+footprint.y);
        float band=exp(-wave*wave/(roughness*roughness))*.09/roughness;
        float grazing=1.-abs(dot(n,ray));
        float fresnel=grazing*grazing;
        float3 pearl=mix(float3(.38,.87,.96),float3(1.,.72,.48),.5+.5*sin(7.*up+side*4.));
        // The film changes hue across a fold, with its finest colours
        // suppressed as the surface approaches subpixel size.
        float film=9.*grazing+1.6*sin(3.*in.uv.x+5.*in.uv.y+animal->state.w);
        float3 spectrum=.5+.5*cos(film+float3(0.,2.094,4.189));
        float resolve=1.-smoothstep(.025,.19,footprint.x+footprint.y);
        pearl=mix(pearl,.40+.57*spectrum,.54*resolve);
        gel.rgb*=.78+.21*saturate(up+.5);
        gel.rgb+=pearl*(.27*band+.29*fresnel+.105*smoothstep(.4,.95,up));
        // Roll bright folds gently into the shoulder, preserving their hue.
        float peak=max(gel.r,max(gel.g,gel.b));
        gel.rgb/=1.+.68*max(0.f,peak-.91f);
        gel.a=saturate(gel.a*.79+.15*band+.17*fresnel);
    }
    if(!passage && tissue==6u && in.uv.y>=6.) {
        // Only the filaments respond to the local neural state.
        float excite=saturate(.58*animal->axes[1].w+.42*animal->axes[2].w);
        gel.rgb=mix(gel.rgb,float3(.97,.57,.18),.72*excite);
        gel.a*=.83+.37*excite;
    } else if(!passage && tissue==6u && in.uv.y>=4.) {
        // A soft crescent along each inclusion, on the side facing the light.
        float3 n=optics::direction(in.normal);
        float rim=1.-abs(dot(n,in.eyePosition/range));
        float crescent=smoothstep(-.22,.82,dot(n,view.sun.xyz))*rim;
        gel.rgb=mix(gel.rgb,float3(.36,.91,.86),.38*crescent);
        float nucleus=1.-smoothstep(.05,.24,rim);
        float ring=exp(-110.*(rim-.24)*(rim-.24));
        gel.rgb=mix(gel.rgb,float3(.17,.72,.73),.78*nucleus);
        gel.a+=.16*crescent+.29*nucleus+.14*ring;
    }
    if((passage || animal->response.w>.5) && (tissue==0u || (tissue==6u && in.uv.y<1.5))) {
        bool submerged=tissue==6u;
        float2 address=in.uv.xy;
        if(submerged) address.y*=2.;
        float4 lace=hostLace(address,footprint*float2(1.,submerged?2.:1.),view.sun.w,animal->state.w+(submerged?1.3:0.),
                             animal->response,submerged);
        float facing=abs(dot(optics::direction(in.normal),in.eyePosition/range));
        float strength=saturate(lace.a*(.5+.5*facing));
        gel.rgb=mix(gel.rgb,lace.rgb,.58*strength)+animal->bright.rgb*(.35*strength);
        gel.a=saturate(gel.a+.29*strength);
    }
    float2 displacement=float2(in.bend);
    if(tissue==0u) {
        float mass=float(in.lighting.w);
        gel.rgb+=float3(in.lighting.rgb)+mass*(animal->bright.rgb*.60-gel.rgb*float3(.34,.72,.46));
        // Dense folds absorb amber light, leaving thin edges pearlescent.
        float fold=smoothstep(.045,.46,mass);
        gel.rgb=mix(gel.rgb,gel.rgb*float3(.59,.76,.88)+float3(.025,.055,.075),fold);
        // Transparent film at thin edges, milkier scattering in the folds.
        float protein=animal->response.z*.15+.85*(.5+.5*sin(animal->state.w*2.7));
        gel.a*=.61+.24*protein+.17*fold;
        gel.a+=saturate(1.-gel.a)*fold*(.21+.11*protein);
        gel.rgb=mix(gel.rgb,mix(animal->bright.rgb,float3(.94,.79,.74),.68),fold*.21);
        // Material-space cells come into focus only when individually
        // resolvable. The lattice vanishes smoothly at the seam and poles.
        float detail=(1.-smoothstep(.004,.016,max(footprint.x,footprint.y)))
                    *(1.-smoothstep(2.6,6.,localRange));
        if(detail>.001 && in.uv.y>.01 && in.uv.y<1.99) {
            float2 uv=in.uv;
            float2 grid=uv*float2(16.552114,48.);
            grid+=.49*sin(uv.yx*float2(18.,12.)+animal->state.w)+.18*cos(uv*float2(8.,11.));
            grid.x+=.5*float(int(floor(grid.y))%2);
            float2 cell=floor(grid);
            cell.x=cell.x<0.?cell.x+104.:(cell.x>=104.?cell.x-104.:cell.x);
            float seed=fract(sin(dot(cell,float2(13.17,49.42)))*1731.);
            float2 p=fract(grid)-.5;
            float border=1.-smoothstep(.36,.50,max(abs(p.x),abs(p.y)));
            if(seed>.20 && border>0.) {
                p-=.115*float2(sin(53.*seed),cos(24.*seed));
                float rim=length(p*float2(1.,1.25-.4*seed))-.14-.16*seed;
                float membrane=exp(-570.*rim*rim);
                float2 grain=p-.14*float2(sin(seed*27.+view.sun.w*.25),cos(seed*15.+view.sun.w*.18));
                float nucleus=exp(-170.*dot(grain,grain));
                float lane=p.y-.15*sin(4.*p.x+seed);
                float branch=lane-.54*max(0.,p.x+.18);
                float filaments=exp(-180.*lane*lane)+.65*exp(-280.*branch*branch);
                float activity=detail*border*smoothstep(.20,.88,seed)*smoothstep(.01,.21,uv.y)*(1.-smoothstep(1.79,1.99,uv.y));
                gel.rgb+=animal->bright.rgb*activity*(.065*membrane+.25*nucleus+.058*filaments);
                gel.a+=activity*(.032*membrane+.12*nucleus);
            }
        }
    }
    float fogRange=mix(range,localRange,interior);
    float fog=1.f/(1.f+.085f*fogRange*fogRange);
    // Inside a giant, let tissue dissolve over a fraction of its own
    // diameter instead of clipping an enormous surface against the lens.
    float nearTissue=smoothstep(.09f,.55f,localRange);
    float alpha=gel.a*nearTissue*smoothstep(1.08f,8.f,clipRange)*(.20f+.80f*fog);
    // Longer optical paths extinguish red first. Keep the swimmer and
    // its microscopic residents bright even in a dark inter-colony reach.
    float distance=max(0.,fogRange-7.*view.fog.w);
    float3 absorption=view.counts.w?float3(.47,.23,.135):float3(.62,.25,.15);
    float3 transmissionRGB=exp(-absorption*distance);
    float quiet=view.centre.w*smoothstep(10.,65.,clipRange);
    float3 deep=mix(view.fog.rgb,float3(.009,.038,.063),.72);
    float3 lit=mix(deep,gel.rgb,transmissionRGB)*(.98-.76*quiet);
    auto result=scatter(mix(deep,lit,fog),alpha,range);
    result.light*=visibility*half(clamp(14.f*view.fog.w/max(range,view.fog.w),.035f,1.f));
    result.density*=visibility;
    result.density.zw=half2(displacement*saturate(alpha*3.)*float(visibility));
    if(foreground) {
        result.density.y=result.density.x;
        // The player's outer membrane is resolved after the world. Optical
        // depth is additive, even where multiple folds overlap.
        if(tissue==0u) {
            result.skin=half4(half3(gel.rgb)*result.density.x,result.density.x);
            result.light=half4(0);
        }
    }
    return result;
}
[[early_fragment_tests]]
fragment Scatter medusaFragment(Surface in [[stage_in]],const device Animal* animals [[buffer(1)]],
                                constant View& view [[buffer(2)]],texture2d<float,access::read> wall [[texture(0)]],
                                texture2d<half,access::read> weights [[texture(1)]],
                                texture2d<uint,access::read> owners [[texture(2)]]) {
    return lightMedusa<false,-1>(in,animals+in.animal,view,wall,weights,owners);
}
[[early_fragment_tests]]
fragment Scatter nearbyMedusaFragment(Surface in [[stage_in]],constant Animal& a [[buffer(1)]],
                                constant View& view [[buffer(2)]],texture2d<float,access::read> wall [[texture(0)]],
                                texture2d<half,access::read> weights [[texture(1)]],
                                texture2d<uint,access::read> owners [[texture(2)]]) {
    return lightMedusa<false,0>(in,&a,view,wall,weights,owners);
}

[[early_fragment_tests]]
fragment Scatter waterFragment(Surface in [[stage_in]],constant Animal& a [[buffer(1)]],
                                constant View& view [[buffer(2)]],texture2d<float,access::read> wall [[texture(0)]],
                                texture2d<half,access::read> weights [[texture(1)]],
                                texture2d<uint,access::read> owners [[texture(2)]]) {
    return lightMedusa<false,6>(in,&a,view,wall,weights,owners);
}

[[early_fragment_tests]]
fragment Scatter hostShellFragment(Surface in [[stage_in]],constant Animal& a [[buffer(1)]],
                                constant View& view [[buffer(2)]],texture2d<float,access::read> wall [[texture(0)]],
                                texture2d<half,access::read> weights [[texture(1)]],
                                texture2d<uint,access::read> owners [[texture(2)]]) {
    return lightMedusa<false,0,true>(in,&a,view,wall,weights,owners);
}

[[early_fragment_tests]]
fragment Scatter hostWaterFragment(Surface in [[stage_in]],constant Animal& a [[buffer(1)]],
                                constant View& view [[buffer(2)]],texture2d<float,access::read> wall [[texture(0)]],
                                texture2d<half,access::read> weights [[texture(1)]],
                                texture2d<uint,access::read> owners [[texture(2)]]) {
    return lightMedusa<false,6,true>(in,&a,view,wall,weights,owners);
}

[[early_fragment_tests]]
fragment Scatter residentFragment(Surface in [[stage_in]],const device Animal* animals [[buffer(1)]],
                                constant View& view [[buffer(2)]],texture2d<float,access::read> wall [[texture(0)]],
                                texture2d<half,access::read> weights [[texture(1)]],
                                texture2d<uint,access::read> owners [[texture(2)]]) {
    return lightMedusa<true,-1>(in,animals+in.animal,view,wall,weights,owners);
}
[[early_fragment_tests]]
fragment Scatter nearbyResidentFragment(Surface in [[stage_in]],constant Animal& a [[buffer(1)]],
                                constant View& view [[buffer(2)]],texture2d<float,access::read> wall [[texture(0)]],
                                texture2d<half,access::read> weights [[texture(1)]],
                                texture2d<uint,access::read> owners [[texture(2)]]) {
    return lightMedusa<true,0>(in,&a,view,wall,weights,owners);
}

struct TrackVertex { float4 positionPhase,tintAcross; };
struct Track { float4 position [[position]]; float3 p,tint; float2 uv; };
vertex Track trackVertex(uint i [[vertex_id]],const device TrackVertex* vertices [[buffer(0)]],
                         constant View& view [[buffer(2)]]) {
    TrackVertex v=vertices[i];
    float3 p=v.positionPhase.xyz;
    return {float4(p.xy*view.lens.xy,view.fog.w,p.z),p,v.tintAcross.xyz,float2(v.tintAcross.w,v.positionPhase.w)};
}
fragment half4 trackFragment(Track t [[stage_in]],texture2d<float,access::read> wall [[texture(0)]],
                             texture2d<half,access::read> weights [[texture(1)]],
                             texture2d<half,access::read> density [[texture(2)]]) {
    uint2 pixel=uint2(t.position.xy);
    float2 footprint=fwidth(t.uv);
    float visibility=optics::skyTransmission(length(t.p),wall.read(pixel),float4(weights.read(pixel)));
    if(visibility<=0.f) discard_fragment();
    float glow=optics::currentGlow(t.uv,footprint);
    return half4(half3(t.tint*(glow*visibility*exp(-float(density.read(pixel).r)))),0);
}

struct Filament { float4 position [[position]]; uint index [[flat]]; };
vertex Filament traceVertex(uint corner [[vertex_id]],uint id [[instance_id]],
                            const device optics::Trace* traces [[buffer(0)]],constant View& view [[buffer(2)]]) {
    optics::Trace trace=traces[id];
    float2 d=trace.b.xy-trace.a.xy;
    float2 along=dot(d,d)>.0001f?normalize(d):float2(1,0);
    float2 across=float2(-along.y,along.x);
    float margin=optics::traceMargin(trace);
    float2 p=(corner&1)?trace.b.xy+along*margin:trace.a.xy-along*margin;
    p+=across*((corner&2)?margin:-margin);
    return {float4((2.f*p/view.lens.zw-1.f)*float2(1,-1),0,1),id};
}
fragment half4 traceFragment(Filament in [[stage_in]],const device optics::Trace* traces [[buffer(0)]],
                             constant View& view [[buffer(2)]],
                             texture2d<float,access::read> wall [[texture(0)]],
                             texture2d<half,access::read> weights [[texture(1)]],
                             texture2d<half,access::read> density [[texture(2)]]) {
    uint2 pixel=uint2(in.position.xy);
    float2 veil=in.index<view.tiles.z?float2(density.read(pixel).rg):float2(0);
    return half4(optics::traceLight(traces[in.index],in.position.xy,wall.read(pixel),float4(weights.read(pixel)),veil));
}

struct Screen { float4 position [[position]]; };
vertex Screen screenVertex(uint i [[vertex_id]]) {
    float2 p=float2((i<<1)&2,i&2);
    return {float4(2*p-1,0,1)};
}
struct Backdrop { half4 colour [[color(0)]]; float4 wall [[color(1)]]; half4 weight [[color(2)]]; uint4 owner [[color(3)]]; };
fragment Backdrop skyFragment(Screen in [[stage_in]],const device optics::BellSky* skies [[buffer(0)]],
                              const device optics::SkyTile* tiles [[buffer(1)]],constant View& view [[buffer(2)]],
                              const device uint* indices [[buffer(3)]]) {
    float2 uv=in.position.xy/view.lens.zw;
    uint2 tile=min(uint2(uv*float2(view.tiles.xy)),view.tiles.xy-1u);
    float2 ndc=(uv*2.f-1.f)*float2(1,-1);
    auto sky=optics::resolveSky(skies,indices,tiles[tile.y*view.tiles.x+tile.x],ndc,
                                float3(ndc/view.lens.xy,1),2.f/(view.lens.y*view.lens.w));
    return {half4(sky.colour),sky.distance,half4(sky.weight),uint4(sky.owner)};
}

// Reversed depth for the first completely occluding stack of sky walls.
// An unfinished translucent stack must leave the full ray open. Depths
// are radial, whereas the hardware compares near / view-space z.
inline float opaqueRange(uint2 px,texture2d<float,access::read> walls,
                          texture2d<half,access::read> weights) {
    float4 w=float4(weights.read(px));
    float4 d=walls.read(px);
    float covered=0.;
    float limit=0.;
    for(int k=0;k<4;++k) {
        covered+=w[k];
        limit=max(limit,d[k]);
        if(covered>=1.) break;
    }
    return covered>=1. && limit>0.?limit:1.e30f;
}

// Keep the furthest occluder in each 8x8 block. Even one open pixel
// makes the block unusable for whole-object rejection.
kernel void reduceWalls(texture2d<float,access::read> walls [[texture(0)]],
                        texture2d<half,access::read> weights [[texture(1)]],
                        device float* blocks [[buffer(0)]],
                        uint2 group [[threadgroup_position_in_grid]],
                        uint lane [[thread_index_in_threadgroup]]) {
    uint2 size=uint2(walls.get_width(),walls.get_height());
    uint2 pixel=8*group+uint2(lane%8,lane/8);
    float a=opaqueRange(min(pixel,size-1),walls,weights);
    float b=opaqueRange(min(pixel+uint2(0,4),size-1),walls,weights);
    float farthest=simd_max(max(a,b));
    if(lane==0) blocks[group.y*((size.x+7)/8)+group.x]=farthest;
}

struct DrawArgs { uint indices, count, firstIndex; int baseVertex; uint first; };
kernel void compactShoals(device DrawArgs* draws [[buffer(0)]],
                           const device float4* bounds [[buffer(1)]],
                           device uint* visible [[buffer(2)]],
                           const device float* blocks [[buffer(3)]],
                           constant View& view [[buffer(4)]],
                           uint batch [[threadgroup_position_in_grid]],
                           uint lane [[thread_index_in_threadgroup]]) {
    DrawArgs draw=draws[batch];
    uint written=0;
    uint2 size=uint2(view.lens.zw);
    uint stride=(size.x+7)/8;
    // One SIMD group walks a batch in order, preserving half-float summation.
    for(uint base=0;base<draw.count;base+=32) {
        uint index=draw.first+base+lane;
        bool keep=base+lane<draw.count;
        if(keep) {
            float4 sphere=bounds[index];
            float r=sphere.w;
            if(sphere.z>r && r>0.) {
                float2 lo=sphere.xy-r,hi=sphere.xy+r;
                lo/=sphere.z+select(float2(r),float2(-r),lo<0.);
                hi/=sphere.z+select(float2(-r),float2(r),hi<0.);
                float4 rect=(float4(lo.x,-hi.y,hi.x,-lo.y)*view.lens.xyxy+1.)*.5*view.lens.zwzw;
                uint4 cells=uint4(clamp(rect+float4(-2,-2,2,2),0.,float4(size.xyxy)-1.))/8;
                float front=(length(sphere.xyz)-r)/1.025;
                keep=false;
                for(uint y=cells.y;y<=cells.w && !keep;++y)
                    for(uint x=cells.x;x<=cells.z;++x)
                        if(blocks[y*stride+x]>=front) {keep=true; break;}
            }
        }
        uint offset=simd_prefix_exclusive_sum(uint(keep));
        if(keep) visible[draw.first+written+offset]=index;
        written+=simd_sum(uint(keep));
    }
    if(lane==0) draws[batch].count=written;
}

struct Barrier { float z [[depth(any)]]; };
fragment Barrier visibilityFragment(Screen in [[stage_in]],
                                     texture2d<float,access::read> walls [[texture(0)]],
                                     texture2d<half,access::read> weights [[texture(1)]],
                                     constant View& view [[buffer(2)]]) {
    uint2 px=uint2(in.position.xy);
    float limit=opaqueRange(px,walls,weights);
    float2 xy=(2.*in.position.xy/view.lens.zw-1.)/view.lens.xy;
    // Leave a guard beyond the existing 1.012 wall fade for MSAA edges.
    return {view.fog.w*sqrt(1.+dot(xy,xy))/(1.025*limit)};
}

constexpr sampler gelSampler(coord::normalized,address::clamp_to_edge,filter::linear);
// View directions are expressed in a fixed ocean basis. At this distance
// camera translation is negligible, but turning reveals the reverse view.
// One radius crosses the field in about 100 seconds of simulation time.
// Project the actual next chambers. As their mouths resolve, the physical
// mesh and its resident colony take over from the distant silhouette.
inline float2 leviathan(float3 ray,float3 up,float3 east,float4 host,float t) {
    float distance=length(host.xyz);
    if(distance<=1.35*host.w || host.w<=0.) return 0.;
    float3 forward=host.xyz/distance;
    float z=dot(ray,forward);
    float size=host.w/distance;
    if(z<.45 || size<.012) return 0.;
    float3 right=cross(up,forward);
    right=length(right)<.001?east:normalize(right);
    float2 p=float2(dot(ray,right),dot(ray,cross(forward,right)))/(z*size);
    float phase=.5;
    float fade=smoothstep(.012,.065,size)*(1.-smoothstep(.33,.74,size));
    float2 q=p+float2(.08*sin(5.*p.y+.025*t+phase),.09*sin(4.*p.x-.031*t));
    float r=length(q);
    float a=atan2(q.y,q.x);
    float edge=.72+.072*sin(5.*a+.032*t)+.042*cos(8.*a-.022*t+phase);
    float body=1.-smoothstep(edge-.075,edge+.05,r);
    float skirt=exp(-24.*abs(edge-r));
    float folds=.5+.5*cos(12.*a+5.*r+.34*sin(.1*t));
    float fringe=skirt*(.24+.76*folds);
    // A chain of small, independently breathing inhabitants in a fold.
    float arc=a*4.77465+.12*sin(.05*t);
    float row=.78*edge+.025*sin(3.*floor(arc)+phase);
    float2 offset=float2(fract(arc)-.5,(r-row)*9.);
    float breath=1.+.24*sin(.17*t+floor(arc)*2.);
    float colony=exp(-23.*breath*dot(offset,offset))*smoothstep(.55,.86,folds);
    return fade*float2(body*(.76+.21*folds*smoothstep(.1,.35,r)),fringe+.39*colony);
}

// A slow procession far outside the navigable chambers. Only the
// phosphor banks see these bodies, never the live scene or its depth.
inline float abyssalTrace(float3 ray,float t,float phase) {
    float angle=.039*t+phase;
    float3 axis=float3(sin(angle),0,cos(angle));
    float z=dot(ray,axis);
    if(z<.22) return 0.;
    float2 q=float2(dot(ray,float3(axis.z,0,-axis.x)),ray.y)/z;
    q.y-=.27+.12*sin(.17*t+phase);
    q.x+=.13*sin(2.9*q.y-.19*t+phase)+.12*q.y;
    q.y+=.09*sin(3.*q.x+.21*t)+.048*cos(6.*q.x-.13*t);
    float width=1.08+.09*cos(t*.24+phase);
    float x=q.x/width;
    float skirt=q.y+.08*cos(9.*x+.20*t);
    float2 dome=float2(x,skirt*(skirt>0.?1.65:5.));
    float r=length(dome);
    float edge=exp(-38.*abs(r-1.));
    float pleat=.5+.5*cos(23.*atan2(dome.y,dome.x)+3.*r+.27*t);
    float veil=(1.-smoothstep(.9,1.,r))*(.045+.16*pleat*pleat*smoothstep(.18,1.,r));
    float strand=x+.09*sin(5.*x+2.8*skirt+.12*t)+.047*cos(8.*skirt-.23*t);
    float threads=exp(-13.*abs(sin(15.*strand+phase)))*smoothstep(.0,.20,-skirt)
                  *(1.-smoothstep(.65,1.,abs(x)))*(1.-smoothstep(.45,1.68,-skirt));
    return smoothstep(.22,.48,z)*(.71*edge+veil+.54*threads);
}
// Curl of a drifting stream function plus local flow from the simulation.
// xy is displacement per second, z controls dissipation in fast water.
inline float3 wakeFlow(float2 uv,float t,float3 tide) {
    float2 phase=uv*float2(7.,9.)+float2(.17,-.13)*t;
    float2 curl=float2(sin(phase.x)*cos(phase.y),-.78*cos(phase.x)*sin(phase.y));
    float3 current=tide*rsqrt(.09+dot(tide,tide));
    float2 velocity=.068*(current.xy-(uv-.5)*current.z)+(.036+.043*abs(current.z))*curl;
    return float3(velocity,1.+2.8*length(velocity));
}
struct WaterOutput {
    half4 atmosphere [[color(0)]];
    half4 wake [[color(1)]];
};
fragment WaterOutput scatterWater(Screen s [[stage_in]],
                             constant float4& tideVector [[buffer(3)]],
                             texture2d<half> priorWake [[texture(4)]],
                             constant float4& timing [[buffer(0)]],
                             constant float4* horizon [[buffer(1)]],
                             texture2d<half> skin [[texture(0)]],
                             texture2d<half> light [[texture(1)]],
                             texture2d<half> density [[texture(2)]],
                             texture2d<float,access::read> walls [[texture(3)]],
                             constant View& view [[buffer(2)]]) {
    float2 size=float2(skin.get_width(),skin.get_height());
    float2 uv=s.position.xy/ceil(size*.25);
    float3 ray=normalize(float3((2.*uv-1.)*float2(1,-1)/view.lens.xy,1.));
    float depth=walls.read(uint2(uv*size)).x;
    float path=depth>0.?1.-exp(-.016*depth/view.fog.w):1.;
    float t=view.sun.w, quiet=view.centre.w;
    float3 across=normalize(cross(view.up.xyz,view.sun.xyz));
    float3 north=cross(across,view.up.xyz);
    float2 giant=leviathan(ray,view.up.xyz,across,view.giants[0],t)
                +leviathan(ray,view.up.xyz,across,view.giants[1],t);
    float sweep=(fmod(t,540.)-285.)*.026;
    float canopy=dot(ray,across)-sweep;
    giant.x=min(.85,giant.x+.54*view.up.w*exp(-2.7*canopy*canopy)
                  *smoothstep(-.55,.65,dot(ray,view.up.xyz)));
    float2 section=float2(dot(ray,across),dot(ray,cross(across,view.sun.xyz)));
    float shafts=0.;
    for(int i=0;i<5;i++) {
        float2 p=section*(.75+.23*i*path);
        float wave=sin(8.*p.x+2.*p.y+.11*t)+.43*cos(12.*p.y-3.*p.x-.16*t);
        float beam=sin(13.*p.x+4.*p.y+2.*wave+.17*t);
        shafts+=exp(-6.*beam*beam)*.20;
    }
    float sun=saturate(.5+.5*dot(ray,view.sun.xyz));
    bool vivid=view.counts.w!=0;
    float3 mist=vivid?mix(float3(.075,.082,.16),view.centre.rgb,.32)
                     :mix(float3(.038,.115,.16),view.centre.rgb,.38);
    float beamLight=shafts*sun*sun;
    float3 scatter=mist*(vivid?.12+1.95*beamLight:.17+1.65*beamLight)*path;
    scatter+=giant.y*float3(.055,.089,.094);
    scatter*=1.-.74*quiet;
    // Integrate each moving emitter as a Gaussian along the eye ray.
    // The prior sample of its curved route supplies the fading wake.
    float3 glow=0.;
    for(uint j=0;j<view.counts.y;++j) {
        PulseLight pulse=view.pulses[j];
        float4 c=pulse.centreRadius;
        float z=dot(c.xyz,ray);
        float3 d=(c.xyz-ray*z)/max(1.e-7,c.w);
        float visible=depth>0.?1.-smoothstep(depth,depth+c.w,z):1.;
        glow+=pulse.radiance.rgb*(pulse.radiance.w*visible*exp(-.82*dot(d,d)));
    }
    // Soft light around the nearest bells. Use a broad falloff so a
    // swimmer crossing the lens cannot flood the frame with its colour.
    for(uint i=0;i<view.counts.x;++i) {
        float4 c=view.casters[i];
        float z=dot(c.xyz,ray);
        float3 d=(c.xyz-ray*z)/c.w;
        float r2=dot(d,d);
        if(z<=0. || r2>16.) continue;
        float visible=depth>0.?1.-smoothstep(depth,depth+1.4*c.w,z):1.;
        float fade=smoothstep(.025,.086,c.w/c.z)*(1.-smoothstep(.21,.5,c.w/c.z));
        glow+=view.emission[i].rgb*(view.emission[i].w*visible*fade*exp(-.53*r2));
    }
    // Diffuse only the emissive part. Sample premultiplied optical
    // depth to prevent a transparent edge from becoming a bright halo.
    float3 halo=0.;
    for(int i=0;i<12;++i) {
        float a=2.399963*float(i);
        float2 p=uv+float2(cos(a),sin(a))*(3.+1.75*i)/size;
        float4 outer=float4(skin.sample(gelSampler,p));
        float4 inner=float4(light.sample(gelSampler,p));
        float mass=max(0.,float(density.sample(gelSampler,p).r)-outer.a);
        float3 energy=outer.xyz/max(.1,outer.a)*(1.-exp(-outer.a))
                     +inner.xyz/max(.00001,inner.a)*(1.-exp(-mass));
        halo+=max(energy-.34,0.);
    }
    scatter+=.18*glow/(1.+glow)+halo*.021;
    float4 trail=0.;
    if(timing.w>.5) {
        float3 bearing=float3(dot(ray,horizon[0].xyz),dot(ray,horizon[1].xyz),dot(ray,horizon[2].xyz));
        float trace=abyssalTrace(bearing,t,-.56)+abyssalTrace(bearing,t,1.72)+abyssalTrace(bearing,t,3.64);
        float dt=timing.y;
        float3 flow=wakeFlow(uv,t,tideVector.xyz);
        float2 drift=flow.xy+float2(.009,.014);
        trace+=quiet*.36*abyssalTrace(bearing,t*.37,5.12);
        float residual=timing.z>.5?float(priorWake.sample(gelSampler,uv-drift*dt).r)*exp(-.43*dt*flow.z):0.;
        trail.x=timing.z>.5 && dt==0.?residual:max(trace,residual);
        // Patches of colour pass through the afterimage at different depths.
        float tide=sin(4.1*uv.x+2.2*uv.y+.19*t)+.43*cos(7.*uv.y-.27*t);
        float arc=6.1*uv.x-3.8*uv.y+tide;
        trail.yzw=smoothstep(.72,1.,cos(float3(arc-.28*t-1.4,arc+.23*t+1.1,arc-.16*t-4.2)))
                 *smoothstep(.18,.9,cos(float3(.23*t-.55,.19*t+1.2,.17*t-1.4)));
    }
    return {half4(half3(scatter),half(giant.x)),half4(trail)};
}

// Increase saturation along the existing hue. Scaling channel differences
// together keeps the zone pigment intact, even at the highlight shoulder.
inline float3 gradeWater(float3 rgb,bool vivid) {
    rgb=max(rgb,0.);
    float peak=max(rgb.r,max(rgb.g,rgb.b));
    float floorValue=min(rgb.r,min(rgb.g,rgb.b));
    float chroma=peak-floorValue;
    float saturation=chroma/max(.001,peak);
    if(vivid) {
        float mask=smoothstep(.018,.15,peak)*smoothstep(.015,.24,saturation);
        float boost=1.+1.75*mask*(1.-saturation)/(1.+.75*saturation);
        float3 pigment=peak-(peak-rgb)*boost;
        float value=peak*(1.+mask*(1.03-.58*smoothstep(.16,.79,peak)));
        float high=max(0.,value-.70);
        value=value-high+high/(1.+3.42*high);
        return max(pigment,0.)*(value/max(.001,peak));
    }
    // Emphasise colour in the midtones. Leave the darkest water
    // and the pearly reflections on the gel close to neutral.
    float mids=smoothstep(.035,.22,peak)*(1.-smoothstep(.42,.92,peak));
    float boost=1.+.86*mids*(1.-saturation);
    float3 pigment=peak-(peak-rgb)*boost;
    float value=peak*(1.+.60/(1.+2.4*peak));
    float high=max(0.,value-.63);
    value=value-high+high/(1.+2.8*high);
    pigment=mix(pigment,float3(peak),.14*smoothstep(.58,1.,peak));
    return pigment*(value/max(.001,peak));
}

fragment half4 composite(Screen s [[stage_in]],texture2d<half> light [[texture(0)]],
                         texture2d<half> density [[texture(1)]],
                         texture2d<half> sky [[texture(2)]],texture2d<float,access::read> walls [[texture(3)]],
                         texture2d<half> skin [[texture(4)]],
                         texture2d<half> flow [[texture(5)]],
                         texture2d<half> atmosphere [[texture(6)]],
                         constant View& view [[buffer(2)]]) {
    float2 size=float2(light.get_width(),light.get_height());
    float2 uv=s.position.xy/size;
    float4 optical=float4(density.sample(gelSampler,uv));
    float2 shift=optical.zw/(1.+28.*length(optical.zw));
    float2 bent=uv+shift;
    float r=saturate(length((bent-.5)*size)/(max(size.x,size.y)*.72));
    float3 water=mix(view.centre.rgb,view.edge.rgb,r);
    float4 background=float4(sky.sample(gelSampler,bent));
    water=background.rgb+water*(1.f-background.a);
    float4 mist=float4(atmosphere.sample(gelSampler,bent));
    float quiet=view.centre.w;
    float falloff=1.-.82*quiet;
    water*=float3(.67,.74,.84)*falloff*(1.-(.63+.24*quiet)*mist.a);
    water+=float3(.005,.012,.029)-quiet*float3(.003,.008,.019);
    // Refract the colony and its interior at the same coordinate. Never
    // refract the outline of the membrane through itself.
    float4 shell=float4(skin.sample(gelSampler,uv));
    float2 through=uv+shift*smoothstep(.0,.35,shell.a);
    float4 sum=float4(light.sample(gelSampler,through));
    float worldDepth=max(0.f,float(density.sample(gelSampler,through).r)-float(skin.sample(gelSampler,through).a));
    float3 colour=mix(water,sum.rgb/max(sum.a,.00001f),1.-exp(-worldDepth));
    if(shell.a>.0001) {
        float2 d=(1.2+2.3*saturate(shell.a))/size;
        float4 diffuse=float4(skin.sample(gelSampler,uv+d)+skin.sample(gelSampler,uv-d)
                    +skin.sample(gelSampler,uv+float2(d.x,-d.y))+skin.sample(gelSampler,uv+float2(-d.x,d.y)))*.25;
        float3 material=mix(shell.rgb/shell.a,diffuse.rgb/max(.001f,diffuse.a),.14);
        float3 transmittance=exp(-shell.a*float3(.96,1.16,1.09));
        colour=colour*transmittance+material*(1.-transmittance);
    }
    colour+=mist.rgb*(1.-.43*saturate(shell.a));
    // Gently compress overlapping light crests, preserving faint currents.
    float3 flowLight=float3(flow.sample(gelSampler,bent).rgb);
    float peakFlow=max(flowLight.r,max(flowLight.g,flowLight.b));
    colour+=flowLight*(.86-.40*quiet)/(1.+3.5*max(0.,peakFlow-.13));
    float luminance=dot(colour,float3(.2126,.7152,.0722));
    colour=mix(float3(luminance),colour,.91);
    colour*=.65+.49*smoothstep(.025,.69,colour);
    // Compress peak intensity without bleaching saturated highlights.
    float peak=max(colour.r,max(colour.g,colour.b));
    float over=max(0.,peak-.68);
    colour*=(peak-over+over/(1.+3.25*over))/max(peak,.00001);
    float grain=fract(52.982*fract(dot(floor(s.position.xy),float2(.06711056,.00583715))))-.5;
    colour+=grain*.006*smoothstep(.01,.16,luminance);
    // Weighted light falls with range while optical depth does not.
    // Use their ratio as a soft distance cue, with the actual player
    // coverage taking precedence even when it overlaps another bell.
    float gain=1.;
    if(view.tiles.w!=0u) {
        float distant=(1.-smoothstep(.06,.78,sum.a/max(worldDepth,.001)))
                      *smoothstep(.035,.45,worldDepth);
        float player=smoothstep(.015,.42,optical.y);
        gain=mix(.69+.31*distant,.18,player);
    }
    if(view.tiles.w==0u) colour=gradeWater(colour,view.counts.w!=0);
    return half4(half3(colour),half(gain));
}

struct VideoOutput {
    half4 monitor [[color(0)]];
    half2 memory [[color(1)]];
};

inline float feedbackSeed(float4 centre,float3 late,float3 early) {
    float y=dot(centre.rgb,float3(.3,.54,.16));
    float edge=abs(late.g-early.g)+.6*abs(late.r-early.r);
    float bright=smoothstep(.055,.32,y);
    return saturate(centre.a*((1.65+1.28*bright)*edge+1.12*max(0.,y-.28)));
}

fragment VideoOutput analogueVideo(Screen s [[stage_in]],
                             constant float4& tideVector [[buffer(3)]],
                                    texture2d<half> live [[texture(0)]],
                                    texture2d<half> history [[texture(1)]],
                                    texture2d<half> wake [[texture(2)]],
                                    constant uint& vivid [[buffer(2)]],
                                    constant float4& water [[buffer(1)]],
                                    constant float4& timing [[buffer(0)]]) {
    float2 size=float2(live.get_width(),live.get_height());
    float2 uv=s.position.xy/size;
    float t=timing.x, dt=timing.y;
    float2 p=(uv-.5)*size/size.y;
    float r2=dot(p,p);
    // A rolling loss of horizontal sync bends a narrow band of lines.
    float line=floor(s.position.y);
    float band=fract(uv.y-.075*t+.28)-.5;
    float loss=exp(-420.*band*band);
    float noise=fract(sin(line*7.17+floor(t*18.)*.31)*2394.31)-.5;
    float skew=vivid?.00085*sin(uv.y*14.+t*1.7)+loss*(.005*sin(89.*band)+.002*noise)
                    :.00068*sin(uv.y*14.+t*1.7)+loss*(.0037*sin(89.*band)+.0013*noise);
    float2 feed=uv+(uv-.5)*(.018*r2-.012);
    feed.x+=skew;
    float2 delay=float2((vivid?1.1+3.8*r2+3.*loss:1.0+3.2*r2+2.5*loss)/size.y,0.);
    float4 sampleNow=float4(live.sample(gelSampler,feed));
    float3 source=sampleNow.rgb;
    float3 late=float3(live.sample(gelSampler,feed-delay).rgb);
    float3 early=float3(live.sample(gelSampler,feed+delay).rgb);
    float3 signal=float3(mix(source.r,late.r,.65),source.g,mix(source.b,early.b,.59));
    float y=dot(source,float3(.3,.54,.16));
    float seed=feedbackSeed(sampleNow,late,early);
    // Two recirculating exposures wind outwards at different rates.
    // Gains and displacements are relative to simulated seconds.
    // Slow crimson phosphor and a shorter, sharper amber exposure.
    float3 flow=wakeFlow(uv,t,tideVector.xyz);
    float2 decay=float2(.35,.72)*flow.z;
    float2 echo=0.;
    float2 inv=size.y/size;
    float twist=.12+.05*sin(t*.47);
    if(timing.z>.5) {
        float2 turn=float2(-p.y,p.x);
        float2 a=uv-dt*(.20*p+turn*twist)*inv-dt*flow.xy;
        float2 b=uv-dt*(.12*p-turn*.08)*inv-dt*.65*flow.xy;
        echo=float2(history.sample(gelSampler,a).r,history.sample(gelSampler,b).g);
    } else {
        // On the first frame trace both echo paths back through the live
        // image. Seed the persistent banks without advancing the game clock.
        float2 a=p, b=p;
        float2 gain=float2(1.,.82);
        constexpr float step=.07;
        for(int i=0;i<12;++i) {
            a-=step*(.20*a+float2(-a.y,a.x)*twist+flow.xy/inv);
            b-=step*(.12*b-float2(-b.y,b.x)*.08+.65*flow.xy/inv);
            gain*=exp(-step*decay);
            float2 qa=feed+(a-p)*inv, qb=feed+(b-p)*inv;
            float red=feedbackSeed(float4(live.sample(gelSampler,qa)),
                                   float3(live.sample(gelSampler,qa-delay).rgb),
                                   float3(live.sample(gelSampler,qa+delay).rgb));
            float gold=feedbackSeed(float4(live.sample(gelSampler,qb)),
                                    float3(live.sample(gelSampler,qb-delay).rgb),
                                    float3(live.sample(gelSampler,qb+delay).rgb));
            echo=max(echo,gain*float2(red,gold));
        }
    }
    float2 memory=echo*exp(-dt*decay);
    if(timing.z<.5 || dt>0.) memory=max(memory,float2(seed,.82*seed));
    // Hot copper cores, carmine afterimages and violet shadow detail.
    float ember=max(0.,memory.x-.48*seed);
    // Keep the live membrane colours intact. The receding phosphor
    // picks up the local pigment and the water between chambers.
    float background=smoothstep(.18,.73,sampleNow.a);
    float3 colour=vivid?signal*float3(1.015,.98,1.)+y*float3(.034,.008,.003)
                       :mix(source,signal,mix(.48,.90,background));
    float3 zone=water.rgb/max(.001,max(water.r,max(water.g,water.b)));
    float3 local=source/max(.08,max(source.r,max(source.g,source.b)));
    float3 pigment=mix(zone,local,.48*smoothstep(.045,.21,y));
    // Hold back passing afterimages over the swimmer as well as
    // reducing its contribution to the next exposure.
    float exposure=mix(vivid?.31:.19,1.08,background);
    // Dark water between hosts should survive even a sustained camera turn.
    // Attenuate only the displayed echo, preserving its full decay history.
    exposure*=.22+.78*smoothstep(.025,.155,y+.08*seed);
    float4 trail=float4(wake.sample(gelSampler,feed));
    float3 oxide=float3(.085,.65,.44), bruise=float3(.49,.12,.82), sulphur=float3(.96,.67,.085);
    float3 carmine=mix(float3(.86,.044,.036),pigment*.80,.80);
    float3 hue=mix(carmine,oxide,trail.y);
    hue=mix(hue,bruise,trail.z);
    hue=mix(hue,sulphur,trail.w);
    float3 hotTrail=hue*ember+mix(float3(.29,.115,.017),local*.24,.67)*memory.y;
    if(vivid) colour+=.64*exposure*hotTrail;
    else colour+=.58*exposure*mix(hotTrail,pigment*(ember+.24*memory.y),.12);
    // A cool, light-absorbing edge stays legible against saturated red
    // as well as open water. Keep it behind the player membrane.
    float veil=saturate(trail.x)*smoothstep(.2,.69,sampleNow.a);
    if(vivid) {
        colour=mix(colour,mix(float3(.23,.095,.35),hue,.32),veil*.64);
        colour+=veil*float3(.092,.057,.143);
    } else {
        colour=mix(colour,mix(float3(.085,.15,.23),hue,.24),veil*.58);
        colour+=veil*float3(.065,.075,.125);
    }
    colour+=float3(.12,.024,.012)*max(0.,late.r-source.r);
    // A shared black toe preserves the hue of dim violet folds.
    float level=dot(colour,float3(.30,.54,.16));
    float toe=smoothstep(.012,.17,level);
    colour*=mix(vivid?.25:.59,1.,toe)*(1.-(vivid?.45:.27)*smoothstep(.15,1.04,r2));
    colour=gradeWater(colour,vivid!=0);
    float scan=cos(line*3.14159265);
    colour*=vivid?.965+.035*scan+.035*loss:.974+.026*scan+.022*loss;
    float grain=fract(52.982*fract(dot(floor(s.position.xy),float2(.06711,.00584))+floor(19.*t)*.071))-.5;
    colour+=toe*(vivid?grain*(.020+.035*loss)+noise*.008
                       :grain*(.016+.026*loss)+noise*.006);
    return {half4(half3(colour),1),half2(memory)};
}
