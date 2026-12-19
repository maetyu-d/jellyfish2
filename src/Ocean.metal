// JellyOptics.h is prepended by the native renderer and is also used by the CPU renderer.
using namespace metal;

struct View {
    float4 lens; // projection x/y, logical width/height
    float4 fog, centre, edge;
    uint4 tiles; // sky grid dimensions, number of traces behind the player
    float4 sun; // fog.w is the near clip distance in camera space.
};
struct Animal {
    float4 originScale, axes[3], body, bright, accent;
    float4 state; // opacity, lobe count, wave phase
    float4 flex;
    optics::Section sections[optics::sectionCount];
};
struct Surface {
    float4 position [[position]];
    float3 eyePosition,normal;
    float4 uv;
    uint animal [[flat]];
    uint tissue [[flat]];
};
vertex Surface medusaVertex(uint i [[vertex_id]],uint id [[instance_id]],
                            const device optics::Vertex* vertices [[buffer(0)]],
                            const device Animal* animals [[buffer(1)]],constant View& view [[buffer(2)]]) {
    optics::Vertex v=vertices[i];
    const device Animal& a=animals[id];
    float section=optics::sectionIndex(v);
    int k=min(int(section),optics::sectionCount-2);
    auto skin=optics::skin(v,a.sections[k],a.sections[k+1],section-k,a.flex);
    float3x3 axes(a.axes[0].xyz,a.axes[1].xyz,a.axes[2].xyz);
    float3 p=a.originScale.xyz+axes*skin.p*a.originScale.w;
    if (uint(v.position.w)==5u) {
        float pixelSize=max(p.z,0.f)/(a.originScale.w*.5f*view.lens.y*view.lens.w);
        p+=axes*skin.n*(a.originScale.w*optics::filamentExpansion(pixelSize,v.coord.y));
    }
    return {float4(p.xy*view.lens.xy,view.fog.w,p.z),p,axes*skin.n,v.coord,id,uint(v.position.w)};
}

// Weighted colour and optical depth accumulate independently. Both near and
// far membranes contribute, including when the camera is inside a bell.
// Track the player's optical depth separately so the colony's own
// translucent tissue doesn't obscure the circuitry on its surface.
struct Scatter { half4 light [[color(0)]]; half2 density [[color(1)]]; };
Scatter scatter(float3 colour,float alpha,float z) {
    alpha=clamp(alpha,0.f,.996f);
    float weight=alpha*(.35f+.65f*alpha)*clamp(1.f/(.24f+.14f*z*z),.075f,4.f);
    return {half4(float4(colour*weight,weight)),half2(-log(1.f-alpha),0)};
}
// Ordinary residents never use the enclosing membrane or player lighting.
template<bool ordinaryResident,class AnimalPointer>
inline Scatter lightMedusa(Surface in,AnimalPointer animal,constant View& view,texture2d<float,access::read> wall,
                           texture2d<half,access::read> weights,texture2d<uint,access::read> owners) {
    uint2 pixel=uint2(in.position.xy);
    float2 footprint=fwidth(in.uv.xy);
    float range=length(in.eyePosition);
    float localRange=range/animal->originScale.w;
    float clipRange=range/view.fog.w;
    // Both fades below are exactly zero this close to the lens. A nearby
    // membrane can cover the screen several times within that dead zone.
    if(localRange<=.09f || clipRange<=1.08f) discard_fragment();
    float interior=ordinaryResident?0.f:animal->bright.w;
    float4 depths=wall.read(pixel);
    float transmission=1.f;
    // resolveSky stores hits nearest first. In front of the first fade
    // interval even the most opaque wall contributes zero attenuation.
    if(depths.x>0.f && range>.988f*depths.x) {
        float4 coverage=float4(weights.read(pixel));
        transmission=interior>0.f && in.tissue!=6u
            ? optics::membraneTransmission(range,depths,coverage,uchar4(owners.read(pixel)),uint(animal->accent.w),interior)
            : optics::skyTransmission(range,depths,coverage);
    }
    half visibility=half(animal->state.x*transmission);
    if(visibility<=0.h) discard_fragment();
    bool foreground=!ordinaryResident && animal->axes[0].w>0.f;
    float4 gel=optics::shade(in.normal,-in.eyePosition,view.sun.xyz,in.uv,in.tissue,animal->state.y,animal->state.z,
                             animal->body.rgb,animal->bright.rgb,animal->accent.rgb,animal->state.w,animal->body.w,interior,foreground,footprint);
    gel.rgb*=optics::surfaceRelief(in.uv.xy,footprint,in.tissue,animal->state.y,animal->state.w);
    float fogRange=mix(range,localRange,interior);
    float fog=1.f/(1.f+.085f*fogRange*fogRange);
    // Inside a giant, let tissue dissolve over a fraction of its own
    // diameter instead of clipping an enormous surface against the lens.
    float nearTissue=smoothstep(.09f,.55f,localRange);
    float alpha=gel.a*nearTissue*smoothstep(1.08f,8.f,clipRange)*(.20f+.80f*fog);
    auto result=scatter(mix(view.fog.rgb,gel.rgb,fog),alpha,range);
    result.light*=visibility*half(clamp(14.f*view.fog.w/max(range,view.fog.w),.035f,1.f));
    result.density*=visibility;
    if(foreground) result.density.y=result.density.x;
    return result;
}
fragment Scatter medusaFragment(Surface in [[stage_in]],const device Animal* animals [[buffer(1)]],
                                constant View& view [[buffer(2)]],texture2d<float,access::read> wall [[texture(0)]],
                                texture2d<half,access::read> weights [[texture(1)]],
                                texture2d<uint,access::read> owners [[texture(2)]]) {
    return lightMedusa<false>(in,animals+in.animal,view,wall,weights,owners);
}
fragment Scatter nearbyMedusaFragment(Surface in [[stage_in]],constant Animal& a [[buffer(1)]],
                                constant View& view [[buffer(2)]],texture2d<float,access::read> wall [[texture(0)]],
                                texture2d<half,access::read> weights [[texture(1)]],
                                texture2d<uint,access::read> owners [[texture(2)]]) {
    return lightMedusa<false>(in,&a,view,wall,weights,owners);
}

fragment Scatter residentFragment(Surface in [[stage_in]],const device Animal* animals [[buffer(1)]],
                                constant View& view [[buffer(2)]],texture2d<float,access::read> wall [[texture(0)]],
                                texture2d<half,access::read> weights [[texture(1)]],
                                texture2d<uint,access::read> owners [[texture(2)]]) {
    return lightMedusa<true>(in,animals+in.animal,view,wall,weights,owners);
}
fragment Scatter nearbyResidentFragment(Surface in [[stage_in]],constant Animal& a [[buffer(1)]],
                                constant View& view [[buffer(2)]],texture2d<float,access::read> wall [[texture(0)]],
                                texture2d<half,access::read> weights [[texture(1)]],
                                texture2d<uint,access::read> owners [[texture(2)]]) {
    return lightMedusa<true>(in,&a,view,wall,weights,owners);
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

fragment half4 composite(Screen s [[stage_in]],texture2d<half,access::read> light [[texture(0)]],
                         texture2d<half,access::read> density [[texture(1)]],
                         texture2d<half,access::read> sky [[texture(2)]],constant View& view [[buffer(2)]]) {
    uint2 pixel=uint2(s.position.xy);
    float4 sum=float4(light.read(pixel));
    float2 size=float2(light.get_width(),light.get_height());
    float r=saturate(length(s.position.xy-size*.5)/(max(size.x,size.y)*.72));
    float3 water=mix(view.centre.rgb,view.edge.rgb,r);
    float4 background=float4(sky.read(pixel));
    water=background.rgb+water*(1.f-background.a);
    float alpha=1-exp(-float(density.read(pixel).r));
    return half4(half3(mix(water,sum.rgb/max(sum.a,.00001f),alpha)),1);
}
