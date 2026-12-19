#include <metal_stdlib>
using namespace metal;
constant float TAU=6.28318530718;
struct Camera { float4 right,top,look,eye,water,depth,deep,bright,contrast; };
struct Bell { float4 pos,u,n,v,flex,ink,edge,code; };
struct Filament { float4 start,end,ink; };

float hash(float n){return fract(sin(n)*43758.5453);}
float hash2(float2 p){
    float3 a=fract(p.xyx*.1031);
    a+=dot(a,a.yzx+33.33);
    return fract((a.x+a.y)*a.z);
}
float noise(float2 p){
    float2 i=floor(p),f=fract(p); f=f*f*(3.-2.*f);
    return mix(mix(hash2(i),hash2(i+float2(1,0)),f.x),
               mix(hash2(i+float2(0,1)),hash2(i+1.),f.x),f.y);
}
float3 toEye(float3 p,constant Camera& cam){
    float3 d=p-cam.eye.xyz;
    return float3(dot(d,cam.right.xyz),dot(d,cam.top.xyz),dot(d,cam.look.xyz));
}
float4 clip(float3 p,constant Camera& cam){
    return float4(p.xy*cam.top.w*2./float2(cam.right.w,1.),p.z-.075,p.z);
}
float3 polar(float r,float a,float y){return float3(r*cos(a),y,r*sin(a));}
float3 mantle(Bell b,float a,float t){
    float ph=b.v.w, seed=b.code.x;
    float theta=t*1.695;
    float s=sin(theta),c=cos(theta);
    float fold=sin(12.*a+seed+.31*sin(3.*a+ph));
    float outer=t*t*t;
    float lean=dot(float2(cos(a),sin(a)),b.flex.xy);
    // The thick shoulder resists the squeeze longer than the lip.
    float breadth=mix(1.-.058*b.flex.z,b.u.w,smoothstep(.05,.70,t));
    float radius=breadth*s*(1.+outer*(.034*fold+.012*cos(24.*a+seed))
                         +.032*t*sin(3.*a+seed-ph)-lean*t);
    float y=b.n.w*c+outer*(.067*fold+.021*cos(6.*a-ph)+.84*lean);
    return polar(radius,a,y);
}
float3 material(Bell b,float3 p){
    return b.pos.xyz+b.pos.w*(b.u.xyz*p.x+b.n.xyz*p.y+b.v.xyz*p.z);
}
float3 guide(const device float4* cords,int start,int j,float t){
    float k=clamp(t*14.,0.,13.9999);
    int i=int(k); float u=k-i;
    int a=start+j*15;
    float3 p=cords[a+i].xyz,q=cords[a+i+1].xyz;
    float3 v=.5*(q-cords[a+max(i-1,0)].xyz);
    float3 w=.5*(cords[a+min(i+2,14)].xyz-p);
    return mix(p,q,u*u*(3.-2.*u))+u*(1.-u)*((1.-u)*v-u*w);
}
float3 threadPos(Bell b,float a,float t,float time,const device float4* cords){
    float3 foot=mantle(b,a,1.);
    float3 p;
    if(b.code.y>=0.){
        float jf=fract(a/TAU)*10.;int j=min(9,int(jf));
        int k=(j+1)%10, base=int(b.code.y);
        float3 line=mix(guide(cords,base,j,t),guide(cords,base,k,t),fract(jf));
        float3 root=mix(cords[base+j*15].xyz,cords[base+k*15].xyz,fract(jf));
        p=line+foot-root;
    }else{
        p=foot+float3(.26*sin(.26*time+a+4.*t)*t,-3.1*t,.25*t*sin(time*.21+4.*t));
    }
    float wave=6.8*t-b.v.w+4.*a;
    p+=polar(-.28*t+.235*t*sin(wave),a,0.);
    p+=polar(.21*t*cos(5.7*t-time*.41+11.*a),a+1.57,0.);
    return p;
}
float3 armCentre(Bell b,float t,const device float4* cords){
    float3 p=float3(0.,.18-2.55*t,0.);
    if(b.code.y>=0.){
        float3 centre=0.;
        for(int k=0;k<10;k+=2) centre+=guide(cords,int(b.code.y),k,.77*t);
        p=mix(p,centre*.2+float3(0,.21,0),smoothstep(0.,.48,t));
    }
    return p;
}
struct Surface {
    float4 position [[position]];
    float3 relative;
    float4 uv;
    uint id [[flat]];
};
vertex Surface tissueVertex(uint i [[vertex_id]],uint j [[instance_id]],
                     const device float4* chart [[buffer(0)]],const device Bell* bells [[buffer(1)]],
                     const device float4* cords [[buffer(2)]],constant Camera& cam [[buffer(3)]]) {
    Bell b=bells[j];float4 info=chart[i];
    float u=info.x,t=info.y,seed=b.code.x,time=cam.look.w;
    int tissue=int(info.z);
    // Passage animals have a clear central channel. Large feeding ribbons
    // crossing the camera would fill the entire field of view.
    if(b.code.z==1. && (tissue==2 || tissue==3))
        return {float4(0.,0.,-1.,1.),float3(0.),float4(0.),j};
    float a=TAU*u;
    float3 p,adjacent=0.;float radius=0.;
    if(tissue==0){
        p=mantle(b,a,t);
    }else if(tissue==1){
        a=TAU*t;
        p=mantle(b,a,1.); adjacent=mantle(b,a+.006,1.);
        radius=.010;
    }else if(tissue==2){
        // Four horseshoes suspended under the dome.
        float theta=(t-.5)*5.14+3.14159;
        float phi=info.w*TAU*.25+seed*.21;
        float3 q=polar(.34+.17*cos(theta)+.021*cos(a)*cos(theta),phi,.49*b.n.w+.042*sin(a)-.066*cos(theta));
        q+=polar((.129+.024*cos(a))*sin(theta),phi+TAU*.25,0.);
        p=q*float3(b.u.w,1.,b.u.w);
    }else if(tissue==3){
        float phi=info.w*TAU*.25+seed+4.8*t+.82*sin(6.3*t-.34*time+seed);
        float width=(.106+.088*sin(3.14159*t))*(1.-.64*t)*(1.-smoothstep(.79,1.,t));
        float x=2.*u-1.;
        float ruffle=sin(26.*t+phi+2.*x)+.19*cos(51.*t-2.2*x+seed);
        p=armCentre(b,t,cords)+polar(.207+.092*sin(8.*t-b.v.w+phi)+width*x,phi,0.);
        p+=polar(width*(.46*ruffle+.17*sin(5.*x+phi)),phi+TAU*.25,.017*x*ruffle);
    }else{
        float total=floor(info.w*.01),index=info.w-100.*total;
        a=TAU*index/total;
        float reach=.74+.25*(.5+.5*cos(a*13.+seed));
        p=threadPos(b,a,t*reach,time,cords);
        adjacent=threadPos(b,a,(t+.003)*reach,time,cords);
        radius=(.0038+.0032*(.5+.5*cos(a*9.)))*(1.-.79*t);
        if(b.code.z==1.)radius*=.037;
    }
    float3 world=material(b,p);
    float3 camera=toEye(world,cam);
    float4 projected=clip(camera,cam);
    float coverage=1.;
    if(radius>0.){
        float3 other=toEye(material(b,adjacent),cam);
        float2 delta=other.xy*camera.z-camera.xy*other.z;
        float2 across=float2(-delta.y,delta.x)*rsqrt(max(dot(delta,delta),1.e-12f));
        float pixels=radius*b.pos.w*cam.eye.w*cam.top.w/max(.08f,camera.z);
        // Integrate a fine translucent thread over a full pixel on either
        // side. A narrower strip would sparkle as it moves between pixels.
        coverage=min(1.,pixels/.83);
        projected.xy+=across*float2(1./cam.right.w,1.)*((2.*u-1.)*max(1.24f,pixels)*2.*camera.z/cam.eye.w);
    }
    return {projected,world-cam.eye.xyz,float4(u,t,info.z,coverage),j};
}
float band(float x,float width){float k=x/max(.00001f,width);return exp(-k*k);}
struct Layers {
    half4 colony [[color(0)]];
    half4 canopy [[color(1)]];
};
fragment Layers tissueLight(Surface s [[stage_in]],const device Bell* bells [[buffer(1)]],
                         constant Camera& cam [[buffer(3)]]){
    Bell b=bells[s.id];
    float d=length(s.relative);
    float3 eye=-s.relative/max(.00001f,d);
    float3 n=cross(dfdx(s.relative),dfdy(s.relative));
    n*=rsqrt(max(1.e-22f,dot(n,n)));
    float facing=abs(dot(n,eye)), edge=1.-saturate(facing);
    float fresnel=edge*edge;
    float3 light=normalize(float3(-.53,.84,-.25));
    float spec=pow(saturate(abs(dot(n,normalize(light+eye)))),26.);
    float diffuse=abs(dot(n,light));
    float a=s.uv.x*TAU,t=s.uv.y;
    float2 span=fwidth(s.uv.xy);
    float3 ink=b.ink.xyz,pearl=b.edge.xyz;
    float3 tint=0.;float density=0.;
    int type=int(round(s.uv.z));
    if(type==0){
        float seed=b.code.x;
        float fold=12.*a+seed+.67*sin(3.*a+4.*t);
        float canals=abs(sin(fold));
        float forks=.61*smoothstep(.31,.83,t);
        float antialias=36.*span.x+1.8*span.y;
        float width=.064+antialias;
        float vein=(band(canals,width)+.7*band(canals-forks,width)*smoothstep(.32,.61,t))*.064/width;
        float line=vein*smoothstep(.07,.52,t);
        float lace=band(t-.943-.015*sin(12.*a+seed),.013+span.y);
        float ribs=.5+.5*cos(fold*2.);
        float texture=.5+.5*sin(41.*t+3.*sin(fold)+2.*sin(a*4.-b.v.w));
        float speckle=pow(.5+.5*cos(a*72.+seed),8.)*band(t-.875,.02+span.y);
        float wave=.5+.5*cos(a-b.code.w);
        float reply=b.flex.w*pow(wave,6.)*smoothstep(.62,.98,t);
        density=.050+.57*fresnel+.060*ribs*t+.39*line+.16*lace+.18*speckle+.15*spec;
        density+=b.edge.w*.27*lace+reply*.19;
        float sheen=.38*fresnel+.46*line+.29*lace+.11*texture+.12*diffuse;
        tint=mix(ink,pearl,saturate(sheen))*(.68+.72*diffuse+.85*fresnel);
        tint+=mix(pearl,float3(.59,.78,1.),.34)*(.40*spec+.25*speckle+.19*line);
        if(b.code.z==1.){
            // Keep the host's pigment visible through the long water column.
            float filigree=mix(.5,texture,smoothstep(.08,.48,t));
            density+=.76+.43*ribs*t+.48*filigree;
            density*=1.-smoothstep(.972,1.,t);
            tint=mix(ink,pearl,saturate(.085+.17*ribs*t+.68*line+.64*lace+.75*fresnel))
                *(.46+.38*diffuse+.21*filigree+.43*fresnel);
        }else if(b.code.z==2.){
            density=.20+1.65*density;
            tint*=1.20;
        }else if(b.code.z==3.){
            density=.85+2.1*density;
            tint=mix(ink,pearl,.28*sheen);
        }else{
            density=.31+2.1*density;
            tint*=.73;
        }
        tint=mix(tint,float3(.18,.92,1.),b.edge.w*.69);
        tint=mix(tint,float3(1.,.51,.17),reply);
    }else if(type==1 || type==4){
        float coverage=s.uv.w*smoothstep(0.,.92,1.-abs(2.*s.uv.x-1.));
        if(type==1){
            density=.62*coverage;
            tint=pearl*(1.26+.26*b.flex.z);
        }else{
            float glow=pow(.5+.5*sin(t*134.-cam.look.w*.53),8.);
            density=coverage*(.68+.21*glow)*(1.-smoothstep(.65,1.,t));
            tint=mix(pearl,ink,t)*(.95+.27*glow);
        }
    }else if(type==2){
        float grain=.5+.5*cos(t*178.+sin(13.*a));
        tint=mix(ink*.86,pearl,.19*grain+.34*fresnel);
        if(b.code.z==2.) tint=mix(float3(.25,.16,.29),float3(.66,.71,.92),.24*grain+.37*fresnel);
        density=.19+.14*grain+.29*fresnel;
    }else{
        float r=abs(2.*s.uv.x-1.);
        float flute=.5+.5*sin(a*2.+21.*t);
        density=(.095+.094*flute+.19*fresnel+.34*pow(r,5.))*(1.-.59*t);
        tint=mix(ink,pearl,.16+.55*r)*(.87+.60*diffuse);
    }
    float path=d*(b.code.z==1. ? .32 : 1.);
    float distanceFade=exp(-.046*path)*smoothstep(.27,1.58,d);
    tint=mix(tint,cam.water.xyz*.22,1.-exp(-.014*path));
    float opacity=density*b.ink.w*distanceFade;
    half4 layer=half4(float4(tint*opacity,opacity));
    return b.code.z==1. ? Layers{half4(0),layer} : Layers{layer,half4(0)};
}

struct Glint {float4 position [[position]];float4 ink;float2 uv;};
vertex Glint fiberVertex(uint i [[vertex_id]],uint j [[instance_id]],
                    const device Filament* runs [[buffer(0)]],constant Camera& cam [[buffer(3)]]){
    Filament f=runs[j];
    float3 p=toEye(f.start.xyz,cam),q=toEye(f.end.xyz,cam);
    float2 d=q.xy*p.z-p.xy*q.z;
    float2 dir=dot(d,d)<1.e-13?float2(1.,0.):normalize(d);
    float2 side=float2(dir.y,-dir.x);
    float2 uv=float2(i&1?1.:-1.,i&2?1.:-1.);
    float4 pos=clip(i&1?q:p,cam);
    float scale=max(.82f,f.start.w*cam.eye.w/960.);
    pos.xy+=(side*uv.y+dir*uv.x)*scale*2.*pos.w/cam.eye.w/float2(cam.right.w,1.);
    bool point=dot(d,d)<1.e-13;
    if(!point) uv.x=0.;
    float w=f.ink.w*exp(-.027*p.z);
    return {pos,float4(f.ink.xyz*w,w*.52),uv};
}
fragment Layers glint(Glint s [[stage_in]]){
    return {half4(s.ink*(1.-smoothstep(.10,1.,dot(s.uv,s.uv)))),half4(0)};
}
vertex Glint plankton(uint i [[vertex_id]],uint j [[instance_id]],constant Camera& cam [[buffer(3)]]){
    float k=float(j+1);
    float h=hash(k*1.85);
    float time=cam.look.w;
    float3 p=float3(h,hash(k*3.17),hash(k*7.83))*34.-17.;
    p+=float3(.41*sin(time*.12+k),.65*cos(.091*time+2.*k),.32*cos(time*.21+k));
    p-=cam.depth.xyz*(cam.water.w*20.4);
    p-=34.*round(p/34.);
    float3 v=toEye(p,cam);
    float4 pos=clip(v,cam);
    float2 uv=float2(i&1?1.:-1.,i&2?1.:-1.);
    float r=(.39+1.28*hash(11.*k))*(1.+3./max(.27f,v.z));
    float w=.33*smoothstep(.25,1.8,v.z)*(1.-smoothstep(10.,17.,length(p)));
    w*=.26+.74*hash(k*6.37);
    pos.xy+=uv*r*2.*pos.w/960./float2(cam.right.w,1.);
    return {pos,float4(float3(.55,.84,.99)*w,.04*w),uv};
}

struct Screen {float4 position [[position]];float2 st;};
vertex Screen full(uint i [[vertex_id]]){
    float2 st=float2((i<<1)&2,i&2);
    return {float4(st*2.-1.,0.,1.),st};
}
constexpr sampler linearFilter(coord::normalized,address::clamp_to_edge,filter::linear);
fragment half4 reduceGlow(Screen s [[stage_in]],texture2d<half> optical [[texture(0)]]){
    float2 uv=float2(s.st.x,1.-s.st.y);
    float2 d=1./float2(optical.get_width(),optical.get_height());
    half4 v=optical.sample(linearFilter,uv+d)+optical.sample(linearFilter,uv-d)
          +optical.sample(linearFilter,uv+float2(d.x,-d.y))+optical.sample(linearFilter,uv+float2(-d.x,d.y));
    return v*.25h;
}

float3 ocean(float3 ray,float time,constant Camera& cam){
    float3 water=cam.water.xyz*(.54+cam.water.xyz);
    float h=saturate(.51+.68*ray.y);
    float2 p=ray.xz/(1.13+ray.y*.62);
    float swell=noise(3.7*p+time*.011);
    float weave=noise(p*9.+swell*.66-time*.016);
    float3 sky=mix(cam.deep.xyz,water,.14+.30*h*h+.13*weave);
    float veil=noise(4.8*p+float2(.31*swell,.17*weave)-.014*time);
    sky+=water*(.04+.21*veil*veil)*h;
    // Light curtains refracted by the slowly moving surface.
    float3 sun=normalize(float3(-.47,.76,-.61));
    float sunward=saturate(.5+.5*dot(ray,sun));
    float2 offset=ray.xz+float2(.47,.61);
    float2 axis=offset*rsqrt(dot(offset,offset)+.0001);
    float2 caustic=axis*7.+.19*weave+.12*swell;
    float shafts=.72*noise(caustic+time*.023)+.28*noise(caustic*3.3-time*.034);
    float edge=mix(.26,pow(shafts,3.)+.22*pow(shafts,7.),smoothstep(.018,.17,length(offset)));
    float3 sheen=mix(cam.bright.xyz,cam.contrast.xyz,.16);
    sky+=sheen*(.81*edge+.012)*pow(h,1.4)*pow(sunward,3.);
    sky+=sheen*(.28+.48*swell)*pow(sunward,24.);
    float2 lattice=ray.xz/max(.13f,ray.y)*3.;
    float ripples=noise(lattice*float2(.87,2.1)+swell+.04*time);
    float film=band(ripples-.48,.086+.24*fwidth(ripples));
    sky+=sheen*(.14*film+.24*weave)*smoothstep(.32,.97,ray.y);
    return sky;
}
fragment half4 combine(Screen s [[stage_in]],constant Camera& cam [[buffer(3)]],
              texture2d<half,access::read> optical [[texture(0)]],texture2d<half> halo [[texture(1)]],
              texture2d<half,access::read> canopy [[texture(2)]]){
    float2 uv=s.st-.5;
    float3 ray=normalize(cam.look.xyz*cam.top.w+cam.right.xyz*uv.x*cam.right.w+cam.top.xyz*uv.y);
    float3 bg=ocean(ray,cam.look.w,cam);
    float4 host=float4(canopy.read(uint2(s.position.xy)));
    // Coloured membrane transmits more light in its own hue.
    float3 pigment=host.rgb/max(.0001f,host.a);
    float3 transmission=exp(-host.a*mix(float3(2.55),float3(.65),saturate(pigment*2.)));
    bg=bg*transmission+pigment*(1.-exp(-host.a));
    float4 layer=float4(optical.read(uint2(s.position.xy)));
    float3 bloom=float3(halo.sample(linearFilter,float2(s.st.x,1.-s.st.y)).rgb);
    float through=exp(-layer.a);
    float3 radiance=bg*through+layer.rgb*((1.-through)/max(.0001f,layer.a))+.245*bloom;
    radiance*=1.-.54*dot(uv,uv);
    float3 col=pow(saturate(1.-exp(-1.24*radiance)),float3(.59));
    col+=(hash2(s.position.xy)-.5)*.005;
    return half4(half3(col),1.h);
}
