#import "MetalPainter.hpp"
#import <Metal/Metal.h>
#include "MeshArchive.hpp"
#include "OceanPipelines.hpp"
#include <cstring>
#include <unistd.h>

using namespace pelagic;
namespace {
struct View { Float4 lens,fog,centre,edge; simd_uint4 tiles; Float4 sun,up;
    simd_uint4 counts;
    Float4 casters[8], emission[8];
    PulseLight pulses[8]; Float4 giants[2]; };
struct Animal {
    Float4 originScale,axes[3],body,bright,accent,state,flex;
    SwimPose sections;
    Float4 response,organ,core;
};
static_assert(sizeof(CurrentVertex)==2*sizeof(Float4));
// Cull only the mesh. A swimmer outside the frustum can still cast light
// into it. Bound each pose over the sections touched by the rest mesh.
double visibleRadius(const Medusa& a,const Frame& frame) {
    const Vec3 p=a.centre;
    double x=frame.width/(2*frame.focal),y=frame.height/(2*frame.focal);
    double margin=std::max({frame.nearPlane-p.z,
        (std::abs(p.x)-x*p.z)/std::sqrt(1+x*x),
        (std::abs(p.y)-y*p.z)/std::sqrt(1+y*y)})/a.scale;
    // Only distant batches use a sphere again during GPU compaction.
    if(margin<=1. && a.detail!=Detail::distant) return a.scale;
    // Rest radius <= .855 * (1 + .145 + .115 + .085). The inner
    // inclusions including their free movement fit inside that envelope.
    float stretch=1,shift=0;
    constexpr int bottom=int((-.85f-optics::sectionBottom)*optics::sectionRate);
    const auto& pose=frame.poses[a.poseIndex];
    for(int i=bottom;i<optics::sectionCount;++i) {
        auto m=pose[i].radial;
        auto z=pose[i].current.x;
        stretch=std::max(stretch,m.x*m.x+m.y*m.y);
        shift=std::max(shift,m.z*m.z+m.w*m.w+z*z);
    }
    // Flex can expand the xy radius, shift z, then the five sinusoidal
    // shears move a point by at most length(.240,.155,.198).
    double pull=1.15*1.15*std::max(0.f,-simd_reduce_min(a.flex));
    double lift=1.15*1.15*.32*std::max(double(simd_reduce_max(a.flex)),pull);
    double bound=(1.15*std::sqrt(stretch)+std::sqrt(shift))*(1+pull)+lift+.35;
    return margin>bound?0.:bound*a.scale;
}
struct Target { id<MTLTexture> image=nil, multisample=nil; };
struct ResidentPipelines {
    id<MTLRenderPipelineState> batch=nil, nearby=nil, nearbyResident=nil, water=nil;
    id<MTLRenderPipelineState> hostShell=nil, hostWater=nil;
};
struct FrameUpload {
    id<MTLBuffer> buffer=nil;
    dispatch_semaphore_t available=dispatch_semaphore_create(1);
};
static_assert(sizeof(SurfaceVertex)==48 && sizeof(optics::Section)==32);
static_assert(offsetof(Animal,sections)==9*sizeof(Float4));

Target target(id<MTLDevice> device,MTLPixelFormat format,NSUInteger w,NSUInteger h,NSUInteger samples) {
    auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format width:w height:h mipmapped:NO];
    desc.usage=MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    desc.storageMode=MTLStorageModePrivate;
    Target t;
    t.image=[device newTextureWithDescriptor:desc];
    if(samples>1) {
        desc.usage=MTLTextureUsageRenderTarget;
        desc.textureType=MTLTextureType2DMultisample;
        desc.sampleCount=samples;
        if(@available(macOS 11.0,*)) {
            if([device supportsFamily:MTLGPUFamilyApple1]) desc.storageMode=MTLStorageModeMemoryless;
        }
        t.multisample=[device newTextureWithDescriptor:desc];
    }
    return t;
}
void attach(MTLRenderPassColorAttachmentDescriptor *a,const Target& t) {
    a.texture=t.multisample ?: t.image;
    a.resolveTexture=t.multisample?t.image:nil;
    a.loadAction=MTLLoadActionClear;
    a.storeAction=t.multisample?MTLStoreActionMultisampleResolve:MTLStoreActionStore;
    a.clearColor=MTLClearColorMake(0,0,0,0);
}

id<MTLRenderPipelineState> pipeline(id<MTLDevice> device,id<MTLLibrary> library,Stage stage,
                                    NSUInteger samples,id<MTLBinaryArchive> archive,bool depth=false) {
    auto d=oceanPipeline(library,stage,samples,depth);
    if(!d) return nil;
    if(archive) d.binaryArchives=@[archive];
    NSError *error=nil;
    auto result=[device newRenderPipelineStateWithDescriptor:d error:&error];
    if(!result) NSLog(@"%@",error);
    return result;
}


}

@implementation MetalPainter {
    CAMetalLayer *_layer;
    id<MTLBuffer> _meshBuffer;
    MeshDirectory _meshDirectory;
    id<MTLDevice> _device;
    id<MTLCommandQueue> _queue;
    id<MTLRenderPipelineState> _medusa, _track, _composite, _sky, _signals, _scattering;
    id<MTLRenderPipelineState> _visibility, _analogue;
    Target _live, _echo[2], _wake[2];
    unsigned _readEcho, _epoch;
    double _echoTime;
    bool _hasEcho;
    id<MTLDepthStencilState> _writeBarrier, _testBarrier;
    id<MTLTexture> _barrier;
    id<MTLComputePipelineState> _reduce, _compact;
    id<MTLLibrary> _residentLibrary;
    id<MTLBinaryArchive> _archive;
    ResidentPipelines _residents;
    std::array<FrameUpload,3> _uploads;
    size_t _nextUpload;
    NSUInteger _samples;
    Target _atmosphere, _light, _density, _skin, _flow, _background, _wall, _weights, _owners;
}
- (instancetype)initWithLayer:(CAMetalLayer *)layer {
    self=[super init];
    if(!self) return nil;
    _device=MTLCreateSystemDefaultDevice();
    if(!_device) return nil;
    _queue=[_device newCommandQueue];
    _samples=[_device supportsTextureSampleCount:4]?4:1;
    NSURL *url=[NSBundle.mainBundle URLForResource:@"Ocean" withExtension:@"metallib"];
    id<MTLLibrary> lib=url?[_device newLibraryWithURL:url error:nullptr]:nil;
    if(lib) {
        auto descriptor=[MTLBinaryArchiveDescriptor new];
        descriptor.url=url;
        _archive=[_device newBinaryArchiveWithDescriptor:descriptor error:nullptr];
    }
    if(!lib || ![self prepareOpeningPipelines:lib]) {
        _archive=nil;
        NSError *error=nil;
        lib=oceanSourceLibrary(_device,NSBundle.mainBundle.resourceURL,&error);
        if(!lib || ![self prepareOpeningPipelines:lib]) { NSLog(@"Cannot load ocean shaders: %@",error); return nil; }
    }
    if(@available(macOS 11.0,*)) {
        if([_device supportsFamily:MTLGPUFamilyApple7]) {
            if(_archive) [self prepareResidentPipelines:lib];
            else _residentLibrary=lib;
        }
    }
    NSURL *archiveURL=[NSBundle.mainBundle URLForResource:@"Medusae" withExtension:@"mesh"];
    NSData *archive=archiveURL?[NSData dataWithContentsOfURL:archiveURL options:NSDataReadingMappedAlways error:nullptr]:nil;
    if(archive.length<sizeof(_meshDirectory)) return nil;
    [archive getBytes:&_meshDirectory length:sizeof(_meshDirectory)];
    for(const auto& family:_meshDirectory) for(const auto& mesh:family) {
        if(!mesh.vertexCount || !mesh.shellCount || mesh.shellCount>=mesh.indexCount ||
           mesh.vertexOffset+size_t(mesh.vertexCount)*sizeof(SurfaceVertex)>archive.length ||
           mesh.indexOffset+size_t(mesh.indexCount)*mesh.indexStride()>archive.length) return nil;
    }
    NSUInteger page=getpagesize();
    if(uintptr_t(archive.bytes)%page==0 && archive.length%page==0) {
        // Hold the file mapping until Metal releases the last use of its bytes.
        _meshBuffer=[_device newBufferWithBytesNoCopy:const_cast<void*>(archive.bytes) length:archive.length
            options:MTLResourceStorageModeShared deallocator:^(void*,NSUInteger){ (void)[archive length]; }];
    }
    if(!_meshBuffer) _meshBuffer=[_device newBufferWithBytes:archive.bytes length:archive.length options:MTLResourceStorageModeShared];
    if(!_meshBuffer) return nil;
    _layer=layer;
    layer.device=_device;
    layer.pixelFormat=MTLPixelFormatBGRA8Unorm;
    auto space=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    layer.colorspace=space;
    CGColorSpaceRelease(space);
    return self;
}
- (BOOL)prepareOpeningPipelines:(id<MTLLibrary>)lib {
    if(!getenv("PELAGIC_REFERENCE")) {
        _visibility=pipeline(_device,lib,Stage::visibility,_samples,_archive);
        auto desc=[MTLDepthStencilDescriptor new];
        desc.depthWriteEnabled=YES;
        desc.depthCompareFunction=MTLCompareFunctionAlways;
        _writeBarrier=[_device newDepthStencilStateWithDescriptor:desc];
        desc.depthWriteEnabled=NO;
        desc.depthCompareFunction=MTLCompareFunctionGreaterEqual;
        _testBarrier=[_device newDepthStencilStateWithDescriptor:desc];
        if(!_writeBarrier || !_testBarrier) _visibility=nil;
    }
    if(_visibility) {
        auto kernel=[&](NSString* name) -> id<MTLComputePipelineState> {
            auto function=[lib newFunctionWithName:name];
            return function?[_device newComputePipelineStateWithFunction:function error:nullptr]:nil;
        };
        _reduce=kernel(@"reduceWalls");
        _compact=kernel(@"compactShoals");
    }
    _medusa=pipeline(_device,lib,Stage::medusa,_samples,_archive,_visibility!=nil);
    _track=pipeline(_device,lib,Stage::currents,_samples,_archive);
    _signals=pipeline(_device,lib,Stage::signals,_samples,_archive);
    _composite=pipeline(_device,lib,Stage::composite,_samples,_archive);
    _scattering=pipeline(_device,lib,Stage::scattering,_samples,_archive);
    _analogue=pipeline(_device,lib,Stage::analogue,1,_archive);
    _sky=pipeline(_device,lib,Stage::sky,_samples,_archive);
    return _analogue && _scattering && _medusa && _track && _signals && _composite && _sky;
}
- (void)prepareResidentPipelines:(id<MTLLibrary>)lib {
    ResidentPipelines ready;
    ready.hostShell=pipeline(_device,lib,Stage::hostShell,_samples,_archive,_visibility!=nil);
    ready.hostWater=pipeline(_device,lib,Stage::hostWater,_samples,_archive,_visibility!=nil);
    ready.water=pipeline(_device,lib,Stage::water,_samples,_archive,_visibility!=nil);
    ready.batch=pipeline(_device,lib,Stage::resident,_samples,_archive,_visibility!=nil);
    ready.nearby=pipeline(_device,lib,Stage::nearby,_samples,_archive,_visibility!=nil);
    ready.nearbyResident=pipeline(_device,lib,Stage::nearbyResident,_samples,_archive,_visibility!=nil);
    @synchronized(self) { _residents=ready; }
}
- (BOOL)encodeFrame:(const Frame&)frame into:(id<MTLTexture>)output commandBuffer:(id<MTLCommandBuffer>)cmd {
    // The general pipeline draws the full scene while the specialized
    // pipelines compile. Start that work once the GPU has the opening frame.
    id<MTLLibrary> lib=_residentLibrary;
    if(lib) {
        _residentLibrary=nil;
        [cmd addScheduledHandler:^(id<MTLCommandBuffer> buffer) {
            dispatch_async(dispatch_get_global_queue(QOS_CLASS_UTILITY,0), ^{
                @autoreleasepool { [self prepareResidentPipelines:lib]; }
            });
        }];
    }
    ResidentPipelines residents;
    @synchronized(self) { residents=_residents; }
    // Keep one shared upload buffer per frame in flight. A buffer becomes
    // writable again only after Metal has finished reading that frame.
    auto& slot=_uploads[_nextUpload];
    _nextUpload=(_nextUpload+1)%_uploads.size();
    dispatch_semaphore_t available=slot.available;
    dispatch_semaphore_wait(available,DISPATCH_TIME_FOREVER);
    size_t bytes=frame.animals.size()*sizeof(Animal);
    auto reserve=[&](size_t length) {
        size_t offset=(bytes+255)&~size_t(255);
        bytes=offset+length;
        return offset;
    };
    using Args=MTLDrawIndexedPrimitivesIndirectArguments;
    constexpr size_t drawCount=shapeCount*2*3;
    static_assert(sizeof(Args)==5*sizeof(uint32_t));
    bool compact=_reduce.threadExecutionWidth==32 && _compact.threadExecutionWidth==32
              && !frame.animals.empty() && frame.width==output.width && frame.height==output.height;
    auto remap=reserve(std::max(size_t(1),frame.animals.size())*sizeof(uint32_t));
    auto bounds=reserve(compact?frame.animals.size()*sizeof(Float4):0);
    auto draws=reserve(compact?drawCount*sizeof(Args):0);
    size_t columns=(output.width+7)/8,rows=(output.height+7)/8;
    auto blocks=reserve(compact?columns*rows*sizeof(float):0);
    auto skies=reserve(frame.skies.size()*sizeof(optics::BellSky));
    auto tiles=reserve(frame.skyTiles.size()*sizeof(optics::SkyTile));
    auto indices=reserve(frame.skyIndices.size()*sizeof(unsigned));
    auto currents=reserve(frame.currents.size()*sizeof(CurrentVertex));
    auto signals=reserve(frame.signals.size()*sizeof(optics::Trace));
    if(!slot.buffer || bytes>slot.buffer.length) {
        constexpr size_t page=65536;
        size_t capacity=(std::max(bytes,size_t(1))+page-1)/page*page;
        slot.buffer=[_device newBufferWithLength:capacity options:MTLResourceStorageModeShared];
    }
    if(!slot.buffer) { dispatch_semaphore_signal(available); return NO; }
    [cmd addCompletedHandler:^(id<MTLCommandBuffer>){ dispatch_semaphore_signal(available); }];
    auto buffer=slot.buffer;
    auto memory=static_cast<uint8_t*>(buffer.contents);
    auto upload=[&](size_t offset,const auto& values) {
        if(!values.empty()) std::memcpy(memory+offset,values.data(),values.size()*sizeof(values.front()));
    };
    upload(skies,frame.skies);
    upload(tiles,frame.skyTiles);
    upload(indices,frame.skyIndices);
    upload(currents,frame.currents);
    upload(signals,frame.signals);
    if(!_light.image || _light.image.width!=output.width || _light.image.height!=output.height) {
        if(_visibility) {
            auto depth=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatDepth32Float
                                      width:output.width height:output.height mipmapped:NO];
            depth.usage=MTLTextureUsageRenderTarget;
            depth.storageMode=MTLStorageModePrivate;
            if(@available(macOS 11.0,*)) {
                if([_device supportsFamily:MTLGPUFamilyApple1]) depth.storageMode=MTLStorageModeMemoryless;
            }
            if(_samples>1) depth.textureType=MTLTextureType2DMultisample;
            depth.sampleCount=_samples;
            _barrier=[_device newTextureWithDescriptor:depth];
            if(!_barrier) return NO;
        }
        _hasEcho=false;
        for(auto& bank:_wake) bank=target(_device,MTLPixelFormatRGBA16Float,(output.width+3)/4,(output.height+3)/4,1);
        if(!_wake[0].image || !_wake[1].image) return NO;
        _atmosphere=target(_device,MTLPixelFormatRGBA16Float,(output.width+3)/4,(output.height+3)/4,1);
        _light=target(_device,MTLPixelFormatRGBA16Float,output.width,output.height,_samples);
        _owners=target(_device,MTLPixelFormatRGBA8Uint,output.width,output.height,1);
        _weights=target(_device,MTLPixelFormatRGBA16Float,output.width,output.height,1);
        _wall=target(_device,MTLPixelFormatRGBA32Float,output.width,output.height,1);
        _background=target(_device,MTLPixelFormatRGBA16Float,output.width,output.height,1);
        _skin=target(_device,MTLPixelFormatRGBA16Float,output.width,output.height,_samples);
        _flow=target(_device,MTLPixelFormatBGRA8Unorm,output.width,output.height,1);
        _density=target(_device,MTLPixelFormatRGBA16Float,output.width,output.height,_samples);
    }
    View view{{float(2*frame.focal/frame.width),float(2*frame.focal/frame.height),float(frame.width),float(frame.height)},
              pack(frame.fog,frame.nearPlane),pack(frame.waterCentre,frame.openWater),pack(frame.waterEdge),
              {frame.skyColumns,frame.skyRows,unsigned(frame.residentSignals),0},pack(frame.light,frame.waterTime),pack(frame.upInView,frame.shadow),{},{},{},{},{frame.giants[0],frame.giants[1]}};
    view.counts.w=frame.vivid?1u:0u;
    // Bound the fragment cost. Keep nearby, large silhouettes and the strongest pulses.
    double scores[8]={};
    for(const auto& a:frame.animals) {
        if(a.interior>0 || a.opacity<.1 || a.centre.z<a.scale || a.passage) continue;
        double score=a.scale*a.opacity/a.centre.z;
        if(score<.025) continue;
        unsigned i=0;
        while(i<8 && scores[i]>=score) ++i;
        if(i==8) continue;
        for(unsigned j=7;j>i;--j) {
            scores[j]=scores[j-1];
            view.casters[j]=view.casters[j-1];
            view.emission[j]=view.emission[j-1];
        }
        scores[i]=score;
        view.casters[i]=pack(a.centre,.78*a.scale*a.opacity);
        double activity=std::clamp(.65*a.received+.35*a.emitted,0.,1.);
        view.emission[i]=pack(a.colour.bright,(.22+.51*activity)*a.opacity);
        view.counts.x=std::min(8u,view.counts.x+1);
    }
    for(auto pulse:frame.pulses) {
        unsigned i=0;
        while(i<view.counts.y && view.pulses[i].radiance.w>=pulse.radiance.w) ++i;
        if(i==8) continue;
        for(unsigned j=7;j>i;--j) view.pulses[j]=view.pulses[j-1];
        view.pulses[i]=pulse;
        view.counts.y=std::min(8u,view.counts.y+1);
    }
    auto skyPass=[MTLRenderPassDescriptor renderPassDescriptor];
    attach(skyPass.colorAttachments[0],_background);
    attach(skyPass.colorAttachments[1],_wall);
    attach(skyPass.colorAttachments[2],_weights);
    attach(skyPass.colorAttachments[3],_owners);
    auto backdrop=[cmd renderCommandEncoderWithDescriptor:skyPass];
    if(!frame.skies.empty()) {
        [backdrop setRenderPipelineState:_sky];
        [backdrop setFragmentBuffer:buffer offset:tiles atIndex:1];
        [backdrop setFragmentBuffer:buffer offset:indices atIndex:3];
        [backdrop setFragmentBuffer:buffer offset:skies atIndex:0];
        [backdrop setFragmentBytes:&view length:sizeof(view) atIndex:2];
        [backdrop drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    }
    [backdrop endEncoding];
    struct Batch { size_t first=0, count=0; bool ordinary=true; };
    std::array<Batch,shapeCount*2*3> batches{};
    auto batchIndex=[](const Medusa& a){return (a.shape+(a.passage?shapeCount:0))*3+int(a.detail);};
    std::vector<std::pair<const Medusa*,double>> visible;
    visible.reserve(frame.animals.size());
    for(const auto& a:frame.animals) {
        double radius=visibleRadius(a,frame);
        if(!radius) continue;
        visible.emplace_back(&a,radius);
        ++batches[batchIndex(a)].count;
    }
    size_t total=0;
    for(auto& batch:batches) {
        batch.first=total;
        total+=batch.count;
        batch.count=0;
    }
    auto* instances=reinterpret_cast<Animal*>(memory);
    for(auto [swimmer,radius]:visible) {
        const Medusa& a=*swimmer;
        auto& batch=batches[batchIndex(a)];
        batch.ordinary &= !a.foreground && a.interior==0.;
        size_t id=batch.first+batch.count++;
        if(compact) {
            reinterpret_cast<uint32_t*>(memory+remap)[id]=uint32_t(id);
            reinterpret_cast<Float4*>(memory+bounds)[id]=pack(a.centre,radius);
        }
        instances[id]={pack(a.centre,a.scale),{pack(a.axes[0],a.foreground),pack(a.axes[1],a.received),pack(a.axes[2],a.emitted)},
            pack(a.colour.water,a.observation),pack(a.colour.bright,a.interior),pack(a.colour.contrast,a.wallOwner),
            {float(a.opacity),float(bellLobes(a.shape)),float(a.drift),float(a.worldPhase)},a.flex,frame.poses[a.poseIndex],
            {float(a.answerAge),float(a.answerAngle),float(a.chorus),float(a.passage)},a.organ,a.core};
    }
    if(compact) {
        auto args=reinterpret_cast<Args*>(memory+draws);
        for(size_t i=0;i<drawCount;++i) {
            const auto& b=batches[i];
            bool filter=b.ordinary && i%3==int(Detail::distant);
            args[i]={_meshDirectory[i/3][i%3].indexCount,filter?uint32_t(b.count):0u,0,0,uint32_t(b.first)};
        }
        auto reduce=[cmd computeCommandEncoder];
        [reduce setComputePipelineState:_reduce];
        [reduce setTexture:_wall.image atIndex:0];
        [reduce setTexture:_weights.image atIndex:1];
        [reduce setBuffer:buffer offset:blocks atIndex:0];
        [reduce dispatchThreadgroups:MTLSizeMake(columns,rows,1) threadsPerThreadgroup:MTLSizeMake(32,1,1)];
        [reduce endEncoding];
        auto filter=[cmd computeCommandEncoder];
        [filter setComputePipelineState:_compact];
        [filter setBuffer:buffer offset:draws atIndex:0];
        [filter setBuffer:buffer offset:bounds atIndex:1];
        [filter setBuffer:buffer offset:remap atIndex:2];
        [filter setBuffer:buffer offset:blocks atIndex:3];
        [filter setBytes:&view length:sizeof(view) atIndex:4];
        [filter dispatchThreadgroups:MTLSizeMake(drawCount,1,1) threadsPerThreadgroup:MTLSizeMake(32,1,1)];
        [filter endEncoding];
        view.counts.z=1;
    }
    auto pass=[MTLRenderPassDescriptor renderPassDescriptor];
    attach(pass.colorAttachments[0],_light);
    attach(pass.colorAttachments[1],_density);
    attach(pass.colorAttachments[2],_skin);
    if(_visibility) {
        pass.depthAttachment.texture=_barrier;
        pass.depthAttachment.loadAction=MTLLoadActionDontCare;
        pass.depthAttachment.storeAction=MTLStoreActionDontCare;
    }
    auto enc=[cmd renderCommandEncoderWithDescriptor:pass];
    if(_visibility) {
        [enc setRenderPipelineState:_visibility];
        [enc setDepthStencilState:_writeBarrier];
        [enc setFragmentTexture:_wall.image atIndex:0];
        [enc setFragmentTexture:_weights.image atIndex:1];
        [enc setFragmentBytes:&view length:sizeof(view) atIndex:2];
        [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        [enc setDepthStencilState:_testBarrier];
    }
    [enc setRenderPipelineState:_medusa];
    [enc setFragmentTexture:_wall.image atIndex:0];
    [enc setFragmentTexture:_weights.image atIndex:1];
    [enc setFragmentTexture:_owners.image atIndex:2];
    [enc setVertexBytes:&view length:sizeof(view) atIndex:2];
    [enc setFragmentBytes:&view length:sizeof(view) atIndex:2];
    [enc setVertexBuffer:buffer offset:0 atIndex:1];
    [enc setVertexBuffer:buffer offset:remap atIndex:3];
    [enc setFragmentBuffer:buffer offset:0 atIndex:1];
    for(size_t i=0;i<batches.size();++i) {
        const auto& batch=batches[i];
        if(!batch.count) continue;
        const auto& mesh=_meshDirectory[i/3][i%3];
        auto indexType=mesh.indexStride()==2?MTLIndexTypeUInt16:MTLIndexTypeUInt32;
        [enc setVertexBuffer:_meshBuffer offset:mesh.vertexOffset atIndex:0];
        // Distant shoals share a draw. A nearby swimmer covers enough pixels
        // to amortize binding one uniform material for all of its fragments.
        bool nearby=residents.water && residents.nearby && residents.nearbyResident && i%3!=int(Detail::distant);
        // Passage meshes have neither inclusions nor the player skin target.
        bool host=i/3>=shapeCount && residents.hostShell && residents.hostWater;
        size_t count=nearby?1:batch.count;
        for(size_t first=batch.first;first<batch.first+batch.count;first+=count) {
            // An enclosing passage can see through its own wall. It must
            // retain the full ownership-aware shader test.
            if(_visibility) {
                bool bypass=nearby?instances[first].bright.w>0:!batch.ordinary;
                [enc setDepthStencilState:bypass?nil:_testBarrier];
            }
            if(nearby) {
                const Animal& a=instances[first];
                bool ordinary=a.bright.w==0.f && a.axes[0].w==0.f;
                [enc setRenderPipelineState:host?residents.hostShell:(ordinary?residents.nearbyResident:residents.nearby)];
                [enc setFragmentBufferOffset:first*sizeof(Animal) atIndex:1];
            } else {
                [enc setRenderPipelineState:batch.ordinary && residents.batch?residents.batch:_medusa];
                [enc setFragmentBufferOffset:0 atIndex:1];
            }
            if(compact && batch.ordinary && i%3==int(Detail::distant)) {
                [enc drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexType:indexType
                               indexBuffer:_meshBuffer indexBufferOffset:mesh.indexOffset
                            indirectBuffer:buffer indirectBufferOffset:draws+i*sizeof(Args)];
                continue;
            }
            [enc drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:(nearby?mesh.shellCount:mesh.indexCount) indexType:indexType
                           indexBuffer:_meshBuffer indexBufferOffset:mesh.indexOffset instanceCount:count
                            baseVertex:0 baseInstance:first];
            if(nearby) {
                if(_visibility) [enc setDepthStencilState:_testBarrier];
                [enc setRenderPipelineState:host?residents.hostWater:residents.water];
                [enc drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:mesh.indexCount-mesh.shellCount
                                 indexType:indexType indexBuffer:_meshBuffer
                         indexBufferOffset:mesh.indexOffset+mesh.shellCount*mesh.indexStride()
                             instanceCount:1 baseVertex:0 baseInstance:first];
            }
        }
    }
    [enc endEncoding];
    auto flowPass=[MTLRenderPassDescriptor renderPassDescriptor];
    attach(flowPass.colorAttachments[0],_flow);
    auto flow=[cmd renderCommandEncoderWithDescriptor:flowPass];
    {
        [flow setFragmentBytes:&view length:sizeof(view) atIndex:2];
        [flow setVertexBytes:&view length:sizeof(view) atIndex:2];
        [flow setFragmentTexture:_wall.image atIndex:0];
        [flow setFragmentTexture:_weights.image atIndex:1];
        [flow setFragmentTexture:_density.image atIndex:2];
    }
    if(!frame.currents.empty()) {
        [flow setRenderPipelineState:_track];
        [flow setVertexBuffer:buffer offset:currents atIndex:0];
        [flow drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:frame.currents.size()];
    }
    if(frame.residentSignals) {
        [flow setRenderPipelineState:_signals];
        [flow setVertexBuffer:buffer offset:signals atIndex:0];
        [flow setFragmentBuffer:buffer offset:signals atIndex:0];
        [flow drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4 instanceCount:frame.residentSignals];
    }
    [flow endEncoding];
    // Low-frequency light transport is independent of the number of
    // overlapping membranes. Keep the actual scene and signals full size.
    bool tape=frame.analogue;
    if(tape && (!_live.image || _live.image.width!=output.width || _live.image.height!=output.height)) {
        _hasEcho=false;
        _live=target(_device,MTLPixelFormatBGRA8Unorm,output.width,output.height,1);
        for(auto& bank:_echo)
            bank=target(_device,MTLPixelFormatRG16Float,output.width,output.height,1);
        if(!_echo[0].image || !_echo[1].image) _live={};
    }
    tape=tape && _live.image;
    // Only the private video input carries feedback gain in alpha.
    view.tiles.w=tape?1u:0u;
    double elapsed=frame.waterTime-_echoTime;
    bool valid=_hasEcho && frame.feedbackEpoch==_epoch && elapsed>=0 && elapsed<.5;
    Float4 timing={float(frame.waterTime),valid?float(elapsed):0.f,valid?1.f:0.f,0.f};
    timing.w=tape?1.f:0.f;
    auto waterPass=[MTLRenderPassDescriptor renderPassDescriptor];
    attach(waterPass.colorAttachments[0],_atmosphere);
    attach(waterPass.colorAttachments[1],_wake[1-_readEcho]);
    auto water=[cmd renderCommandEncoderWithDescriptor:waterPass];
    [water setFragmentTexture:_wake[_readEcho].image atIndex:4];
    [water setFragmentBytes:&frame.tide length:sizeof(frame.tide) atIndex:3];
    [water setFragmentBytes:&timing length:sizeof(timing) atIndex:0];
    [water setFragmentBytes:frame.horizon length:sizeof(frame.horizon) atIndex:1];
    [water setRenderPipelineState:_scattering];
    [water setFragmentBytes:&view length:sizeof(view) atIndex:2];
    [water setFragmentTexture:_skin.image atIndex:0];
    [water setFragmentTexture:_light.image atIndex:1];
    [water setFragmentTexture:_density.image atIndex:2];
    [water setFragmentTexture:_wall.image atIndex:3];
    [water drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [water endEncoding];
    auto finalPass=[MTLRenderPassDescriptor renderPassDescriptor];
    finalPass.colorAttachments[0].texture=tape?_live.image:output;
    finalPass.colorAttachments[0].loadAction=MTLLoadActionDontCare;
    finalPass.colorAttachments[0].storeAction=MTLStoreActionStore;
    auto screen=[cmd renderCommandEncoderWithDescriptor:finalPass];
    [screen setRenderPipelineState:_composite];
    [screen setFragmentBytes:&view length:sizeof(view) atIndex:2];
    [screen setFragmentTexture:_light.image atIndex:0];
    [screen setFragmentTexture:_density.image atIndex:1];
    [screen setFragmentTexture:_background.image atIndex:2];
    [screen setFragmentTexture:_wall.image atIndex:3];
    [screen setFragmentTexture:_skin.image atIndex:4];
    [screen setFragmentTexture:_flow.image atIndex:5];
    [screen setFragmentTexture:_atmosphere.image atIndex:6];
    [screen drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    if(frame.signals.size()>frame.residentSignals) {
        [screen setVertexBytes:&view length:sizeof(view) atIndex:2];
        [screen setFragmentTexture:_wall.image atIndex:0];
        [screen setFragmentTexture:_weights.image atIndex:1];
        [screen setFragmentTexture:_density.image atIndex:2];
    }
    if(frame.signals.size()>frame.residentSignals) {
        [screen setRenderPipelineState:_signals];
        [screen setVertexBuffer:buffer offset:signals atIndex:0];
        [screen setFragmentBuffer:buffer offset:signals atIndex:0];
        [screen drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4 instanceCount:frame.signals.size()-frame.residentSignals baseInstance:frame.residentSignals];
    }
    [screen endEncoding];
    if(!tape) {
        _hasEcho=false;
        return YES;
    }
    // Store only the two decaying signal channels. Scanlines and tape
    // noise belong to the monitor and must never amplify in the loop.
    auto videoPass=[MTLRenderPassDescriptor renderPassDescriptor];
    videoPass.colorAttachments[0].texture=output;
    videoPass.colorAttachments[0].loadAction=MTLLoadActionDontCare;
    videoPass.colorAttachments[0].storeAction=MTLStoreActionStore;
    attach(videoPass.colorAttachments[1],_echo[1-_readEcho]);
    auto video=[cmd renderCommandEncoderWithDescriptor:videoPass];
    [video setRenderPipelineState:_analogue];
    [video setFragmentTexture:_live.image atIndex:0];
    [video setFragmentTexture:_echo[_readEcho].image atIndex:1];
    [video setFragmentTexture:_wake[1-_readEcho].image atIndex:2];
    [video setFragmentBytes:&view.centre length:sizeof(view.centre) atIndex:1];
    uint32_t vivid=view.counts.w;
    [video setFragmentBytes:&vivid length:sizeof(vivid) atIndex:2];
    [video setFragmentBytes:&frame.tide length:sizeof(frame.tide) atIndex:3];
    [video setFragmentBytes:&timing length:sizeof(timing) atIndex:0];
    [video drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [video endEncoding];
    if(!valid || elapsed>0) _readEcho=1-_readEcho;
    _epoch=frame.feedbackEpoch;
    _echoTime=frame.waterTime;
    _hasEcho=true;
    return YES;
}
- (BOOL)draw:(const Frame&)frame {
    CGSize size=CGSizeMake(std::max(1.,std::round(frame.width)),std::max(1.,std::round(frame.height)));
    if(!CGSizeEqualToSize(_layer.drawableSize,size)) _layer.drawableSize=size;
    auto drawable=[_layer nextDrawable];
    if(!drawable) return NO;
    auto cmd=[_queue commandBuffer];
    if(!cmd || ![self encodeFrame:frame into:drawable.texture commandBuffer:cmd]) return NO;
    [cmd presentDrawable:drawable];
    [cmd commit];
    return YES;
}
@end
