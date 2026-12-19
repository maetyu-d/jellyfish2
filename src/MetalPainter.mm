#import "MetalPainter.hpp"
#import <Metal/Metal.h>
#include "MeshArchive.hpp"
#include "OceanPipelines.hpp"
#include <cstring>
#include <unistd.h>

using namespace pelagic;
namespace {
struct View { Float4 lens,fog,centre,edge; simd_uint4 tiles; Float4 sun; };
struct Animal {
    Float4 originScale,axes[3],body,bright,accent,state,flex;
    SwimPose sections;
};
static_assert(sizeof(CurrentVertex)==2*sizeof(Float4));
struct Target { id<MTLTexture> image=nil, multisample=nil; };
struct ResidentPipelines {
    id<MTLRenderPipelineState> batch=nil, nearby=nil, nearbyResident=nil;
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
                                    NSUInteger samples,id<MTLBinaryArchive> archive) {
    auto d=oceanPipeline(library,stage,samples);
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
    id<MTLRenderPipelineState> _medusa, _track, _composite, _sky, _signals;
    id<MTLLibrary> _residentLibrary;
    id<MTLBinaryArchive> _archive;
    ResidentPipelines _residents;
    std::array<FrameUpload,3> _uploads;
    size_t _nextUpload;
    NSUInteger _samples;
    Target _light, _density, _background, _wall, _weights, _owners;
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
        if(!mesh.vertexCount || !mesh.indexCount ||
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
    _medusa=pipeline(_device,lib,Stage::medusa,_samples,_archive);
    _track=pipeline(_device,lib,Stage::currents,_samples,_archive);
    _signals=pipeline(_device,lib,Stage::signals,_samples,_archive);
    _composite=pipeline(_device,lib,Stage::composite,_samples,_archive);
    _sky=pipeline(_device,lib,Stage::sky,_samples,_archive);
    return _medusa && _track && _signals && _composite && _sky;
}
- (void)prepareResidentPipelines:(id<MTLLibrary>)lib {
    ResidentPipelines ready;
    ready.batch=pipeline(_device,lib,Stage::resident,_samples,_archive);
    ready.nearby=pipeline(_device,lib,Stage::nearby,_samples,_archive);
    ready.nearbyResident=pipeline(_device,lib,Stage::nearbyResident,_samples,_archive);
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
        _light=target(_device,MTLPixelFormatRGBA16Float,output.width,output.height,_samples);
        _owners=target(_device,MTLPixelFormatRGBA8Uint,output.width,output.height,1);
        _weights=target(_device,MTLPixelFormatRGBA16Float,output.width,output.height,1);
        _wall=target(_device,MTLPixelFormatRGBA32Float,output.width,output.height,1);
        _background=target(_device,MTLPixelFormatRGBA16Float,output.width,output.height,1);
        _density=target(_device,MTLPixelFormatRG16Float,output.width,output.height,_samples);
    }
    View view{{float(2*frame.focal/frame.width),float(2*frame.focal/frame.height),float(frame.width),float(frame.height)},
              pack(frame.fog,frame.nearPlane),pack(frame.waterCentre),pack(frame.waterEdge),
              {frame.skyColumns,frame.skyRows,unsigned(frame.residentSignals),0},pack(frame.light)};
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
    for(const auto& a:frame.animals) ++batches[batchIndex(a)].count;
    size_t total=0;
    for(auto& batch:batches) {
        batch.first=total;
        total+=batch.count;
        batch.count=0;
    }
    auto* instances=reinterpret_cast<Animal*>(memory);
    for(const Medusa& a:frame.animals) {
        auto& batch=batches[batchIndex(a)];
        batch.ordinary &= !a.foreground && a.interior==0.;
        instances[batch.first+batch.count++]={pack(a.centre,a.scale),{pack(a.axes[0],a.foreground),pack(a.axes[1]),pack(a.axes[2])},
            pack(a.colour.water,a.observation),pack(a.colour.bright,a.interior),pack(a.colour.contrast,a.wallOwner),
            {float(a.opacity),float(bellLobes(a.shape)),float(a.drift),float(a.worldPhase)},a.flex,frame.poses[a.poseIndex]};
    }
    auto pass=[MTLRenderPassDescriptor renderPassDescriptor];
    attach(pass.colorAttachments[0],_light);
    attach(pass.colorAttachments[1],_density);
    auto enc=[cmd renderCommandEncoderWithDescriptor:pass];
    [enc setRenderPipelineState:_medusa];
    [enc setFragmentTexture:_wall.image atIndex:0];
    [enc setFragmentTexture:_weights.image atIndex:1];
    [enc setFragmentTexture:_owners.image atIndex:2];
    [enc setVertexBytes:&view length:sizeof(view) atIndex:2];
    [enc setFragmentBytes:&view length:sizeof(view) atIndex:2];
    [enc setVertexBuffer:buffer offset:0 atIndex:1];
    [enc setFragmentBuffer:buffer offset:0 atIndex:1];
    for(size_t i=0;i<batches.size();++i) {
        const auto& batch=batches[i];
        if(!batch.count) continue;
        const auto& mesh=_meshDirectory[i/3][i%3];
        auto indexType=mesh.indexStride()==2?MTLIndexTypeUInt16:MTLIndexTypeUInt32;
        [enc setVertexBuffer:_meshBuffer offset:mesh.vertexOffset atIndex:0];
        // Distant shoals share a draw. A nearby swimmer covers enough pixels
        // to amortize binding one uniform material for all of its fragments.
        bool nearby=residents.nearby && residents.nearbyResident && i%3!=int(Detail::distant);
        size_t count=nearby?1:batch.count;
        for(size_t first=batch.first;first<batch.first+batch.count;first+=count) {
            if(nearby) {
                const Animal& a=instances[first];
                bool ordinary=a.bright.w==0.f && a.axes[0].w==0.f;
                [enc setRenderPipelineState:ordinary?residents.nearbyResident:residents.nearby];
                [enc setFragmentBufferOffset:first*sizeof(Animal) atIndex:1];
            } else {
                [enc setRenderPipelineState:batch.ordinary && residents.batch?residents.batch:_medusa];
                [enc setFragmentBufferOffset:0 atIndex:1];
            }
            [enc drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:mesh.indexCount indexType:indexType
                           indexBuffer:_meshBuffer indexBufferOffset:mesh.indexOffset instanceCount:count
                            baseVertex:0 baseInstance:first];
        }
    }
    [enc endEncoding];
    auto finalPass=[MTLRenderPassDescriptor renderPassDescriptor];
    finalPass.colorAttachments[0].texture=output;
    finalPass.colorAttachments[0].loadAction=MTLLoadActionDontCare;
    finalPass.colorAttachments[0].storeAction=MTLStoreActionStore;
    auto screen=[cmd renderCommandEncoderWithDescriptor:finalPass];
    [screen setRenderPipelineState:_composite];
    [screen setFragmentBytes:&view length:sizeof(view) atIndex:2];
    [screen setFragmentTexture:_light.image atIndex:0];
    [screen setFragmentTexture:_density.image atIndex:1];
    [screen setFragmentTexture:_background.image atIndex:2];
    [screen drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    if(!frame.currents.empty() || !frame.signals.empty()) {
        [screen setVertexBytes:&view length:sizeof(view) atIndex:2];
        [screen setFragmentTexture:_wall.image atIndex:0];
        [screen setFragmentTexture:_weights.image atIndex:1];
        [screen setFragmentTexture:_density.image atIndex:2];
    }
    if(!frame.currents.empty()) {
        [screen setRenderPipelineState:_track];
        [screen setVertexBuffer:buffer offset:currents atIndex:0];
        [screen drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:frame.currents.size()];
    }
    if(!frame.signals.empty()) {
        [screen setRenderPipelineState:_signals];
        [screen setVertexBuffer:buffer offset:signals atIndex:0];
        [screen setFragmentBuffer:buffer offset:signals atIndex:0];
        [screen drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4 instanceCount:frame.signals.size()];
    }
    [screen endEncoding];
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
