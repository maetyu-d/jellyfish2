#include "Renderer.hpp"
#include <stdexcept>

namespace still {
constexpr MTLPixelFormat hdr=MTLPixelFormatRGBA16Float;
static void fail(NSError* error) {
    throw std::runtime_error(error?error.localizedDescription.UTF8String:"Metal resource unavailable");
}
Renderer::Renderer(id<MTLDevice> metal):device(metal){
    if(!device) fail(nil);
    queue=[device newCommandQueue];
    NSString* path=[NSBundle.mainBundle pathForResource:@"Sea" ofType:@"metal"];
    NSError* error=nil;
    NSString* shader=[NSString stringWithContentsOfFile:path encoding:NSUTF8StringEncoding error:&error];
    if(!shader)fail(error);
    id<MTLLibrary> library=[device newLibraryWithSource:shader options:nil error:&error];
    if(!library)fail(error);
    auto pipeline=[&](NSString* vertex,NSString* fragment,bool add,MTLPixelFormat format){
        MTLRenderPipelineDescriptor* desc=[MTLRenderPipelineDescriptor new];
        desc.vertexFunction=[library newFunctionWithName:vertex];
        desc.fragmentFunction=[library newFunctionWithName:fragment];
        // Accumulate the distant host separately so its pigment filters
        // the water behind the colony without staining foreground tissue.
        for(int i=0;i<(add?2:1);++i){
            auto out=desc.colorAttachments[i];
            out.pixelFormat=format;
            if(add){
                out.blendingEnabled=YES;
                out.sourceRGBBlendFactor=out.sourceAlphaBlendFactor=MTLBlendFactorOne;
                out.destinationRGBBlendFactor=out.destinationAlphaBlendFactor=MTLBlendFactorOne;
            }
        }
        NSError* issue=nil;
        auto state=[device newRenderPipelineStateWithDescriptor:desc error:&issue];
        if(!state)fail(issue);
        return state;
    };
    skin=pipeline(@"tissueVertex",@"tissueLight",true,hdr);
    lines=pipeline(@"fiberVertex",@"glint",true,hdr);
    dust=pipeline(@"plankton",@"glint",true,hdr);
    reduce=pipeline(@"full",@"reduceGlow",false,hdr);
    finish=pipeline(@"full",@"combine",false,MTLPixelFormatBGRA8Unorm);
    for(int i=0;i<3;++i){
        Form form(i);
        upload(meshes[i].vertices,form.grid.data(),form.grid.size()*sizeof(F));
        upload(meshes[i].indices,form.triangles.data(),form.triangles.size()*sizeof(unsigned));
        meshes[i].count=form.triangles.size();
    }
    blur=[[MPSImageGaussianBlur alloc] initWithDevice:device sigma:4.2];
    blur.edgeMode=MPSImageEdgeModeClamp;
}
void Renderer::resize(int w,int h){
    if(optical && optical.width==unsigned(w) && optical.height==unsigned(h))return;
    auto make=[&](int width,int height){
        auto d=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:hdr width:width height:height mipmapped:NO];
        d.usage=MTLTextureUsageShaderRead|MTLTextureUsageShaderWrite|MTLTextureUsageRenderTarget;
        d.storageMode=MTLStorageModePrivate;
        auto image=[device newTextureWithDescriptor:d];
        if(!image)fail(nil);
        return image;
    };
    optical=make(w,h);
    canopy=make(w,h);
    small=make((w+3)/4,(h+3)/4);
    glow=make((w+3)/4,(h+3)/4);
}
void Renderer::upload(id<MTLBuffer> __strong& dst,const void* src,size_t length){
    if(!dst || dst.length<length)
        dst=[device newBufferWithLength:(length/4096+1)*4096 options:MTLResourceStorageModeShared];
    if(!dst)fail(nil);
    if(length)memcpy(dst.contents,src,length);
}
id<MTLCommandBuffer> Renderer::draw(const Scene& s,id<MTLTexture> target,id<CAMetalDrawable> drawable){
    resize(int(target.width),int(target.height));
    dispatch_semaphore_wait(available,DISPATCH_TIME_FOREVER);
    auto done=available;
    auto& buffers=ring[frame++%3];
    auto cmd=[queue commandBuffer];
    [cmd addCompletedHandler:^(id<MTLCommandBuffer> b){
        if(b.error)NSLog(@"%@",b.error);
        dispatch_semaphore_signal(done);
    }];
    auto encoder=[&](id<MTLTexture> out){
        auto desc=[MTLRenderPassDescriptor renderPassDescriptor];
        for(int i=0;i<(out==optical?2:1);++i){
            auto dest=desc.colorAttachments[i];
            dest.texture=i==0?out:canopy;
            dest.storeAction=MTLStoreActionStore;
            dest.loadAction=MTLLoadActionClear;dest.clearColor=MTLClearColorMake(0,0,0,0);
        }
        return [cmd renderCommandEncoderWithDescriptor:desc];
    };
    auto water=encoder(optical);
    [water setVertexBytes:&s.camera length:sizeof(Camera) atIndex:3];
    [water setFragmentBytes:&s.camera length:sizeof(Camera) atIndex:3];
    [water setRenderPipelineState:dust];
    [water drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4 instanceCount:5600];
    [water setRenderPipelineState:skin];
    upload(buffers.threads,s.guides.data(),s.guides.size()*sizeof(F));
    [water setVertexBuffer:buffers.threads offset:0 atIndex:2];
    for(int i=0;i<3;++i){
        auto& list=s.bells[i];if(list.empty())continue;
        upload(buffers.placement[i],list.data(),list.size()*sizeof(Bell));
        [water setVertexBuffer:meshes[i].vertices offset:0 atIndex:0];
        [water setVertexBuffer:buffers.placement[i] offset:0 atIndex:1];
        [water setFragmentBuffer:buffers.placement[i] offset:0 atIndex:1];
        [water drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:meshes[i].count
                           indexType:MTLIndexTypeUInt32 indexBuffer:meshes[i].indices
                   indexBufferOffset:0 instanceCount:list.size()];
    }
    if(!s.filaments.empty()){
        upload(buffers.lines,s.filaments.data(),s.filaments.size()*sizeof(Filament));
        [water setRenderPipelineState:lines];
        [water setVertexBuffer:buffers.lines offset:0 atIndex:0];
        [water drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4 instanceCount:s.filaments.size()];
    }
    [water endEncoding];
    auto down=encoder(small);
    [down setRenderPipelineState:reduce];
    [down setFragmentTexture:optical atIndex:0];
    [down drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [down endEncoding];
    [blur encodeToCommandBuffer:cmd sourceTexture:small destinationTexture:glow];
    auto screen=encoder(target);
    [screen setRenderPipelineState:finish];
    [screen setFragmentTexture:optical atIndex:0];
    [screen setFragmentTexture:glow atIndex:1];
    [screen setFragmentTexture:canopy atIndex:2];
    [screen setFragmentBytes:&s.camera length:sizeof(Camera) atIndex:3];
    [screen drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [screen endEncoding];
    if(drawable) [cmd presentDrawable:drawable];
    [cmd commit];return cmd;
}
}
