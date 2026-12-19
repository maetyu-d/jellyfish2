#pragma once
#import <MetalKit/MetalKit.h>
#import <MetalPerformanceShaders/MetalPerformanceShaders.h>
#include "Scene.hpp"

namespace still {
class Renderer {
    struct Mesh {
        id<MTLBuffer> vertices, indices;
        NSUInteger count;
    } meshes[3];
    struct Buffers {
        id<MTLBuffer> placement[3], threads, lines;
    } ring[3];
    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLRenderPipelineState> skin, lines, dust, reduce, finish;
    id<MTLTexture> optical,canopy,small,glow;
    MPSImageGaussianBlur* blur;
    dispatch_semaphore_t available=dispatch_semaphore_create(3);
    unsigned frame=0;
    void resize(int width,int height);
    void upload(id<MTLBuffer> __strong& dst,const void* src,size_t length);
public:
    explicit Renderer(id<MTLDevice>);
    id<MTLCommandBuffer> draw(const Scene&,id<MTLTexture>,id<CAMetalDrawable> drawable=nil);
};
}
