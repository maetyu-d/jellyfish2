// Headless 1080p renderer comparison. Run via the pelagic_timing bundle
// so the shader archive and meshes match the app.
#import <Metal/Metal.h>
#include "MetalPainter.hpp"
#include <algorithm>
#include <cstdio>
using namespace pelagic;

@interface MetalPainter (Timing)
- (BOOL)encodeFrame:(const Frame&)frame into:(id<MTLTexture>)output commandBuffer:(id<MTLCommandBuffer>)cmd;
@end

int main() {
    @autoreleasepool {
        constexpr int width=1920,height=1080,frames=180,warmup=16;
        CAMetalLayer* layer=[CAMetalLayer layer];
        MetalPainter* painter=[[MetalPainter alloc] initWithLayer:layer];
        if(!painter) return 2;
        auto queue=[layer.device newCommandQueue];
        auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
                                                                   width:width height:height mipmapped:NO];
        desc.usage=MTLTextureUsageRenderTarget;
        desc.storageMode=MTLStorageModeShared;
        auto output=[layer.device newTextureWithDescriptor:desc];
        if(!output || !queue) return 3;
        Game game;
        game.reset();
        // Render cost must not alter the geometry in a renderer comparison.
        game.controls.fixedDetail=true;
        id<MTLCommandBuffer> history[frames];
        for(int j=0;j<frames;++j) @autoreleasepool {
            // Sweep the view during three seconds of simulated gameplay.
            double u=double(j)/frames;
            game.controls.right=u>.22 && u<.345;
            game.controls.yaw=.8*smooth(.05,1.025,u);
            game.controls.pitch=-.47*smooth(.08,1.025,u);
            game.render(width,height,1./60,[&](const Frame& f) {
                auto cmd=[queue commandBuffer];
                if(![painter encodeFrame:f into:output commandBuffer:cmd]) return;
                history[j]=cmd;
                [cmd commit];
            });
            if(!history[j]) return 4;
        }
        [history[frames-1] waitUntilCompleted];
        constexpr int n=frames-warmup;
        double intervals[n];
        for(int j=0;j<frames;++j) {
            if(history[j].error) { NSLog(@"%@",history[j].error); return 5; }
            if(j>=warmup) intervals[j-warmup]=1000*(history[j].GPUEndTime-history[j-1].GPUEndTime);
        }
        std::sort(intervals,intervals+n);
        double elapsed=history[frames-1].GPUEndTime-history[warmup-1].GPUEndTime;
        auto onTime=std::upper_bound(intervals,intervals+n,1000./60.)-intervals;
        printf("%s   %.2f fps   median %.2f ms   p95 %.2f ms   %td/%d within 60 Hz budget\n",
               getenv("PELAGIC_REFERENCE")?"reference":"default",n/elapsed,intervals[n/2],intervals[(95*n-1)/100],onTime,n);
    }
}
