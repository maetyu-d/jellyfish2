#import "OceanPipelines.hpp"
#include <cstdio>
#include <initializer_list>

using namespace pelagic;

int main(int argc,char** argv) {
    @autoreleasepool {
        if(argc!=3) return 1;
        NSURL* resources=[NSURL fileURLWithPath:@(argv[1]) isDirectory:YES];
        NSURL* output=[NSURL fileURLWithPath:@(argv[2])];
        auto device=MTLCreateSystemDefaultDevice();
        if(!device) {
            // A headless build still has the matching shader source in its bundle.
            if([NSFileManager.defaultManager fileExistsAtPath:output.path] &&
               ![NSFileManager.defaultManager removeItemAtURL:output error:nullptr]) return 1;
            std::fprintf(stderr,"No Metal device available to bake ocean shaders. Using bundled source.\n");
            return 0;
        }
        NSError* error=nil;
        auto library=oceanSourceLibrary(device,resources,&error);
        auto archive=[device newBinaryArchiveWithDescriptor:[MTLBinaryArchiveDescriptor new] error:&error];
        NSUInteger samples=[device supportsTextureSampleCount:4]?4:1;
        if(!library || !archive) { NSLog(@"Could not prepare ocean shaders: %@",error); return 1; }
        for(Stage stage : {Stage::medusa,Stage::currents,Stage::composite,Stage::analogue,Stage::sky,
                           Stage::resident,Stage::nearby,Stage::nearbyResident,Stage::water,
                           Stage::scattering,Stage::hostShell,Stage::hostWater,Stage::signals,Stage::visibility}) {
            auto pipeline=oceanPipeline(library,stage,samples,true);
            if(!pipeline || ![archive addRenderPipelineFunctionsWithDescriptor:pipeline error:&error]) {
                NSLog(@"Could not bake ocean pipeline: %@",error);
                return 1;
            }
        }
        for(NSString* name in @[@"reduceWalls",@"compactShoals"]) {
            auto d=[MTLComputePipelineDescriptor new];
            d.computeFunction=[library newFunctionWithName:name];
            if(!d.computeFunction || ![archive addComputePipelineFunctionsWithDescriptor:d error:&error]) {
                NSLog(@"Could not bake visibility kernel: %@",error);
                return 1;
            }
        }
        if(![archive serializeToURL:output error:&error]) { NSLog(@"Could not write ocean shaders: %@",error); return 1; }
    }
    return 0;
}
