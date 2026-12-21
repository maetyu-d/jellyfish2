#pragma once
#import <Metal/Metal.h>

namespace pelagic {
enum class Stage { medusa, currents, composite, sky, resident, nearby, nearbyResident, water, hostShell, hostWater, signals, visibility, scattering, analogue };

inline MTLRenderPipelineDescriptor* oceanPipeline(id<MTLLibrary> library,Stage stage,NSUInteger animalSamples,bool depth=false) {
    const bool host=stage==Stage::hostShell || stage==Stage::hostWater;
    const bool animal=host || stage==Stage::medusa || stage==Stage::resident ||
                      stage==Stage::nearby || stage==Stage::nearbyResident || stage==Stage::water;
    NSString* vertex=animal?@"medusaVertex":stage==Stage::currents?@"trackVertex":@"screenVertex";
    NSString* fragment=nil;
    switch(stage) {
        case Stage::medusa: fragment=@"medusaFragment"; break;
        case Stage::resident: fragment=@"residentFragment"; break;
        case Stage::nearby: fragment=@"nearbyMedusaFragment"; break;
        case Stage::nearbyResident: fragment=@"nearbyResidentFragment"; break;
        case Stage::currents: fragment=@"trackFragment"; break;
        case Stage::hostShell: fragment=@"hostShellFragment"; break;
        case Stage::hostWater: fragment=@"hostWaterFragment"; break;
        case Stage::water: fragment=@"waterFragment"; break;
        case Stage::signals: vertex=@"traceVertex"; fragment=@"traceFragment"; break;
        case Stage::analogue: fragment=@"analogueVideo"; break;
        case Stage::composite: fragment=@"composite"; break;
        case Stage::visibility: fragment=@"visibilityFragment"; break;
        case Stage::scattering: fragment=@"scatterWater"; break;
        case Stage::sky: fragment=@"skyFragment"; break;
    }
    auto d=[MTLRenderPipelineDescriptor new];
    d.vertexFunction=[library newFunctionWithName:vertex];
    d.fragmentFunction=[library newFunctionWithName:fragment];
    if(!d.vertexFunction || !d.fragmentFunction) return nil;
    const bool visibility=stage==Stage::visibility;
    d.rasterSampleCount=(animal || visibility)?animalSamples:1;
    if(visibility || (animal && depth)) d.depthAttachmentPixelFormat=MTLPixelFormatDepth32Float;
    if(animal || visibility) {
        for(int i=0;i<3;++i) {
            auto colour=d.colorAttachments[i];
            colour.pixelFormat=MTLPixelFormatRGBA16Float;
            // Only the player's outer surface contributes to this attachment.
            if(visibility || (i==2 && (host || stage==Stage::nearbyResident || stage==Stage::resident || stage==Stage::water))) {
                colour.writeMask=MTLColorWriteMaskNone;
                continue;
            }
            if(i==1 && stage==Stage::hostWater) colour.writeMask=MTLColorWriteMaskRed;
            colour.blendingEnabled=YES;
            colour.sourceRGBBlendFactor=colour.destinationRGBBlendFactor=MTLBlendFactorOne;
            colour.sourceAlphaBlendFactor=colour.destinationAlphaBlendFactor=MTLBlendFactorOne;
        }
    } else if(stage==Stage::scattering) {
        d.colorAttachments[1].pixelFormat=MTLPixelFormatRGBA16Float;
        d.colorAttachments[0].pixelFormat=MTLPixelFormatRGBA16Float;
    } else if(stage==Stage::sky) {
        d.colorAttachments[0].pixelFormat=MTLPixelFormatRGBA16Float;
        d.colorAttachments[1].pixelFormat=MTLPixelFormatRGBA32Float;
        d.colorAttachments[2].pixelFormat=MTLPixelFormatRGBA16Float;
        d.colorAttachments[3].pixelFormat=MTLPixelFormatRGBA8Uint;
    } else {
        auto colour=d.colorAttachments[0];
        colour.pixelFormat=MTLPixelFormatBGRA8Unorm;
        if(stage==Stage::analogue) d.colorAttachments[1].pixelFormat=MTLPixelFormatRG16Float;
        if(stage==Stage::currents || stage==Stage::signals) {
            colour.blendingEnabled=YES;
            colour.sourceRGBBlendFactor=MTLBlendFactorOne;
            colour.destinationRGBBlendFactor=stage==Stage::signals?MTLBlendFactorOneMinusSourceAlpha:MTLBlendFactorOne;
            colour.writeMask=MTLColorWriteMaskRed | MTLColorWriteMaskGreen | MTLColorWriteMaskBlue;
        }
    }
    return d;
}

inline id<MTLLibrary> oceanSourceLibrary(id<MTLDevice> device,NSURL* resources,NSError** error) {
    NSMutableString* source=[NSMutableString string];
    for(NSString* name in @[@"JellyOptics.h",@"Ocean.metal"]) {
        NSString* part=[NSString stringWithContentsOfURL:[resources URLByAppendingPathComponent:name]
                                                encoding:NSUTF8StringEncoding error:error];
        if(!part) return nil;
        [source appendFormat:@"%@\n",part];
    }
    return [device newLibraryWithSource:source options:nil error:error];
}
} // namespace pelagic
