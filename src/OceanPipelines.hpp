#pragma once
#import <Metal/Metal.h>

namespace pelagic {
enum class Stage { medusa, currents, composite, sky, resident, nearby, nearbyResident, signals };

inline MTLRenderPipelineDescriptor* oceanPipeline(id<MTLLibrary> library,Stage stage,NSUInteger animalSamples) {
    const bool animal=stage==Stage::medusa || stage==Stage::resident ||
                      stage==Stage::nearby || stage==Stage::nearbyResident;
    NSString* vertex=animal?@"medusaVertex":stage==Stage::currents?@"trackVertex":@"screenVertex";
    NSString* fragment=nil;
    switch(stage) {
        case Stage::medusa: fragment=@"medusaFragment"; break;
        case Stage::resident: fragment=@"residentFragment"; break;
        case Stage::nearby: fragment=@"nearbyMedusaFragment"; break;
        case Stage::nearbyResident: fragment=@"nearbyResidentFragment"; break;
        case Stage::currents: fragment=@"trackFragment"; break;
        case Stage::signals: vertex=@"traceVertex"; fragment=@"traceFragment"; break;
        case Stage::composite: fragment=@"composite"; break;
        case Stage::sky: fragment=@"skyFragment"; break;
    }
    auto d=[MTLRenderPipelineDescriptor new];
    d.vertexFunction=[library newFunctionWithName:vertex];
    d.fragmentFunction=[library newFunctionWithName:fragment];
    if(!d.vertexFunction || !d.fragmentFunction) return nil;
    d.rasterSampleCount=animal?animalSamples:1;
    if(animal) {
        for(int i=0;i<2;++i) {
            auto colour=d.colorAttachments[i];
            colour.pixelFormat=i==0?MTLPixelFormatRGBA16Float:MTLPixelFormatRG16Float;
            colour.blendingEnabled=YES;
            colour.sourceRGBBlendFactor=colour.destinationRGBBlendFactor=MTLBlendFactorOne;
            colour.sourceAlphaBlendFactor=colour.destinationAlphaBlendFactor=MTLBlendFactorOne;
        }
    } else if(stage==Stage::sky) {
        d.colorAttachments[0].pixelFormat=MTLPixelFormatRGBA16Float;
        d.colorAttachments[1].pixelFormat=MTLPixelFormatRGBA32Float;
        d.colorAttachments[2].pixelFormat=MTLPixelFormatRGBA16Float;
        d.colorAttachments[3].pixelFormat=MTLPixelFormatRGBA8Uint;
    } else {
        auto colour=d.colorAttachments[0];
        colour.pixelFormat=MTLPixelFormatBGRA8Unorm;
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
