#import <Metal/Metal.h>
#pragma once

#import <QuartzCore/CAMetalLayer.h>
#include "Game.hpp"

@interface MetalPainter : NSObject
- (instancetype)initWithLayer:(CAMetalLayer *)layer;
- (BOOL)draw:(const pelagic::Frame&)frame;
@end
