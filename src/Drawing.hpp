#pragma once
#include <CoreGraphics/CoreGraphics.h>
#include <memory>

namespace pelagic {
using Image=std::shared_ptr<CGImage>;
struct ReleaseContext { void operator()(CGContextRef ctx) const { CGContextRelease(ctx); } };
using Context=std::unique_ptr<CGContext,ReleaseContext>;
Context bitmap(int width,int height);
Image snapshot(CGContextRef context);
} // namespace pelagic
