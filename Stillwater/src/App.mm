#import <Cocoa/Cocoa.h>
#include "Renderer.hpp"
#include <memory>
#include <cstdio>
using namespace still;

@interface DriftView : MTKView
- (void)capture:(BOOL)enabled;
@end
@implementation DriftView {
    std::unique_ptr<Renderer> _renderer;
    std::unique_ptr<World> _ocean;
    Input _input;
    Scene _scene;
    double _last;
    BOOL _locked,_hiddenCursor;
    BOOL _keys[128];
}
- (instancetype)initWithFrame:(NSRect)rect device:(id<MTLDevice>)dev {
    if((self=[super initWithFrame:rect device:dev])){
        self.colorPixelFormat=MTLPixelFormatBGRA8Unorm;
        self.autoResizeDrawable=NO;
        self.preferredFramesPerSecond=60;
        self.paused=YES;
        _renderer=std::make_unique<Renderer>(dev);
        _ocean=std::make_unique<World>();
    }
    return self;
}
- (BOOL)acceptsFirstResponder{return YES;}
- (void)capture:(BOOL)enabled {
    self.paused=!enabled;
    _last=0;
    if(enabled){
        if(!_locked)_locked=CGAssociateMouseAndMouseCursorPosition(false)==kCGErrorSuccess;
        if(!_hiddenCursor){[NSCursor hide];_hiddenCursor=YES;}
    } else {
        if(_locked)CGAssociateMouseAndMouseCursorPosition(true);
        if(_hiddenCursor)[NSCursor unhide];
        _locked=_hiddenCursor=NO;
        memset(_keys,0,sizeof _keys);
    }
}
- (void)mouseDown:(NSEvent*)e {
    if(e.clickCount==2) _input.yaw=_input.pitch=0;
}
- (void)mouseMoved:(NSEvent*)e {
    if(!self.window.isKeyWindow)return;
    _input.yaw+=e.deltaX*.00255;
    _input.tilt(-e.deltaY*.00255);
}
- (void)mouseDragged:(NSEvent*)e{[self mouseMoved:e];}
- (void)keyUp:(NSEvent*)e{if(e.keyCode<128)_keys[e.keyCode]=NO;}
- (void)keyDown:(NSEvent*)e {
    if(e.keyCode<128)_keys[e.keyCode]=YES;
    if(!e.charactersIgnoringModifiers.length)return;
    unichar key=[e.charactersIgnoringModifiers.lowercaseString characterAtIndex:0];
    if(key==27 || (key=='q' && (e.modifierFlags & NSEventModifierFlagCommand))){
        [NSApp terminate:nil];return;
    }
    if(e.isARepeat)return;
    switch(key){
        case ' ':_input.pause=!_input.pause;break;
        case 'c':_input.nerves=!_input.nerves;break;
        case 'v':_input.first=!_input.first;break;
        case 'f':_input.lines=!_input.lines;break;
        case 't':_input.bank=!_input.bank;break;
        case 'r':_ocean=std::make_unique<World>();_input={};_last=0;break;
        case '-':_input.travel=std::max(.16,_input.travel*.8);break;
        case '=':case '+':_input.travel=std::min(5.,_input.travel*1.25);break;
        case '[':_input.fov=std::max(40.,_input.fov-2);break;
        case ']':_input.fov=std::min(85.,_input.fov+2);break;
    }
}
- (void)drawRect:(NSRect)rect {
    if(!_renderer || !_ocean || self.paused)return;
    @autoreleasepool {
        CGSize native=[self convertRectToBacking:self.bounds].size;
        if(native.width<1 || native.height<1)return;
        // Leave GPU time for a close pass through several overlapping bells.
        // Keep this fixed during the swim to avoid resolution changes on beats.
        double scale=std::min(1.,std::sqrt(3200000./(native.width*native.height)));
        CGSize size=CGSizeMake(std::round(native.width*scale),std::round(native.height*scale));
        if(!CGSizeEqualToSize(size,self.drawableSize))self.drawableSize=size;
        id<CAMetalDrawable> surface=self.currentDrawable;
        if(!surface){_last=0;return;}
        double now=CACurrentMediaTime(), dt=_last?std::min(.08,now-_last):1./60;
        _last=now;
        _input.x=int(_keys[2])-int(_keys[0]);
        _input.y=int(_keys[13])-int(_keys[1]);
        _input.yaw+=dt*1.3*(int(_keys[124])-int(_keys[123]));
        _input.tilt(dt*(int(_keys[126])-int(_keys[125])));
        _ocean->advance(_input,dt);
        _scene.build(*_ocean,_input,int(surface.texture.width),int(surface.texture.height));
        _renderer->draw(_scene,surface.texture,surface);
    }
}
@end

@interface WaterWindow : NSWindow
@end
@implementation WaterWindow
- (BOOL)canBecomeKeyWindow{return YES;}
- (BOOL)canBecomeMainWindow{return YES;}
@end
@interface Swim : NSObject <NSApplicationDelegate,NSWindowDelegate>
@end
@implementation Swim {
    WaterWindow *_window;
    DriftView *_water;
}
- (void)applicationDidFinishLaunching:(NSNotification*)n {
    auto frame=NSScreen.mainScreen.frame;
    _window=[[WaterWindow alloc] initWithContentRect:frame styleMask:NSWindowStyleMaskBorderless
        backing:NSBackingStoreBuffered defer:NO];
    _window.delegate=self;
    _window.acceptsMouseMovedEvents=YES;
    _window.releasedWhenClosed=NO;
    _water=[[DriftView alloc] initWithFrame:_window.contentView.bounds device:MTLCreateSystemDefaultDevice()];
    _window.contentView=_water;
    [_window makeFirstResponder:_water];
    NSApp.presentationOptions=NSApplicationPresentationHideDock|NSApplicationPresentationHideMenuBar;
    [_window makeKeyAndOrderFront:nil];
    [NSApp activateIgnoringOtherApps:YES];
    [_water capture:YES];
}
- (void)windowDidBecomeKey:(NSNotification*)n{[_water capture:YES];}
- (void)windowDidResignKey:(NSNotification*)n{[_water capture:NO];}
- (void)applicationWillResignActive:(NSNotification*)n{[_water capture:NO];}
- (void)applicationDidBecomeActive:(NSNotification*)n{if(_window.isKeyWindow)[_water capture:YES];}
- (void)applicationWillTerminate:(NSNotification*)n{[_water capture:NO];}
- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication*)app{return YES;}
@end

// The recorder and the game share the renderer and clock. Pipe raw BGRA
// to an encoder so long captures need no temporary frame sequences.
static int record(int width,int height,int frames,int fps,int skip,const char* mode) {
    auto dev=MTLCreateSystemDefaultDevice();
    Renderer renderer(dev);
    auto descriptor=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
        width:width height:height mipmapped:NO];
    descriptor.usage=MTLTextureUsageRenderTarget;
    descriptor.storageMode=MTLStorageModeShared;
    auto image=[dev newTextureWithDescriptor:descriptor];
    if(!image)return 2;
    World w;Input input;Scene scene;
    bool orbit=!strcmp(mode,"orbit");
    bool explore=!strcmp(mode,"explore");
    input.first=!strcmp(mode,"first");
    if(!strcmp(mode,"passage"))input.travel=5;
    std::vector<unsigned char> bytes(size_t(width)*height*4);
    double gpu=0,work=0;
    for(int f=0;f<frames+skip;++f) @autoreleasepool {
        double t=double(f)/fps;
        if(orbit){
            input.yaw=-1.04*fade(.4,16.,t);
            input.pitch=.19*fade(1.,14.,t);
            input.x=(t>5.4 && t<7.3);
        }else if(explore){
            // Ease past both banks, then look back up into the host.
            input.yaw=-.88*fade(1.,9.,t)+1.67*fade(9.,21.,t)-.79*fade(21.,29.,t);
            input.pitch=-.45*fade(1.,8.,t)+.52*fade(8.,15.,t)
                        -.39*fade(15.,21.,t)+.32*fade(21.,29.,t);
            input.x=(t>3. && t<4.35)?-1:(t>15.6 && t<17.)?1:0;
            input.y=(t>10.5 && t<11.35)?1:0;
        }
        double begin=CACurrentMediaTime();
        w.advance(input,1./fps);
        if(f<skip)continue;
        scene.build(w,input,width,height);
        work+=CACurrentMediaTime()-begin;
        auto cmd=renderer.draw(scene,image);
        [cmd waitUntilCompleted];
        if(cmd.error)return 3;
        gpu+=cmd.GPUEndTime-cmd.GPUStartTime;
        [image getBytes:bytes.data() bytesPerRow:width*4 fromRegion:MTLRegionMake2D(0,0,width,height) mipmapLevel:0];
        if(fwrite(bytes.data(),1,bytes.size(),stdout)!=bytes.size())return 4;
    }
    fprintf(stderr,"Stillwater %d frames, CPU %.2f ms, GPU %.2f ms per frame\n",frames,1000*work/frames,1000*gpu/frames);
    return 0;
}
int main(int argc,char** argv) {
    @autoreleasepool {
        try {
            if(argc>=7 && !strcmp(argv[1],"--record")){
                int width=atoi(argv[2]),height=atoi(argv[3]),frames=atoi(argv[4]),fps=atoi(argv[5]),skip=atoi(argv[6]);
                if(width<1||height<1||width>8192||height>8192||frames<=0||fps<10||skip<0)return 1;
                return record(width,height,frames,fps,skip,argc>7?argv[7]:"drift");
            }
            auto app=NSApplication.sharedApplication;
            Swim* __attribute__((objc_precise_lifetime)) delegate=[Swim new];
            app.delegate=delegate;
            [app setActivationPolicy:NSApplicationActivationPolicyRegular];
            [app run];
        } catch(const std::exception& e) {
            fprintf(stderr,"Stillwater: %s\n",e.what());return 1;
        }
    }
    return 0;
}
