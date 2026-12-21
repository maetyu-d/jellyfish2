#import <AppKit/AppKit.h>
#import <QuartzCore/QuartzCore.h>
#import "MetalPainter.hpp"

using namespace pelagic;

@interface GameWindow : NSWindow
@end
@implementation GameWindow
- (BOOL)canBecomeKeyWindow { return YES; }
- (BOOL)canBecomeMainWindow { return YES; }
@end

@interface TitleScreen : NSView
@end
@implementation TitleScreen
- (instancetype)initWithFrame:(NSRect)frame {
    if ((self=[super initWithFrame:frame])) {
        self.wantsLayer=YES;
        self.autoresizingMask=NSViewWidthSizable | NSViewHeightSizable;
        [self setAccessibilityElement:YES];
        [self setAccessibilityRole:NSAccessibilityStaticTextRole];
        [self setAccessibilityLabel:@"Pelagic. Press Space to swim."];
    }
    return self;
}
- (NSView *)hitTest:(NSPoint)point { return nil; }
- (void)drawRect:(NSRect)dirtyRect {
    NSRect bounds=self.bounds;
    NSColor *ink=[NSColor colorWithSRGBRed:.035 green:.028 blue:.10 alpha:1];
    NSGradient *shade=[[NSGradient alloc] initWithStartingColor:[ink colorWithAlphaComponent:.72]
                                                    endingColor:[ink colorWithAlphaComponent:.05]];
    [shade drawInRect:bounds angle:90];
    CGFloat inset=std::clamp(NSWidth(bounds)*.067,24.,108.);
    CGFloat bottom=std::clamp(NSHeight(bounds)*.10,22.,92.);
    CGFloat size=std::clamp(NSWidth(bounds)*.071,44.,110.);
    NSFont *title=[NSFont fontWithName:@"Avenir-Light" size:size] ?: [NSFont systemFontOfSize:size weight:NSFontWeightLight];
    NSFont *prompt=[NSFont fontWithName:@"Avenir-Medium" size:15] ?: [NSFont systemFontOfSize:15 weight:NSFontWeightMedium];
    [@"Pelagic" drawAtPoint:NSMakePoint(inset,bottom+25) withAttributes:@{
        NSFontAttributeName:title, NSKernAttributeName:@(size*.035),
        NSForegroundColorAttributeName:NSColor.whiteColor}];
    [@"Press Space to swim" drawAtPoint:NSMakePoint(inset+2,bottom) withAttributes:@{
        NSFontAttributeName:prompt, NSKernAttributeName:@.35,
        NSForegroundColorAttributeName:[NSColor colorWithWhite:1 alpha:.85]}];
}
@end

@interface OceanView : NSView
- (void)showTitle;
- (void)start;
- (void)stop;
- (void)releaseInput;
@end

@implementation OceanView {
    // AppKit owns input and scheduling. Only the serial render queue touches
    // the simulation, bitmap and per-frame renderer resources.
    Controls _controls;
    dispatch_queue_t _renderQueue;
    Game _game;
    MetalPainter *_metal;
    Context _surface;
    TitleScreen *_title;
    id _frameClock;
    double _last;
    NSSize _surfaceSize;
    BOOL _relativeMouse;
    BOOL _cursorHidden;
    BOOL _dirty;
    BOOL _framePending;
    BOOL _lookSettling;
    BOOL _resetPending;
}
- (instancetype)initWithFrame:(NSRect)frame {
    self = [super initWithFrame:frame];
    if (self) {
        self.wantsLayer = YES;
        self.layer.backgroundColor = NSColor.blackColor.CGColor;
        self.layer.contentsGravity = kCAGravityResize;
        _renderQueue=dispatch_queue_create("local.pelagic.render",DISPATCH_QUEUE_SERIAL);
        _framePending=YES;
        CAMetalLayer *display=[CAMetalLayer layer];
        dispatch_async(_renderQueue, ^{
            @autoreleasepool {
                MetalPainter *painter=[[MetalPainter alloc] initWithLayer:display];
                dispatch_async(dispatch_get_main_queue(), ^{
                    if(painter) {
                        display.backgroundColor=NSColor.blackColor.CGColor;
                        self.layer=display;
                    }
                    self->_metal=painter;
                    self->_framePending=NO;
                    // Present as soon as the renderer and the window are both ready.
                    if(self->_frameClock) [self tick:self->_frameClock];
                });
            }
        });
        _dirty = YES;
    }
    return self;
}
- (BOOL)acceptsFirstResponder { return YES; }
- (BOOL)isOpaque { return YES; }
- (void)showTitle {
    _title=[[TitleScreen alloc] initWithFrame:self.frame];
    [self.superview addSubview:_title positioned:NSWindowAbove relativeTo:self];
    _resetPending=YES;
}
- (void)beginSwim {
    TitleScreen *title=_title;
    _title=nil;
    _dirty=YES;
    [self start];
    [NSAnimationContext runAnimationGroup:^(NSAnimationContext *context) {
        context.duration=NSWorkspace.sharedWorkspace.accessibilityDisplayShouldReduceMotion ? 0 : .35;
        title.animator.alphaValue=0;
    } completionHandler:^{ [title removeFromSuperview]; }];
}
- (void)start {
    if (!_title && NSApp.isActive && self.window.isKeyWindow && !_cursorHidden) {
        [NSCursor hide];
        _cursorHidden=YES;
    }
    if (!_title && NSApp.isActive && !_relativeMouse && self.window.isKeyWindow) {
        if (!NSPointInRect(self.window.mouseLocationOutsideOfEventStream,self.bounds)) {
            NSNumber *screenID=self.window.screen.deviceDescription[@"NSScreenNumber"];
            if (screenID) {
                CGRect bounds=CGDisplayBounds(screenID.unsignedIntValue);
                CGWarpMouseCursorPosition(CGPointMake(CGRectGetMidX(bounds),CGRectGetMidY(bounds)));
            }
        }
        _relativeMouse=CGAssociateMouseAndMouseCursorPosition(false)==kCGErrorSuccess;
    }
    if (_frameClock) return;
    _last = 0;
    _dirty = YES;
    if (@available(macOS 14.0,*)) {
        CADisplayLink *link=[self displayLinkWithTarget:self selector:@selector(tick:)];
        link.preferredFrameRateRange=CAFrameRateRangeMake(30,60,60);
        [link addToRunLoop:NSRunLoop.mainRunLoop forMode:NSRunLoopCommonModes];
        _frameClock=link;
    } else {
        NSTimer *timer=[NSTimer timerWithTimeInterval:1./60 target:self
                                selector:@selector(tick:) userInfo:nil repeats:YES];
        [NSRunLoop.mainRunLoop addTimer:timer forMode:NSRunLoopCommonModes];
        _frameClock=timer;
    }
}
- (void)releaseInput {
    _controls.left=_controls.right=_controls.up=_controls.down=false;
    if (_relativeMouse) {
        CGAssociateMouseAndMouseCursorPosition(true);
        _relativeMouse=NO;
    }
    if (_cursorHidden) { [NSCursor unhide]; _cursorHidden=NO; }
}
- (void)stop {
    [self releaseInput];
    [_frameClock invalidate];
    _frameClock = nil;
    _last = 0;
}
- (void)tick:(id)sender {
    (void)sender;
    if (!(self.window.occlusionState & NSWindowOcclusionStateVisible)) { _last=0; return; }
    NSSize size=self.bounds.size;
    if (size.width<1 || size.height<1) return;
    double now=CACurrentMediaTime();
    if (!NSEqualSizes(size,_surfaceSize)) {
        _surfaceSize=size;
        _dirty=YES;
    }
    if(_framePending) return;
    double elapsed=_last?now-_last:.0167;
    _last=now;
    if (_controls.paused && !_dirty && !_lookSettling) return;

    Controls input=_controls;
    // Hold the opening station while the bells, their residents and the water move.
    if (_title) { input.speed=0; input.analogue=true; }
    BOOL reset=_resetPending;
    MetalPainter *metal=_metal;
    _resetPending=NO;
    _dirty=NO;
    _framePending=YES;
    dispatch_async(_renderQueue, ^{
        @autoreleasepool {
            Game& game=self->_game;
            game.controls=input;
            if(reset) {
                game.reset();
                game.controls=input; // Include input received after the reset key.
            }
            Image image;
            BOOL submitted=YES;
            // Keep slow frames on the same simulation clock. Only the final
            // step builds geometry, and every presented image is a fresh render.
            double duration=std::clamp(elapsed,0.,.25);
            int steps=std::max(1,int(std::ceil(duration/.075)));
            double step=duration/steps;
            for(int i=1;i<steps;++i) game.render(size.width,size.height,step,{});
            game.render(size.width,size.height,step,[&](const Frame& frame) {
                if(metal) {
                    submitted=[metal draw:frame];
                    return;
                }
                auto& surface=self->_surface;
                int w=std::max(1,int(std::round(size.width*.75)));
                int h=std::max(1,int(std::round(size.height*.75)));
                if(!surface || CGBitmapContextGetWidth(surface.get())!=size_t(w) ||
                   CGBitmapContextGetHeight(surface.get())!=size_t(h)) surface=bitmap(w,h);
                paintBitmap(surface.get(),frame);
                image=snapshot(surface.get());
            });
            BOOL settling=game.lookIsSettling();
            dispatch_async(dispatch_get_main_queue(), ^{
                self->_lookSettling=settling;
                self->_framePending=NO;
                if(!submitted) self->_dirty=YES;
                if(image && self->_frameClock && NSEqualSizes(size,self.bounds.size)) {
                    [CATransaction begin];
                    [CATransaction setDisableActions:YES];
                    self.layer.contents=(__bridge id)image.get();
                    [CATransaction commit];
                }
            });
        }
    });
}
- (void)keyDown:(NSEvent *)event {
    auto& c=_controls;
    NSString *key=event.charactersIgnoringModifiers.lowercaseString;
    if (!key.length) return;
    unichar ch=[key characterAtIndex:0];
    if (ch==27 || ((event.modifierFlags & NSEventModifierFlagCommand) && ch=='q')) {
        [NSApp terminate:nil]; return;
    }
    if (_title) {
        if (!event.isARepeat && (ch==' ' || ch=='\r' || ch==NSEnterCharacter)) [self beginSwim];
        return;
    }
    switch (ch) {
        case 'a': c.left=true; break;
        case 'd': c.right=true; break;
        case 'w': c.up=true; break;
        case 's': c.down=true; break;
        case NSLeftArrowFunctionKey:  c.look(-.048,0); break;
        case NSRightArrowFunctionKey: c.look(.048,0); break;
        case NSUpArrowFunctionKey:    c.look(0,.048); break;
        case NSDownArrowFunctionKey:  c.look(0,-.048); break;
        case '-': case '_': c.speed=std::max(.02,c.speed/1.25); break;
        case '=': case '+': c.speed=std::min(3.,c.speed*1.25); break;
        case '[': c.fieldOfView=std::max(65.,c.fieldOfView-2); break;
        case ']': c.fieldOfView=std::min(120.,c.fieldOfView+2); break;
        case ' ': if (!event.isARepeat) c.paused=!c.paused; break;
        case 'r':
            c.left=c.right=c.up=c.down=false;
            c.yaw=c.pitch=0;
            _resetPending=YES;
            break;
        case 'v': if (!event.isARepeat) c.avatar=!c.avatar; break;
        case 'f': if (!event.isARepeat) c.showCurrents=!c.showCurrents; break;
        case 'c': if (!event.isARepeat) c.showSignals=!c.showSignals; break;
        case 'g': if (!event.isARepeat) c.vivid=!c.vivid; break;
        case 'b': if (!event.isARepeat) c.analogue=!c.analogue; break;
        case 't': if (!event.isARepeat) c.steeringBank=!c.steeringBank; break;
        default: return;
    }
    _dirty=YES;
}
- (void)keyUp:(NSEvent *)event {
    NSString *key=event.charactersIgnoringModifiers.lowercaseString;
    if (!key.length) return;
    switch ([key characterAtIndex:0]) {
        case 'a': _controls.left=false; break;
        case 'd': _controls.right=false; break;
        case 'w': _controls.up=false; break;
        case 's': _controls.down=false; break;
        default: [super keyUp:event]; break;
    }
}
- (void)mouseDown:(NSEvent *)event {
    if (_title) { [self beginSwim]; return; }
    if (event.clickCount==2) {
        _controls.yaw=_controls.pitch=0;
        _dirty=YES;
    }
}
- (void)mouseMoved:(NSEvent *)event {
    if (_title || !NSApp.isActive || !self.window.isKeyWindow) return;
    constexpr double sensitivity=.00144;
    _controls.look(event.deltaX*sensitivity,-event.deltaY*sensitivity);
    _dirty=YES;
}
- (void)mouseDragged:(NSEvent *)event { [self mouseMoved:event]; }
@end

@interface OceanApp : NSObject <NSApplicationDelegate,NSWindowDelegate>
@end
@implementation OceanApp {
    GameWindow *_window;
    OceanView *_ocean;
}
- (void)applicationDidFinishLaunching:(NSNotification *)notification {
    (void)notification;
    NSScreen *screen=NSScreen.mainScreen ?: NSScreen.screens.firstObject;
    _window=[[GameWindow alloc] initWithContentRect:screen.frame styleMask:NSWindowStyleMaskBorderless
                                           backing:NSBackingStoreBuffered defer:NO];
    _ocean=[[OceanView alloc] initWithFrame:_window.contentView.bounds];
    _ocean.autoresizingMask=NSViewWidthSizable | NSViewHeightSizable;
    _window.delegate=self;
    _window.acceptsMouseMovedEvents=YES;
    _window.backgroundColor=NSColor.blackColor;
    [_window.contentView addSubview:_ocean];
    [_ocean showTitle];
    _window.releasedWhenClosed=NO;
    [_window setFrame:screen.frame display:NO];
    [_window makeFirstResponder:_ocean];
    NSApp.presentationOptions=NSApplicationPresentationHideDock | NSApplicationPresentationHideMenuBar;
    [_window makeKeyAndOrderFront:nil];
    [NSApp activateIgnoringOtherApps:YES];
    [_ocean start];
}
- (void)applicationDidChangeScreenParameters:(NSNotification *)notification {
    (void)notification;
    NSScreen *screen=_window.screen ?: NSScreen.mainScreen;
    if (screen) [_window setFrame:screen.frame display:YES];
}
- (void)windowDidBecomeKey:(NSNotification *)notification {
    if (NSApp.isActive) [_ocean start];
}
- (void)windowDidResignKey:(NSNotification *)notification { [_ocean releaseInput]; }
- (void)windowDidChangeOcclusionState:(NSNotification *)notification {
    if(_window.occlusionState & NSWindowOcclusionStateVisible) [_ocean start];
    else [_ocean stop];
}
- (void)applicationDidBecomeActive:(NSNotification *)notification {
    (void)notification;
    [_ocean start];
}
- (void)applicationWillResignActive:(NSNotification *)notification {
    (void)notification;
    [_ocean releaseInput];
}
- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication *)app { return YES; }
- (void)applicationWillTerminate:(NSNotification *)notification {
    (void)notification;
    [_ocean stop];
}
@end

int main() {
    @autoreleasepool {
        NSApplication *app=NSApplication.sharedApplication;
        OceanApp * __attribute__((objc_precise_lifetime)) delegate=[OceanApp new];
        app.delegate=delegate;
        [app setActivationPolicy:NSApplicationActivationPolicyRegular];
        [app run];
    }
    return 0;
}
