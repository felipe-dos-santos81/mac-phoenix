/*
 * main.mm - the Quadra 800 in a Mac window, or headless for tests.
 *
 * Copyright (C) 2026 MacPhoenix contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The pointer is never captured: the window sends absolute positions and the
 * machine steers the guest's cursor there (q800.cpp). Without arguments it
 * runs as an application: ROM, disk and PRAM from the bundle's Resources,
 * the last two copied to Application Support the first time.
 *
 * --headless reads commands from standard input, one per line:
 *   wait SECONDS | shot FILE.png | move X Y | click | double | down | up |
 *   key CODE | type TEXT | enter | cmd KEY | audio FILE | status | quit
 */
#import <AppKit/AppKit.h>
#import <AudioToolbox/AudioToolbox.h>
#import <QuartzCore/QuartzCore.h>
#include "q800.h"

#include <iostream>
#include <set>
#include <sstream>
#include <copyfile.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

static std::unique_ptr<q800::Machine> machine;

static CGImageRef make_image(const q800::Frame &f)
{
    NSData *data = [NSData dataWithBytes:f.pixels.data() length:f.pixels.size() * 4];
    CGDataProviderRef provider = CGDataProviderCreateWithCFData((__bridge CFDataRef)data);
    CGColorSpaceRef space = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    CGImageRef image = CGImageCreate(f.width, f.height, 8, 32, f.width * 4, space,
        (CGBitmapInfo)kCGImageAlphaNoneSkipFirst | kCGBitmapByteOrder32Little, provider, nullptr, false, kCGRenderingIntentDefault);
    CGColorSpaceRelease(space);
    CGDataProviderRelease(provider);
    return image;
}

/* macOS key codes are ADB's, except for these. */
static int adb_code(int key)
{
    switch(key)
    {
        case 0x3b: return 0x36;   /* control */
        case 0x3e: return 0x7d;   /* right control */
        case 0x3c: return 0x7b;   /* right shift */
        case 0x3d: return 0x7c;   /* right option */
        case 0x36: return 0x37;   /* right command */
        case 0x7b: return 0x3b;   /* arrows */
        case 0x7c: return 0x3c;
        case 0x7d: return 0x3d;
        case 0x7e: return 0x3e;
    }
    return key;
}

/* ------------------------------------------------------------------ */

static void audio_callback(void *, AudioQueueRef queue, AudioQueueBufferRef buffer)
{
    int pairs = buffer->mAudioDataBytesCapacity / 2;
    uint8_t *out = (uint8_t *)buffer->mAudioData;
    int n = machine->audio(out, pairs);
    memset(out + n * 2, 0x80, (size_t)(pairs - n) * 2);
    buffer->mAudioDataByteSize = pairs * 2;
    AudioQueueEnqueueBuffer(queue, buffer, 0, nullptr);
}

static void start_audio()
{
    AudioStreamBasicDescription d = {};
    d.mSampleRate = 22257;
    d.mFormatID = kAudioFormatLinearPCM;
    d.mFormatFlags = kLinearPCMFormatFlagIsPacked;
    d.mChannelsPerFrame = 2;
    d.mBitsPerChannel = 8;
    d.mFramesPerPacket = 1;
    d.mBytesPerFrame = d.mBytesPerPacket = 2;
    AudioQueueRef queue;
    if(AudioQueueNewOutput(&d, audio_callback, nullptr, nullptr, nullptr, 0, &queue)) return;
    for(int i = 0; i < 3; i++)
    {
        AudioQueueBufferRef buffer;
        AudioQueueAllocateBuffer(queue, 1024, &buffer);
        audio_callback(nullptr, queue, buffer);
    }
    AudioQueueStart(queue, nullptr);
}

@interface Screen : NSView
@property(nonatomic) int guestWidth, guestHeight;
@end

@implementation Screen
{
    NSTrackingArea *_area;
    NSCursor *_hidden;
    BOOL _tracking;
}
- (instancetype)initWithFrame:(NSRect)r
{
    self = [super initWithFrame:r];
    _guestWidth = 800;
    _guestHeight = 600;
    self.wantsLayer = YES;
    self.layer.contentsGravity = kCAGravityResize;
    self.layer.backgroundColor = NSColor.blackColor.CGColor;
    _hidden = [[NSCursor alloc] initWithImage:[[NSImage alloc] initWithSize:NSMakeSize(16, 16)] hotSpot:NSZeroPoint];
    return self;
}
- (BOOL)acceptsFirstResponder { return YES; }
- (BOOL)acceptsFirstMouse:(NSEvent *)e { return YES; }
- (void)updateTrackingAreas
{
    [super updateTrackingAreas];
    if(_area) [self removeTrackingArea:_area];
    _area = [[NSTrackingArea alloc] initWithRect:NSZeroRect
        options:NSTrackingMouseMoved | NSTrackingActiveInKeyWindow | NSTrackingInVisibleRect owner:self userInfo:nil];
    [self addTrackingArea:_area];
}
- (void)resetCursorRects
{
    /* The guest draws its cursor under the host's; show only one. */
    [self addCursorRect:self.bounds cursor:_tracking ? _hidden : NSCursor.arrowCursor];
}
- (void)tick
{
    q800::Frame f;
    if(machine->frame(f))
    {
        if(f.width != _guestWidth || f.height != _guestHeight)
        {
            _guestWidth = f.width;
            _guestHeight = f.height;
            self.window.contentAspectRatio = NSMakeSize(f.width, f.height);
            [self.window setContentSize:NSMakeSize(self.bounds.size.width, round(self.bounds.size.width * f.height / f.width))];
        }
        CGImageRef image = make_image(f);
        [CATransaction begin];
        [CATransaction setDisableActions:YES];
        self.layer.contents = (__bridge id)image;
        [CATransaction commit];
        CGImageRelease(image);
    }
    if(machine->tracking() != _tracking)
    {
        _tracking = !_tracking;
        [self.window invalidateCursorRectsForView:self];
    }
}
- (void)move:(NSEvent *)e
{
    NSPoint p = [self convertPoint:e.locationInWindow fromView:nil];
    NSSize s = self.bounds.size;
    int x = (int)floor(p.x * _guestWidth / s.width), y = (int)floor((s.height - p.y) * _guestHeight / s.height);
    machine->pointer(MIN(MAX(x, 0), _guestWidth - 1), MIN(MAX(y, 0), _guestHeight - 1));
}
- (void)mouseMoved:(NSEvent *)e { [self move:e]; }
- (void)mouseDragged:(NSEvent *)e { [self move:e]; }
- (void)mouseDown:(NSEvent *)e { [self move:e]; machine->button(true); }
- (void)mouseUp:(NSEvent *)e { [self move:e]; machine->button(false); }
@end

@interface App : NSObject <NSApplicationDelegate, NSWindowDelegate>
@property(nonatomic) double scale;
@property(nonatomic, copy) NSString *title;
@end

@implementation App
{
    NSWindow *_window;
    Screen *_screen;
    std::set<int> _down;
    id _activity;
}
- (void)applicationDidFinishLaunching:(NSNotification *)n
{
    NSMenu *bar = [NSMenu new], *menu = [NSMenu new];
    NSMenuItem *item = [NSMenuItem new];
    item.submenu = menu;
    [bar addItem:item];
    /* No key equivalents: Command keys belong to the guest. */
    [menu addItemWithTitle:[@"Hide " stringByAppendingString:_title] action:@selector(hide:) keyEquivalent:@""];
    [menu addItem:NSMenuItem.separatorItem];
    [menu addItemWithTitle:@"Switch Off…" action:@selector(terminate:) keyEquivalent:@""];
    NSApp.mainMenu = bar;

    _activity = [NSProcessInfo.processInfo beginActivityWithOptions:NSActivityUserInitiatedAllowingIdleSystemSleep reason:@"Emulation"];
    NSRect r = NSMakeRect(0, 0, round(800 * _scale), round(600 * _scale));
    _window = [[NSWindow alloc] initWithContentRect:r
        styleMask:NSWindowStyleMaskTitled | NSWindowStyleMaskClosable | NSWindowStyleMaskMiniaturizable | NSWindowStyleMaskResizable
        backing:NSBackingStoreBuffered defer:NO];
    _window.releasedWhenClosed = NO;
    _window.title = _title;
    _window.delegate = self;
    _window.contentAspectRatio = NSMakeSize(800, 600);
    _window.contentMinSize = NSMakeSize(400, 300);
    _window.collectionBehavior = NSWindowCollectionBehaviorFullScreenNone;
    _screen = [[Screen alloc] initWithFrame:r];
    _window.contentView = _screen;
    [_window center];
    [_window makeFirstResponder:_screen];
    [_window makeKeyAndOrderFront:nil];

    Screen *screen = _screen;
    NSTimer *timer = [NSTimer timerWithTimeInterval:1.0 / 60 repeats:YES block:^(NSTimer *) { [screen tick]; }];
    [NSRunLoop.mainRunLoop addTimer:timer forMode:NSRunLoopCommonModes];

    __weak App *me = self;
    [NSEvent addLocalMonitorForEventsMatchingMask:NSEventMaskKeyDown | NSEventMaskKeyUp | NSEventMaskFlagsChanged
        handler:^NSEvent *(NSEvent *e) { return [me key:e] ? nil : e; }];

    start_audio();
    NSThread *cpu = [[NSThread alloc] initWithBlock:^{
        machine->run();
        dispatch_async(dispatch_get_main_queue(), ^{ [me poweredOff]; });
    }];
    cpu.stackSize = 8 << 20;
    cpu.qualityOfService = NSQualityOfServiceUserInteractive;
    [cpu start];
}
- (BOOL)key:(NSEvent *)e
{
    if(!_window.keyWindow || _window.attachedSheet) return NO;
    int code = adb_code(e.keyCode);
    if(e.type == NSEventTypeFlagsChanged)
    {
        bool down = e.keyCode == 0x39 ? e.modifierFlags & NSEventModifierFlagCapsLock : !_down.count(code);
        if(down) _down.insert(code); else _down.erase(code);
        machine->key(code, down);
        return YES;
    }
    if(code > 0x7f) return YES;
    if(e.type == NSEventTypeKeyDown)
    {
        if(!e.ARepeat) { _down.insert(code); machine->key(code, true); }   /* the guest repeats keys itself */
    }
    else if(_down.erase(code)) machine->key(code, false);
    return YES;
}
- (void)windowDidResignKey:(NSNotification *)n
{
    for(auto i = _down.begin(); i != _down.end(); )
        if(*i != 0x39) { machine->key(*i, false); i = _down.erase(i); }
        else ++i;
}
/* The disk is written and synchronized; the sound thread still uses the machine. */
- (void)poweredOff { _exit(0); }
- (BOOL)windowShouldClose:(NSWindow *)w { [NSApp terminate:nil]; return NO; }
- (NSApplicationTerminateReply)applicationShouldTerminate:(NSApplication *)a
{
    if(_window.attachedSheet) return NSTerminateCancel;
    NSAlert *alert = [NSAlert new];
    alert.messageText = @"Switch off the Macintosh?";
    alert.informativeText = @"Do this when its screen says it is safe. Until then, choose Special › Shut Down in the Finder: switching off a running A/UX can damage its file systems.";
    [alert addButtonWithTitle:@"Cancel"];
    [alert addButtonWithTitle:@"Switch Off"];
    alert.buttons[1].hasDestructiveAction = YES;
    [alert beginSheetModalForWindow:_window completionHandler:^(NSModalResponse r) {
        if(r != NSAlertSecondButtonReturn) return;
        fprintf(stderr, "switched off from the window\n");
        machine->stop();
    }];
    return NSTerminateCancel;
}
@end

/* ------------------------------------------------------------------ */

static void type_text(const std::string &text)
{
    static const char *keys = "asdfhgzxcv\001bqweryt123465=97-80]ou[ip\rlj'k;\\,/nm.\t `";
    static const char *shifted = "ASDFHGZXCV\001BQWERYT!@#$^%+(&_*)}OU{IP\001LJ\"K:|<?NM>\001\001~";
    for(char c : text)
    {
        const char *k = strchr(keys, c), *s = k ? nullptr : strchr(shifted, c);
        if(!k && !s) continue;
        int code = (int)(k ? k - keys : s - shifted);
        if(s) machine->key(0x38, true);
        machine->key(code, true);
        usleep(60000);
        machine->key(code, false);
        if(s) machine->key(0x38, false);
        usleep(60000);
    }
}

static int headless()
{
    std::thread cpu([] { machine->run(); std::cout << "stopped" << std::endl; });
    q800::Frame frame;
    std::string line;
    while(std::getline(std::cin, line))
    {
        std::istringstream in(line);
        std::string cmd, file;
        in >> cmd;
        if(cmd == "wait") { double s = 1; in >> s; usleep((useconds_t)(s * 1e6)); }
        else if(cmd == "move") { int x = 0, y = 0; in >> x >> y; machine->pointer(x, y); }
        else if(cmd == "down" || cmd == "up") machine->button(cmd == "down");
        else if(cmd == "click" || cmd == "double")
            for(int i = cmd == "double" ? 2 : 1; i > 0; i--)
            {
                machine->button(true); usleep(80000);
                machine->button(false); usleep(80000);
            }
        else if(cmd == "key") { int c = 0; in >> std::hex >> c; machine->key(c, true); usleep(60000); machine->key(c, false); }
        else if(cmd == "type") type_text(line.size() > 5 ? line.substr(5) : "");
        else if(cmd == "enter") type_text("\r");
        else if(cmd == "cmd") { std::string c; in >> c; machine->key(0x37, true); usleep(60000); type_text(c); machine->key(0x37, false); }
        else if(cmd == "status") std::cout << machine->status() << std::endl;
        else if(cmd == "shot")
        {
            in >> file;
            machine->frame(frame);
            if(!frame.width) continue;
            CGImageRef image = make_image(frame);
            NSBitmapImageRep *rep = [[NSBitmapImageRep alloc] initWithCGImage:image];
            NSData *png = [rep representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
            std::cout << ([png writeToFile:@(file.c_str()) atomically:YES] ? "shot " : "shot failed ") << file << std::endl;
            CGImageRelease(image);
        }
        else if(cmd == "audio")                      /* what was played since: raw U8 stereo */
        {
            in >> file;
            std::vector<uint8_t> buf(1 << 16);
            int n = machine->audio(buf.data(), (int)buf.size() / 2);
            if(FILE *f = fopen(file.c_str(), "wb")) { fwrite(buf.data(), 2, n, f); fclose(f); }
            std::cout << "audio " << n << std::endl;
        }
        else if(cmd == "quit") break;
    }
    machine->stop();
    cpu.join();
    return 0;
}

static bool no_window;

static int fail(const std::string &message)
{
    fprintf(stderr, "%s\n", message.c_str());
    if(!no_window && !isatty(2))
    {
        [NSApplication sharedApplication];
        NSApp.activationPolicy = NSApplicationActivationPolicyRegular;
        NSAlert *alert = [NSAlert new];
        alert.messageText = @"A/UX could not start.";
        alert.informativeText = @(message.c_str());
        [alert runModal];
    }
    return 1;
}

int main(int argc, char **argv)
{
    signal(SIGPIPE, SIG_IGN);                 /* a closed connection is libslirp's to handle */
    @autoreleasepool
    {
        q800::Options o;
        double scale = 1;
        NSString *title = NSBundle.mainBundle.infoDictionary[@"CFBundleName"] ?: @"Quadra 800";
        for(int i = 1; i < argc; i++)
        {
            std::string a = argv[i], v = i + 1 < argc ? argv[i + 1] : "";
            if(a == "--rom") o.rom = v, i++;
            else if(a == "--disk") o.disks.push_back(v), i++;
            else if(a == "--pram") o.pram = v, i++;
            else if(a == "--ram") o.ram_mb = atoi(v.c_str()), i++;
            else if(a == "--net")          /* HOST:GUEST,... TCP ports, or "" */
            {
                o.network = true;
                for(size_t at = 0; at < v.size(); at = std::min(v.find(',', at), v.size() - 1) + 1)
                    if(int h, g; sscanf(v.c_str() + at, "%d:%d", &h, &g) == 2) o.forwards.push_back({ h, g });
                i++;
            }
            else if(a == "--scale") scale = atof(v.c_str()), i++;
            else if(a == "--headless") no_window = true;
            else if(a == "--verbose") o.verbose = true;
            else if(a.compare(0, 4, "-psn") && a.compare(0, 3, "-NS") && a.compare(0, 6, "-Apple"))
            {
                fprintf(stderr, "usage: %s --rom FILE --pram FILE --disk RAW [--disk RAW]... [--ram MB] [--net HOST:GUEST,...] [--scale X] [--headless] [--verbose]\n", argv[0]);
                return 2;
            }
        }
        if(o.ram_mb < 8 || o.ram_mb > 520 || o.ram_mb % 4) return fail("--ram must be 8 to 520 MB, in steps of 4");

        if(o.rom.empty())      /* the application */
        {
            NSFileManager *fm = NSFileManager.defaultManager;
            NSString *res = NSBundle.mainBundle.resourcePath;
            NSString *library = NSSearchPathForDirectoriesInDomains(NSLibraryDirectory, NSUserDomainMask, YES)[0];
            NSString *state = [library stringByAppendingPathComponent:@"Application Support/AUX-311"];
            [fm createDirectoryAtPath:state withIntermediateDirectories:YES attributes:nil error:nil];
            freopen([library stringByAppendingPathComponent:@"Logs/AUX-311.log"].fileSystemRepresentation, "w", stderr);
            setvbuf(stderr, nullptr, _IOLBF, 0);
            /* Copied under another name, so an interrupted copy is never used;
             * one instance at a time. */
            int lock = open(state.fileSystemRepresentation, O_RDONLY | O_CLOEXEC);
            if(lock < 0 || flock(lock, LOCK_EX)) return fail(std::string("Could not use ") + state.UTF8String + ": " + strerror(errno));
            NSArray<NSString *> *disks = NSBundle.mainBundle.infoDictionary[@"Q800Disks"];   /* make_app.sh; SCSI IDs from 1 */
            for(NSString *name in [disks arrayByAddingObject:@"pram.img"])
            {
                NSString *from = [res stringByAppendingPathComponent:name], *to = [state stringByAppendingPathComponent:name];
                NSString *part = [to stringByAppendingString:@".part"];
                if([fm fileExistsAtPath:to]) continue;
                struct stat st;
                if(!lstat(to.fileSystemRepresentation, &st))
                    return fail(std::string(to.UTF8String) + " is a link to a file that is missing. Is its drive connected?");
                unlink(part.fileSystemRepresentation);
                if(copyfile(from.fileSystemRepresentation, part.fileSystemRepresentation, nullptr, COPYFILE_CLONE | COPYFILE_DATA_SPARSE) ||
                   chmod(part.fileSystemRepresentation, 0644) || rename(part.fileSystemRepresentation, to.fileSystemRepresentation))
                    return fail(std::string("Could not copy ") + name.UTF8String + " to " + state.UTF8String + ": " + strerror(errno));
            }
            flock(lock, LOCK_UN);
            o.rom = [res stringByAppendingPathComponent:@"f1acad13.rom"].UTF8String;
            for(NSString *name in disks) o.disks.push_back([state stringByAppendingPathComponent:name].UTF8String);
            o.pram = [state stringByAppendingPathComponent:@"pram.img"].UTF8String;
            scale = 1.4;
            o.network = true;
            o.forwards = { { 2324, 23 }, { 2122, 21 } };
        }

        std::string error;
        machine = q800::Machine::create(o, &error);
        if(!machine) return fail(error);
        if(no_window) { int r = headless(); machine.reset(); return r; }

        NSApplication *app = NSApplication.sharedApplication;
        app.activationPolicy = NSApplicationActivationPolicyRegular;
        App *delegate = [App new];
        delegate.scale = scale;
        delegate.title = title;
        app.delegate = delegate;
        [app run];
    }
    return 0;
}
