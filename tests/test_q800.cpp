/*
 * test_q800.cpp - the Quadra 800's devices (src/q800), each driven through
 * its registers as the ROM or A/UX does. Host-only: no ROM, no CPU.
 */
#include "adb.h"
#include "asc.h"
#include "dafb.h"
#include "esp.h"
#include "pointer.h"
#include "rtc.h"
#include "scc.h"
#include "sonic.h"
#include "swim.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

using namespace q800;

static int failures;
#define CHECK(cond)                                                                  \
    do {                                                                             \
        if(!(cond))                                                                  \
        {                                                                            \
            failures++;                                                              \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
        }                                                                            \
    } while(0)

static i64 now = SECOND;
static const Clock test_clock = [] { return now; };
static Line to(bool &b) { return [&b](bool on) { b = on; }; }

static void test_frame_ring()
{
    FrameRing ring;
    u8 f[FrameRing::SIZE + 1] = {};
    CHECK(ring.empty());
    CHECK(!ring.push(f, sizeof f));                          /* too long */
    for(u32 round = 0; round < 3; round++)
    {
        for(u32 i = 0; i < FrameRing::COUNT; i++) { f[0] = i; CHECK(ring.push(f, 60 + i)); }
        CHECK(!ring.push(f, 60));                            /* full */
        for(u32 i = 0; i < FrameRing::COUNT; i++)
        {
            CHECK(ring.data()[0] == (u8)i && ring.size() == 60 + i);
            ring.pop();
        }
        CHECK(ring.empty());
    }
}

/* ---- SCSI ---- */

static const u32 BLOCKS = 64;

static void test_scsi(const char *path)
{
    bool irq = false, drq = false;
    Esp esp(to(irq), to(drq), false);
    std::string error;
    CHECK(!esp.disk(2).open("/nonexistent/disk", &error) && !error.empty());
    CHECK(esp.disk(1).open(path, &error));

    auto interrupt = [&] { CHECK(irq); u8 v = esp.read(5); CHECK(!irq); return v; };
    auto phase = [&] { return esp.read(4) & 7; };
    auto select = [&](int id, std::initializer_list<u8> cdb) {
        esp.write(3, 0x01);                                  /* flush the FIFO */
        esp.write(4, id);
        esp.write(2, 0x80);                                  /* identify, LUN 0 */
        for(u8 b : cdb) esp.write(2, b);
        esp.write(3, 0x42);                                  /* select with ATN */
    };
    auto count = [&](u32 n) { esp.write(0, n); esp.write(1, n >> 8); esp.write(14, n >> 16); };
    auto finish = [&] {                                      /* status and message; returns the status */
        CHECK(phase() == 3);
        esp.write(3, 0x11);
        CHECK(interrupt() == 0x08);
        u8 status = esp.read(2);
        CHECK(esp.read(2) == 0);                             /* command complete */
        esp.write(3, 0x12);
        CHECK(interrupt() == 0x20);
        return status;
    };

    select(3, { 0, 0, 0, 0, 0, 0 });                         /* nobody there */
    CHECK(interrupt() == 0x20);

    select(1, { 0, 0, 0, 0, 0, 0 });                         /* test unit ready */
    CHECK(interrupt() == 0x18);
    CHECK(finish() == 0);

    /* Inquiry, byte by byte. */
    select(1, { 0x12, 0, 0, 0, 36, 0 });
    CHECK(interrupt() == 0x18);
    u8 inquiry[36];
    for(u8 &b : inquiry)
    {
        CHECK(phase() == 1);
        esp.write(3, 0x10);
        b = esp.read(2);
        interrupt();
    }
    CHECK(!memcmp(inquiry + 8, " SEAGATE", 8));
    CHECK(finish() == 0);

    /* Two blocks written and read back by pseudo-DMA. */
    select(1, { 0x2a, 0, 0, 0, 0, 5, 0, 0, 2, 0 });
    CHECK(interrupt() == 0x18);
    CHECK(phase() == 0);
    count(1024);
    esp.write(3, 0x90);
    for(u32 i = 0; i < 1024; i += 2) { CHECK(drq); esp.pdma_write(i * 7 & 0xffff, 2); }
    interrupt();
    CHECK(finish() == 0);
    select(1, { 0x28, 0, 0, 0, 0, 5, 0, 0, 2, 0 });
    CHECK(interrupt() == 0x18);
    CHECK(phase() == 1);
    count(1024);
    esp.write(3, 0x90);
    bool same = true;
    for(u32 i = 0; i < 1024; i += 4) same &= esp.pdma_read(4) == ((i * 7 & 0xffff) << 16 | ((i + 2) * 7 & 0xffff));
    CHECK(same);
    interrupt();
    CHECK(finish() == 0);

    /* Past the end: check condition, and its sense once. */
    select(1, { 0x28, 0, 0, 0, 0, BLOCKS - 1, 0, 0, 2, 0 });
    interrupt();
    CHECK(finish() == 2);
    ScsiDisk &d = esp.disk(1);
    const u8 sense[16] = { 0x03, 0, 0, 0, 18 }, capacity[16] = { 0x25 }, odd[16] = { 0xff }, lun[16] = { 0, 0x20 };
    CHECK(d.start(sense, 0) == 18 && d.data()[2] == 5 && d.data()[12] == 0x21);
    CHECK(d.start(sense, 0) == 18 && d.data()[2] == 0);
    CHECK(d.start(capacity, 0) == 8 && d.data()[3] == BLOCKS - 1 && d.data()[6] == 2);
    CHECK(d.start(odd, 0) == 0 && d.status() == 2);
    CHECK(d.start(lun, 0) == 0 && d.status() == 2);
    const u8 mode[16] = { 0x1a, 0, 0x3f, 0, 255 };
    int n = d.start(mode, 0);
    CHECK(n > 12 && d.data()[0] == n - 1);
}

/* ---- Ethernet ---- */

static void test_sonic()
{
    enum { CR = 0, DCR = 1, RCR = 2, TCR = 3, IMR = 4, ISR = 5, UTDA = 6, CTDA = 7, URDA = 0xd, CRDA = 0xe, EOBC = 0x13,
           URRA = 0x14, RSA = 0x15, REA = 0x16, RRP = 0x17, RWP = 0x18, CDP = 0x26, CDC = 0x27 };
    std::vector<u8> memory(0x10000);
    GuestRam ram{ memory.data(), (u32)memory.size() };
    auto word = [&](u32 a, u16 v) { memory[a] = memory[a + 1] = 0; memory[a + 2] = v >> 8; memory[a + 3] = v; };
    auto get = [&](u32 a) { return ram.read32(a); };
    bool irq = false;
    std::vector<u8> sent;
    Sonic s(test_clock, to(irq), ram, [&](const u8 *p, size_t n) { sent.assign(p, p + n); });
    u8 sum = 0;
    for(int i = 0; i < 8; i++) sum ^= s.prom(i);
    CHECK(s.prom(0) == 0x10 && sum == 0xff);                 /* 08, its bits reversed */

    s.write(DCR, 0x20);                                      /* 32 bits wide; taken in reset only */
    s.write(CR, 0);
    s.write(IMR, 0x7fff);

    /* The address filter, from memory. */
    const u32 CDA = 0x1000;
    word(CDA, 0); word(CDA + 4, 0x0008); word(CDA + 8, 0x1207); word(CDA + 12, 0x5634);
    word(CDA + 16, 1);
    s.write(CDP, CDA);
    s.write(CDC, 1);
    s.write(CR, 0x200);
    CHECK(irq && (s.read(ISR) & 0x1000));
    s.write(ISR, 0x7fff);
    CHECK(!irq);

    /* A packet in two fragments. */
    const u32 TD = 0x2000;
    for(int i = 0; i < 60; i++) memory[0x3000 + i] = i;
    u32 a = TD;
    for(u16 v : { 0, 0, 60, 2, 0x3000, 0, 14, 0x300e, 0, 46, 1 }) { word(a, v); a += 4; }
    s.write(UTDA, 0);
    s.write(CTDA, TD);
    s.write(CR, 2);
    CHECK(sent.size() == 60 && !memcmp(sent.data(), &memory[0x3000], 60));
    CHECK(get(TD) & 1);                                      /* sent */
    CHECK(s.read(ISR) & 0x200);
    /* Too long for a frame: nothing goes out, nothing is overrun. */
    sent.clear();
    word(TD + 24, 1500); word(TD + 36, 1500);
    s.write(CTDA, TD);
    s.write(CR, 2);
    CHECK(sent.empty());
    s.write(ISR, 0x7fff);

    /* Two receive buffers of 512 bytes, three descriptors in a list that ends. */
    const u32 RRA = 0x4000, RDA = 0x5000;
    for(int i = 0; i < 2; i++)
    {
        word(RRA + i * 16, 0x6000 + i * 0x1000); word(RRA + i * 16 + 4, 0);
        word(RRA + i * 16 + 8, 256); word(RRA + i * 16 + 12, 0);
    }
    for(int i = 0; i < 3; i++) word(RDA + i * 28 + 20, i == 2 ? 1 : RDA + (i + 1) * 28);
    s.write(URRA, 0); s.write(RSA, RRA); s.write(REA, RRA + 64); s.write(RRP, RRA); s.write(RWP, RRA + 32);
    s.write(URDA, 0); s.write(CRDA, RDA); s.write(EOBC, 200);
    s.write(CR, 0x100);
    s.write(CR, 8);
    s.write(RCR, 0x2000);                                    /* broadcasts, and ours */
    u8 frame[100] = { 0x08, 0, 0x07, 0x12, 0x34, 0x56 };
    for(int i = 14; i < 100; i++) frame[i] = i;

    CHECK(s.deliver(frame, 100) && s.waiting());
    s.drain();
    CHECK(!s.waiting() && irq && (s.read(ISR) & 0x400));
    CHECK(!memcmp(&memory[0x6000], frame, 100));
    CHECK((get(RDA) & 1) && get(RDA + 4) == 104 && get(RDA + 8) == 0x6000 && get(RDA + 24) == 0);
    frame[5] = 0x57;                                         /* somebody else's */
    s.deliver(frame, 100);
    s.drain();
    CHECK(get(RDA + 28) == 0);
    memset(frame, 0xff, 6);
    s.deliver(frame, 100);                                   /* leaves fewer than EOBC: the next buffer */
    s.drain();
    CHECK(get(RDA + 28) & 0x80);
    s.deliver(frame, 100);
    s.drain();
    CHECK(get(RDA + 56 + 8) == 0x7000);
    CHECK(s.read(ISR) & 0x40);                               /* out of descriptors */
    s.deliver(frame, 100);
    s.drain();
    CHECK(s.waiting());                                      /* kept until the driver adds one */
    word(RDA + 56 + 20, RDA);
    s.drain();
    CHECK(!s.waiting() && get(RDA + 8) == 0x7068);

    /* The timer, and what a reset stops. */
    s.write(0x29, 1000); s.write(0x2a, 0);
    s.write(CR, 0x20);
    CHECK(s.due() == now + 200000);
    s.write(ISR, 0x7fff);
    s.run(s.due());
    CHECK(irq && (s.read(ISR) & 0x80) && s.due() == NEVER);
    s.reset();
    CHECK(!irq && s.read(CR) == 0x94);
    s.deliver(frame, 100);
    s.drain();
    CHECK(!s.waiting());                                     /* the receiver is off: lost */
}

/* ---- the clock chip ---- */

static void test_rtc()
{
    int saves = 0;
    Rtc rtc(test_clock, [&](const u8 *) { saves++; });
    u8 b = 4;
    auto set = [&](u8 v, u8 dirb) { u8 last = b; b = v; rtc.update(b, last, dirb); };
    auto send = [&](u8 v) { for(int i = 7; i >= 0; i--) { u8 d = v >> i & 1; set(d, 7); set(d | 2, 7); } };
    auto receive = [&] { u8 v = 0; for(int i = 0; i < 8; i++) { set(b | 2, 6); set(b & ~2, 6); v = v << 1 | (b & 1); } return v; };
    auto write = [&](u8 address, u8 v) { send(0x38 | address >> 5); send((address & 31) << 2); send(v); };
    auto read = [&](u8 address) { send(0xb8 | address >> 5); send((address & 31) << 2); return receive(); };
    write(0x8a, 0x5a);
    CHECK(rtc.pram()[0x8a] == 0x5a && saves == 1);
    CHECK(read(0x8a) == 0x5a);
    send(0x35); send(0x80);                                  /* write protect */
    write(0x8a, 0x11);
    CHECK(rtc.pram()[0x8a] == 0x5a);
}

/* ---- video ---- */

static void test_dafb()
{
    bool irq = false;
    Dafb d(test_clock, to(irq));
    Frame f;
    CHECK(d.frame(f) && f.width == 800 && f.height == 600);
    CHECK(!d.frame(f));                                      /* nothing changed */
    d.write(0x200, 7);
    for(u32 v : { 0x11, 0x22, 0x33 }) d.write(0x210, v);
    d.vram()[0xe00 + 2 * 0x340 + 5] = 7;
    CHECK(d.frame(f) && f.pixels[2 * 800 + 5] == 0xff112233);
    d.write(0x104, 4);
    CHECK(d.due() > now && d.due() <= now + VBL_NS && !irq);
    d.run(d.due());
    CHECK(irq);
    d.write(0x10c, 0);
    CHECK(!irq);
}

/* ---- sound ---- */

static void test_asc()
{
    bool irq = false;
    Asc a(test_clock, to(irq));
    CHECK(a.read(0x800) == 0xb0);
    a.write(0x801, 1);
    a.write(0x806, 7 << 5);
    for(int i = 0; i < 0x200; i++) { a.write(0, 0x90); a.write(0x400, 0x70); }
    now += SECOND / 100;                                     /* 222 samples */
    a.run(now);
    u8 out[2048];
    int n = a.audio(out, 1024);
    CHECK(n >= 220 && n <= 224 && out[0] == 0x90 && out[1] == 0x70);
    now += SECOND / 20;
    a.run(now);
    CHECK(irq && (a.read(0x804) & 0x0a) == 0x0a);            /* both empty */
    CHECK(!irq);
    /* Half empty interrupts while extended register 9 is 0, as A/UX and the ROM leave it to play; 1 masks it. */
    for(int masked = 0; masked < 2; masked++)
    {
        a.write(0xf29, masked);
        for(int k = 0; k < 0x400; k++) a.write(0x400, 1);
        a.read(0x804);                                       /* full: seen */
        now += SECOND / 40;                                  /* 556 samples: past half, not empty */
        a.run(now);
        CHECK(irq == !masked);
        CHECK((a.read(0x804) & 0x0c) == 0x04);               /* B half empty, not empty */
        a.write(0x803, 0x80);
        a.write(0x803, 0);
    }
    a.write(0xf29, 1);
    a.audio(out, 1024);
    CHECK(!irq);
    for(int i = 0; i < 50; i++) { for(int k = 0; k < 0x400; k++) a.write(0x400, 1); now += SECOND / 22; a.run(now); }
    std::vector<u8> all(1 << 18);
    n = a.audio(all.data(), 1 << 17);
    CHECK(n > 10000 && n < 14000);                           /* nobody listens: bounded */
    CHECK(all[2 * (n - 1)] == 1);                            /* one channel: both speakers */
}

/* ---- serial, floppy ---- */

static void test_scc_swim()
{
    bool irq = false;
    Scc c(to(irq));
    CHECK(c.read(0) & 4);                                    /* ready to send */
    Swim s;
    for(u8 v : { 0x40, 0x00, 0x40, 0x40 })                   /* IWM mode register: to SWIM */
        { s.access(0xd, true, 0); s.access(0xf, true, v); }
    s.access(4, true, 0xf5);
    CHECK(s.access(12, false, 0) == 0xf5);
}

/* ---- mouse and keyboard ---- */

static void test_pointer()
{
    std::vector<u8> memory(0x10000);
    GuestRam ram{ memory.data(), (u32)memory.size() };
    auto w16 = [&](u32 a, u16 v) { memory[a] = v >> 8; memory[a + 1] = v; };
    bool irq = false;
    Dafb screen(test_clock, to(irq));
    Pointer p(test_clock, ram, screen);
    const u32 PAGE = 0x3000;
    int x = 400, y = 300;                                    /* the guest's cursor */
    u32 ticks = 0;
    auto toolbox = [&] {
        w16(PAGE + 0x2ae, 0x4080);
        w16(PAGE + 0x838, 600); w16(PAGE + 0x83a, 800);
        w16(PAGE + 0x16c, ++ticks);
        w16(PAGE + 0x828, y); w16(PAGE + 0x82a, x);
        now += SECOND / 60;
    };
    for(int i = 0; i < 120 && p.page() < 0; i++) { toolbox(); p.move(100, 500); }
    CHECK(p.page() == PAGE);

    /* Steered to the host's place; a click waits for the arrival. */
    p.button(true);
    u8 obuf[2];
    bool pressed_early = false, pressed = false;
    for(int i = 0; i < 2000 && !pressed; i++)
    {
        toolbox();
        if(!p.poll(obuf)) continue;
        auto delta = [](u8 v) { return (int)(v & 0x40 ? (v & 0x7f) - 0x80 : v & 0x7f); };
        pressed = !(obuf[0] & 0x80);
        if(pressed && (abs(x - 100) > 2 || abs(y - 500) > 2)) pressed_early = true;
        x += delta(obuf[1]);                                 /* tracking "very slow", near enough */
        y += delta(obuf[0]);
    }
    CHECK(pressed && !pressed_early);
    CHECK(abs(x - 100) <= 2 && abs(y - 500) <= 2);

    now += 3 * SECOND;                                       /* Ticks stand still: the Toolbox is gone */
    p.poll(obuf);
    CHECK(p.page() < 0);
}

static void test_adb()
{
    GuestRam ram;
    bool irq = false;
    Dafb screen(test_clock, to(irq));
    Pointer pointer(test_clock, ram, screen);
    Via via;
    Adb adb(test_clock, via, pointer);
    auto talk = [&](u8 cmd) {                                /* command, two bytes in, idle */
        adb.send(0, cmd);
        adb.receive(1); u32 v = via.sr;
        adb.receive(2); v = v << 8 | via.sr;
        adb.receive(3);
        return v;
    };
    adb.key(0x0c, true);
    CHECK(talk(0x2c) >> 8 == 0x0c);                          /* keyboard, talk register 0 */
    adb.key(0x0c, false);
    CHECK(talk(0x2c) >> 8 == 0x8c);
    CHECK(talk(0x2c) == 0xffff);                             /* nothing: no answer */
    pointer.button(true);
    CHECK((talk(0x3c) & 0x8000) == 0);                       /* mouse: button down */
}

int main()
{
    char path[] = "/tmp/test_q800.XXXXXX";
    int fd = mkstemp(path);
    if(fd < 0 || ftruncate(fd, BLOCKS * 512)) return 1;
    test_frame_ring();
    test_scsi(path);
    test_sonic();
    test_rtc();
    test_dafb();
    test_asc();
    test_scc_swim();
    test_pointer();
    test_adb();
    close(fd);
    unlink(path);
    if(failures)
    {
        fprintf(stderr, "%d failure(s)\n", failures);
        return 1;
    }
    printf("test_q800: ok\n");
    return 0;
}
