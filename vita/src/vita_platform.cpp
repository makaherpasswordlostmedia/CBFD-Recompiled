// Vita input and sound for Conker's Bad Fur Day: Recompiled.

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <vector>

#include <psp2/kernel/sysmem.h>
#include <psp2/audioout.h>
#include <psp2/ctrl.h>
#include <psp2/kernel/threadmgr.h>
#include <psp2/touch.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/cpu.h>

#include "vita_platform.hpp"
#include "bench.hpp"
#include "controls.hpp"
#include "menu.hpp"
#include "audio_hle.hpp"

// ---------------------------------------------------------------- input
//
// The Vita's state goes through the remapping (controls.cpp); SELECT twice opens the
// menu (menu.cpp), and while it's open the game sees a released controller.
extern "C" void conker_vita_register_thread(const char* name);

// The console's fourth core is the system's: a game may not use it unless a kernel plugin
// (CapUnlocker) lifts that, and there a thread gets ~50-65% of it. Asked once, with a thread
// made for it that says which core it ran on (Vita3K always says no). The audio (the RSP's
// audio tasks and the output) goes there when allowed, leaving core 2 to the expander.
// ux0:data/conker/debug_core3 with "0": core 3 left alone even when allowed.
namespace {
    int core3_test(SceSize, void* at) {
        **static_cast<int**>(at) = sceKernelGetCpuId();
        return 0;
    }
}
extern "C" int conker_vita_core3_mask() {
    static const int mask = [] {
        constexpr int system_core = 0x80000; // SCE_KERNEL_CPU_MASK_SYSTEM: the fourth core
        if (FILE* f = std::fopen(CONKER_VITA_DATA_DIR "/debug_core3", "r")) {
            const int c = std::fgetc(f);
            std::fclose(f);
            if (c == '0') {
                std::fprintf(stderr, "[vita] core 3 left alone (debug_core3 = 0)\n");
                return 0;
            }
        }
        int core = -1, *at = &core;
        const SceUID t = sceKernelCreateThread("core3_test", core3_test, 0x10000100, 4096, 0, system_core, nullptr);
        int r = t < 0 ? t : sceKernelStartThread(t, sizeof(at), &at);
        if (r >= 0) r = sceKernelWaitThreadEnd(t, nullptr, nullptr);
        if (t >= 0) sceKernelDeleteThread(t);
        const bool yes = r >= 0 && core == 3;
        std::fprintf(stderr, "[vita] core 3 %s (%08X, ran on core %d): audio %s\n", yes ? "allowed" : "refused",
                     unsigned(r), core, yes ? "on core 3" : "on cores 0-2");
        return yes ? system_core : 0;
    }();
    return mask;
}

namespace controls = conker::vita::controls;
namespace menu = conker::vita::menu;

namespace {
    std::mutex input_mutex;
    controls::VitaState state{};
    bool vita_tv = false;
}

void conker::vita::input_init() {
    // Both modes: the Ext functions (for the PlayStation TV) keep their own, and read the
    // sticks as centred without it (on hardware; Vita3K doesn't mind).
    sceCtrlSetSamplingMode(SCE_CTRL_MODE_ANALOG_WIDE);
    sceCtrlSetSamplingModeExt(SCE_CTRL_MODE_ANALOG_WIDE);
    vita_tv = sceKernelIsPSVitaTV() != 0;
    sceTouchSetSamplingState(SCE_TOUCH_PORT_FRONT, SCE_TOUCH_SAMPLING_STATE_START);
    sceTouchSetSamplingState(SCE_TOUCH_PORT_BACK, SCE_TOUCH_SAMPLING_STATE_START);
    controls::load();
}

void conker::vita::poll_input() {
    controls::VitaState s{};
    // Ext2 on the PlayStation TV: a DualShock's L1/R1/L3/R3 too.
    if (vita_tv) {
        sceCtrlPeekBufferPositiveExt2(0, &s.pad, 1);
    }
    else {
        sceCtrlPeekBufferPositive(0, &s.pad, 1);
    }
    sceTouchPeek(SCE_TOUCH_PORT_FRONT, &s.front, 1);
    sceTouchPeek(SCE_TOUCH_PORT_BACK, &s.back, 1);
    s.pad.buttons |= conker::vita::bench::scripted_vita_buttons();
    conker::vita::bench::scripted_stick(&s.pad.lx, &s.pad.ly);
    conker::vita::bench::scripted_right_stick(&s.pad.rx, &s.pad.ry);
    {
        std::lock_guard lock{input_mutex};
        state = s;
    }
    menu::update(s);
}

bool conker::vita::get_input(int controller_num, uint16_t* buttons, float* x, float* y) {
    *buttons = 0;
    *x = 0.0f;
    *y = 0.0f;
    if (controller_num != 0) {
        return false;
    }
    controls::VitaState s;
    {
        std::lock_guard lock{input_mutex};
        s = state;
    }
    const bool combo = (s.pad.buttons & (SCE_CTRL_START | SCE_CTRL_SELECT)) == (SCE_CTRL_START | SCE_CTRL_SELECT);
    if (!menu::is_open() && !combo) {
        controls::to_n64(controls::current(), s, buttons, x, y);
    }
    *buttons |= conker::vita::bench::scripted_buttons();
    return true;
}

extern "C" void conker_vita_debug_sticks(uint8_t* out) {
    std::lock_guard lock{input_mutex};
    out[0] = state.pad.lx; out[1] = state.pad.ly; out[2] = state.pad.rx; out[3] = state.pad.ry;
}
namespace conker { bool vita_swap_sticks_now(); } // controls.cpp
void controls::camera_stick(float* x, float* y) {
    *x = 0.0f;
    *y = 0.0f;
    // Not while the sticks are swapped for aiming (and a little after): the camera stick is the aim's.
    if (menu::is_open() || conker::vita_swap_sticks_now()) {
        return;
    }
    controls::VitaState s;
    {
        std::lock_guard lock{input_mutex};
        s = state;
    }
    const controls::Config& cfg = controls::current();
    const bool other_is_right = cfg.stick == controls::StickSource::Left;
    const auto axis = [](uint8_t v) { return std::clamp(((float)v - 128.0f) / 127.0f, -1.0f, 1.0f); };
    *x = axis(other_is_right ? s.pad.rx : s.pad.lx);
    *y = axis(other_is_right ? s.pad.ry : s.pad.ly);
    if (cfg.invert_other_x) *x = -*x;
    if (cfg.invert_other_y) *y = -*y;
}

void conker::vita::set_rumble(int, bool) {}

bool conker::vita::quit_combo_held() {
    return menu::quit_requested();
}

// ---------------------------------------------------------------- audio
//
// The game's audio thread hands over each buffer the microcode mixed and paces
// itself by how much is still queued (osAiGetLength). The buffers are resampled
// from the game's rate to 48 kHz into a ring, which a thread feeds to SceAudio in
// fixed blocks.
//
// Two ports, as the Vita's own games have it: the music on a BGM port, which the system
// silences while the Music app plays (or another app has the background music), and the
// sound effects and speech on a MAIN port, which it doesn't. The audio HLE keeps the music
// out of the buffers the game hands over and gives it beside them (audio_hle::take_music);
// with no BGM port it goes back into the one port.
namespace {
    constexpr int out_rate = 48000;
    constexpr int out_block = 512; // frames per sceAudioOutOutput call (~10.7 ms)
    // ~340 ms of 48 kHz stereo.
    constexpr size_t ring_frames = 16384;

    std::mutex audio_mutex;
    // Each frame: the rest's left and right, then the music's.
    std::vector<int16_t> ring(ring_frames * 4);
    size_t ring_read = 0;  // in frames
    size_t ring_count = 0; // frames queued
    uint32_t in_rate = 32000;
    // Resampler position between the last input frame and the next, in input frames.
    double resample_phase = 0.0;
    int16_t last[4] = {};

    int audio_port = -1;  // MAIN: sound effects and speech (everything, without music_port)
    int music_port = -1;  // BGM: the music
    // The game paces its audio by how much is still queued. That's worked out from the
    // clock rather than from the ring, so the game never waits on the output device: the
    // frames handed over, less those a 48 kHz clock has played since.
    uint64_t frames_given = 0;     // output frames, since the clock started
    uint64_t clock_start_us = 0;
    SceUID audio_thread_id = -1;
    std::atomic<bool> audio_running{false};

    int16_t sat16(int32_t v) { return (int16_t)std::clamp(v, -32768, 32767); }

    int audio_thread(SceSize, void*) {
        conker_vita_register_thread("audio_out");
        if (const int c3 = conker_vita_core3_mask()) sceKernelChangeThreadCpuAffinityMask(sceKernelGetThreadId(), c3);
        static int16_t block[out_block * 2];
        static int16_t music_block[out_block * 2];
        while (audio_running.load()) {
            {
                std::lock_guard lock{audio_mutex};
                size_t frames = std::min<size_t>(ring_count, out_block);
                for (size_t i = 0; i < frames; i++) {
                    const int16_t* f = &ring[((ring_read + i) % ring_frames) * 4];
                    if (music_port >= 0) {
                        block[i * 2 + 0] = f[0];
                        block[i * 2 + 1] = f[1];
                        music_block[i * 2 + 0] = f[2];
                        music_block[i * 2 + 1] = f[3];
                    }
                    else {
                        block[i * 2 + 0] = sat16((int32_t)f[0] + f[2]);
                        block[i * 2 + 1] = sat16((int32_t)f[1] + f[3]);
                    }
                }
                // An underrun plays silence for the rest of the block.
                if (frames < (size_t)out_block) {
                    std::memset(&block[frames * 2], 0, (out_block - frames) * 2 * sizeof(int16_t));
                    std::memset(&music_block[frames * 2], 0, (out_block - frames) * 2 * sizeof(int16_t));
                }
                ring_read = (ring_read + frames) % ring_frames;
                ring_count -= frames;
            }
            // Each blocks until the hardware takes the block before (the ports have the same
            // rate and block, so they keep in step), which paces this thread.
            sceAudioOutOutput(audio_port, block);
            if (music_port >= 0) {
                sceAudioOutOutput(music_port, music_block);
            }
        }
        return 0;
    }

    int open_port(SceAudioOutPortType type, const char* name) {
        const int port = sceAudioOutOpenPort(type, out_block, out_rate, SCE_AUDIO_OUT_MODE_STEREO);
        if (port < 0) {
            std::fprintf(stderr, "[audio] sceAudioOutOpenPort (%s) failed: 0x%08X\n", name, port);
            return port;
        }
        int volume[2] = { SCE_AUDIO_VOLUME_0DB, SCE_AUDIO_VOLUME_0DB };
        sceAudioOutSetVolume(port, (SceAudioOutChannelFlag)(SCE_AUDIO_VOLUME_FLAG_L_CH | SCE_AUDIO_VOLUME_FLAG_R_CH), volume);
        std::fprintf(stderr, "[audio] %s port %d\n", name, port);
        return port;
    }
}

void conker::vita::audio_init() {
    audio_port = open_port(SCE_AUDIO_OUT_PORT_TYPE_MAIN, "main");
    if (audio_port < 0) {
        // As before the split: everything on the BGM port.
        audio_port = open_port(SCE_AUDIO_OUT_PORT_TYPE_BGM, "bgm (everything)");
        if (audio_port < 0) {
            return;
        }
    }
    else {
        music_port = open_port(SCE_AUDIO_OUT_PORT_TYPE_BGM, "bgm (music)");
    }
    audio_running = true;
    // A high priority, on core 0 with the system's audio work, away from the game's threads.
    // Above the game's threads, but not starving them if the output doesn't block.
    audio_thread_id = sceKernelCreateThread("conker_audio", audio_thread, 0x10000100 - 8, 0x10000, 0, 0, nullptr);
    if (audio_thread_id >= 0) {
        sceKernelStartThread(audio_thread_id, 0, nullptr);
    }
}

void conker::vita::audio_shutdown() {
    if (audio_thread_id >= 0) {
        audio_running = false;
        sceKernelWaitThreadEnd(audio_thread_id, nullptr, nullptr);
        sceKernelDeleteThread(audio_thread_id);
        audio_thread_id = -1;
    }
    for (int* port : { &audio_port, &music_port }) {
        if (*port >= 0) {
            sceAudioOutReleasePort(*port);
            *port = -1;
        }
    }
}

// After the process was stopped (suspended, asleep, another app in front: the VI thread saw the
// gap and took it out of the game's clock, ultramodern events.cpp): what was queued before is
// dropped and the pacing clock starts again, so the game refills from nothing instead of the
// old sound playing on, or the game thinking all of it was played and hurrying.
extern "C" void conker_vita_resumed(uint64_t gap_us) {
    {
        std::lock_guard lock{audio_mutex};
        ring_read = 0;
        ring_count = 0;
        frames_given = 0;
        clock_start_us = 0;
        resample_phase = 0.0;
    }
    std::fprintf(stderr, "[vita] resumed after %llu ms stopped: game clock held, audio queue dropped\n",
                 (unsigned long long)(gap_us / 1000));
}

void conker::vita::set_frequency(uint32_t frequency) {
    std::fprintf(stderr, "[audio] frequency %u\n", frequency);
    std::lock_guard lock{audio_mutex};
    if (frequency > 0) {
        in_rate = frequency;
    }
    resample_phase = 0.0;
}

namespace {
    // Debugging: ux0:data/conker/debug_record_audio makes the game's audio (as handed
    // over, at its own rate) go to audio.raw too, and the music apart to music.raw.
    bool audio_recording = [] {
        if (FILE* f = std::fopen(CONKER_VITA_DATA_DIR "/debug_record_audio", "r")) {
            std::fclose(f);
            return true;
        }
        return false;
    }();
    FILE* audio_record = audio_recording ? std::fopen(CONKER_VITA_DATA_DIR "/audio.raw", "wb") : nullptr;
    FILE* music_record = audio_recording ? std::fopen(CONKER_VITA_DATA_DIR "/music.raw", "wb") : nullptr;
    std::vector<int16_t> music_samples;
}

void conker::vita::queue_samples(int16_t* samples, size_t sample_count) {
    if (music_samples.size() < sample_count) {
        music_samples.resize(sample_count);
    }
    const int16_t* music = music_samples.data();
    conker::audio_hle::take_music(samples, sample_count, music_samples.data());
    std::lock_guard lock{audio_mutex};
    if (audio_record != nullptr) {
        for (size_t i = 0; i + 1 < sample_count; i += 2) {
            const int16_t lr[2] = { samples[i + 1], samples[i] };
            std::fwrite(lr, sizeof(lr), 1, audio_record);
            if (music_record != nullptr) {
                const int16_t mlr[2] = { music[i + 1], music[i] };
                std::fwrite(mlr, sizeof(mlr), 1, music_record);
            }
        }
    }
    const double step = (double)in_rate / (double)out_rate;
    const size_t in_frames = sample_count / 2;
    // Linear interpolation between the previous frame and the current one. RDRAM is
    // kept as native-endian 32-bit words, so each frame's samples read back swapped:
    // [i * 2 + 1] is the left channel and [i * 2] the right.
    for (size_t i = 0; i < in_frames; i++) {
        const int16_t cur[4] = { samples[i * 2 + 1], samples[i * 2 + 0], music[i * 2 + 1], music[i * 2 + 0] };
        while (resample_phase < 1.0) {
            frames_given++;
            if (ring_count >= ring_frames) {
                // Full: drop the rest rather than overwrite what's playing.
                std::memcpy(last, cur, sizeof(last));
                return;
            }
            float t = (float)resample_phase;
            int16_t* f = &ring[((ring_read + ring_count) % ring_frames) * 4];
            for (int c = 0; c < 4; c++) {
                f[c] = (int16_t)(last[c] + (cur[c] - last[c]) * t);
            }
            ring_count++;
            resample_phase += step;
        }
        resample_phase -= 1.0;
        std::memcpy(last, cur, sizeof(last));
    }
}

size_t conker::vita::get_frames_remaining() {
    std::lock_guard lock{audio_mutex};
    const uint64_t now = sceKernelGetProcessTimeWide();
    if (clock_start_us == 0) {
        clock_start_us = now;
    }
    uint64_t played = (now - clock_start_us) * out_rate / 1000000;
    if (played > frames_given) {
        // Starved (loading, a slow frame): the clock restarts from what was given.
        clock_start_us = now - frames_given * 1000000 / out_rate;
        played = frames_given;
    }
    const uint64_t pending = frames_given - played;
    // In the game's rate. As on the desktop build, leave one of the game's buffers
    // out: AI_LEN only counts what's left of the one playing.
    size_t queued = (size_t)((double)pending * in_rate / out_rate);
    constexpr size_t one_buffer = 736;
    return queued > one_buffer ? queued - one_buffer : 0;
}

// ---------------------------------------------------------------- errors
#include <psp2/common_dialog.h>
#include <psp2/message_dialog.h>
#include <vitaGL.h>

// Before the game starts there's no renderer yet: bring vitaGL up just to show the
// system's message dialog over a black screen.
void conker::vita::show_error(const char* message) {
    vglInit(0);
    SceMsgDialogUserMessageParam user{};
    user.buttonType = SCE_MSG_DIALOG_BUTTON_TYPE_OK;
    user.msg = (const SceChar8*)message;
    SceMsgDialogParam param;
    sceMsgDialogParamInit(&param);
    param.mode = SCE_MSG_DIALOG_MODE_USER_MSG;
    param.userMsgParam = &user;
    if (sceMsgDialogInit(&param) < 0) {
        return;
    }
    while (sceMsgDialogGetStatus() != SCE_COMMON_DIALOG_STATUS_FINISHED) {
        glClearColor(0, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        vglSwapBuffers(GL_TRUE);
    }
    sceMsgDialogTerm();
}

// ---------------------------------------------------------------- POSIX shims (posix_shim/sys/mman.h)
#include <malloc.h>
#include <sys/mman.h>

extern "C" void* mmap(void*, size_t length, int, int flags, int, off_t) {
    if (!(flags & MAP_ANON)) {
        return MAP_FAILED;
    }
    void* p = memalign(4096, length);
    if (p == nullptr) {
        return MAP_FAILED;
    }
    std::memset(p, 0, length);
    return p;
}

extern "C" int munmap(void* addr, size_t) {
    free(addr);
    return 0;
}

extern "C" int mprotect(void*, size_t, int) {
    return 0;
}

extern "C" int getpagesize(void) {
    return 4096;
}

// Mods' native libraries (.so) can't be loaded on the Vita.
extern "C" void* dlopen(const char*, int) { return nullptr; }
extern "C" void* dlsym(void*, const char*) { return nullptr; }
extern "C" int dlclose(void*) { return 0; }
extern "C" char* dlerror(void) { return (char*)"dynamic libraries aren't supported"; }

// The runtime starts a thread from a global constructor (librecomp's ModContext):
// bring pthreads up before any of them run.
extern "C" int pthread_init(void);
__attribute__((constructor(101))) static void conker_vita_early_pthread_init() {
    pthread_init();
}

extern "C" int posix_memalign(void** memptr, size_t alignment, size_t size) {
    void* p = memalign(alignment < sizeof(void*) ? sizeof(void*) : alignment, size);
    if (p == nullptr) {
        return 12; // ENOMEM
    }
    *memptr = p;
    return 0;
}
