#include <nds.h>
#include <cstdio>
#include "synth_dsp.hpp"

static constexpr int RING_SAMPLES = 2048; // Total samples per channel in looping ring buffer
static constexpr int CHUNK_SIZE   = 512;  // Render chunk per fill

alignas(32) static int16_t audioBufL[RING_SAMPLES];
alignas(32) static int16_t audioBufR[RING_SAMPLES];

static dsp::PocketSynth synth;
static PrintConsole topScreen;
static PrintConsole bottomScreen;

enum class Tab : int { OSC = 0, MOD, FILT, FX, SEQ };
static Tab activeTab = Tab::OSC;
static const char* TAB_NAMES[5] = { "OSC", "MOD", "FILT", "FX", "SEQ" };

static int writeCursor = 0;

static void refillAudioChunk(int offset, int count) {
    synth.renderBlock(&audioBufL[offset], &audioBufR[offset], count);
    // Cache safety: flush ARM9 data cache so ARM7 DMA reads fresh PCM
    DC_FlushRange(&audioBufL[offset], count * sizeof(int16_t));
    DC_FlushRange(&audioBufR[offset], count * sizeof(int16_t));
}

static void drawTopScreen() {
    consoleSelect(&topScreen);
    iprintf("\x1b[0;0H");
    iprintf("=== POCKET VITAL NDS ===\n");
    iprintf("BPM:%3u  STEP:%2u  %s   \n",
            synth.bpm, synth.currentStep, synth.playing ? "[PLAY]" : "[STOP]");
    iprintf("OSC1 M:%5d W:%5d  \n", synth.osc1.morph, synth.osc1.warp);
    iprintf("FILT C:%5d R:%5d  \n", synth.filt.cutoff, synth.filt.res);
    iprintf("--------------------------------\n");

    // Compact ASCII oscilloscope (rows 6..13)
    char wave[9][33];
    for (int r = 0; r < 9; ++r) {
        for (int c = 0; c < 32; ++c) wave[r][c] = (r == 4) ? '-' : ' ';
        wave[r][32] = '\0';
    }
    for (int c = 0; c < 32; ++c) {
        int s = synth.scope[(c * 2) & (dsp::PocketSynth::SCOPE_SIZE - 1)];
        int r = 4 - (s / 8192);
        if (r < 0) r = 0;
        if (r > 8) r = 8;
        wave[r][c] = '*';
    }
    for (int r = 0; r < 9; ++r) {
        iprintf("%s\n", wave[r]);
    }
    iprintf("--------------------------------\n");
    iprintf("START: Play/Stop  L/R: +/-BPM   \n");
    iprintf("D-PAD: Adjust Active Param      \n");
}

static void drawBottomScreen() {
    consoleSelect(&bottomScreen);
    iprintf("\x1b[0;0H");

    // Top tab bar (touchable row 0..1)
    for (int i = 0; i < 5; ++i) {
        if ((int)activeTab == i)
            iprintf("[%s] ", TAB_NAMES[i]);
        else
            iprintf(" %s  ", TAB_NAMES[i]);
    }
    iprintf("\n--------------------------------\n");

    // Active tab details
    switch (activeTab) {
        case Tab::OSC:
            iprintf("OSC1 Bank:%u Morph:%5d\n", synth.osc1.bank, synth.osc1.morph);
            iprintf("OSC1 Warp:%5d Sub:%5d\n", synth.osc1.warp, synth.subLevel);
            break;
        case Tab::MOD:
            iprintf("M0: E2->Cut  Amt:%5d\n", synth.mods[0].amount);
            iprintf("M1: L1->Mrp  Amt:%5d\n", synth.mods[1].amount);
            break;
        case Tab::FILT: {
            const char* m = (synth.filt.mode == dsp::FilterMode::LP) ? "LP"
                          : (synth.filt.mode == dsp::FilterMode::BP) ? "BP" : "HP";
            iprintf("Mode:%s Cut:%5d Res:%5d\n", m, synth.filt.cutoff, synth.filt.res);
            iprintf("Press A to cycle LP/BP/HP\n");
            break;
        }
        case Tab::FX:
            iprintf("Drive:%5d  Mix:%5d\n", synth.fx.drive, synth.fx.mix);
            iprintf("DelayFb:%5d\n", synth.fx.feedback);
            break;
        case Tab::SEQ:
            iprintf("Tap grid below to toggle gates\n");
            iprintf("16-Step Pattern (2x8)\n");
            break;
    }

    // 16-step toggle grid (2 rows x 8 cols)
    iprintf("\x1b[8;0H");
    iprintf("---- 16-STEP SEQUENCER GRID ----\n");
    for (int row = 0; row < 2; ++row) {
        for (int col = 0; col < 8; ++col) {
            int idx = row * 8 + col;
            bool on = synth.steps[idx].gate != 0;
            bool cur = (synth.currentStep == idx);
            iprintf("%c%c%c ", cur ? '>' : ' ', on ? '#' : '.', cur ? '<' : ' ');
        }
        iprintf("\n\n");
    }
}

static void handleInput() {
    scanKeys();
    uint32_t down = keysDown();
    uint32_t held = keysHeld();

    if (down & KEY_START) synth.playing = !synth.playing;
    if (down & KEY_R) if (synth.bpm < 200) synth.bpm += 2;
    if (down & KEY_L) if (synth.bpm > 60)  synth.bpm -= 2;

    if (activeTab == Tab::FILT && (down & KEY_A)) {
        int m = ((int)synth.filt.mode + 1) % 3;
        synth.filt.mode = (dsp::FilterMode)m;
    }

    if (held & (KEY_LEFT | KEY_RIGHT | KEY_UP | KEY_DOWN)) {
        int dx = (held & KEY_RIGHT) ? 250 : (held & KEY_LEFT) ? -250 : 0;
        int dy = (held & KEY_UP)    ? 250 : (held & KEY_DOWN) ? -250 : 0;
        if (activeTab == Tab::OSC) {
            synth.osc1.morph = (int16_t)dsp::clamp_q15_pos(synth.osc1.morph + dx);
            int32_t w = synth.osc1.warp + dy;
            if (w > 16384) w = 16384;
            if (w < -16384) w = -16384;
            synth.osc1.warp = (int16_t)w;
        } else if (activeTab == Tab::FILT) {
            synth.filt.cutoff = (int16_t)dsp::clamp_q15_pos(synth.filt.cutoff + dx);
            synth.filt.res    = (int16_t)dsp::clamp_q15_pos(synth.filt.res + dy);
        } else if (activeTab == Tab::FX) {
            synth.fx.drive = (int16_t)dsp::clamp_q15_pos(synth.fx.drive + dx);
            synth.fx.mix   = (int16_t)dsp::clamp_q15_pos(synth.fx.mix + dy);
        }
    }

    if (down & KEY_TOUCH) {
        touchPosition touch;
        touchRead(&touch);

        // Tab bar (top 24px of bottom screen)
        if (touch.py < 24) {
            int t = touch.px / 51;
            if (t >= 0 && t < 5) activeTab = (Tab)t;
        }
        // 16-step grid (middle rows)
        else if (touch.py >= 64 && touch.py < 136) {
            int col = touch.px / 32;
            int row = (touch.py - 64) / 36;
            if (col >= 0 && col < 8 && row >= 0 && row < 2) {
                synth.toggleStep(row * 8 + col);
            }
        }
    }
}

int main() {
    videoSetMode(MODE_0_2D);
    videoSetModeSub(MODE_0_2D);
    vramSetBankA(VRAM_A_MAIN_BG);
    vramSetBankC(VRAM_C_SUB_BG);

    consoleInit(&topScreen,    0, BgType_Text4bpp, BgSize_T_256x256, 31, 0, true,  true);
    consoleInit(&bottomScreen, 0, BgType_Text4bpp, BgSize_T_256x256, 31, 0, false, true);

    synth.init();

    // Pre-fill looping stereo ring buffer
    for (int off = 0; off < RING_SAMPLES; off += CHUNK_SIZE) {
        refillAudioChunk(off, CHUNK_SIZE);
    }

    soundEnable();
    // Play stereo looping PCM buffers directly via hardware sound channels (0=left, 127=right)
    soundPlaySample(audioBufL, SoundFormat_16Bit, sizeof(audioBufL), dsp::SAMPLE_RATE, 127, 0,   true, 0);
    soundPlaySample(audioBufR, SoundFormat_16Bit, sizeof(audioBufR), dsp::SAMPLE_RATE, 127, 127, true, 0);

    // Simple frame-paced ring buffer refill (~367 samples/frame at 60Hz -> 1 chunk every frame/half)
    int frameCount = 0;
    while (pmMainLoop()) {
        handleInput();

        // Refill the next chunk ahead of playback cursor with DC_FlushRange safety
        refillAudioChunk(writeCursor, CHUNK_SIZE);
        writeCursor = (writeCursor + CHUNK_SIZE) % RING_SAMPLES;

        if ((frameCount & 1) == 0) {
            drawTopScreen();
            drawBottomScreen();
        }
        ++frameCount;

        swiWaitForVBlank();
    }

    return 0;
}