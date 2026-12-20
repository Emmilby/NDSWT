#pragma once
#include <cstdint>

namespace dsp {

static constexpr int SAMPLE_RATE = 22050;
static constexpr int WT_SIZE     = 256;   // Samples per wavetable frame
static constexpr int WT_FRAMES   = 4;     // Frames per wavetable bank
static constexpr int NUM_STEPS   = 16;
static constexpr int NUM_MODS    = 4;

// Q15 helpers (-32768..32767 -> -1.0..+1.0)
static constexpr int32_t Q15_ONE = 32767;
inline int32_t clamp16(int32_t x) {
    if (x > 32767) return 32767;
    if (x < -32768) return -32768;
    return x;
}
inline int32_t clamp_q15_pos(int32_t x) {
    if (x > 32767) return 32767;
    if (x < 0) return 0;
    return x;
}
inline int32_t mul_q15(int32_t a, int32_t b) {
    return (int32_t)(((int64_t)a * (int64_t)b) >> 15);
}

enum class FilterMode : uint8_t { LP = 0, BP = 1, HP = 2 };

enum class ModSource : uint8_t {
    None = 0,
    Env1,
    Env2,
    Lfo1,
    Lfo2,
    Velocity
};

enum class ModDest : uint8_t {
    None = 0,
    Osc1Morph,
    Osc2Morph,
    Osc1Warp,
    FilterCutoff,
    FilterRes,
    Pitch,
    Amp
};

struct ModSlot {
    ModSource src = ModSource::None;
    ModDest   dst = ModDest::None;
    int16_t   amount = 0; // -32768..32767 (Q15)
};

struct OscParams {
    uint8_t  bank   = 0;     // 0 = Basic (Sin/Tri/Saw/Sq), 1 = Formant/Harmonic
    int16_t  morph  = 0;     // 0..32767 across WT_FRAMES
    int16_t  warp   = 0;     // -16384..16384 phase warp bend
    int8_t   semi   = 0;     // -24..+24 semitones
    int8_t   detune = 0;     // cents approx
    int16_t  level  = 18000; // Q15
};

struct EnvParams {
    uint16_t attack  = 40;    // samples-scaled rate (smaller = slower)
    uint16_t decay   = 120;
    int16_t  sustain = 20000; // Q15
    uint16_t release = 80;
};

struct LfoParams {
    uint32_t phaseInc = 600000; // Q32 phase increment
    uint8_t  shape    = 0;      // 0=tri, 1=saw, 2=sq
};

struct FilterParams {
    FilterMode mode   = FilterMode::LP;
    int16_t    cutoff = 14000; // 0..32767
    int16_t    res    = 8000;  // 0..28000
};

struct FxParams {
    int16_t drive   = 6000;  // 0..32767 soft clip
    int16_t mix     = 10000; // Delay wet Q15
    uint16_t delaySamples = 5512; // ~250ms @ 22050Hz
    int16_t feedback = 14000; // Q15
};

struct Step {
    uint8_t note    = 48;    // MIDI note (C3=48)
    uint8_t gate    = 0;     // 0=off, 1=on
    uint8_t glide   = 0;     // 0=off, 1=on
    uint8_t vel     = 100;   // 0..127
    int16_t plockCutoff = -1; // -1 = none, 0..32767
    int16_t plockMorph  = -1; // -1 = none, 0..32767
};

class PocketSynth {
public:
    OscParams    osc1, osc2;
    int16_t      subLevel = 9000;
    EnvParams    env1, env2;
    LfoParams    lfo1, lfo2;
    FilterParams filt;
    FxParams     fx;
    ModSlot      mods[NUM_MODS];
    Step         steps[NUM_STEPS];

    uint16_t bpm = 124;
    bool     playing = true;
    uint8_t  currentStep = 0;

    // Last rendered mono scope samples for top screen
    static constexpr int SCOPE_SIZE = 64;
    int16_t scope[SCOPE_SIZE] = {};
    uint8_t scopeIdx = 0;

    void init();
    void renderBlock(int16_t* outL, int16_t* outR, int frames);
    void toggleStep(int idx);

private:
    static constexpr int DELAY_BUF_SIZE = 8192; // power of 2
    int16_t wavetables[2][WT_FRAMES][WT_SIZE];
    int16_t delayBuf[DELAY_BUF_SIZE] = {};
    int     delayIdx = 0;

    // Oscillator & modulation state
    uint32_t ph1 = 0, ph2 = 0, phSub = 0;
    uint32_t lfoPh1 = 0, lfoPh2 = 0;
    uint32_t curFreqInc = 0, targetFreqInc = 0;
    int32_t  curVel = 0;
    bool     curGlide = false;

    // Envelopes (Q15 level, stage 0=idle,1=atk,2=dec,3=sus,4=rel)
    int32_t env1Val = 0, env2Val = 0;
    uint8_t env1Stg = 0, env2Stg = 0;

    // SVF state
    int32_t svfLp = 0, svfBp = 0;

    // Sequencer timing
    int32_t seqSampleCounter = 0;
    int32_t gateSampleCounter = 0;
    int16_t activePlockCutoff = -1;
    int16_t activePlockMorph = -1;

    void initWavetables();
    void triggerStep(int idx);
    int32_t sampleWavetable(uint8_t bank, uint32_t phase, int32_t morphQ15, int32_t warpQ15) const;
    int32_t stepEnvelope(const EnvParams& p, int32_t& val, uint8_t& stg) const;
    int32_t stepLfo(const LfoParams& p, uint32_t& ph) const;
    static uint32_t midiNoteToInc(int32_t note);
    static int32_t softClip(int32_t x, int32_t driveQ15);
};

} // namespace dsp