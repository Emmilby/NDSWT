#include "synth_dsp.hpp"

namespace dsp {

// One octave of MIDI note phase increments (Q32) at SAMPLE_RATE=22050, C4=60..B4=71
// Calculated as round(freq * 2^32 / 22050)
static constexpr uint32_t NOTE_INC_OCT4[12] = {
    50953671,  // C4  261.63 Hz
    53983606,  // C#4
    57193697,  // D4
    60594692,  // D#4
    64197920,  // E4
    68015329,  // F4
    72059560,  // F#4
    76344006,  // G4
    80882885,  // G#4
    85691294,  // A4  440.00 Hz
    90785205,  // A#4
    96181563   // B4
};

// Fast integer sine approximation for [-128..127] -> Q15
static int16_t fastSin256(int idx) {
    int q = idx & 255;
    bool neg = (q >= 128);
    if (neg) q -= 128;
    if (q > 64) q = 128 - q;
    // Parabolic fit on [0..64]: y = q*(128 - q) * 32767 / 4096
    int32_t y = (q * (128 - q) * 32767) >> 12;
    return (int16_t)(neg ? -y : y);
}

uint32_t PocketSynth::midiNoteToInc(int32_t note) {
    if (note < 12) note = 12;
    if (note > 108) note = 108;
    int oct  = (note / 12) - 5; // 60 -> oct 0
    int semi = note % 12;
    uint32_t base = NOTE_INC_OCT4[semi];
    if (oct > 0) return base << oct;
    if (oct < 0) return base >> (-oct);
    return base;
}

void PocketSynth::initWavetables() {
    for (int i = 0; i < WT_SIZE; ++i) {
        // Bank 0: Basic Shapes (Sine, Triangle, Saw, Square)
        wavetables[0][0][i] = fastSin256(i);
        // Triangle
        int t = (i < 64) ? (i * 511)
              : (i < 192) ? (32767 - (i - 64) * 511)
              : (-32768 + (i - 192) * 511);
        wavetables[0][1][i] = (int16_t)clamp16(t);
        // Saw
        wavetables[0][2][i] = (int16_t)((i * 256) - 32768);
        // Square
        wavetables[0][3][i] = (i < 128) ? 28000 : -28000;

        // Bank 1: Harmonic / Formant-like procedural frames
        int32_t f0 = fastSin256(i);
        int32_t f1 = (fastSin256(i) * 2 + fastSin256(i * 2) + fastSin256(i * 3)) >> 2;
        int32_t f2 = (fastSin256(i) + fastSin256(i * 3) + fastSin256(i * 5)) / 3;
        int32_t f3 = (fastSin256(i * 2) + fastSin256(i * 4) + fastSin256(i * 7)) / 3;
        wavetables[1][0][i] = (int16_t)clamp16(f0);
        wavetables[1][1][i] = (int16_t)clamp16(f1);
        wavetables[1][2][i] = (int16_t)clamp16(f2);
        wavetables[1][3][i] = (int16_t)clamp16(f3);
    }
}

void PocketSynth::init() {
    initWavetables();

    osc1.bank = 0; osc1.morph = 10000; osc1.warp = 2000; osc1.semi = 0; osc1.level = 17000;
    osc2.bank = 1; osc2.morph = 12000; osc2.warp = 0;    osc2.semi = 7; osc2.level = 9000;

    env1 = { 600, 140, 16000, 90 };
    env2 = { 1200, 220, 8000, 120 };
    lfo1 = { 420000, 0 };
    lfo2 = { 180000, 1 };
    filt = { FilterMode::LP, 13000, 9000 };
    fx   = { 5000, 8000, 5512, 13000 };

    // Default mod matrix routing (Vital-style starter patch)
    mods[0] = { ModSource::Env2, ModDest::FilterCutoff, 14000 };
    mods[1] = { ModSource::Lfo1, ModDest::Osc1Morph,    8000 };
    mods[2] = { ModSource::Lfo2, ModDest::Osc1Warp,     6000 };
    mods[3] = { ModSource::Env1, ModDest::Amp,          32767 };

    // Starter 16-step acid/bassline sequence
    static const uint8_t initNotes[16] = {
        36, 36, 48, 36, 39, 36, 43, 46,
        36, 36, 51, 36, 41, 43, 48, 46
    };
    static const uint8_t initGates[16] = {
        1, 0, 1, 1, 1, 0, 1, 1,
        1, 1, 1, 0, 1, 1, 1, 0
    };
    static const uint8_t initGlides[16] = {
        0, 0, 1, 0, 0, 0, 1, 0,
        0, 0, 1, 0, 0, 1, 0, 0
    };

    for (int i = 0; i < NUM_STEPS; ++i) {
        steps[i].note = initNotes[i];
        steps[i].gate = initGates[i];
        steps[i].glide = initGlides[i];
        steps[i].vel = (i % 4 == 0) ? 120 : 90;
        steps[i].plockCutoff = (i == 2 || i == 10) ? 24000 : -1;
        steps[i].plockMorph  = (i == 6 || i == 14) ? 28000 : -1;
    }

    curFreqInc = midiNoteToInc(36);
    targetFreqInc = curFreqInc;
}

void PocketSynth::toggleStep(int idx) {
    if (idx >= 0 && idx < NUM_STEPS) {
        steps[idx].gate ^= 1;
    }
}

void PocketSynth::triggerStep(int idx) {
    const Step& s = steps[idx];
    if (!s.gate) return;

    targetFreqInc = midiNoteToInc(s.note);
    curGlide = (s.glide != 0);
    if (!curGlide) curFreqInc = targetFreqInc;

    curVel = (int32_t)s.vel << 8; // ~0..32512
    env1Stg = 1;
    env2Stg = 1;
    activePlockCutoff = s.plockCutoff;
    activePlockMorph  = s.plockMorph;
    gateSampleCounter = (SAMPLE_RATE * 60) / (bpm * 8); // ~50% gate
}

int32_t PocketSynth::sampleWavetable(uint8_t bank, uint32_t phase, int32_t morphQ15, int32_t warpQ15) const {
    // Basic phase warp (bend phase around midpoint)
    uint32_t p = phase;
    if (warpQ15 != 0) {
        int32_t norm = (int32_t)(p >> 17); // 0..32767
        int32_t bend = mul_q15(warpQ15, mul_q15(norm, 32767 - norm) << 2);
        int32_t warped = norm + (bend >> 1);
        if (warped < 0) warped = 0;
        if (warped > 32767) warped = 32767;
        p = (uint32_t)warped << 17;
    }

    uint32_t idx = p >> 24;          // 0..255
    uint32_t frac = (p >> 16) & 255; // 0..255
    uint32_t idx2 = (idx + 1) & 255;

    // Linear frame morph across WT_FRAMES
    int32_t m = clamp_q15_pos(morphQ15);
    int32_t mPos = m * (WT_FRAMES - 1); // 0..3*32767
    int f0 = mPos >> 15;
    if (f0 >= WT_FRAMES - 1) f0 = WT_FRAMES - 2;
    int f1 = f0 + 1;
    int32_t fFrac = mPos & 32767;

    const int16_t* tbl0 = wavetables[bank & 1][f0];
    const int16_t* tbl1 = wavetables[bank & 1][f1];

    int32_t s0 = tbl0[idx] + (((tbl0[idx2] - tbl0[idx]) * (int32_t)frac) >> 8);
    int32_t s1 = tbl1[idx] + (((tbl1[idx2] - tbl1[idx]) * (int32_t)frac) >> 8);
    return s0 + (((s1 - s0) * fFrac) >> 15);
}

int32_t PocketSynth::stepEnvelope(const EnvParams& p, int32_t& val, uint8_t& stg) const {
    switch (stg) {
        case 1: // Attack
            val += p.attack;
            if (val >= Q15_ONE) { val = Q15_ONE; stg = 2; }
            break;
        case 2: // Decay
            val -= p.decay;
            if (val <= p.sustain) { val = p.sustain; stg = 3; }
            break;
        case 3: // Sustain
            break;
        case 4: // Release
            val -= p.release;
            if (val <= 0) { val = 0; stg = 0; }
            break;
        default:
            val = 0;
            break;
    }
    return val;
}

int32_t PocketSynth::stepLfo(const LfoParams& p, uint32_t& ph) const {
    ph += p.phaseInc;
    int32_t t = (int32_t)(ph >> 17); // 0..32767
    if (p.shape == 0) { // Triangle bipolar
        return (t < 16384) ? ((t << 2) - 32768) : (32767 - ((t - 16384) << 2));
    } else if (p.shape == 1) { // Saw bipolar
        return (t << 1) - 32768;
    }
    return (t < 16384) ? 32767 : -32768; // Square
}

int32_t PocketSynth::softClip(int32_t x, int32_t driveQ15) {
    int32_t gained = x + mul_q15(x, driveQ15 << 1);
    if (gained > 32767) return 32767 - ((gained - 32767) >> 2);
    if (gained < -32768) return -32768 - ((gained + 32768) >> 2);
    return gained;
}

void PocketSynth::renderBlock(int16_t* outL, int16_t* outR, int frames) {
    const int32_t samplesPerStep = (SAMPLE_RATE * 60) / (bpm * 4);

    for (int i = 0; i < frames; ++i) {
        if (playing) {
            if (seqSampleCounter <= 0) {
                triggerStep(currentStep);
                currentStep = (currentStep + 1) & (NUM_STEPS - 1);
                seqSampleCounter = samplesPerStep;
            }
            --seqSampleCounter;

            if (gateSampleCounter > 0) {
                if (--gateSampleCounter == 0) {
                    if (env1Stg != 0) env1Stg = 4;
                    if (env2Stg != 0) env2Stg = 4;
                }
            }
        }

        // Smooth glide
        if (curGlide && curFreqInc != targetFreqInc) {
            int32_t diff = (int32_t)(targetFreqInc - curFreqInc);
            curFreqInc += diff >> 6;
        }

        // Mod sources
        int32_t e1 = stepEnvelope(env1, env1Val, env1Stg);
        int32_t e2 = stepEnvelope(env2, env2Val, env2Stg);
        int32_t l1 = stepLfo(lfo1, lfoPh1);
        int32_t l2 = stepLfo(lfo2, lfoPh2);

        // Apply compact mod matrix
        int32_t modMorph1 = (activePlockMorph >= 0) ? activePlockMorph : osc1.morph;
        int32_t modMorph2 = osc2.morph;
        int32_t modWarp1  = osc1.warp;
        int32_t modCut    = (activePlockCutoff >= 0) ? activePlockCutoff : filt.cutoff;
        int32_t modRes    = filt.res;
        int32_t modAmp    = e1;

        for (int m = 0; m < NUM_MODS; ++m) {
            if (mods[m].src == ModSource::None || mods[m].dst == ModDest::None) continue;
            int32_t sv = 0;
            switch (mods[m].src) {
                case ModSource::Env1: sv = e1; break;
                case ModSource::Env2: sv = e2; break;
                case ModSource::Lfo1: sv = l1; break;
                case ModSource::Lfo2: sv = l2; break;
                case ModSource::Velocity: sv = curVel; break;
                default: break;
            }
            int32_t delta = mul_q15(sv, mods[m].amount);
            switch (mods[m].dst) {
                case ModDest::Osc1Morph:    modMorph1 += delta; break;
                case ModDest::Osc2Morph:    modMorph2 += delta; break;
                case ModDest::Osc1Warp:     modWarp1  += delta; break;
                case ModDest::FilterCutoff: modCut    += delta; break;
                case ModDest::FilterRes:    modRes    += delta; break;
                case ModDest::Amp:          modAmp    = mul_q15(modAmp, clamp_q15_pos(delta)); break;
                default: break;
            }
        }

        // Advance oscillators
        ph1 += curFreqInc;
        uint32_t inc2 = (osc2.semi == 7) ? (curFreqInc + (curFreqInc >> 1)) : curFreqInc;
        ph2 += inc2;
        phSub += curFreqInc >> 1;

        int32_t s1 = sampleWavetable(osc1.bank, ph1, modMorph1, modWarp1);
        int32_t s2 = sampleWavetable(osc2.bank, ph2, modMorph2, osc2.warp);
        int32_t sSub = (phSub & 0x80000000u) ? 26000 : -26000;

        int32_t mix = mul_q15(s1, osc1.level)
                    + mul_q15(s2, osc2.level)
                    + mul_q15(sSub, subLevel);
        mix = clamp16(mix);

        // Fixed-point State Variable Filter (Chamberlin SVF)
        int32_t f = clamp_q15_pos(modCut) >> 1; // stabilize for SAMPLE_RATE=22050
        int32_t q = 28000 - clamp_q15_pos(modRes);
        if (q < 2500) q = 2500;

        svfLp += mul_q15(f, svfBp);
        int32_t hp = mix - svfLp - mul_q15(q, svfBp);
        svfBp += mul_q15(f, hp);
        svfLp = clamp16(svfLp);
        svfBp = clamp16(svfBp);

        int32_t filtOut = (filt.mode == FilterMode::LP) ? svfLp
                        : (filt.mode == FilterMode::BP) ? svfBp
                        : hp;

        // Amp envelope + soft drive
        int32_t sig = mul_q15(filtOut, modAmp);
        sig = softClip(sig, fx.drive);

        // Simple mono delay
        int readIdx = (delayIdx - (fx.delaySamples & (DELAY_BUF_SIZE - 1))) & (DELAY_BUF_SIZE - 1);
        int32_t dSample = delayBuf[readIdx];
        delayBuf[delayIdx] = (int16_t)clamp16(sig + mul_q15(dSample, fx.feedback));
        delayIdx = (delayIdx + 1) & (DELAY_BUF_SIZE - 1);

        int32_t out = clamp16(sig + mul_q15(dSample, fx.mix));
        int16_t pcm = (int16_t)out;

        outL[i] = pcm;
        outR[i] = pcm;

        if ((i & 3) == 0) {
            scope[scopeIdx] = pcm;
            scopeIdx = (scopeIdx + 1) & (SCOPE_SIZE - 1);
        }
    }
}

} // namespace dsp