#include "mpc_plugin.h"
#include <algorithm>
#include <cmath>

namespace {

enum ParamIndex
{
    kGain = 0,      // Input Gain (dB)
    kOutput,        // Output level (dB)
    kFilterMode,    // 0: LP, 1: BP, 2: HP
    kCutoff,        // Base Cutoff (Hz)
    kResonance,     // Resonance (0..1)
    kEnvMod,        // Envelope -> Cutoff depth (-1..1)
    kDrive,         // Analog Drive (dB)
    kRectify,       // 0: Full-Wave, 1: Positive/Peak
    kLfoDepth,      // LFO -> Cutoff depth (0..1)
    kLfoSpeed,      // LFO rate (Hz when unsynced)
    kLfoRange,      // 0: Fast, 1: Slow
    kAttack,        // Envelope attack (ms)
    kDecay,         // Envelope decay (ms)
    kThreshold,     // Envelope threshold (0..1)
    kHoldTime,      // Envelope hold time (ms)
    kEnvSource,     // 0: Input, 1: LFO, 2: Env+LFO
    kTrigger,       // Momentary/toggle trigger boost (0/1)
    kRingMod,       // Ring Mod amount (0..1)
    kFmMod,         // FM Mod amount (0..1)
    kLfoSync,       // 0: Off, 1: On
    kSyncDiv,       // 0..19: 1/2..1/192, then 1/3..1/96, then 1/5..1/160
    kSyncMode,      // 0: Normal, 1: . (Dotted), 2: d (Double), 3: t (Triplet)
    kInVu,          // Real-time Input VU level (dB)
    kOutVu,         // Real-time Output VU level (dB)
    kNumParams
};

constexpr int   kMaxChannels = 2;
constexpr float kTwoPi       = 6.283185307179586f;

struct Smoother
{
    float value = 0.0f;
    float rate  = 0.01f;

    void snap(float v) { value = v; }
    float next(float target)
    {
        value += rate * (target - value);
        return value;
    }
};

struct SvFilterState
{
    float lp = 0.0f;
    float bp = 0.0f;

    void reset()
    {
        lp = 0.0f;
        bp = 0.0f;
    }
};

struct VuMeter
{
    float level = 0.0f;

    void reset() { level = 0.0f; }

    float next(float samplePeak, float sampleRate)
    {
        const float sr = std::max(1.0f, sampleRate);
        // Classic VU ballistics (~300 ms integration/fall time)
        const float attackCoeff = std::exp(-1.0f / std::max(1.0f, 0.015f * sr));
        const float decayCoeff  = std::exp(-1.0f / std::max(1.0f, 0.300f * sr));
        const float coeff       = (samplePeak > level) ? attackCoeff : decayCoeff;
        level = coeff * level + (1.0f - coeff) * samplePeak;
        return level;
    }
};

float syncDivisionToCyclesPerBeat(int divIndex)
{
    // 1 beat = 1/4 note. Cycles per beat = (1/4) / (1/denom) = denom / 4.
    switch (divIndex)
    {
        // 1/2 and straight divisions
        case 0:  return 2.0f / 4.0f;    // 1/2
        case 1:  return 4.0f / 4.0f;    // 1/4
        case 2:  return 8.0f / 4.0f;    // 1/8
        case 3:  return 16.0f / 4.0f;   // 1/16
        case 4:  return 32.0f / 4.0f;   // 1/32
        case 5:  return 64.0f / 4.0f;   // 1/64
        case 6:  return 128.0f / 4.0f;  // 1/128
        case 7:  return 192.0f / 4.0f;  // 1/192

        // 1/3 divisions
        case 8:  return 3.0f / 4.0f;    // 1/3
        case 9:  return 6.0f / 4.0f;    // 1/6
        case 10: return 12.0f / 4.0f;   // 1/12
        case 11: return 24.0f / 4.0f;   // 1/24
        case 12: return 48.0f / 4.0f;   // 1/48
        case 13: return 96.0f / 4.0f;   // 1/96

        // 1/5 divisions
        case 14: return 5.0f / 4.0f;    // 1/5
        case 15: return 10.0f / 4.0f;   // 1/10
        case 16: return 20.0f / 4.0f;   // 1/20
        case 17: return 40.0f / 4.0f;   // 1/40
        case 18: return 80.0f / 4.0f;   // 1/80
        case 19: return 160.0f / 4.0f;  // 1/160

        default: return 1.0f;
    }
}

float syncModeToRateMultiplier(int modeIndex)
{
    switch (modeIndex)
    {
        case 1:  return 1.0f / 1.5f; // '.' mode (dotted: 1.5x duration -> slower rate)
        case 2:  return 2.0f;        // 'd' mode (double rate)
        case 3:  return 1.5f;        // 't' mode (triplet rate)
        default: return 1.0f;        // Normal
    }
}

} // namespace

class TwoPoleEnvFilter : public mpc::Plugin
{
public:
    TwoPoleEnvFilter() : mpc::Plugin(makeInfo())
    {
        addParam(mpc::floatParam ("gain",       "Gain",      -24.0f, 24.0f,    0.0f,    "dB", 1));
        addParam(mpc::floatParam ("output",     "Output",    -24.0f, 24.0f,    0.0f,    "dB", 1));
        addParam(mpc::choiceParam("mode",       "Mode",      {"LP", "BP", "HP"}, 0));
        addParam(mpc::logParam   ("cutoff",     "Cutoff",    20.0f,  18000.0f, 900.0f,  "Hz", 0));
        addParam(mpc::floatParam ("resonance",  "Resonance", 0.0f,   1.0f,     0.25f,   "",   2));
        addParam(mpc::floatParam ("env_mod",    "Env Mod",   -1.0f,  1.0f,     0.50f,   "",   2));
        addParam(mpc::floatParam ("drive",      "Drive",     0.0f,   24.0f,    3.0f,    "dB", 1));
        addParam(mpc::choiceParam("rectify",    "Rectify",   {"Full", "Peak"}, 0));
        addParam(mpc::floatParam ("lfo_depth",  "Depth",     0.0f,   1.0f,     0.15f,   "",   2));
        addParam(mpc::logParam   ("lfo_speed",  "Speed",     0.05f,  20.0f,    1.5f,    "Hz", 2));
        addParam(mpc::choiceParam("lfo_range",  "Range",     {"Fast", "Slow"}, 0));
        addParam(mpc::logParam   ("attack",     "Attack",    0.1f,   500.0f,   8.0f,    "ms", 1));
        addParam(mpc::logParam   ("decay",      "Decay",     5.0f,   2500.0f,  220.0f,  "ms", 0));
        addParam(mpc::floatParam ("threshold",  "Threshold", 0.0f,   1.0f,     0.05f,   "",   2));
        addParam(mpc::floatParam ("hold_time",  "Hold Time", 0.0f,   500.0f,   15.0f,   "ms", 0));
        addParam(mpc::choiceParam("source",     "Source",    {"Input", "LFO", "Both"}, 0));
        addParam(mpc::boolParam  ("trigger",    "Trigger",   false));
        addParam(mpc::floatParam ("ring_mod",   "Ring Mod",  0.0f,   1.0f,     0.0f,    "",   2));
        addParam(mpc::floatParam ("fm_mod",     "FM Mod",    0.0f,   1.0f,     0.0f,    "",   2));
        addParam(mpc::boolParam  ("lfo_sync",   "LFO Sync",  false));
        addParam(mpc::choiceParam("sync_div",   "Sync Div",  {
            "1/2", "1/4", "1/8", "1/16", "1/32", "1/64", "1/128", "1/192",
            "1/3", "1/6", "1/12", "1/24", "1/48", "1/96",
            "1/5", "1/10", "1/20", "1/40", "1/80", "1/160"
        }, 1));
        addParam(mpc::choiceParam("sync_mode",  "Sync Mode", {"Normal", ".", "d", "t"}, 0));
        addParam(mpc::floatParam ("in_vu",      "In VU",     -60.0f, 6.0f,     -60.0f,  "dB", 1));
        addParam(mpc::floatParam ("out_vu",     "Out VU",    -60.0f, 6.0f,     -60.0f,  "dB", 1));

        addProgram("Acid 2-Pole", {2.0f, 0.0f, 0, 650.0f,  0.65f, 0.75f, 8.0f,  0, 0.20f, 3.2f, 0, 4.0f,  190.0f, 0.05f, 10.0f, 0, false, 0.15f, 0.20f, false, 2, 0, -60.0f, -60.0f});
        addProgram("Analog LP",   {0.0f, 0.0f, 0, 1200.0f, 0.25f, 0.45f, 3.0f,  0, 0.10f, 1.2f, 1, 12.0f, 260.0f, 0.05f, 20.0f, 0, false, 0.0f,  0.05f, false, 1, 0, -60.0f, -60.0f});

        reset();
    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        (void)maxBlockSize;
        sampleRate_ = (sampleRate > 0.0) ? static_cast<float>(sampleRate) : 44100.0f;
        reset();
    }

    void reset() override
    {
        envLevel_    = 0.0f;
        holdTimer_   = 0.0f;
        lfoPhase_    = 0.0f;
        prevTrigger_ = false;
        inVu_.reset();
        outVu_.reset();
        for (int ch = 0; ch < kMaxChannels; ++ch)
        {
            svf_[ch].reset();
        }
        gainSmooth_.snap(dbToGain(get(kGain)));
        outSmooth_.snap(dbToGain(get(kOutput)));
        cutoffSmooth_.snap(get(kCutoff));
        resSmooth_.snap(get(kResonance));
        envModSmooth_.snap(get(kEnvMod));
        driveSmooth_.snap(dbToGain(get(kDrive)));
        lfoDepthSmooth_.snap(get(kLfoDepth));
        ringSmooth_.snap(get(kRingMod));
        fmSmooth_.snap(get(kFmMod));
    }

    void process(mpc::ProcessContext& ctx) override
    {
        const int numFrames  = ctx.numFrames;
        const int numOutputs = mpc::clamp(ctx.numOutputs, 0, kMaxChannels);
        if (numFrames <= 0 || numOutputs <= 0 || ctx.outputs == nullptr)
        {
            return;
        }

        const float sr = (ctx.sampleRate > 0.0) ? static_cast<float>(ctx.sampleRate) : sampleRate_;
        sampleRate_ = sr;

        const float targetGain   = dbToGain(mpc::clamp(get(kGain), -24.0f, 24.0f));
        const float targetOut    = dbToGain(mpc::clamp(get(kOutput), -24.0f, 24.0f));
        const int   mode         = mpc::clamp(getInt(kFilterMode), 0, 2);
        const float targetCutoff = mpc::clamp(get(kCutoff), 20.0f, 18000.0f);
        const float targetRes    = mpc::clamp(get(kResonance), 0.0f, 1.0f);
        const float targetEnvMod = mpc::clamp(get(kEnvMod), -1.0f, 1.0f);
        const float targetDrive  = dbToGain(mpc::clamp(get(kDrive), 0.0f, 24.0f));
        const int   rectMode     = mpc::clamp(getInt(kRectify), 0, 1);
        const float targetLfoD   = mpc::clamp(get(kLfoDepth), 0.0f, 1.0f);
        const int   rangeMode    = mpc::clamp(getInt(kLfoRange), 0, 1);
        const bool  lfoSync      = getBool(kLfoSync);
        const int   syncDiv      = mpc::clamp(getInt(kSyncDiv), 0, 19);
        const int   syncMode     = mpc::clamp(getInt(kSyncMode), 0, 3);
        const float rawSpeed     = mpc::clamp(get(kLfoSpeed), 0.05f, 20.0f);

        const float attackSamples = std::max(1.0f, (mpc::clamp(get(kAttack), 0.1f, 500.0f) * 0.001f) * sr);
        const float decaySamples  = std::max(1.0f, (mpc::clamp(get(kDecay), 5.0f, 2500.0f) * 0.001f) * sr);
        const float threshold     = mpc::clamp(get(kThreshold), 0.0f, 1.0f);
        const float holdSamples   = (mpc::clamp(get(kHoldTime), 0.0f, 500.0f) * 0.001f) * sr;
        const int   sourceMode    = mpc::clamp(getInt(kEnvSource), 0, 2);
        const bool  triggerActive = getBool(kTrigger);

        const float targetRing    = mpc::clamp(get(kRingMod), 0.0f, 1.0f);
        const float targetFm      = mpc::clamp(get(kFmMod), 0.0f, 1.0f);

        const float atkCoeff = std::exp(-1.0f / attackSamples);
        const float decCoeff = std::exp(-1.0f / decaySamples);

        float lfoFreqHz = rawSpeed;
        if (lfoSync)
        {
            const double bpm = (ctx.transport.bpm > 1.0) ? ctx.transport.bpm : 120.0;
            const float beatHz = static_cast<float>(bpm) / 60.0f;
            const float cyclesPerBeat = syncDivisionToCyclesPerBeat(syncDiv);
            const float modeMult = syncModeToRateMultiplier(syncMode);
            lfoFreqHz = std::max(0.05f, beatHz * cyclesPerBeat * modeMult);
        }
        else if (rangeMode == 1)
        {
            lfoFreqHz *= 0.25f;
        }
        const float phaseInc = lfoFreqHz / sr;

        const float targetDamp = std::max(0.04f, 1.85f * (1.0f - 0.93f * targetRes));

        float blockPeakIn  = 0.0f;
        float blockPeakOut = 0.0f;

        for (int i = 0; i < numFrames; ++i)
        {
            if (ctx.outputs[0] == nullptr || (numOutputs > 1 && ctx.outputs[1] == nullptr))
            {
                continue;
            }

            const float gain     = gainSmooth_.next(targetGain);
            const float outGain  = outSmooth_.next(targetOut);
            const float baseCut  = cutoffSmooth_.next(targetCutoff);
            const float damp     = resSmooth_.next(targetDamp);
            const float envMod   = envModSmooth_.next(targetEnvMod);
            const float drive    = driveSmooth_.next(targetDrive);
            const float lfoDepth = lfoDepthSmooth_.next(targetLfoD);
            const float ringAmt  = ringSmooth_.next(targetRing);
            const float fmAmt    = fmSmooth_.next(targetFm);

            const float rawL = (ctx.inputs != nullptr && ctx.numInputs > 0 && ctx.inputs[0] != nullptr)
                                   ? ctx.inputs[0][i] : 0.0f;
            const float rawR = (ctx.inputs != nullptr && ctx.numInputs > 1 && ctx.inputs[1] != nullptr)
                                   ? ctx.inputs[1][i] : rawL;

            blockPeakIn = std::max(blockPeakIn, std::max(std::fabs(rawL), std::fabs(rawR)));

            const float inL = std::tanh(rawL * gain * drive);
            const float inR = std::tanh(rawR * gain * drive);

            const float lfoVal = std::sin(kTwoPi * lfoPhase_);
            lfoPhase_ += phaseInc;
            if (lfoPhase_ >= 1.0f)
            {
                lfoPhase_ -= std::floor(lfoPhase_);
            }

            const float detIn = (rectMode == 1)
                                    ? std::max(0.0f, std::max(inL, inR))
                                    : 0.5f * (std::fabs(inL) + std::fabs(inR));

            float envSourceVal = detIn;
            if (sourceMode == 1)
            {
                envSourceVal = 0.5f * (lfoVal + 1.0f);
            }
            else if (sourceMode == 2)
            {
                envSourceVal = mpc::clamp(0.5f * detIn + 0.5f * (0.5f * (lfoVal + 1.0f)), 0.0f, 1.0f);
            }

            if (triggerActive && !prevTrigger_)
            {
                envLevel_  = std::max(envLevel_, 0.95f);
                holdTimer_ = holdSamples;
            }
            prevTrigger_ = triggerActive;

            const float gated = (envSourceVal > threshold) ? (envSourceVal - threshold) / std::max(0.001f, 1.0f - threshold) : 0.0f;
            if (gated > envLevel_)
            {
                envLevel_  = atkCoeff * envLevel_ + (1.0f - atkCoeff) * gated;
                holdTimer_ = holdSamples;
            }
            else if (holdTimer_ > 0.0f)
            {
                holdTimer_ -= 1.0f;
            }
            else
            {
                envLevel_ = decCoeff * envLevel_ + (1.0f - decCoeff) * gated;
            }

            const float envOctaves = envLevel_ * envMod * 4.0f;
            const float lfoOctaves = lfoVal * lfoDepth * 2.5f;
            const float fmOctaves  = (lfoVal * 0.5f * fmAmt) + (0.5f * (inL + inR) * fmAmt * 1.5f);

            const float modCutoff = mpc::clamp(
                baseCut * std::pow(2.0f, envOctaves + lfoOctaves + fmOctaves),
                20.0f,
                std::min(18000.0f, sr * 0.42f));

            const float f = mpc::clamp(2.0f * std::sin(kTwoPi * modCutoff / (2.0f * sr)), 0.0f, 0.95f);

            SvFilterState& stL = svf_[0];
            const float hpL = (inL - stL.lp - damp * stL.bp);
            stL.bp = std::tanh(stL.bp + f * hpL);
            stL.lp = std::tanh(stL.lp + f * stL.bp);
            float outL = stL.lp;
            if (mode == 1) outL = stL.bp;
            else if (mode == 2) outL = hpL;
            if (ringAmt > 0.0001f)
            {
                outL = outL * (1.0f - ringAmt) + (outL * lfoVal) * ringAmt;
            }
            const float finalL = std::tanh(outL * outGain);
            ctx.outputs[0][i] = finalL;
            blockPeakOut = std::max(blockPeakOut, std::fabs(finalL));

            if (numOutputs > 1)
            {
                SvFilterState& stR = svf_[1];
                const float hpR = (inR - stR.lp - damp * stR.bp);
                stR.bp = std::tanh(stR.bp + f * hpR);
                stR.lp = std::tanh(stR.lp + f * stR.bp);
                float outR = stR.lp;
                if (mode == 1) outR = stR.bp;
                else if (mode == 2) outR = hpR;
                if (ringAmt > 0.0001f)
                {
                    outR = outR * (1.0f - ringAmt) + (outR * lfoVal) * ringAmt;
                }
                const float finalR = std::tanh(outR * outGain);
                ctx.outputs[1][i] = finalR;
                blockPeakOut = std::max(blockPeakOut, std::fabs(finalR));
            }
        }

        const float smoothedIn  = inVu_.next(blockPeakIn, sr);
        const float smoothedOut = outVu_.next(blockPeakOut, sr);
        set(kInVu, mpc::clamp(gainToDb(smoothedIn), -60.0f, 6.0f));
        set(kOutVu, mpc::clamp(gainToDb(smoothedOut), -60.0f, 6.0f));
    }

private:
    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo info;
        info.name         = "Two Pole Env Filter";
        info.vendor       = "ForcezZ";
        info.uniqueId     = MPC_FOURCC(kUid[0], kUid[1], kUid[2], kUid[3]);
        info.version      = 1000;
        info.isInstrument = false;
        info.numInputs    = 2;
        info.numOutputs   = 2;
        info.tailSamples  = 1;
        return info;
    }

    static constexpr char kUid[5] = "FJBw";

    static float dbToGain(float dB) { return std::pow(10.0f, dB / 20.0f); }
    static float gainToDb(float gain)
    {
        return (gain > 1.0e-6f) ? (20.0f * std::log10(gain)) : -60.0f;
    }

    SvFilterState svf_[kMaxChannels];
    Smoother      gainSmooth_;
    Smoother      outSmooth_;
    Smoother      cutoffSmooth_;
    Smoother      resSmooth_;
    Smoother      envModSmooth_;
    Smoother      driveSmooth_;
    Smoother      lfoDepthSmooth_;
    Smoother      ringSmooth_;
    Smoother      fmSmooth_;
    VuMeter       inVu_;
    VuMeter       outVu_;
    float         envLevel_    = 0.0f;
    float         holdTimer_   = 0.0f;
    float         lfoPhase_    = 0.0f;
    bool          prevTrigger_ = false;
    float         sampleRate_  = 44100.0f;
};

MPC_PLUGIN_ENTRY(TwoPoleEnvFilter)
