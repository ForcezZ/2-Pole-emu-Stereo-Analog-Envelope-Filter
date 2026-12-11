#include "mpc_plugin.h"
#include <algorithm>
#include <cmath>

namespace {

enum ParamIndex
{
    kCutoff = 0,
    kResona#include "mpc_plugin.h"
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
    kLfoSpeed,      // LFO rate (Hz or synced divisions)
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

        addProgram("Acid 2-Pole", {2.0f, 0.0f, 0, 650.0f,  0.65f, 0.75f, 8.0f,  0, 0.20f, 3.2f, 0, 4.0f,  190.0f, 0.05f, 10.0f, 0, false, 0.15f, 0.20f, false});
        addProgram("Analog LP",   {0.0f, 0.0f, 0, 1200.0f, 0.25f, 0.45f, 3.0f,  0, 0.10f, 1.2f, 1, 12.0f, 260.0f, 0.05f, 20.0f, 0, false, 0.0f,  0.05f, false});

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
        envLevel_   = 0.0f;
        holdTimer_  = 0.0f;
        lfoPhase_   = 0.0f;
        prevTrigger_ = false;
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
        if (rangeMode == 1)
        {
            lfoFreqHz *= 0.25f; // Slow range
        }
        if (lfoSync && ctx.transport.bpm > 1.0)
        {
            // Synchroniseer LFO-stappen op kwartnoten/achtsten rond het tempo
            const float beatHz = static_cast<float>(ctx.transport.bpm) / 60.0f;
            const float divMult = (rangeMode == 1) ? 0.25f : 1.0f;
            lfoFreqHz = std::max(0.05f, beatHz * divMult);
        }
        const float phaseInc = lfoFreqHz / sr;

        // Damping: lager = hogere resonantie, met zachte begrenzing tegen instabiliteit
        const float targetDamp = std::max(0.04f, 1.85f * (1.0f - 0.93f * targetRes));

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

            const float inL = std::tanh(rawL * gain * drive);
            const float inR = std::tanh(rawR * gain * drive);

            // LFO-golfvorm (-1..+1)
            const float lfoVal = std::sin(kTwoPi * lfoPhase_);
            lfoPhase_ += phaseInc;
            if (lfoPhase_ >= 1.0f)
            {
                lfoPhase_ -= std::floor(lfoPhase_);
            }

            // Detectiesignaal op basis van Rectify en Source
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
                envLevel_ = std::max(envLevel_, 0.95f);
                holdTimer_ = holdSamples;
            }
            prevTrigger_ = triggerActive;

            const float gated = (envSourceVal > threshold) ? (envSourceVal - threshold) / std::max(0.001f, 1.0f - threshold) : 0.0f;
            if (gated > envLevel_)
            {
                envLevel_ = atkCoeff * envLevel_ + (1.0f - atkCoeff) * gated;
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

            // Modulatie op filter-cutoff (Envelope + LFO + FM Mod)
            const float envOctaves = envLevel_ * envMod * 4.0f;
            const float lfoOctaves = lfoVal * lfoDepth * 2.5f;
            const float fmOctaves  = (lfoVal * 0.5f * fmAmt) + (0.5f * (inL + inR) * fmAmt * 1.5f);

            const float modCutoff = mpc::clamp(
                baseCut * std::pow(2.0f, envOctaves + lfoOctaves + fmOctaves),
                20.0f,
                std::min(18000.0f, sr * 0.42f));

            const float f = mpc::clamp(2.0f * std::sin(kTwoPi * modCutoff / (2.0f * sr)), 0.0f, 0.95f);

            // Linkerkanaal 2-polige SVF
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
            ctx.outputs[0][i] = std::tanh(outL * outGain);

            // Rechterkanaal 2-polige SVF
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
                ctx.outputs[1][i] = std::tanh(outR * outGain);
            }
        }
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
    float         envLevel_    = 0.0f;
    float         holdTimer_   = 0.0f;
    float         lfoPhase_    = 0.0f;
    bool          prevTrigger_ = false;
    float         sampleRate_  = 44100.0f;
};

MPC_PLUGIN_ENTRY(TwoPoleEnvFilter)nce,
    kEnvDepth,
    kAttack,
    kRelease,
    kSensitivity,
    kDrive,
    kMix,
    kGain,
    kNumParams
};

constexpr int   kMaxChannels = 2;
constexpr float kPi          = 3.14159265358979f;

struct Smoother
{
    float value = 0.0f;
    float rate  = 0.005f;

    void snap(float v) { value = v; }
    float next(float target)
    {
        value += rate * (target - value);
        return value;
    }
};

struct TwoPoleState
{
    float v0 = 0.0f;
    float v1 = 0.0f;

    void reset()
    {
        v0 = 0.0f;
        v1 = 0.0f;
    }
};

} // namespace

class TwoPoleEnvFilter : public mpc::Plugin
{
public:
    TwoPoleEnvFilter() : mpc::Plugin(makeInfo())
    {
        addParam(mpc::logParam  ("cutoff",      "Cutoff",   20.0f,  20000.0f, 1200.0f, "Hz", 0));
        addParam(mpc::floatParam("resonance",   "Res",      0.0f,   1.0f,     0.25f,   "",   2));
        addParam(mpc::floatParam("env_depth",   "EnvDepth", 0.0f,   1.0f,     0.50f,   "",   2));
        addParam(mpc::logParam  ("attack",      "Attack",   0.1f,   500.0f,   10.0f,   "ms", 1));
        addParam(mpc::logParam  ("release",     "Release",  1.0f,   2000.0f,  150.0f,   "ms", 0));
        addParam(mpc::floatParam("sensitivity", "Sens",     0.0f,   1.0f,     0.50f,   "",   2));
        addParam(mpc::floatParam("drive",       "Drive",    -24.0f, 24.0f,    0.0f,    "dB", 1));
        addParam(mpc::floatParam("mix",         "Mix",      0.0f,   100.0f,   100.0f,  "%",  0));
        addParam(mpc::floatParam("gain",        "Gain",     -24.0f, 24.0f,    0.0f,    "dB", 1));

        addProgram("Envelope Wah", {800.0f,  0.55f, 0.70f, 5.0f,  180.0f, 0.65f, 2.0f, 100.0f, 0.0f});
        addProgram("Subtle LP",     {2400.0f, 0.20f, 0.30f, 20.0f, 250.0f, 0.40f, 0.0f, 100.0f, 0.0f});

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
        envState_ = 0.0f;
        for (int ch = 0; ch < kMaxChannels; ++ch)
        {
            filters_[ch].reset();
        }
        cutoffSmooth_.snap(get(kCutoff));
        resSmooth_.snap(get(kResonance));
        envDepthSmooth_.snap(get(kEnvDepth));
        sensSmooth_.snap(get(kSensitivity));
        driveSmooth_.snap(dbToGain(get(kDrive)));
        mixSmooth_.snap(mpc::clamp(get(kMix) * 0.01f, 0.0f, 1.0f));
        gainSmooth_.snap(dbToGain(get(kGain)));
    }

    void process(mpc::ProcessContext& ctx) override
    {
        const int numFrames = ctx.numFrames;
        const int numOutputs = mpc::clamp(ctx.numOutputs, 0, kMaxChannels);
        if (numFrames <= 0 || numOutputs <= 0 || ctx.outputs == nullptr)
        {
            return;
        }

        const float sr = (ctx.sampleRate > 0.0) ? static_cast<float>(ctx.sampleRate) : sampleRate_;
        sampleRate_ = sr;

        const float targetCutoff   = mpc::clamp(get(kCutoff), 20.0f, 20000.0f);
        const float targetRes      = mpc::clamp(get(kResonance), 0.0f, 1.0f);
        const float targetEnvDepth = mpc::clamp(get(kEnvDepth), 0.0f, 1.0f);
        const float attackMs       = mpc::clamp(get(kAttack), 0.1f, 500.0f);
        const float releaseMs      = mpc::clamp(get(kRelease), 1.0f, 2000.0f);
        const float targetSens     = mpc::clamp(get(kSensitivity), 0.0f, 1.0f);
        const float targetDrive    = dbToGain(mpc::clamp(get(kDrive), -24.0f, 24.0f));
        const float targetMix      = mpc::clamp(get(kMix) * 0.01f, 0.0f, 1.0f);
        const float targetGain     = dbToGain(mpc::clamp(get(kGain), -24.0f, 24.0f));

        const float attackSamples  = std::max(1.0f, (attackMs * 0.001f) * sr);
        const float releaseSamples = std::max(1.0f, (releaseMs * 0.001f) * sr);
        const float ga = std::exp(-1.0f / attackSamples);
        const float gr = std::exp(-1.0f / releaseSamples);

        for (int i = 0; i < numFrames; ++i)
        {
            if (ctx.outputs[0] == nullptr || (numOutputs > 1 && ctx.outputs[1] == nullptr))
            {
                continue;
            }

            const float cutoff   = cutoffSmooth_.next(targetCutoff);
            const float res      = resSmooth_.next(targetRes);
            const float envDepth = envDepthSmooth_.next(targetEnvDepth);
            const float sens     = sensSmooth_.next(targetSens);
            const float drive    = driveSmooth_.next(targetDrive);
            const float mix      = mixSmooth_.next(targetMix);
            const float gain     = gainSmooth_.next(targetGain);

            const float inL = (ctx.inputs != nullptr && ctx.numInputs > 0 && ctx.inputs[0] != nullptr)
                                  ? ctx.inputs[0][i] : 0.0f;
            const float inR = (ctx.inputs != nullptr && ctx.numInputs > 1 && ctx.inputs[1] != nullptr)
                                  ? ctx.inputs[1][i] : inL;

            const float drivenL = inL * drive;
            const float drivenR = inR * drive;

            const float detector = mpc::clamp(0.5f * (std::fabs(drivenL) + std::fabs(drivenR)) * (sens * 2.0f), 0.0f, 1.0f);
            if (detector > envState_)
            {
                envState_ = ga * envState_ + (1.0f - ga) * detector;
            }
            else
            {
                envState_ = gr * envState_ + (1.0f - gr) * detector;
            }

            const float modCutoff = mpc::clamp(
                cutoff * std::pow(2.0f, envState_ * envDepth * 4.0f),
                20.0f,
                std::min(20000.0f, sr * 0.45f));

            const float f = mpc::clamp(2.0f * std::sin(kPi * modCutoff / sr), 0.0f, 1.0f);
            const float q = 2.0f - (res * 1.95f);

            const float hpL = drivenL - filters_[0].v0 * q - filters_[0].v1;
            filters_[0].v0 += f * hpL;
            filters_[0].v1 += f * filters_[0].v0;
            const float wetL = filters_[0].v1;

            ctx.outputs[0][i] = (inL + (wetL - inL) * mix) * gain;

            if (numOutputs > 1)
            {
                const float hpR = drivenR - filters_[1].v0 * q - filters_[1].v1;
                filters_[1].v0 += f * hpR;
                filters_[1].v1 += f * filters_[1].v0;
                const float wetR = filters_[1].v1;

                ctx.outputs[1][i] = (inR + (wetR - inR) * mix) * gain;
            }
        }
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

    TwoPoleState filters_[kMaxChannels];
    Smoother     cutoffSmooth_;
    Smoother     resSmooth_;
    Smoother     envDepthSmooth_;
    Smoother     sensSmooth_;
    Smoother     driveSmooth_;
    Smoother     mixSmooth_;
    Smoother     gainSmooth_;
    float        envState_   = 0.0f;
    float        sampleRate_ = 44100.0f;
};

MPC_PLUGIN_ENTRY(TwoPoleEnvFilter)
