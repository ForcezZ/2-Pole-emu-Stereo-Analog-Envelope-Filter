#include "mpc_plugin.h"
#include <algorithm>
#include <cmath>

namespace {

enum ParamIndex
{
    kCutoff = 0,
    kResonance,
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

            // Lees beide ingangen vooraf in voordat we in-place naar ctx.outputs schrijven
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
