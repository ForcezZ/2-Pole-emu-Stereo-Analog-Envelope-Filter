#include "TwoPoleFilter.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

extern "C" {

typedef long VstIntPtr;
typedef int VstInt32;

struct AEffect;
typedef VstIntPtr (*audioMasterCallback)(AEffect* effect, VstInt32 opcode, VstInt32 index,
                                         VstIntPtr value, void* ptr, float opt);

enum VstOpcode {
    effOpen = 0,
    effClose = 1,
    effSetProgram = 2,
    effGetProgram = 3,
    effSetSampleRate = 10,
    effSetBlockSize = 11,
    effMainsChanged = 12,
    effGetParamLabel = 6,
    effGetParamDisplay = 7,
    effGetParamName = 8,
    effGetEffectName = 47,
    effGetVendorString = 48,
    effGetProductString = 49,
    effGetVendorVersion = 50,
    effCanDo = 51,
    effGetVstVersion = 58
};

struct AEffect {
    VstInt32 magic;
    VstIntPtr (*dispatcher)(AEffect*, VstInt32, VstInt32, VstIntPtr, void*, float);
    void (*process)(AEffect*, float**, float**, VstInt32);
    void (*setParameter)(AEffect*, VstInt32, float);
    float (*getParameter)(AEffect*, VstInt32);
    VstInt32 numPrograms;
    VstInt32 numParams;
    VstInt32 numInputs;
    VstInt32 numOutputs;
    VstInt32 flags;
    VstIntPtr resvd1;
    VstIntPtr resvd2;
    VstInt32 initialDelay;
    VstInt32 realQualities;
    VstInt32 offQualities;
    float ratio;
    void* object;
    void* user;
    VstInt32 uniqueId;
    VstInt32 version;
    void (*processReplacing)(AEffect*, float**, float**, VstInt32);
    void (*processDoubleReplacing)(AEffect*, double**, double**, VstInt32);
    char future[56];
};

constexpr VstInt32 kEffectMagic = (('V' << 24) | ('s' << 16) | ('t' << 8) | 'P');
constexpr VstInt32 effFlagsCanReplacing = 1 << 4;

enum ParamIndex {
    kCutoff = 0,
    kResonance = 1,
    kDrive = 2,
    kEnvAmount = 3,
    kMix = 4,
    kNumParams = 5
};

struct TwoPoleChannelState {
    float lp = 0.0f;
    float bp = 0.0f;
    float env = 0.0f;

    void reset() {
        lp = 0.0f;
        bp = 0.0f;
        env = 0.0f;
    }

    float step(float x, float cutoffHz, float resonanceNorm, float driveNorm, double sampleRate) {
        const float sr = (sampleRate > 1000.0) ? static_cast<float>(sampleRate) : 44100.0f;
        const float peak = std::fabs(x);
        const float envCoeff = (peak > env) ? 0.05f : 0.0005f;
        env += (peak - env) * envCoeff;

        const float f = std::clamp(cutoffHz, 20.0f, sr * 0.45f);
        const float g = 2.0f * std::sin(3.14159265358979323846f * f / sr);
        const float q = 1.0f - std::clamp(resonanceNorm, 0.0f, 0.98f) * 0.92f;
        const float driven = x * (1.0f + std::clamp(driveNorm, 0.0f, 1.0f) * 4.0f);

        const float hp = driven - lp - q * bp;
        bp += g * hp;
        lp += g * bp;
        return std::tanh(lp);
    }
};

struct FilterPluginInstance {
    AEffect effect{};
    audioMasterCallback hostCallback = nullptr;
    TwoPoleChannelState chL;
    TwoPoleChannelState chR;
    double sampleRate = 44100.0;
    float params[kNumParams]{ 0.35f, 0.20f, 0.15f, 0.50f, 1.00f };
};

static void vstSetParameter(AEffect* effect, VstInt32 index, float value) {
    auto* inst = static_cast<FilterPluginInstance*>(effect->object);
    if (!inst || index < 0 || index >= kNumParams) return;
    inst->params[index] = std::clamp(value, 0.0f, 1.0f);
}

static float vstGetParameter(AEffect* effect, VstInt32 index) {
    auto* inst = static_cast<FilterPluginInstance*>(effect->object);
    if (!inst || index < 0 || index >= kNumParams) return 0.0f;
    return inst->params[index];
}

static void vstProcessReplacing(AEffect* effect, float** inputs, float** outputs, VstInt32 sampleFrames) {
    auto* inst = static_cast<FilterPluginInstance*>(effect->object);
    if (!inst || sampleFrames <= 0) return;

    float* inL = inputs[0];
    float* inR = (effect->numInputs > 1 && inputs[1]) ? inputs[1] : inputs[0];
    float* outL = outputs[0];
    float* outR = (effect->numOutputs > 1 && outputs[1]) ? outputs[1] : nullptr;

    const float baseCut = 20.0f * std::pow(1000.0f, std::clamp(inst->params[kCutoff], 0.0f, 1.0f));
    const float res = inst->params[kResonance];
    const float drive = inst->params[kDrive];
    const float envAmt = inst->params[kEnvAmount];
    const float mix = inst->params[kMix];
    const float maxFreq = static_cast<float>(inst->sampleRate) * 0.45f;

    for (VstInt32 i = 0; i < sampleFrames; ++i) {
        const float sL = inL ? inL[i] : 0.0f;
        const float sR = inR ? inR[i] : sL;

        const float envLevel = 0.5f * (inst->chL.env + inst->chR.env);
        const float modHz = std::clamp(baseCut + envLevel * envAmt * 8000.0f, 20.0f, maxFreq);

        const float yL = inst->chL.step(sL, modHz, res, drive, inst->sampleRate);
        const float yR = inst->chR.step(sR, modHz, res, drive, inst->sampleRate);

        if (outL) outL[i] = sL * (1.0f - mix) + yL * mix;
        if (outR) outR[i] = sR * (1.0f - mix) + yR * mix;
    }
}

static VstIntPtr vstDispatcher(AEffect* effect, VstInt32 opcode, VstInt32 index,
                               VstIntPtr value, void* ptr, float opt) {
    auto* inst = static_cast<FilterPluginInstance*>(effect->object);
    if (!inst) return 0;

    switch (opcode) {
        case effOpen:
            return 0;
        case effClose:
            delete inst;
            return 0;
        case effSetSampleRate:
            inst->sampleRate = (opt > 1.0f) ? static_cast<double>(opt) : 44100.0;
            return 0;
        case effSetBlockSize:
            return 0;
        case effMainsChanged:
            if (value == 0) {
                inst->chL.reset();
                inst->chR.reset();
            }
            return 0;
        case effGetParamName:
            if (ptr && index >= 0 && index < kNumParams) {
                static const char* names[kNumParams] = { "Cutoff", "Resonance", "Drive", "Env Amt", "Mix" };
                std::strncpy(static_cast<char*>(ptr), names[index], 24);
                static_cast<char*>(ptr)[24] = '\0';
            }
            return 0;
        case effGetParamDisplay:
            if (ptr && index >= 0 && index < kNumParams) {
                std::snprintf(static_cast<char*>(ptr), 24, "%.0f%%", inst->params[index] * 100.0f);
            }
            return 0;
        case effGetEffectName:
            if (ptr) std::strncpy(static_cast<char*>(ptr), "2 Pole Stereo Env Filter", 31);
            return 1;
        case effGetVendorString:
            if (ptr) std::strncpy(static_cast<char*>(ptr), "CustomARM", 31);
            return 1;
        case effGetProductString:
            if (ptr) std::strncpy(static_cast<char*>(ptr), "2 Pole emu Stereo Analog Envelope Filter", 63);
            return 1;
        case effGetVendorVersion:
            return 1000;
        case effGetVstVersion:
            return 2400;
        case effCanDo:
            if (ptr) {
                const char* s = static_cast<const char*>(ptr);
                if (std::strcmp(s, "receiveVstEvents") == 0 ||
                    std::strcmp(s, "receiveVstMidiEvent") == 0 ||
                    std::strcmp(s, "plugAsChannelInsert") == 0 ||
                    std::strcmp(s, "plugAsSend") == 0) {
                    return 1;
                }
            }
            return 0;
        default:
            return 0;
    }
}

__attribute__((visibility("default")))
AEffect* VSTPluginMain(audioMasterCallback audioMaster) {
    auto* inst = new FilterPluginInstance();
    inst->hostCallback = audioMaster;

    AEffect* eff = &inst->effect;
    eff->magic = kEffectMagic;
    eff->dispatcher = vstDispatcher;
    eff->process = nullptr;
    eff->setParameter = vstSetParameter;
    eff->getParameter = vstGetParameter;
    eff->numPrograms = 1;
    eff->numParams = kNumParams;
    eff->numInputs = 2;
    eff->numOutputs = 2;
    eff->flags = effFlagsCanReplacing;
    eff->initialDelay = 0;
    eff->object = inst;
    eff->uniqueId = (('2' << 24) | ('P' << 16) | ('E' << 8) | 'F');
    eff->version = 1000;
    eff->processReplacing = vstProcessReplacing;
    eff->processDoubleReplacing = nullptr;
    return eff;
}

} // extern "C"
