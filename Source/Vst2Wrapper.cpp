#include "TwoPoleFilter.h"
#include <algorithm>
#include <cmath>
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

struct FilterPluginInstance {
    AEffect effect{};
    audioMasterCallback hostCallback = nullptr;
    TwoPoleFilter filterL;
    TwoPoleFilter filterR;
    double sampleRate = 44100.0;
    float params[kNumParams]{ 0.35f, 0.20f, 0.15f, 0.50f, 1.00f };
    float envState = 0.0f;

    void applyParams() {
        const float cutNorm = params[kCutoff];
        const float freq = 20.0f * std::pow(1000.0f, std::clamp(cutNorm, 0.0f, 1.0f));
        const float res = std::clamp(params[kResonance], 0.0f, 1.0f);
        const float drive = std::clamp(params[kDrive], 0.0f, 1.0f);
        // Pas aan op de exacte setters/methodes van jouw TwoPoleFilter-klasse:
        filterL.setSampleRate(sampleRate);
        filterR.setSampleRate(sampleRate);
        filterL.setCutoff(freq);
        filterR.setCutoff(freq);
        filterL.setResonance(res);
        filterR.setResonance(res);
        (void)drive;
    }
};

static void vstSetParameter(AEffect* effect, VstInt32 index, float value) {
    auto* inst = static_cast<FilterPluginInstance*>(effect->object);
    if (!inst || index < 0 || index >= kNumParams) return;
    inst->params[index] = std::clamp(value, 0.0f, 1.0f);
    inst->applyParams();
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

    const float mix = inst->params[kMix];
    const float envAmt = inst->params[kEnvAmount];
    const float baseCut = 20.0f * std::pow(1000.0f, inst->params[kCutoff]);

    for (VstInt32 i = 0; i < sampleFrames; ++i) {
        const float sL = inL ? inL[i] : 0.0f;
        const float sR = inR ? inR[i] : sL;

        // Eenvoudige envelope-volger op het ingangssignaal
        const float peak = std::max(std::abs(sL), std::abs(sR));
        const float coeff = (peak > inst->envState) ? 0.05f : 0.0005f;
        inst->envState += (peak - inst->envState) * coeff;

        const float modHz = std::clamp(baseCut + inst->envState * envAmt * 8000.0f,
                                       20.0f, static_cast<float>(inst->sampleRate) * 0.45f);
        inst->filterL.setCutoff(modHz);
        inst->filterR.setCutoff(modHz);

        const float yL = inst->filterL.processSample(sL);
        const float yR = inst->filterR.processSample(sR);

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
            inst->applyParams();
            return 0;
        case effClose:
            delete inst;
            return 0;
        case effSetSampleRate:
            inst->sampleRate = (opt > 1.0f) ? static_cast<double>(opt) : 44100.0;
            inst->applyParams();
            return 0;
        case effSetBlockSize:
            return 0;
        case effMainsChanged:
            if (value == 0) {
                inst->envState = 0.0f;
                inst->filterL.reset();
                inst->filterR.reset();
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
    inst->applyParams();
    return eff;
}

} // extern "C"
