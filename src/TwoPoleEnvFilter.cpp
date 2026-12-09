#include "mpc_plugin.h"
#include <cmath>
#include <algorithm>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

class TwoPoleEnvFilter : public mpc::Plugin {
public:
    TwoPoleEnvFilter(const mpc::PluginInfo& info) : mpc::Plugin(info) {
        // Initialiseer parameters met standaardwaarden
        cutoffParam = 1000.0f;
        resParam = 0.5f;
        envDepthParam = 0.5f;
        attackParam = 15.0f;
        releaseParam = 200.0f;
        sensParam = 0.5f;
        driveParam = 0.0f;
        mixParam = 100.0f;
        gainParam = 0.0f;

        // Envelope follower state
        envState = 0.0f;

        // Filter coefficients en state (Stereo: L=0, R=1)
        for (int i = 0; i < 2; ++i) {
            v0[i] = 0.0f;
            v1[i] = 0.0f;
        }
    }

    void prepareToPlay(double sampleRate, int maxBlockSize) override {
        sRate = static_cast<float>(sampleRate);
        if (sRate <= 0.0f) sRate = 44100.0f;

        envState = 0.0f;
        for (int i = 0; i < 2; ++i) {
            v0[i] = 0.0f;
            v1[i] = 0.0f;
        }
    }

    void setParameter(int index, float value) override {
        switch (index) {
            case 0: cutoffParam = value; break;
            case 1: resParam = value; break;
            case 2: envDepthParam = value; break;
            case 3: attackParam = value; break;
            case 4: releaseParam = value; break;
            case 5: sensParam = value; break;
            case 6: driveParam = value; break;
            case 7: mixParam = value; break;
            case 8: gainParam = value; break;
        }
    }

    float getParameter(int index) const override {
        switch (index) {
            case 0: return cutoffParam;
            case 1: return resParam;
            case 2: return envDepthParam;
            case 3: return attackParam;
            case 4: return releaseParam;
            case 5: return sensParam;
            case 6: return driveParam;
            case 7: return mixParam;
            case 8: return gainParam;
            default: return 0.0f;
        }
    }

    void processAudio(const float** inputs, float** outputs, int numChannels, int numSamples) override {
        if (numSamples <= 0) return;

        // Bereken tijdcoëfficiënten voor envelope follower
        float attackSamples = (attackParam * 0.001f) * sRate;
        float releaseSamples = (releaseParam * 0.001f) * sRate;
        float ga = (attackSamples > 1.0f) ? std::exp(-1.0f / attackSamples) : 0.0f;
        float gr = (releaseSamples > 1.0f) ? std::exp(-1.0f / releaseSamples) : 0.0f;

        // Gain en Drive multipliers
        float driveGain = std::pow(10.0f, driveParam / 20.0f);
        float outputGain = std::pow(10.0f, gainParam / 20.0f);
        float mixDry = (100.0f - mixParam) * 0.01f;
        float mixWet = mixParam * 0.01f;

        // Zorg voor minstens 1 en maximaal 2 kanalen
        int channelsToProcess = std::min(numChannels, 2);

        for (int s = 0; s < numSamples; ++s) {
            // 1. Meet inputniveau (stereo)
            float inL = inputs[0] ? inputs[0][s] : 0.0f;
            float inR = (channelsToProcess > 1 && inputs[1]) ? inputs[1][s] : inL;

            // Input met Drive
            float drivenL = inL * driveGain;
            float drivenR = inR * driveGain;

            // Envelope follower
            float inputAbs = 0.5f * (std::abs(drivenL) + std::abs(drivenR));
            float detector = inputAbs * (sensParam * 2.0f);

            if (detector > envState) {
                envState = ga * envState + (1.0f - ga) * detector;
            } else {
                envState = gr * envState + (1.0f - gr) * detector;
            }
            envState = std::clamp(envState, 0.0f, 1.0f);

            // 2. Bereken dynamische cutoff frequentie
            // Envelope depth moduleert tot max 4 octaven omhoog/omlaag
            float modAmount = envState * envDepthParam * 4.0f;
            float targetCutoff = cutoffParam * std::pow(2.0f, modAmount);
            targetCutoff = std::clamp(targetCutoff, 20.0f, std::min(20000.0f, sRate * 0.48f));

            // 3. 2-pole resonant filter coëfficiënten (Chamberlin SVF)
            float f = 2.0f * std::sin(static_cast<float>(M_PI) * targetCutoff / sRate);
            f = std::clamp(f, 0.0f, 1.0f);
            // q = 2 - 2 * resonance (resParam = 0..1 => q = 2..0.05)
            float q = 2.0f - (resParam * 1.95f);

            // Filter kanaal L
            float hpL = drivenL - v0[0] * q - v1[0];
            v0[0] += f * hpL;
            v1[0] += f * v0[0];
            float filteredL = v1[0]; // Lowpass output

            // Filter kanaal R
            float hpR = drivenR - v0[1] * q - v1[1];
            v0[1] += f * hpR;
            v1[1] += f * v0[1];
            float filteredR = v1[1]; // Lowpass output

            // Mix en output volume
            float outL = (mixDry * inL + mixWet * filteredL) * outputGain;
            float outR = (mixDry * inR + mixWet * filteredR) * outputGain;

            if (outputs[0]) outputs[0][s] = outL;
            if (channelsToProcess > 1 && outputs[1]) outputs[1][s] = outR;
        }
    }

private:
    float sRate;
    float envState;

    // Parameters
    float cutoffParam;
    float resParam;
    float envDepthParam;
    float attackParam;
    float releaseParam;
    float sensParam;
    float driveParam;
    float mixParam;
    float gainParam;

    // Filter state
    float v0[2];
    float v1[2];
};

MPC_PLUGIN_ENTRY(TwoPoleEnvFilter)
