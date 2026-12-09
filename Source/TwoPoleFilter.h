#pragma once
#include <cmath>
#include <algorithm>

// 2 Pole emu Stereo Analog Envelope Filter
class TwoPoleFilter
{
public:
    enum Mode { LowPass = 0, BandPass, HighPass };

    TwoPoleFilter() { reset(); }

    void reset()
    {
        s1[0] = s1[1] = 0.0f;
        s2[0] = s2[1] = 0.0f;
    }

    void setSampleRate(float sr)
    {
        sampleRate = sr > 0.0f ? sr : 44100.0f;
    }

    void process(float& left, float& right, float cutoffHz, float resonance, float drive, float rectify, Mode mode)
    {
        processChannel(left, 0, cutoffHz, resonance, drive, rectify, mode);
        processChannel(right, 1, cutoffHz, resonance, drive, rectify, mode);
    }

private:
    float sampleRate = 44100.0f;
    float s1[2] = {0.0f, 0.0f};
    float s2[2] = {0.0f, 0.0f};

    void processChannel(float& x, int ch, float cutoffHz, float resonance, float drive, float rectify, Mode mode)
    {
        if (rectify > 0.001f)
        {
            float fullWave = std::abs(x);
            x = (1.0f - rectify) * x + rectify * fullWave;
        }

        float driveGain = 1.0f + drive * 5.0f;
        x = std::tanh(x * driveGain);

        cutoffHz = std::clamp(cutoffHz, 20.0f, sampleRate * 0.45f);
        float w = 2.0f * 3.14159265358979323846f * cutoffHz / sampleRate;
        float g = std::tan(w * 0.5f);
        float r = 1.0f / (0.5f + resonance * 14.5f);

        float hp = (x - (r + g) * s1[ch] - s2[ch]) / (1.0f + r * g + g * g);
        float bp = g * hp + s1[ch];
        s1[ch] = g * hp + bp;

        float lp = g * bp + s2[ch];
        s2[ch] = g * bp + lp;

        lp = std::tanh(lp);
        bp = std::tanh(bp);
        hp = std::tanh(hp);

        if (mode == LowPass)
            x = lp;
        else if (mode == BandPass)
            x = bp;
        else
            x = hp;
    }
};
