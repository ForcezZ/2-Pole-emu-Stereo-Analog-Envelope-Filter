#pragma once
#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_dsp/juce_dsp.h>
#include "TwoPoleFilter.h"

// 2 Pole emu Stereo Analog Envelope Filter
class StereoAnalogEnvelopeFilterAudioProcessor : public juce::AudioProcessor
{
public:
    StereoAnalogEnvelopeFilterAudioProcessor();
    ~StereoAnalogEnvelopeFilterAudioProcessor() override;

    void prepareToPlay (double sampleRate, int samplesPerBlock) override;
    void releaseResources() override;
    bool isBusesLayoutSupported (const BusesLayout& layouts) const override;
    void processBlock (juce::AudioBuffer<float>&, juce::MidiBuffer&) override;

    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }

    const juce::String getName() const override { return "2 Pole emu Stereo Analog Envelope Filter"; }
    bool acceptsMidi() const override { return true; }
    bool producesMidi() const override { return true; }
    bool isMidiEffect() const override { return false; }
    double getTailLengthSeconds() const override { return 0.0; }

    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram (int) override {}
    const juce::String getProgramName (int) override { return {}; }
    void changeProgramName (int, const juce::String&) override {}

    void getStateInformation (juce::MemoryBlock& destData) override;
    void setStateInformation (const void* data, int sizeInBytes) override;

    juce::AudioProcessorValueTreeState& getAPVTS() { return apvts; }
    float getLfoPhase() const { return lfoPhase.load(); }
    bool isEnvTriggered() const { return envActive.load(); }

private:
    juce::AudioProcessorValueTreeState apvts;
    juce::AudioProcessorValueTreeState::ParameterLayout createParameterLayout();

    TwoPoleFilter filter;

    std::atomic<float> lfoPhase { 0.0f };
    std::atomic<bool> envActive { false };
    float envLevel = 0.0f;
    float holdCounter = 0.0f;
    float currentLfoVal = 0.0f;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (StereoAnalogEnvelopeFilterAudioProcessor)
};
