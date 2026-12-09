#pragma once
#include <juce_gui_basics/juce_gui_basics.h>
#include <juce_audio_processors/juce_audio_processors.h>
#include "PluginProcessor.h"

// 2 Pole emu Stereo Analog Envelope Filter
class StereoAnalogEnvelopeFilterAudioProcessorEditor : public juce::AudioProcessorEditor, private juce::Timer
{
public:
    StereoAnalogEnvelopeFilterAudioProcessorEditor (StereoAnalogEnvelopeFilterAudioProcessor&);
    ~StereoAnalogEnvelopeFilterAudioProcessorEditor() override;

    void paint (juce::Graphics&) override;
    void resized() override;
    void timerCallback() override;

private:
    StereoAnalogEnvelopeFilterAudioProcessor& audioProcessor;

    juce::Slider gainSlider, outputSlider;
    juce::Slider cutoffSlider, resonanceSlider, rectifySlider, envModSlider, driveSlider;
    juce::Slider lfoDepthSlider, lfoSpeedSlider;
    juce::Slider envAttackSlider, envDecaySlider, envThresholdSlider, envHoldSlider;

    juce::ComboBox filterModeBox;
    juce::ComboBox lfoRangeBox;
    juce::ComboBox modSourceBox;
    juce::ComboBox midiChBox, cvChBox;

    juce::TextButton triggerButton;

    using SliderAttachment = juce::AudioProcessorValueTreeState::SliderAttachment;
    using ComboBoxAttachment = juce::AudioProcessorValueTreeState::ComboBoxAttachment;

    std::vector<std::unique_ptr<SliderAttachment>> sliderAttachments;
    std::vector<std::unique_ptr<ComboBoxAttachment>> boxAttachments;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (StereoAnalogEnvelopeFilterAudioProcessorEditor)
};
