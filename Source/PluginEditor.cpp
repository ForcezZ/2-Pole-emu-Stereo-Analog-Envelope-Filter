#include "PluginEditor.h"

// 2 Pole emu Stereo Analog Envelope Filter
StereoAnalogEnvelopeFilterAudioProcessorEditor::StereoAnalogEnvelopeFilterAudioProcessorEditor (StereoAnalogEnvelopeFilterAudioProcessor& p)
    : AudioProcessorEditor (&p), audioProcessor (p)
{
    setSize (1280, 720);

    auto setupKnob = [this](juce::Slider& slider, const juce::String& paramId) {
        slider.setSliderStyle(juce::Slider::RotaryHorizontalVerticalDrag);
        slider.setTextBoxStyle(juce::Slider::NoTextBox, false, 0, 0);
        addAndMakeVisible(slider);
        sliderAttachments.push_back(std::make_unique<SliderAttachment>(audioProcessor.getAPVTS(), paramId, slider));
    };

    setupKnob(gainSlider, "gain");
    setupKnob(outputSlider, "output");
    setupKnob(cutoffSlider, "cutoff");
    setupKnob(resonanceSlider, "resonance");
    setupKnob(rectifySlider, "rectify");
    setupKnob(envModSlider, "env_mod");
    setupKnob(driveSlider, "drive");

    setupKnob(lfoDepthSlider, "lfo_depth");
    setupKnob(lfoSpeedSlider, "lfo_speed");

    setupKnob(envAttackSlider, "env_attack");
    setupKnob(envDecaySlider, "env_decay");
    setupKnob(envThresholdSlider, "env_threshold");
    setupKnob(envHoldSlider, "env_hold");

    filterModeBox.addItemList({"LP", "BP", "HP"}, 1);
    addAndMakeVisible(filterModeBox);
    boxAttachments.push_back(std::make_unique<ComboBoxAttachment>(audioProcessor.getAPVTS(), "filter_mode", filterModeBox));

    lfoRangeBox.addItemList({"Fast", "Slow", "Gemütlich"}, 1);
    addAndMakeVisible(lfoRangeBox);
    boxAttachments.push_back(std::make_unique<ComboBoxAttachment>(audioProcessor.getAPVTS(), "lfo_range", lfoRangeBox));

    modSourceBox.addItemList({"Gate", "LFO", "Follower"}, 1);
    addAndMakeVisible(modSourceBox);
    boxAttachments.push_back(std::make_unique<ComboBoxAttachment>(audioProcessor.getAPVTS(), "mod_source", modSourceBox));

    for (int i = 1; i <= 16; ++i) midiChBox.addItem("CH: " + juce::String(i), i);
    addAndMakeVisible(midiChBox);
    boxAttachments.push_back(std::make_unique<ComboBoxAttachment>(audioProcessor.getAPVTS(), "midi_ch", midiChBox));

    cvChBox.addItemList({"CH: A", "CH: B", "CH: C", "CH: D"}, 1);
    addAndMakeVisible(cvChBox);
    boxAttachments.push_back(std::make_unique<ComboBoxAttachment>(audioProcessor.getAPVTS(), "cv_ch", cvChBox));

    triggerButton.setButtonText("Trigger");
    addAndMakeVisible(triggerButton);

    startTimerHz(30);
}

StereoAnalogEnvelopeFilterAudioProcessorEditor::~StereoAnalogEnvelopeFilterAudioProcessorEditor()
{
    stopTimer();
}

void StereoAnalogEnvelopeFilterAudioProcessorEditor::timerCallback()
{
    repaint();
}

void StereoAnalogEnvelopeFilterAudioProcessorEditor::paint (juce::Graphics& g)
{
    g.fillAll (juce::Colour (0xff141414));

    auto bounds = getLocalBounds().toFloat();
    float w = bounds.getWidth();
    float h = bounds.getHeight();

    g.setColour (juce::Colour (0x1affffff));
    g.drawEllipse (w * 0.05f, h * 0.35f, 48.0f, 48.0f, 2.0f);
    g.drawEllipse (w * 0.08f, h * 0.70f, 32.0f, 32.0f, 1.5f);
    g.drawEllipse (w * 0.90f, h * 0.20f, 40.0f, 40.0f, 2.0f);
    g.drawEllipse (w * 0.92f, h * 0.65f, 52.0f, 52.0f, 2.0f);

    auto centerArea = bounds.withTrimmedLeft(w * 0.14f).withTrimmedRight(w * 0.14f);
    g.setColour(juce::Colour(0xff1e1e1e));
    g.fillRect(centerArea);
    g.setColour(juce::Colour(0xff2d2d2d));
    g.drawRect(centerArea, 2.0f);

    juce::Colour accentOrange (0xffff6f00);
    g.setColour(accentOrange);
    g.setFont(juce::Font(20.0f, juce::Font::bold));
    g.drawText("2 Pole emu Stereo Analog Envelope Filter", centerArea.getX() + 140, centerArea.getY() + 35, 520, 30, juce::Justification::centred);

    g.setFont(juce::Font(14.0f, juce::Font::bold));
    g.drawText("FILTER", centerArea.getX() + 20, centerArea.getY() + 155, 80, 20, juce::Justification::left);
    g.drawText("LFO", centerArea.getX() + 20, centerArea.getY() + 395, 80, 20, juce::Justification::left);
    g.drawText("ENV", centerArea.getX() + 420, centerArea.getY() + 395, 80, 20, juce::Justification::left);

    g.drawLine(centerArea.getX() + 20, centerArea.getY() + 175, centerArea.getRight() - 20, centerArea.getY() + 175, 1.5f);
    g.drawLine(centerArea.getX() + 20, centerArea.getY() + 415, centerArea.getRight() - 20, centerArea.getY() + 415, 1.5f);
    g.drawLine(centerArea.getX() + 390, centerArea.getY() + 415, centerArea.getX() + 390, centerArea.getBottom() - 70, 1.5f);

    g.setColour(juce::Colours::white.withAlpha(0.25f));
    auto cutoffBounds = cutoffSlider.getBounds().toFloat();
    auto center = cutoffBounds.getCentre();
    for (int r = 1; r <= 4; ++r)
    {
        g.drawEllipse(center.x - r * 22, center.y - r * 22, r * 44, r * 44, 1.0f);
    }

    float lfoPhase = audioProcessor.getLfoPhase();
    float ledAlpha = 0.3f + 0.7f * (0.5f + 0.5f * std::sin(lfoPhase));
    g.setColour(juce::Colours::lime.withAlpha(ledAlpha));
    g.fillEllipse(centerArea.getX() + 145, centerArea.getY() + 490, 12, 12);

    g.setColour(juce::Colours::white.withAlpha(0.85f));
    g.setFont(juce::Font(20.0f, juce::Font::plain));
    g.drawText("2 Pole emu Stereo Analog Envelope Filter", centerArea.getX(), centerArea.getBottom() - 55, centerArea.getWidth(), 35, juce::Justification::centred);
}

void StereoAnalogEnvelopeFilterAudioProcessorEditor::resized()
{
    auto bounds = getLocalBounds();
    int w = bounds.getWidth();
    auto center = bounds.withTrimmedLeft(static_cast<int>(w * 0.14f)).withTrimmedRight(static_cast<int>(w * 0.14f));

    midiChBox.setBounds(center.getX() + 50, center.getY() + 30, 90, 28);
    cvChBox.setBounds(center.getX() + 155, center.getY() + 30, 90, 28);

    gainSlider.setBounds(center.getX() + 60, center.getY() + 75, 65, 65);
    outputSlider.setBounds(center.getX() + 175, center.getY() + 75, 65, 65);

    filterModeBox.setBounds(center.getX() + 35, center.getY() + 195, 75, 26);
    rectifySlider.setBounds(center.getX() + 35, center.getY() + 240, 70, 70);
    cutoffSlider.setBounds(center.getX() + 165, center.getY() + 210, 125, 125);
    resonanceSlider.setBounds(center.getX() + 340, center.getY() + 210, 75, 75);
    envModSlider.setBounds(center.getX() + 450, center.getY() + 210, 75, 75);
    driveSlider.setBounds(center.getX() + 560, center.getY() + 210, 75, 75);

    lfoDepthSlider.setBounds(center.getX() + 35, center.getY() + 435, 75, 75);
    lfoSpeedSlider.setBounds(center.getX() + 35, center.getY() + 535, 75, 75);
    lfoRangeBox.setBounds(center.getX() + 130, center.getY() + 545, 110, 28);

    envAttackSlider.setBounds(center.getX() + 415, center.getY() + 435, 70, 70);
    envDecaySlider.setBounds(center.getX() + 505, center.getY() + 435, 70, 70);
    envThresholdSlider.setBounds(center.getX() + 415, center.getY() + 530, 70, 70);
    envHoldSlider.setBounds(center.getX() + 505, center.getY() + 530, 70, 70);
    modSourceBox.setBounds(center.getX() + 600, center.getY() + 450, 95, 28);

    triggerButton.setBounds(center.getX() + 610, center.getY() + 535, 70, 55);
}
