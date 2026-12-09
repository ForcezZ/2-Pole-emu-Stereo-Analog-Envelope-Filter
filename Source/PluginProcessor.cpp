#include "PluginProcessor.h"
#include "PluginEditor.h"

// 2 Pole emu Stereo Analog Envelope Filter
StereoAnalogEnvelopeFilterAudioProcessor::StereoAnalogEnvelopeFilterAudioProcessor()
    : AudioProcessor (BusesProperties()
                      .withInput  ("Input",  juce::AudioChannelSet::stereo(), true)
                      .withOutput ("Output", juce::AudioChannelSet::stereo(), true)),
      apvts (*this, nullptr, "2 Pole emu Stereo Analog Envelope Filter", createParameterLayout())
{
}

StereoAnalogEnvelopeFilterAudioProcessor::~StereoAnalogEnvelopeFilterAudioProcessor() {}

juce::AudioProcessorValueTreeState::ParameterLayout StereoAnalogEnvelopeFilterAudioProcessor::createParameterLayout()
{
    std::vector<std::unique_ptr<juce::RangedAudioParameter>> params;

    params.push_back(std::make_unique<juce::AudioParameterFloat>("gain", "Gain", juce::NormalisableRange<float>(0.0f, 2.0f, 0.01f), 1.0f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("output", "Output", juce::NormalisableRange<float>(0.0f, 2.0f, 0.01f), 1.0f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("rectify", "Rectify", juce::NormalisableRange<float>(0.0f, 1.0f, 0.01f), 0.0f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("cutoff", "Cutoff", juce::NormalisableRange<float>(20.0f, 20000.0f, 0.1f, 0.25f), 1000.0f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("resonance", "Resonance", juce::NormalisableRange<float>(0.0f, 0.99f, 0.01f), 0.2f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("env_mod", "Env Mod", juce::NormalisableRange<float>(-1.0f, 1.0f, 0.01f), 0.0f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("drive", "Drive", juce::NormalisableRange<float>(0.0f, 1.0f, 0.01f), 0.1f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("lfo_depth", "LFO Depth", juce::NormalisableRange<float>(0.0f, 1.0f, 0.01f), 0.0f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("lfo_speed", "LFO Speed/Rate", juce::NormalisableRange<float>(0.01f, 1.0f, 0.01f), 0.5f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("env_attack", "Attack", juce::NormalisableRange<float>(0.001f, 5.0f, 0.001f, 0.3f), 0.01f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("env_decay", "Decay", juce::NormalisableRange<float>(0.01f, 10.0f, 0.01f, 0.3f), 0.3f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("env_threshold", "Threshold", juce::NormalisableRange<float>(0.0f, 1.0f, 0.01f), 0.5f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("env_hold", "Hold Time", juce::NormalisableRange<float>(0.0f, 2.0f, 0.01f), 0.1f));

    params.push_back(std::make_unique<juce::AudioParameterChoice>("filter_mode", "Filter Mode", juce::StringArray{"LP", "BP", "HP"}, 0));
    params.push_back(std::make_unique<juce::AudioParameterChoice>("lfo_range", "LFO Range", juce::StringArray{"Fast", "Slow", "Gemütlich"}, 1));
    params.push_back(std::make_unique<juce::AudioParameterChoice>("mod_source", "Source", juce::StringArray{"Gate", "LFO", "Follower"}, 0));
    params.push_back(std::make_unique<juce::AudioParameterInt>("midi_ch", "MIDI Channel", 1, 16, 1));
    params.push_back(std::make_unique<juce::AudioParameterChoice>("cv_ch", "CV Channel", juce::StringArray{"A", "B", "C", "D"}, 0));

    return { params.begin(), params.end() };
}

void StereoAnalogEnvelopeFilterAudioProcessor::prepareToPlay (double sampleRate, int)
{
    filter.setSampleRate(static_cast<float>(sampleRate));
    filter.reset();
    holdCounter = 0.0f;
}

void StereoAnalogEnvelopeFilterAudioProcessor::releaseResources()
{
    filter.reset();
}

bool StereoAnalogEnvelopeFilterAudioProcessor::isBusesLayoutSupported (const BusesLayout& layouts) const
{
    if (layouts.getMainOutputChannelSet() != juce::AudioChannelSet::stereo())
        return false;
    return (layouts.getMainInputChannelSet() == juce::AudioChannelSet::stereo() ||
            layouts.getMainInputChannelSet() == juce::AudioChannelSet::mono());
}

void StereoAnalogEnvelopeFilterAudioProcessor::processBlock (juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midiMessages)
{
    juce::ScopedNoDenormals noDenormals;
    auto totalNumInputChannels  = getTotalNumInputChannels();
    auto totalNumOutputChannels = getTotalNumOutputChannels();

    for (auto i = totalNumInputChannels; i < totalNumOutputChannels; ++i)
        buffer.clear (i, 0, buffer.getNumSamples());

    int selectedCh = static_cast<int>(*apvts.getRawParameterValue("midi_ch"));
    float envHoldSec = *apvts.getRawParameterValue("env_hold");
    float sampleRate = static_cast<float>(getSampleRate());

    for (const auto metadata : midiMessages)
    {
        auto msg = metadata.getMessage();
        if (msg.getChannel() != selectedCh) continue;

        if (msg.isController())
        {
            int cc = msg.getControllerNumber();
            float normVal = msg.getControllerValue() / 127.0f;

            auto setParam = [this](const juce::String& id, float normalized) {
                if (auto* p = apvts.getParameter(id))
                    p->setValueNotifyingHost(normalized);
            };

            switch (cc)
            {
                case 16: setParam("cutoff", normVal); break;
                case 17: setParam("resonance", normVal); break;
                case 18:
                    if (normVal > 0.5f) {
                        envActive.store(true);
                        holdCounter = envHoldSec * sampleRate;
                    }
                    break;

                case 20: setParam("cutoff", normVal); break;
                case 21: setParam("resonance", normVal); break;
                case 22: setParam("drive", normVal); break;
                case 23: setParam("rectify", normVal); break;
                case 24: setParam("env_mod", normVal); break;
                case 25: setParam("lfo_depth", normVal); break;
                case 26: setParam("lfo_speed", normVal); break;
                case 27: setParam("output", normVal); break;

                case 30: if (normVal > 0.5f) setParam("filter_mode", 0.0f); break;
                case 31: if (normVal > 0.5f) setParam("filter_mode", 0.5f); break;
                case 32: if (normVal > 0.5f) setParam("filter_mode", 1.0f); break;
                case 33:
                    if (normVal > 0.5f) {
                        envActive.store(true);
                        holdCounter = envHoldSec * sampleRate;
                    }
                    break;
                case 34: if (normVal > 0.5f) setParam("lfo_range", 0.0f); break;
                case 35: if (normVal > 0.5f) setParam("lfo_range", 0.5f); break;
                case 36: if (normVal > 0.5f) setParam("lfo_range", 1.0f); break;
                case 37:
                    if (normVal > 0.5f) {
                        int cur = static_cast<int>(*apvts.getRawParameterValue("mod_source"));
                        setParam("mod_source", ((cur + 1) % 3) / 2.0f);
                    }
                    break;
                default: break;
            }
        }
    }

    float gain = *apvts.getRawParameterValue("gain");
    float outGain = *apvts.getRawParameterValue("output");
    int filterMode = static_cast<int>(*apvts.getRawParameterValue("filter_mode"));
    float baseCutoff = *apvts.getRawParameterValue("cutoff");
    float resonance = *apvts.getRawParameterValue("resonance");
    float rectify = *apvts.getRawParameterValue("rectify");
    float envMod = *apvts.getRawParameterValue("env_mod");
    float drive = *apvts.getRawParameterValue("drive");

    float lfoDepth = *apvts.getRawParameterValue("lfo_depth");
    float lfoSpeedNorm = *apvts.getRawParameterValue("lfo_speed");
    int lfoRange = static_cast<int>(*apvts.getRawParameterValue("lfo_range"));
    int modSource = static_cast<int>(*apvts.getRawParameterValue("mod_source"));

    float envAttack = *apvts.getRawParameterValue("env_attack");
    float envDecay = *apvts.getRawParameterValue("env_decay");
    float envThreshold = *apvts.getRawParameterValue("env_threshold");

    float lfoHz = 1.0f;
    if (lfoRange == 0)
        lfoHz = 1.0f + lfoSpeedNorm * 99.0f;
    else if (lfoRange == 1)
        lfoHz = 0.05f + lfoSpeedNorm * 4.95f;
    else
        lfoHz = 0.005f + lfoSpeedNorm * 0.495f;

    float lfoPhaseInc = (2.0f * 3.14159265358979323846f * lfoHz) / sampleRate;
    float attackCoeff = 1.0f - std::exp(-1.0f / (std::max(0.001f, envAttack) * sampleRate));
    float decayCoeff  = 1.0f - std::exp(-1.0f / (std::max(0.005f, envDecay) * sampleRate));

    auto* channelLeft = buffer.getWritePointer(0);
    auto* channelRight = totalNumInputChannels > 1 ? buffer.getWritePointer(1) : channelLeft;

    for (int sample = 0; sample < buffer.getNumSamples(); ++sample)
    {
        float inL = channelLeft[sample] * gain;
        float inR = channelRight[sample] * gain;
        float peak = std::max(std::abs(inL), std::abs(inR));

        if (modSource == 2 && peak >= envThreshold)
        {
            envActive.store(true);
            holdCounter = envHoldSec * sampleRate;
        }

        if (holdCounter > 0.0f)
        {
            holdCounter -= 1.0f;
        }
        else if (modSource != 2 || peak < envThreshold)
        {
            envActive.store(false);
        }

        float targetEnv = envActive.load() ? 1.0f : 0.0f;
        if (targetEnv > envLevel)
            envLevel += attackCoeff * (targetEnv - envLevel);
        else
            envLevel += decayCoeff * (targetEnv - envLevel);

        float phase = lfoPhase.load();
        phase += lfoPhaseInc;
        if (phase >= 2.0f * 3.14159265358979323846f) phase -= 2.0f * 3.14159265358979323846f;
        lfoPhase.store(phase);
        currentLfoVal = std::sin(phase);

        float modFactor = (currentLfoVal * lfoDepth * 2.0f) + (envLevel * envMod * 3.0f);
        float modulatedCutoff = baseCutoff * std::pow(2.0f, modFactor);

        filter.process(inL, inR, modulatedCutoff, resonance, drive, rectify, static_cast<TwoPoleFilter::Mode>(filterMode));

        channelLeft[sample] = inL * outGain;
        if (totalNumInputChannels > 1)
            channelRight[sample] = inR * outGain;
    }
}

juce::AudioProcessorEditor* StereoAnalogEnvelopeFilterAudioProcessor::createEditor()
{
    return new StereoAnalogEnvelopeFilterAudioProcessorEditor (*this);
}

void StereoAnalogEnvelopeFilterAudioProcessor::getStateInformation (juce::MemoryBlock& destData)
{
    auto state = apvts.copyState();
    std::unique_ptr<juce::XmlElement> xml (state.createXml());
    copyXmlToBinary (*xml, destData);
}

void StereoAnalogEnvelopeFilterAudioProcessor::setStateInformation (const void* data, int sizeInBytes)
{
    std::unique_ptr<juce::XmlElement> xmlState (getXmlFromBinary (data, sizeInBytes));
    if (xmlState != nullptr && xmlState->hasTagName (apvts.state.getType()))
        apvts.replaceState (juce::ValueTree::fromXml (*xmlState));
}

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter()
{
    return new StereoAnalogEnvelopeFilterAudioProcessor();
}
