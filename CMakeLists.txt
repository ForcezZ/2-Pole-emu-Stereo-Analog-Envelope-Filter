cmake_minimum_required(VERSION 3.15)
project(TwoPoleEmuStereoAnalogEnvelopeFilter VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)
FetchContent_Declare(
    JUCE
    GIT_REPOSITORY https://github.com/juce-framework/JUCE.git
    GIT_TAG        7.0.9
)
FetchContent_MakeAvailable(JUCE)

juce_add_plugin(TwoPoleStereoEnvFilter
    COMPANY_NAME "2 Pole emu Stereo Analog Envelope Filter"
    BUNDLE_ID "com.twopoleemu.stereoanalogenvelopefilter"
    IS_SYNTH FALSE
    NEEDS_MIDI_INPUT TRUE
    NEEDS_MIDI_OUTPUT TRUE
    IS_MIDI_EFFECT FALSE
    EDITOR_WANTS_KEYBOARD_FOCUS FALSE
    COPY_PLUGIN_AFTER_BUILD FALSE
    PLUGIN_MANUFACTURER_CODE EnvF
    PLUGIN_CODE Ef02
    FORMATS VST3
    PRODUCT_NAME "2 Pole emu Stereo Analog Envelope Filter"
)

target_sources(TwoPoleStereoEnvFilter PRIVATE
    Source/PluginProcessor.cpp
    Source/PluginProcessor.h
    Source/PluginEditor.cpp
    Source/PluginEditor.h
    Source/TwoPoleFilter.h
)

target_compile_definitions(TwoPoleStereoEnvFilter PRIVATE
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0
    JUCE_VST3_CAN_REPLACE_VST2=0
)

target_link_libraries(TwoPoleStereoEnvFilter PRIVATE
    juce::juce_audio_utils
    juce::juce_audio_processors
    juce::juce_dsp
    juce::juce_gui_basics
    juce::juce_gui_extra
)
