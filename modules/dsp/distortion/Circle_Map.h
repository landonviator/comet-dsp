//
// Created by Landon Viator on 12/5/25.
//

#pragma once
#include "../eq/Filter.h"

namespace comet
{
    template<typename SampleType>
    class CircleMap final
    {
    public:
        CircleMap() = default;

        void prepare(const juce::dsp::ProcessSpec &spec)
        {
            m_samplerate = static_cast<SampleType>(spec.sampleRate);

            initSmoother(m_drive);
            initSmoother(m_mix);

            for (auto &filter: m_low_shelf_cut) {
                filter.prepare(spec);
                filter.setFilterType(Filter<SampleType>::FilterType::kLowShelf);
                filter.setCutoffFrequency(m_band_split_cutoff);
                filter.setGain(-10.0f);
            }

            for (auto &filter: m_low_shelf_amp) {
                filter.prepare(spec);
                filter.setFilterType(Filter<SampleType>::FilterType::kLowShelf);
                filter.setCutoffFrequency(m_band_split_cutoff);
                filter.setGain(10.0f);
            }
        }

        template<typename ProcessContext>
        void process(const ProcessContext &context) noexcept
        {
            const auto &inputBlock = context.getInputBlock();
            auto &outputBlock = context.getOutputBlock();
            const auto numChannels = outputBlock.getNumChannels();
            const auto numSamples = outputBlock.getNumSamples();

            jassert(inputBlock.getNumChannels() == numChannels);
            jassert(inputBlock.getNumSamples() == numSamples);

            for (size_t channel = 0; channel < numChannels; ++channel) {
                auto *inputSamples = inputBlock.getChannelPointer(channel);
                auto *outputSamples = outputBlock.getChannelPointer(channel);

                for (size_t i = 0; i < numSamples; ++i)
                    outputSamples[i] = processSample(channel, inputSamples[i]);
            }
        }

        void setDriveDB(const SampleType value)
        {
            const auto drive = juce::jlimit(Drive::min, Drive::max, value) * Drive::multiplier;
            setSmoother(m_drive, drive);
        }

        void setMixTo100(const SampleType value)
        {
            const auto mix = juce::jlimit(Mix::min, Mix::max, static_cast<SampleType>(value) * Mix::multiplier);
            setSmoother(m_mix, mix);
        }

    private:
        // --- Parameter ranges ---
        struct Drive
        {
            static constexpr SampleType min = static_cast<SampleType>(0.0);
            static constexpr SampleType max = static_cast<SampleType>(10.0);
            static constexpr SampleType multiplier = static_cast<SampleType>(0.095);
        };

        struct Mix
        {
            static constexpr SampleType min = static_cast<SampleType>(0.0);
            static constexpr SampleType max = static_cast<SampleType>(100.0);
            static constexpr SampleType multiplier = static_cast<SampleType>(0.01);
        };

        struct Out
        {
            static constexpr SampleType min = static_cast<SampleType>(-100.0);
            static constexpr SampleType max = static_cast<SampleType>(100.0);
        };

        // --- State ---
        SampleType m_samplerate{static_cast<SampleType>(44100.0)};

        // --- Smoothers ---
        std::array<juce::SmoothedValue<SampleType>, 2> m_drive;
        std::array<juce::SmoothedValue<SampleType>, 2> m_mix;

        // --- DSP ---
        std::array<Filter<SampleType>, 2> m_low_shelf_cut, m_low_shelf_amp;

        // --- Constants ---
        static constexpr SampleType m_2_pi = static_cast<SampleType>(2.0) * juce::MathConstants<SampleType>::pi;
        static constexpr SampleType m_track_mode_multiplier = static_cast<SampleType>(7.94);
        static constexpr SampleType m_track_mode_inverse = static_cast<SampleType>(0.126);
        static constexpr SampleType m_band_split_cutoff = static_cast<SampleType>(150.0);

        // --- DSP ---
        SampleType processSample(size_t channel, SampleType xn) noexcept
        {
            const auto k = m_drive[channel].getNextValue();
            const auto mix = m_mix[channel].getNextValue();
            auto yn = xn;

            yn = m_low_shelf_cut[channel].processSample(yn, channel);
            yn = shapeBand(yn, k);
            yn = m_low_shelf_amp[channel].processSample(yn, channel);
            yn = mixSamples(xn, yn, mix);

            return yn;
        }

        static SampleType shapeBand(const SampleType high, const SampleType k) noexcept
        {
            auto xn = high * m_track_mode_multiplier;
            xn = (xn + (k / m_2_pi) * std::sin(m_2_pi * xn)) * m_track_mode_inverse;
            return xn;
        }

        // --- Helpers ---
        void initSmoother(std::array<juce::SmoothedValue<SampleType>, 2> &smoother) const
        {
            for (auto &s: smoother) {
                s.reset(m_samplerate, static_cast<SampleType>(0.02));
            }
        }

        static void setSmoother(std::array<juce::SmoothedValue<SampleType>, 2> &smoother, const SampleType value)
        {
            for (auto &s: smoother) {
                s.setTargetValue(value);
            }
        }

        static SampleType mixSamples(const SampleType xn, const SampleType yn, const SampleType mix_zero_to_one)
        {
            return (static_cast<SampleType>(1.0) - mix_zero_to_one) * xn + yn * mix_zero_to_one;
        }
    };
}
