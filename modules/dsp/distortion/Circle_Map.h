//
// Created by Landon Viator on 12/5/25.
//

#pragma once

namespace comet
{
    template<typename SampleType>
    class CircleMap final {
    public:
        CircleMap() = default;

        void prepare(const juce::dsp::ProcessSpec &spec)
        {
            m_samplerate = static_cast<SampleType>(spec.sampleRate);

            initSmoother(m_drive);
            initSmoother(m_saturation);
            initSmoother(m_drive_mix_smoothers);
            initSmoother(m_mix);

            for (auto& filter : m_band_splitter)
            {
                filter.prepare(spec);
                filter.setCutoffFrequency(m_band_split_cutoff);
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

            for (size_t channel = 0; channel < numChannels; ++channel)
            {
                auto *inputSamples = inputBlock.getChannelPointer(channel);
                auto *outputSamples = outputBlock.getChannelPointer(channel);

                for (size_t i = 0; i < numSamples; ++i)
                    outputSamples[i] = processSample(channel, inputSamples[i]);
            }
        }

        void setDrive(const SampleType value)
        {
            const auto drive = juce::jlimit(Drive::min, Drive::max, value) * Drive::multiplier;
            setSmoother(m_drive, drive);

            const auto saturation = juce::jlimit(Drive::min, Drive::max, juce::Decibels::decibelsToGain(value * 0.5f));
            setSmoother(m_saturation, saturation);

            setSmoother(m_drive_mix_smoothers, value * 0.1f);
        }

        void setMix(const SampleType value)
        {
            const auto mix = juce::jlimit(Mix::min, Mix::max, static_cast<SampleType>(value) * Mix::multiplier);
            setSmoother(m_mix, mix);
        }

    private:
        // --- Parameter ranges ---
        struct Drive {
            static constexpr SampleType min        = static_cast<SampleType>(0.0);
            static constexpr SampleType max        = static_cast<SampleType>(10.0);
            static constexpr SampleType multiplier = static_cast<SampleType>(0.095);
        };

        struct Mix {
            static constexpr SampleType min        = static_cast<SampleType>(0.0);
            static constexpr SampleType max        = static_cast<SampleType>(100.0);
            static constexpr SampleType multiplier = static_cast<SampleType>(0.01);
        };

        struct Out {
            static constexpr SampleType min        = static_cast<SampleType>(-100.0);
            static constexpr SampleType max        = static_cast<SampleType>(100.0);
        };

        struct Signal {
            static constexpr SampleType min        = static_cast<SampleType>(-0.18);
            static constexpr SampleType max        = static_cast<SampleType>(0.18);
        };

        // --- State ---
        SampleType m_samplerate { static_cast<SampleType>(44100.0) };

        // --- Smoothers ---
        std::array<juce::SmoothedValue<SampleType>, 2> m_drive, m_saturation, m_drive_mix_smoothers;
        std::array<juce::SmoothedValue<SampleType>, 2> m_mix;

        // --- DSP ---
        std::array<juce::dsp::LinkwitzRileyFilter<SampleType>, 2> m_band_splitter;

        // --- Constants ---
        static constexpr SampleType m_2_pi               = static_cast<SampleType>(2.0) * juce::MathConstants<SampleType>::pi;
        static constexpr SampleType m_track_mode_multiplier = static_cast<SampleType>(7.94);
        static constexpr SampleType m_track_mode_inverse    = static_cast<SampleType>(0.126);
        static constexpr SampleType m_band_split_cutoff     = static_cast<SampleType>(150.0);

        // --- DSP ---
        SampleType processSample(size_t channel, SampleType xn) noexcept
        {
            // Smooth parameter values
            const auto k   = m_drive[channel].getNextValue();
            const auto s   = m_saturation[channel].getNextValue();
            const auto mix = m_mix[channel].getNextValue();
            const auto drive_mix = m_drive_mix_smoothers[channel].getNextValue();

            // Band split
            auto low = static_cast<SampleType>(0.0), high = static_cast<SampleType>(0.0);
            m_band_splitter[channel].processSample(static_cast<int>(channel), xn, low, high);

            // Waveshape the high band
            const auto shaped = shapeBand(high, k, s);

            // Recombine
            const auto yn = mixSamples(xn, shaped + low, drive_mix);

            // Mix
            return mixSamples(xn, yn, mix);
        }

        static SampleType shapeBand(const SampleType high, const SampleType k, const SampleType s) noexcept
        {
            const auto driven = high * m_track_mode_multiplier;
            auto result = (driven + (k / m_2_pi) * std::sin(m_2_pi * driven)) * m_track_mode_inverse;
            result = std::clamp(result * s, Signal::min, Signal::max);
            return result;
        }

        // --- Helpers ---
        void initSmoother(std::array<juce::SmoothedValue<SampleType>, 2> &smoother) const
        {
            for (auto &s: smoother)
            {
                s.reset(m_samplerate, static_cast<SampleType>(0.02));
            }
        }

        static void setSmoother(std::array<juce::SmoothedValue<SampleType>, 2> &smoother, const SampleType value)
        {
            for (auto &s: smoother)
            {
                s.setTargetValue(value);
            }
        }

        static SampleType mixSamples(const SampleType xn, const SampleType yn, const SampleType mix_zero_to_one)
        {
            return (static_cast<SampleType>(1.0) - mix_zero_to_one) * xn + yn * mix_zero_to_one;
        }
    };
}
