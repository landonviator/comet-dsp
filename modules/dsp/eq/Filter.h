//
// Created by Landon Viator on 12/22/25.
//

#pragma once
#include <juce_dsp/juce_dsp.h>

namespace comet
{
    template<typename SampleType>
    class Filter
    {
    public:
        Filter() = default;

        void prepare(const juce::dsp::ProcessSpec &spec)
        {
            m_spec = spec;
            m_samplerate = spec.sampleRate;

            m_filter_duplicator.prepare(m_spec);

            for (auto &filter: m_filters) {
                filter.prepare(m_spec);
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

            m_filter_duplicator.process(context);
        }

        SampleType processSample(const SampleType xn, const int channel)
        {
            return m_filters[channel].processSample(xn);
        }

        enum class FilterType
        {
            kLowPass,
            kHighPass,
            kLowShelf,
            kHighShelf,
            kBandShelf
        };

        void setFilterType(const FilterType value)
        {
            m_type = value;
            updateFilter();
        }

        void setCutoffFrequency(const SampleType value)
        {
            const auto nyquist = m_samplerate * static_cast<SampleType>(0.5);
            const SampleType safe_cutoff = juce::jlimit(static_cast<SampleType>(20.0), nyquist, value);
            m_cutoff = safe_cutoff;
            updateFilter();
        }

        void setGain(const SampleType value)
        {
            const SampleType safe_gain = juce::jlimit(static_cast<SampleType>(-100.0), static_cast<SampleType>(100.0), value);
            m_gain = juce::Decibels::decibelsToGain(safe_gain);
            updateFilter();
        }

        void setBandwidth(const SampleType value)
        {
            const SampleType safe_Q = juce::jlimit(static_cast<SampleType>(0.01), static_cast<SampleType>(9.99), value);
            m_bandwidth = safe_Q;
            updateFilter();
        }

        void updateFilter() const
        {
            if (m_spec.sampleRate <= 0.0)
                return;

            switch (m_type) {
                case FilterType::kLowPass:
                {
                    *m_filter_duplicator.state = *juce::dsp::IIR::Coefficients<SampleType>::makeLowPass(
                        m_spec.sampleRate, m_cutoff);
                    for (auto &filter: m_filters) {
                        *filter.coefficients = *juce::dsp::IIR::Coefficients<
                            SampleType>::makeLowPass(m_spec.sampleRate, m_cutoff);
                    }
                }
                break;
                case FilterType::kHighPass:
                {
                    *m_filter_duplicator.state = *juce::dsp::IIR::Coefficients<SampleType>::makeHighPass(
                        m_spec.sampleRate, m_cutoff);
                    for (auto &filter: m_filters) {
                        *filter.coefficients = *juce::dsp::IIR::Coefficients<SampleType>::makeHighPass(
                            m_spec.sampleRate, m_cutoff);
                    }
                }
                break;
                case FilterType::kLowShelf:
                {
                    *m_filter_duplicator.state = *juce::dsp::IIR::Coefficients<SampleType>::makeLowShelf(
                        m_spec.sampleRate, m_cutoff, m_bandwidth, m_gain);
                    for (auto &filter: m_filters) {
                        *filter.coefficients = *juce::dsp::IIR::Coefficients<SampleType>::makeLowShelf(
                            m_spec.sampleRate, m_cutoff, m_bandwidth, m_gain);
                    }
                }
                break;
                case FilterType::kHighShelf:
                {
                    *m_filter_duplicator.state = *juce::dsp::IIR::Coefficients<SampleType>::makeHighShelf(
                        m_spec.sampleRate, m_cutoff, m_bandwidth, m_gain);
                    for (auto &filter: m_filters) {
                        *filter.coefficients = *juce::dsp::IIR::Coefficients<SampleType>::makeHighShelf(
                            m_spec.sampleRate, m_cutoff, m_bandwidth, m_gain);
                    }
                }
                break;
                case FilterType::kBandShelf:
                {
                    *m_filter_duplicator.state = *juce::dsp::IIR::Coefficients<SampleType>::makePeakFilter(
                        m_spec.sampleRate, m_cutoff, m_bandwidth, m_gain);
                    for (auto &filter: m_filters) {
                        *filter.coefficients = *juce::dsp::IIR::Coefficients<SampleType>::makePeakFilter(
                            m_spec.sampleRate, m_cutoff, m_bandwidth, m_gain);
                    }
                }
                break;
            }
        }

    private:
        juce::dsp::ProcessorDuplicator<juce::dsp::IIR::Filter<SampleType>, juce::dsp::IIR::Coefficients<SampleType> >
        m_filter_duplicator;

        std::array<juce::dsp::IIR::Filter<SampleType>, 2> m_filters;
        std::array<typename juce::dsp::IIR::Coefficients<SampleType>::Ptr, 2> m_coeffs;

        SampleType m_samplerate{44100.0f};

        SampleType m_cutoff{1000.0f}, m_gain{1.0f}, m_bandwidth{0.707f};

        FilterType m_type{FilterType::kLowPass};

        juce::dsp::ProcessSpec m_spec{};
    };
}
