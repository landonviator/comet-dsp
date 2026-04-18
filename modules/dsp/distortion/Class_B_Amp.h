//
// Created by Landon Viator on 12/5/25.
//

#pragma once

namespace comet
{
    template<typename SampleType>
    class ClassBAmp final
    {
    public:
        ClassBAmp() = default;

        void prepare(const juce::dsp::ProcessSpec& spec)
        {
            for (auto &drive: m_drive_smoothers)
            {
                drive.reset(spec.sampleRate, 0.02);
            }

            for (auto &mix: m_mix_smoothers)
            {
                mix.reset(spec.sampleRate, 0.02);
            }

            for (auto &smoother: m_drive_mix_smoothers)
            {
                smoother.reset(spec.sampleRate, 0.02);
            }

            for (auto &smoother: m_drive_compensate)
            {
                smoother.reset(spec.sampleRate, 0.02);
            }

            for (auto& filter : m_negative_dc) {
                filter.prepare(spec);
                filter.setType(juce::dsp::LinkwitzRileyFilterType::highpass);
                filter.setCutoffFrequency(5.0f);
            }

            for (auto& filter : m_positive_dc) {
                filter.prepare(spec);
                filter.setType(juce::dsp::LinkwitzRileyFilterType::highpass);
                filter.setCutoffFrequency(5.0f);
            }

            m_low_shelf_cut.prepare(spec);
            m_low_shelf_cut.setFilterType(Filter<SampleType>::FilterType::kLowShelf);
            m_low_shelf_cut.setCutoffFrequency(m_band_split_cutoff);
            m_low_shelf_cut.setGain(-10.0f);

            m_low_shelf_amp.prepare(spec);
            m_low_shelf_amp.setFilterType(Filter<SampleType>::FilterType::kLowShelf);
            m_low_shelf_amp.setCutoffFrequency(m_band_split_cutoff);
            m_low_shelf_amp.setGain(10.0f);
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

            m_low_shelf_cut.process(context);

            for (size_t channel = 0; channel < numChannels; ++channel)
            {
                auto *inputSamples = inputBlock.getChannelPointer(channel);
                auto *outputSamples = outputBlock.getChannelPointer(channel);

                for (size_t i = 0; i < numSamples; ++i)
                {
                    const auto chIdx = juce::jmin<int>(static_cast<int>(channel), 1);
                    const SampleType drive = m_drive_smoothers[chIdx].getNextValue();
                    const SampleType drive_compensate = m_drive_compensate[chIdx].getNextValue();
                    const SampleType drive_mix = m_drive_mix_smoothers[chIdx].getNextValue();
                    const SampleType mix = m_mix_smoothers[chIdx].getNextValue();
                    const SampleType xn = inputSamples[i];
                    const SampleType reduced_input = xn * drive * 0.05f;

                    SampleType positive = polettiWaveshaper(reduced_input, 1.5f, 0.6f, 6.6f);
                    SampleType negative = polettiWaveshaper(reduced_input, 1.5f, 6.6f, 0.6f);

                    positive = m_positive_dc[chIdx].processSample(chIdx, positive);
                    negative = m_negative_dc[chIdx].processSample(chIdx, negative);

                    constexpr SampleType coeff = 0.4f;
                    positive = polettiWaveshaper(positive, 3.0f, coeff, coeff);
                    negative = polettiWaveshaper(negative, 3.0f, coeff, coeff);
                    const SampleType blend = mixSamples(xn, (positive + negative) * 2.6f, drive_mix) * drive_compensate;

                    outputSamples[i] = mixSamples(xn, blend, mix);
                }
            }

            m_low_shelf_amp.process(context);
        }

        void setDriveDB(const SampleType newValue)
        {
            for (auto& drive : m_drive_smoothers) {
                drive.setTargetValue(juce::Decibels::decibelsToGain(newValue));
            }

            for (auto& drive : m_drive_compensate) {
                drive.setTargetValue(juce::Decibels::decibelsToGain(newValue * -0.5f));
            }

            for (auto& smoother : m_drive_mix_smoothers) {
                smoother.setTargetValue(newValue * 0.1f);
            }
        }

        void setMixTo100(const SampleType newValue)
        {
            for (auto& mix : m_mix_smoothers) {
                mix.setTargetValue(newValue * 0.01f);
            }
        }

    private:

        static constexpr SampleType m_band_split_cutoff = static_cast<SampleType>(100.0);

        std::array<juce::SmoothedValue<SampleType>, 2> m_drive_smoothers, m_mix_smoothers, m_drive_mix_smoothers, m_drive_compensate;
        std::array<juce::dsp::LinkwitzRileyFilter<SampleType>, 2> m_positive_dc, m_negative_dc;

        Filter<SampleType> m_low_shelf_cut, m_low_shelf_amp;

        SampleType mixSamples(const SampleType xn, const SampleType yn, const SampleType mix_zero_to_one)
        {
            return (1.0f - mix_zero_to_one) * xn + yn * mix_zero_to_one;
        }

        SampleType polettiWaveshaper(const SampleType xn, const SampleType drive, const SampleType ln, const SampleType lp)
        {
            constexpr SampleType eps = 1.0e-12f;
            const SampleType numerator = xn * drive;
            SampleType denomNeg = 1.0f - numerator / ln;
            SampleType denomPos = 1.0f + numerator / lp;

            denomNeg += copysignf(eps, denomNeg);
            denomPos += copysignf(eps, denomPos);

            const SampleType negative = numerator / denomNeg;
            const SampleType positive = numerator / denomPos;

            const auto mask = static_cast<SampleType>(xn >= 0.0f);

            return negative + (positive - negative) * mask;
        }
    };
}
