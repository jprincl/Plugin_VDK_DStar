using SDRSharp.Radio;
using System;

namespace SDRSharp.DStar
{
    // GMSK front end: channel IQ at any rate -> IQResampler to about WorkRate -> channel filter -> FM discriminator
    // -> low-pass after the discriminator -> SampleHistory. Output unit: the frequency in units of the nominal deviation
    // (+1 / -1 for a long run of equal bits). Worker thread only.
    public unsafe sealed class GmskDemodulator : IDisposable
    {
        public const double WorkRate = 48000.0; // S/s

        private const int ChannelFilterOrder = 127;
        private const int PostFilterSpan = 8; // symbols, length of the post-discriminator low-pass
        private const double PostFilterCutoff = 0.5; // x symbol rate, Hz: the 3 dB bandwidth of the transmit Gaussian filter (BT = 0.5)

        private IQResampler _resampler;
        private ComplexFilter _channelFilter;
        private ComplexFilter _postFilter;
        private UnsafeBuffer _iqBuffer;
        private UnsafeBuffer _frequencyBuffer;
        private double _inputRate;
        private double _outputRate;
        private double _symbolRate;
        private double _deviation;
        private double _bandwidth;
        private float _scale;
        private Complex _previous;

        // Rate of the samples written to the history, S/s (the resampler's actual output rate).
        public double OutputRate => _outputRate;

        // inputRate: S/s; symbolRate: symbols/s; deviation: Hz of the nominal deviation; bandwidth: Hz, two-sided.
        public void Configure(double inputRate, double symbolRate, double deviation, double bandwidth)
        {
            DisposeFilters();

            _inputRate = inputRate;
            _symbolRate = symbolRate;
            _deviation = deviation;
            _bandwidth = bandwidth;
            _resampler = new IQResampler(inputRate, WorkRate);
            _outputRate = _resampler.ActualSampleRate;
            _scale = (float)(_outputRate / (2.0 * Math.PI) / deviation);

            var channelKernel = FilterBuilder.MakeComplexKernel(_outputRate, ChannelFilterOrder, bandwidth, 0.0, WindowType.BlackmanHarris4);
            _channelFilter = new ComplexFilter(channelKernel);

            var order = (int)(PostFilterSpan * _outputRate / symbolRate);
            var postKernel = FilterBuilder.MakeLowPassKernel(_outputRate, order, PostFilterCutoff * symbolRate, WindowType.Hamming);
            _postFilter = new ComplexFilter(postKernel);

            _previous = new Complex(0.0f, 0.0f);
        }

        // Clears the filter and discriminator state after a gap in the input.
        public void Reset()
        {
            if (_resampler != null)
            {
                Configure(_inputRate, _symbolRate, _deviation, _bandwidth);
            }
        }

        public void Process(Complex* input, int length, SampleHistory history)
        {
            var maxOutput = (int)Math.Ceiling((length + 1) * _outputRate / _inputRate) + 1;
            if (_iqBuffer == null || _iqBuffer.Length < maxOutput)
            {
                if (_iqBuffer != null)
                {
                    _iqBuffer.Dispose();
                }
                _iqBuffer = UnsafeBuffer.Create(maxOutput, sizeof(Complex));
                if (_frequencyBuffer != null)
                {
                    _frequencyBuffer.Dispose();
                }
                _frequencyBuffer = UnsafeBuffer.Create(maxOutput, sizeof(float));
            }

            var iqPtr = (Complex*)_iqBuffer;
            var frequencyPtr = (float*)_frequencyBuffer;
            var count = _resampler.Process(input, iqPtr, length);
            _channelFilter.Process(iqPtr, count);

            var previous = _previous;
            var scale = _scale;
            for (var i = 0; i < count; i++)
            {
                var sample = iqPtr[i];
                frequencyPtr[i] = (sample * ~previous).Argument() * scale;
                previous = sample;
            }
            _previous = previous;

            _postFilter.Process(frequencyPtr, count);
            history.Append(frequencyPtr, count);
        }

        private void DisposeFilters()
        {
            if (_resampler != null)
            {
                _resampler.Dispose();
                _resampler = null;
            }
            if (_channelFilter != null)
            {
                _channelFilter.Dispose();
                _channelFilter = null;
            }
            if (_postFilter != null)
            {
                _postFilter.Dispose();
                _postFilter = null;
            }
        }

        public void Dispose()
        {
            DisposeFilters();
            if (_iqBuffer != null)
            {
                _iqBuffer.Dispose();
                _iqBuffer = null;
            }
            if (_frequencyBuffer != null)
            {
                _frequencyBuffer.Dispose();
                _frequencyBuffer = null;
            }
        }
    }
}
