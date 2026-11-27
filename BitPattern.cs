using System;

namespace SDRSharp.DStar
{
    // A synchronisation pattern of binary symbols. Measures how well the demodulated samples match it, whatever their
    // level, offset and polarity, and measures the levels of the 1 and 0 bits on it.
    public sealed class BitPattern
    {
        private readonly int _symbols;
        private readonly byte[] _bits;
        private readonly float[] _centred;
        private readonly float _norm;

        // bits: the pattern as '0' / '1' characters, first transmitted bit first.
        public BitPattern(string bits)
        {
            _symbols = bits.Length;
            _bits = new byte[_symbols];
            var mean = 0.0f;
            for (var k = 0; k < _symbols; k++)
            {
                if (bits[k] != '0' && bits[k] != '1')
                {
                    throw new ArgumentException("A bit pattern holds 0 and 1 only");
                }
                _bits[k] = (byte)(bits[k] - '0');
                mean += _bits[k];
            }
            mean /= _symbols;

            _centred = new float[_symbols];
            var norm = 0.0f;
            for (var k = 0; k < _symbols; k++)
            {
                _centred[k] = _bits[k] - mean;
                norm += _centred[k] * _centred[k];
            }
            _norm = MathF.Sqrt(norm);
        }

        public int Symbols => _symbols;

        // Pearson correlation of the samples at start + k * samplesPerSymbol with the pattern: +1 = the pattern with
        // the 1 bits at the higher level, -1 = the pattern with the 1 bits at the lower level (inverted polarity).
        // history.Contains must hold for the span.
        public float Correlate(SampleHistory history, double start, double samplesPerSymbol)
        {
            var sum = 0.0f;
            var sumSquares = 0.0f;
            var cross = 0.0f;
            for (var k = 0; k < _symbols; k++)
            {
                var x = history.Sample(start + k * samplesPerSymbol);
                sum += x;
                sumSquares += x * x;
                cross += _centred[k] * x;
            }
            var variance = sumSquares - sum * sum / _symbols;
            if (variance <= 0.0f)
            {
                return 0.0f;
            }
            return cross / (_norm * MathF.Sqrt(variance));
        }

        // Levels of the 1 and 0 bits measured on the pattern.
        public void MeasureLevels(SampleHistory history, double start, double samplesPerSymbol, BitSlicer slicer)
        {
            var one = 0.0f;
            var zero = 0.0f;
            var oneCount = 0;
            var zeroCount = 0;
            for (var k = 0; k < _symbols; k++)
            {
                var x = history.Sample(start + k * samplesPerSymbol);
                if (_bits[k] == 1)
                {
                    one += x;
                    oneCount++;
                }
                else
                {
                    zero += x;
                    zeroCount++;
                }
            }
            if (oneCount > 0 && zeroCount > 0)
            {
                slicer.Set(one / oneCount, zero / zeroCount);
            }
        }

        // Bits that differ between the samples at start + k * samplesPerSymbol, sliced, and the pattern.
        public int BitErrors(SampleHistory history, double start, double samplesPerSymbol, BitSlicer slicer)
        {
            var errors = 0;
            for (var k = 0; k < _symbols; k++)
            {
                if (slicer.Bit(history.Sample(start + k * samplesPerSymbol)) != _bits[k])
                {
                    errors++;
                }
            }
            return errors;
        }
    }
}
