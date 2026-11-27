using SDRSharp.Radio;
using System;

namespace SDRSharp.DStar
{
    // The latest samples of the demodulated stream, addressed by absolute index: the count of samples appended since
    // the last Reset. A linear buffer with rebase (docs\04-streams-threads.md 4.8): at least Capacity samples stay
    // addressable; Start .. End - 1 are available. Worker thread only.
    public unsafe sealed class SampleHistory : IDisposable
    {
        private const int BufferingFactor = 4; // rebase copies about 1 / 3 sample per sample appended

        private UnsafeBuffer _buffer;
        private int _capacity;
        private int _bufferLength;
        private int _writePosition;
        private long _base;

        public long Start => _base;

        public long End => _base + _writePosition;

        // Grow-only (worker thread): keeps the buffer when it is large enough.
        public void Configure(int capacity)
        {
            var bufferLength = capacity * BufferingFactor;
            if (_buffer == null || _buffer.Length < bufferLength)
            {
                if (_buffer != null)
                {
                    _buffer.Dispose();
                }
                _buffer = UnsafeBuffer.Create(bufferLength, sizeof(float));
            }
            _capacity = capacity;
            _bufferLength = bufferLength;
            Reset();
        }

        public void Reset()
        {
            _writePosition = 0;
            _base = 0;
        }

        public void Append(float* samples, int count)
        {
            var bufferPtr = (float*)_buffer;
            while (count > 0)
            {
                var chunk = Math.Min(count, _capacity);
                if (_writePosition + chunk > _bufferLength)
                {
                    var keep = Math.Min(_capacity, _writePosition);
                    Utils.Memcpy(bufferPtr, bufferPtr + _writePosition - keep, keep * sizeof(float));
                    _base += _writePosition - keep;
                    _writePosition = keep;
                }
                Utils.Memcpy(bufferPtr + _writePosition, samples, chunk * sizeof(float));
                _writePosition += chunk;
                samples += chunk;
                count -= chunk;
            }
        }

        // True when every sample needed to read positions from .. to (interpolated) is available.
        public bool Contains(double from, double to)
        {
            return from >= _base && to + 1.0 < _base + _writePosition;
        }

        // Linear interpolation at an absolute position; Contains(position, position) must hold.
        public float Sample(double position)
        {
            var bufferPtr = (float*)_buffer;
            var whole = Math.Floor(position);
            var fraction = (float)(position - whole);
            var index = (int)((long)whole - _base);
            return bufferPtr[index] + (bufferPtr[index + 1] - bufferPtr[index]) * fraction;
        }

        public void Dispose()
        {
            if (_buffer != null)
            {
                _buffer.Dispose();
                _buffer = null;
            }
        }
    }
}
