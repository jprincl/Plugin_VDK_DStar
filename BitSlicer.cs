namespace SDRSharp.DStar
{
    // Binary slicer: the levels of the 1 and 0 bits, measured on a sync pattern. The threshold is their mean, so a DC
    // offset (a frequency error) and either polarity are taken into account.
    public sealed class BitSlicer
    {
        private const float MinSpan = 0.1f; // nominal deviation units between the two levels: below it they are not a signal

        private float _threshold;
        private float _scale = 1.0f; // 2 / (one - zero): negative when the 1 bits are at the lower level
        private bool _valid;

        public bool Valid => _valid;

        public void Set(float one, float zero)
        {
            var span = one - zero;
            _valid = span > MinSpan || span < -MinSpan;
            if (_valid)
            {
                _threshold = 0.5f * (one + zero);
                _scale = 2.0f / span;
            }
        }

        public void CopyFrom(BitSlicer source)
        {
            _threshold = source._threshold;
            _scale = source._scale;
            _valid = source._valid;
        }

        // Soft value: +1 at the level of a 1 bit, -1 at the level of a 0 bit.
        public float Soft(float x)
        {
            return (x - _threshold) * _scale;
        }

        public byte Bit(float x)
        {
            return Soft(x) > 0.0f ? (byte)1 : (byte)0;
        }
    }
}
