using SDRSharp.Radio;
using System.Threading;

namespace SDRSharp.DStar
{
    // PreAF hook: replaces the host's audio with the decoded audio while the decoder is locked on a signal (and while
    // decoded audio is still queued); otherwise the host's audio passes unchanged, in any mode.
    // The decoded audio arrives from the worker as interleaved stereo frames through a FIFO. The FIFO lives as long as
    // this processor (the host disposes the stream before Close), so a Process call that races a disable never reads
    // freed memory; a circular buffer would be closed and disposed at each disable while its slot may still be held here.
    public unsafe sealed class DecodedAudioProcessor : IRealProcessor
    {
        private const double PrebufferTime = 0.06; // s of audio queued before playback starts or resumes
        private const double MaxBacklogTime = 0.5; // s of audio queued at most; newer audio is dropped beyond it

        private readonly FloatFifoStream _fifo = new FloatFifoStream(BlockMode.None);
        private bool _enabled;
        private double _sampleRate;
        private volatile bool _active;
        private bool _buffering = true;

        // Audio rate, S/s (host, every start).
        public double SampleRate
        {
            get { return _sampleRate; }
            set
            {
                Interlocked.Exchange(ref _sampleRate, value);
            }
        }

        public bool Enabled
        {
            get { return _enabled; }
            set
            {
                _enabled = value;
            }
        }

        // Audio rate read from another thread, S/s; 0 before the host set it.
        public double AudioRate => Interlocked.CompareExchange(ref _sampleRate, 0.0, 0.0);

        // Set by the worker: true while the decoder is locked on a signal.
        public bool Active
        {
            get { return _active; }
            set
            {
                _active = value;
            }
        }

        // UI thread, before the worker starts: drops the audio of an earlier session.
        public void Clear()
        {
            _fifo.Flush();
            _fifo.Open();
            _active = false;
        }

        // Worker thread. frames: interleaved L, R floats; count: floats. Returns false when the backlog is full and the
        // audio was dropped.
        public bool Write(float* frames, int count)
        {
            var maxBacklog = (int)(MaxBacklogTime * AudioRate) * 2;
            if (_fifo.Length + count > maxBacklog)
            {
                return false;
            }
            _fifo.Write(frames, count);
            return true;
        }

        public void Process(float* buffer, int length)
        {
            var queued = _fifo.Length;
            if (!_active && queued == 0)
            {
                _buffering = true;
                return;
            }

            if (_buffering)
            {
                if (queued < (int)(PrebufferTime * _sampleRate) * 2 && _active)
                {
                    Utils.Memset(buffer, 0, length * sizeof(float));
                    return;
                }
                _buffering = false;
            }

            var read = _fifo.Read(buffer, length);
            if (read < length)
            {
                Utils.Memset(buffer + read, 0, (length - read) * sizeof(float));
                _buffering = true;
            }
        }
    }
}
