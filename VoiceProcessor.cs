using SDRSharp.Radio;
using System;
using System.Threading;

namespace SDRSharp.DStar
{
    // PreIF hook (the tuned channel in every mode, before the host's channel filter: the decoder brings its own).
    // Process writes the IQ to a circular buffer; the worker demodulates it (GmskDemodulator), runs the protocol decoder,
    // places the voice on the AudioTimeline, resamples it to the audio rate and hands it to the DecodedAudioProcessor
    // (PreAF), which replaces the host's audio while the decoder is locked.
    public unsafe sealed class VoiceProcessor : IIQProcessor, IDisposable
    {
        private const int BlockLength = 256; // IQ samples per ring slot
        private const int SlotCount = 256;
        private const double MinBandwidthFraction = 0.8; // PreIF is flat up to +/- 0.4 x its rate (docs\02-stream-hooks.md 2.4)
        private const int MaxGapCount = 1000000;
        private const int HistorySymbols = 1024; // symbols kept addressable: more than a D-STAR header (24 sync + 660) or a voice frame (96) plus the sync search

        private readonly IVoiceDecoder _decoder;
        private readonly DecodedAudioProcessor _audio;
        private readonly GmskDemodulator _demodulator = new GmskDemodulator();
        private readonly SampleHistory _history = new SampleHistory();
        private readonly AudioTimeline _timeline = new AudioTimeline();
        private volatile bool _enabled;
        private volatile string _failure;
        private volatile bool _rebuildNeeded = true;
        private volatile bool _gapPending;
        private volatile bool _rateTooLow;
        private volatile int _gapCount;
        private double _sampleRate;
        private ComplexCircularBuffer _ring;
        private Thread _workerThread;
        private RealResampler _outputResampler;
        private double _outputRate;
        private UnsafeBuffer _voiceBuffer;
        private UnsafeBuffer _resampledBuffer;
        private UnsafeBuffer _stereoBuffer;

        public VoiceProcessor(IVoiceDecoder decoder, DecodedAudioProcessor audio)
        {
            _decoder = decoder;
            _audio = audio;
        }

        // Rate of the tuned channel at PreIF, S/s (host).
        public double SampleRate
        {
            get { return _sampleRate; }
            set
            {
                Interlocked.Exchange(ref _sampleRate, value);
                _rebuildNeeded = true;
            }
        }

        public bool Enabled
        {
            get { return _enabled; }
            set
            {
                if (value)
                {
                    if (!_enabled)
                    {
                        Start();
                        _enabled = true;
                        _audio.Enabled = true;
                    }
                }
                else
                {
                    _enabled = false;
                    _audio.Enabled = false;
                    if (_workerThread != null)
                    {
                        Stop();
                    }
                }
            }
        }

        // Lowest PreIF rate that holds the protocol's channel, S/s.
        public double MinSampleRate => _decoder.ChannelBandwidth / MinBandwidthFraction;

        // Rate of the tuned channel read from another thread, S/s.
        public double InputRate => Interlocked.CompareExchange(ref _sampleRate, 0.0, 0.0);

        public bool RateTooLow => _rateTooLow;

        public bool Locked => _audio.Active;

        // Losses in the stream since the enable: the input ring was full (the worker did not keep up).
        public int GapCount => _gapCount;

        public string Failure => _failure;

        public void Process(Complex* buffer, int length)
        {
            if (!_ring.Write(buffer, length, false))
            {
                _gapPending = true;
            }
        }

        private void Start()
        {
            if (_workerThread != null)
            {
                Stop();
            }
            _failure = null;
            _rebuildNeeded = true;
            _gapPending = false;
            _rateTooLow = false;
            _gapCount = 0;
            _audio.Clear();
            _ring = new ComplexCircularBuffer(BlockLength, SlotCount);
            _workerThread = new Thread(WorkerProc);
            _workerThread.Name = "Voice Decoder";
            _workerThread.Start();
        }

        private void Stop()
        {
            _ring.Close();
            _workerThread.Join();
            _workerThread = null;
            _ring.Dispose();
            _audio.Active = false;
        }

        private void WorkerProc()
        {
            var ring = _ring;
            var configured = false;

            while (true)
            {
                var block = ring.Acquire();
                if (block == null)
                {
                    return;
                }

                try
                {
                    if (_rebuildNeeded)
                    {
                        _rebuildNeeded = false;
                        var rate = InputRate;
                        _rateTooLow = rate < MinSampleRate;
                        configured = rate > 0.0 && !_rateTooLow;
                        if (configured)
                        {
                            Configure(rate);
                        }
                        else
                        {
                            _audio.Active = false;
                        }
                    }
                    if (_gapPending)
                    {
                        _gapPending = false;
                        if (_gapCount < MaxGapCount)
                        {
                            _gapCount++;
                        }
                        if (configured)
                        {
                            Restart();
                        }
                    }

                    if (configured)
                    {
                        _demodulator.Process(block, BlockLength, _history);
                        ring.Release();
                        _decoder.Process(_history, _timeline);
                        _audio.Active = _decoder.Locked;
                        Output(_history.End, _decoder.Locked);
                    }
                    else
                    {
                        ring.Release();
                    }
                }
                catch (Exception ex)
                {
                    _failure = ex.Message;
                    _audio.Active = false;
                    _enabled = false;
                    _audio.Enabled = false;
                    return;
                }
            }
        }

        private void Configure(double inputRate)
        {
            _demodulator.Configure(inputRate, _decoder.SymbolRate, _decoder.Deviation, _decoder.ChannelBandwidth);
            var rate = _demodulator.OutputRate;
            _history.Configure((int)(rate / _decoder.SymbolRate * HistorySymbols));
            _decoder.Configure(rate);
            _timeline.Configure(rate);
        }

        // The input has a gap: everything that spans it restarts.
        private void Restart()
        {
            _demodulator.Reset();
            _history.Reset();
            _decoder.Reset();
            _timeline.Reset();
        }

        private void Output(long now, bool active)
        {
            var maxCount = _timeline.MaxEmit(now);
            if (maxCount == 0)
            {
                return;
            }

            var audioRate = _audio.AudioRate;
            if (audioRate <= 0.0)
            {
                return;
            }
            if (_outputResampler == null || audioRate != _outputRate)
            {
                if (_outputResampler != null)
                {
                    _outputResampler.Dispose();
                }
                _outputResampler = new RealResampler(AmbeDecoder.SampleRate, audioRate);
                _outputRate = audioRate;
            }

            var ratio = _outputResampler.ActualSampleRate / AmbeDecoder.SampleRate;
            var maxResampled = (int)Math.Ceiling((maxCount + 1) * ratio) + 1;
            if (_voiceBuffer == null || _voiceBuffer.Length < maxCount)
            {
                if (_voiceBuffer != null)
                {
                    _voiceBuffer.Dispose();
                }
                _voiceBuffer = UnsafeBuffer.Create(maxCount, sizeof(float));
            }
            if (_resampledBuffer == null || _resampledBuffer.Length < maxResampled)
            {
                if (_resampledBuffer != null)
                {
                    _resampledBuffer.Dispose();
                }
                _resampledBuffer = UnsafeBuffer.Create(maxResampled, sizeof(float));
                if (_stereoBuffer != null)
                {
                    _stereoBuffer.Dispose();
                }
                _stereoBuffer = UnsafeBuffer.Create(maxResampled * 2, sizeof(float));
            }

            var voicePtr = (float*)_voiceBuffer;
            var resampledPtr = (float*)_resampledBuffer;
            var stereoPtr = (float*)_stereoBuffer;
            var count = _timeline.Emit(now, active, voicePtr);
            if (count == 0)
            {
                return;
            }
            var resampled = _outputResampler.Process(voicePtr, resampledPtr, count);
            for (var i = 0; i < resampled; i++)
            {
                stereoPtr[2 * i] = resampledPtr[i];
                stereoPtr[2 * i + 1] = resampledPtr[i];
            }
            _audio.Write(stereoPtr, resampled * 2);
        }

        public void Dispose()
        {
            Enabled = false;
            _demodulator.Dispose();
            _history.Dispose();
            _timeline.Dispose();
            if (_outputResampler != null)
            {
                _outputResampler.Dispose();
                _outputResampler = null;
            }
            if (_voiceBuffer != null)
            {
                _voiceBuffer.Dispose();
                _voiceBuffer = null;
            }
            if (_resampledBuffer != null)
            {
                _resampledBuffer.Dispose();
                _resampledBuffer = null;
            }
            if (_stereoBuffer != null)
            {
                _stereoBuffer.Dispose();
                _stereoBuffer = null;
            }
        }
    }
}
