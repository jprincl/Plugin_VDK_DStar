using SDRSharp.Radio;
using System;

namespace SDRSharp.DStar
{
    // D-STAR digital voice (JARL D-STAR specification; layout and constants as in dsd-neo src/protocol/dstar): GMSK,
    // 4800 bit/s. A transmission is a bit sync preamble, the frame sync and the 660-bit coded radio header, then voice
    // frames of 96 bits (20 ms): 72 bits of AMBE 3600x2400 and 24 bits of slow data. Every 21st frame (frame 0) carries
    // the voice sync pattern instead of slow data. Finds the header and the voice syncs, follows the frames, decodes
    // the header (Viterbi, CRC), the AMBE frames and the slow data (text message, header copy, GPS / DPRS data).
    // Worker thread, except the members marked otherwise.
    public unsafe sealed class DStarDecoder : IVoiceDecoder, IDisposable
    {
        private const int FrameSymbols = 96;
        private const int VoiceSymbols = 72;
        private const int SyncSymbols = 24;
        private const int LastFrame = 20; // frame index 0 .. 20 in a superframe
        private const float DetectCorrelation = 0.8f;
        private const int MaxAcquireErrors = 1; // bits of 24, a sync found while searching
        private const int MaxSyncErrors = 3; // bits of 24, the sync of a followed superframe
        private const int MaxMissedSyncs = 2; // superframes (420 ms each)
        private const int MaxHeaderLead = LastFrame + 2; // frames from the end of a radio header to the voice sync it confirms: frame 0 follows the header, the next superframe's when that sync was missed
        private const int TimingSearch = 2; // samples either side of the expected sync
        private const int MinTransitions = 8; // bit transitions in a frame needed to adjust the timing
        private const float TimingGain = 0.5f; // fraction of the measured timing error corrected per frame
        private const float MaxTimingStep = 1.0f; // samples of correction per frame at most
        private const int SyncWindow = 16; // syncs in the bit error rate
        private const int VoiceWindow = 32; // AMBE frames in the mean of the Golay corrections
        private const int StatusSlotCount = 8;
        private const int FlagData = 0x80; // header flag 1: data transmission (the frames carry no voice)
        private const int MiniHeaderGps = 0x30; // slow data block types: upper nibble of the first octet
        private const int MiniHeaderMessage = 0x40;
        private const int MiniHeaderHeader = 0x50;
        private const int MessageSegments = 4; // 4 blocks of 5 characters
        private const int MessageSegmentBytes = 5;
        private const int BlockBytes = 6; // a slow data block spans two frames

        // dsd-neo sync_patterns.h DSTAR_SYNC / DSTAR_HD, with the positive symbol as bit 0 (dsd-neo
        // store_two_level_dibit). The header pattern is the end of the bit sync preamble and the 15-bit frame sync.
        private static readonly BitPattern VoiceSync = new BitPattern("101010101011010001101000");
        private static readonly BitPattern HeaderSync = new BitPattern("010101010111011001010000");

        private readonly AmbeDecoder _ambe = new AmbeDecoder();
        private readonly BitSlicer _slicer = new BitSlicer();
        private readonly BitSlicer _candidate = new BitSlicer();
        private readonly BitSlicer _headerSlicer = new BitSlicer();
        private readonly byte[] _bits = new byte[FrameSymbols];
        private readonly float[] _headerSoft = new float[DStarCodes.HeaderCodedBits];
        private readonly float[] _headerWork = new float[DStarCodes.HeaderCodedBits];
        private readonly byte[,] _headerDecisions = new byte[4, DStarCodes.HeaderInfoBits];
        private readonly byte[] _header = new byte[DStarCodes.HeaderBytes];
        private readonly byte[] _slowHeader = new byte[DStarCodes.HeaderBytes];
        private readonly byte[] _block = new byte[BlockBytes];
        private readonly byte[] _messageParts = new byte[MessageSegments * MessageSegmentBytes];
        private readonly byte[] _message = new byte[DStarStatus.MessageBytes];
        private readonly byte[] _gpsPart = new byte[DStarStatus.GpsBytes];
        private readonly byte[] _gps = new byte[DStarStatus.GpsBytes];
        private readonly byte[] _myCall = new byte[DStarStatus.CallsignBytes];
        private readonly byte[] _mySuffix = new byte[DStarStatus.SuffixBytes];
        private readonly byte[] _yourCall = new byte[DStarStatus.CallsignBytes];
        private readonly byte[] _rpt1 = new byte[DStarStatus.CallsignBytes];
        private readonly byte[] _rpt2 = new byte[DStarStatus.CallsignBytes];
        private readonly int[] _syncErrors = new int[SyncWindow];
        private readonly int[] _voiceErrors = new int[VoiceWindow];
        private readonly DStarStatus[] _statusSlots = new DStarStatus[StatusSlotCount];
        private UnsafeBuffer _pcm;
        private double _samplesPerSymbol;
        private volatile bool _locked;
        private volatile bool _confirmed;
        private bool _acquisition;
        private volatile DStarStatus _lastStatus;
        private double _frameStart;
        private int _frameIndex;
        private long _searchPosition;
        private bool _headerPending;
        private double _headerStart;
        private double _headerEnd = double.MinValue;
        private int _missed;
        private DStarActivity _activity;
        private DStarHeaderSource _headerSource;
        private int _flags = -1;
        private long _lastHeard;
        private int _slowHeaderCount;
        private int _messageMask;
        private bool _messageValid;
        private int _gpsPartLength;
        private int _gpsLength;
        private int _syncIndex;
        private int _syncCount;
        private int _syncErrorSum;
        private int _voiceIndex;
        private int _voiceCount;
        private int _voiceErrorSum;
        private int _statusSlot;

        public DStarDecoder()
        {
            for (var i = 0; i < StatusSlotCount; i++)
            {
                _statusSlots[i] = new DStarStatus();
            }
            _pcm = UnsafeBuffer.Create(AmbeDecoder.FrameSamples, sizeof(float));
        }

        public double SymbolRate => 4800.0; // bit/s

        public double Deviation => 1200.0; // Hz: GMSK, modulation index 0.5 at 4800 bit/s

        public double ChannelBandwidth => 6250.0; // Hz, the 6.25 kHz D-STAR channel

        // Following a confirmed transmission: a radio header whose CRC matched, a second voice sync, or a header copy
        // in the slow data. One sync on its own is no proof (24 bits: noise matches it now and then).
        public bool Locked => _locked && _confirmed;

        // Latest published status (any thread); null until the first frame.
        public DStarStatus LastStatus => _lastStatus;

        public void Configure(double sampleRate)
        {
            _samplesPerSymbol = sampleRate / SymbolRate;
            Reset();
        }

        public void Reset()
        {
            Unlock();
            _activity = DStarActivity.None;
            _headerPending = false;
            _headerEnd = double.MinValue;
            _searchPosition = 0;
            ClearCall();
            _syncIndex = 0;
            _syncCount = 0;
            _syncErrorSum = 0;
            _voiceIndex = 0;
            _voiceCount = 0;
            _voiceErrorSum = 0;
            Array.Clear(_syncErrors);
            Array.Clear(_voiceErrors);
        }

        public void Process(SampleHistory history, IVoiceSink sink)
        {
            var sps = _samplesPerSymbol;
            var frameLength = FrameSymbols * sps;
            while (true)
            {
                if (_headerPending)
                {
                    if (_headerStart < history.Start)
                    {
                        _headerPending = false;
                    }
                    else if (history.Contains(_headerStart, _headerStart + DStarCodes.HeaderCodedBits * sps))
                    {
                        _headerPending = false;
                        RadioHeader(history);
                    }
                }

                if (!_locked)
                {
                    if (!Search(history))
                    {
                        return;
                    }
                    continue;
                }

                if (_frameStart - TimingSearch - sps < history.Start)
                {
                    Unlock();
                    _searchPosition = history.Start;
                    continue;
                }
                if (!history.Contains(_frameStart - TimingSearch, _frameStart + frameLength + TimingSearch))
                {
                    return;
                }
                DecodeFrame(history, sink);
            }
        }

        #region Synchronisation

        // Scans the history for the voice sync and the header sync. A voice sync locks the frame timing on it (returns
        // true); a header sync schedules the header decode and the scan goes on (the voice sync follows the header).
        private bool Search(SampleHistory history)
        {
            var sps = _samplesPerSymbol;
            var refine = (int)Math.Ceiling(sps);
            var span = (SyncSymbols - 1) * sps;
            var position = Math.Max(_searchPosition, history.Start);
            var last = history.End - 2 - (long)Math.Ceiling(span) - refine;

            while (position <= last)
            {
                if (_headerPending && position >= _headerStart + DStarCodes.HeaderCodedBits * sps)
                {
                    // The header is complete: decode it before a voice sync behind it locks.
                    _searchPosition = position;
                    return true;
                }

                var voice = VoiceSync.Correlate(history, position, sps);
                var header = _headerPending ? 0.0f : HeaderSync.Correlate(history, position, sps);
                var isHeader = Math.Abs(header) > Math.Abs(voice);
                var pattern = isHeader ? HeaderSync : VoiceSync;
                var best = isHeader ? header : voice;

                if (Math.Abs(best) >= DetectCorrelation)
                {
                    var bestPosition = (double)position;
                    for (var d = 1; d <= refine; d++)
                    {
                        var r = pattern.Correlate(history, position + d, sps);
                        if (Math.Abs(r) > Math.Abs(best))
                        {
                            best = r;
                            bestPosition = position + d;
                        }
                    }
                    var errors = CheckSync(history, pattern, bestPosition);
                    if (errors <= MaxAcquireErrors)
                    {
                        if (isHeader)
                        {
                            _headerSlicer.CopyFrom(_candidate);
                            _headerStart = bestPosition + SyncSymbols * sps;
                            _headerPending = true;
                            position = (long)bestPosition + SyncSymbols;
                            continue;
                        }
                        _searchPosition = (long)bestPosition + 1;
                        Lock(history, bestPosition);
                        return true;
                    }
                }
                position++;
            }

            _searchPosition = position;
            return false;
        }

        // Measures the levels on a candidate sync into _candidate and returns the bits in error.
        private int CheckSync(SampleHistory history, BitPattern pattern, double start)
        {
            var sps = _samplesPerSymbol;
            pattern.MeasureLevels(history, start, sps, _candidate);
            if (!_candidate.Valid)
            {
                return int.MaxValue;
            }
            return pattern.BitErrors(history, start, sps, _candidate);
        }

        // syncStart: position of the voice sync, the slow data slot of frame 0. A radio header decoded just before
        // confirms the transmission at once; otherwise the next voice sync or a header copy in the slow data does.
        private void Lock(SampleHistory history, double syncStart)
        {
            var sps = _samplesPerSymbol;
            _slicer.CopyFrom(_candidate);
            _locked = true;
            _confirmed = false;
            _missed = 0;
            if (syncStart >= _headerEnd && syncStart - _headerEnd <= MaxHeaderLead * FrameSymbols * sps)
            {
                Confirm(true);
            }

            var frame0 = syncStart - VoiceSymbols * sps;
            if (frame0 - TimingSearch - sps >= history.Start)
            {
                _frameStart = frame0;
                _frameIndex = 0;
                _acquisition = true;
            }
            else
            {
                _frameStart = syncStart + SyncSymbols * sps;
                _frameIndex = 1;
                _acquisition = false;
            }
        }

        // keepCall: the callsigns already belong to this transmission (its radio header or header copy); otherwise
        // what was shown of the previous transmission is cleared.
        private void Confirm(bool keepCall)
        {
            if (!keepCall)
            {
                ClearCall();
            }
            _confirmed = true;
            _ambe.Reset();
            if (_activity != DStarActivity.Data)
            {
                _activity = DStarActivity.Voice;
            }
        }

        private void Unlock()
        {
            _locked = false;
            _confirmed = false;
            _missed = 0;
            _headerEnd = double.MinValue;
            if (_activity == DStarActivity.Voice || _activity == DStarActivity.Data)
            {
                _activity = DStarActivity.End;
            }
        }

        #endregion

        #region Frames

        private void DecodeFrame(SampleHistory history, IVoiceSink sink)
        {
            var sps = _samplesPerSymbol;

            if (_frameIndex == 0)
            {
                var syncStart = _frameStart + VoiceSymbols * sps;
                var best = 0.0f;
                var bestShift = 0;
                for (var shift = -TimingSearch; shift <= TimingSearch; shift++)
                {
                    var r = VoiceSync.Correlate(history, syncStart + shift, sps);
                    if (Math.Abs(r) > Math.Abs(best))
                    {
                        best = r;
                        bestShift = shift;
                    }
                }

                var errors = int.MaxValue;
                if (Math.Abs(best) >= DetectCorrelation)
                {
                    errors = CheckSync(history, VoiceSync, syncStart + bestShift);
                }
                if (errors <= MaxSyncErrors)
                {
                    _slicer.CopyFrom(_candidate);
                    _frameStart += bestShift;
                    _missed = 0;
                    if (!_confirmed && !_acquisition)
                    {
                        Confirm(false);
                    }
                    if (_confirmed)
                    {
                        AddSyncErrors(errors);
                    }
                }
                else if (_missed < MaxMissedSyncs)
                {
                    _missed++;
                }
                _acquisition = false;
                if (_missed >= MaxMissedSyncs || (_missed > 0 && !_confirmed))
                {
                    _searchPosition = (long)syncStart;
                    Unlock();
                    Publish();
                    return;
                }
            }

            for (var k = 0; k < FrameSymbols; k++)
            {
                _bits[k] = _slicer.Bit(history.Sample(_frameStart + k * sps));
            }

            if (_frameIndex > 0)
            {
                SlowData(_frameIndex);
            }

            var isData = _flags >= 0 && (_flags & FlagData) != 0;
            if (_confirmed && !isData)
            {
                var pcmPtr = (float*)_pcm;
                _ambe.Decode(_bits, 0, pcmPtr);
                AddVoiceErrors(_ambe.Errors);
                sink.WriteVoice(pcmPtr, AmbeDecoder.FrameSamples, (long)(_frameStart + VoiceSymbols * sps));
            }
            if (_confirmed)
            {
                _lastHeard = Environment.TickCount64;
            }

            var correction = TimingError(history);
            _frameStart += FrameSymbols * sps + correction;
            if (_frameIndex < LastFrame)
            {
                _frameIndex++;
            }
            else
            {
                _frameIndex = 0;
            }

            Publish();
        }

        // Timing error of the frame from its bit transitions (Gardner): at a transition the sample halfway between the
        // two bits is 0 when the timing is right, and its sign tells early from late. The slope of a transition is about
        // 2 soft units per bit, so the mean of mid * (previous - current) is about -4 x the delay in bits. Returns the
        // correction of the frame start, samples, bounded by MaxTimingStep.
        private double TimingError(SampleHistory history)
        {
            var sps = _samplesPerSymbol;
            var sum = 0.0f;
            var transitions = 0;
            var previous = _slicer.Soft(history.Sample(_frameStart));
            for (var k = 1; k < FrameSymbols; k++)
            {
                var current = _slicer.Soft(history.Sample(_frameStart + k * sps));
                if (_bits[k] != _bits[k - 1])
                {
                    var middle = _slicer.Soft(history.Sample(_frameStart + (k - 0.5) * sps));
                    sum += middle * (previous - current);
                    transitions++;
                }
                previous = current;
            }
            if (transitions < MinTransitions)
            {
                return 0.0;
            }

            var step = TimingGain * (sum / transitions) * 0.25f * (float)sps;
            if (step > MaxTimingStep)
            {
                step = MaxTimingStep;
            }
            else if (step < -MaxTimingStep)
            {
                step = -MaxTimingStep;
            }
            return step;
        }

        // Radio header: 660 coded bits after the header sync, sliced with the levels of that sync.
        private void RadioHeader(SampleHistory history)
        {
            var sps = _samplesPerSymbol;
            for (var k = 0; k < DStarCodes.HeaderCodedBits; k++)
            {
                _headerSoft[k] = _headerSlicer.Soft(history.Sample(_headerStart + k * sps));
            }
            if (DStarCodes.DecodeHeader(_headerSoft, _headerWork, _headerDecisions, _header))
            {
                ClearCall();
                ApplyHeader(_header, DStarHeaderSource.Radio);
                _headerEnd = _headerStart + DStarCodes.HeaderCodedBits * sps;
                _lastHeard = Environment.TickCount64;
                Publish();
            }
        }

        // header: the 41 octets of a radio header whose CRC matched.
        private void ApplyHeader(byte[] header, DStarHeaderSource source)
        {
            _flags = header[0];
            Array.Copy(header, 3, _rpt2, 0, DStarStatus.CallsignBytes);
            Array.Copy(header, 11, _rpt1, 0, DStarStatus.CallsignBytes);
            Array.Copy(header, 19, _yourCall, 0, DStarStatus.CallsignBytes);
            Array.Copy(header, 27, _myCall, 0, DStarStatus.CallsignBytes);
            Array.Copy(header, 35, _mySuffix, 0, DStarStatus.SuffixBytes);
            _headerSource = source;
            _activity = (_flags & FlagData) != 0 ? DStarActivity.Data : DStarActivity.Voice;
        }

        // Forgets what belongs to the previous transmission.
        private void ClearCall()
        {
            _flags = -1;
            _headerSource = DStarHeaderSource.None;
            Array.Clear(_myCall);
            Array.Clear(_mySuffix);
            Array.Clear(_yourCall);
            Array.Clear(_rpt1);
            Array.Clear(_rpt2);
            _slowHeaderCount = 0;
            _messageMask = 0;
            _messageValid = false;
            _gpsPartLength = 0;
            _gpsLength = 0;
        }

        #endregion

        #region Slow data

        // Frames 1 .. 20 carry 3 octets each (least significant bit first, scrambled); frames 2n - 1 and 2n form a
        // block of 6 octets whose first octet (mini header) gives its type.
        private void SlowData(int frameIndex)
        {
            var half = (frameIndex - 1) & 1;
            for (var b = 0; b < DStarCodes.SlowDataBytes; b++)
            {
                var value = 0;
                for (var i = 0; i < 8; i++)
                {
                    value |= _bits[VoiceSymbols + 8 * b + i] << i;
                }
                _block[half * DStarCodes.SlowDataBytes + b] = (byte)(value ^ DStarCodes.SlowDataScrambler[b]);
            }
            if (half == 1)
            {
                SlowDataBlock();
            }
        }

        private void SlowDataBlock()
        {
            var type = _block[0] & 0xF0;
            var count = _block[0] & 0x0F;
            if (count > BlockBytes - 1)
            {
                count = BlockBytes - 1;
            }

            switch (type)
            {
                case MiniHeaderMessage:
                    if (_confirmed && count < MessageSegments)
                    {
                        Array.Copy(_block, 1, _messageParts, count * MessageSegmentBytes, MessageSegmentBytes);
                        _messageMask |= 1 << count;
                        if (_messageMask == (1 << MessageSegments) - 1)
                        {
                            Array.Copy(_messageParts, _message, DStarStatus.MessageBytes);
                            _messageValid = true;
                            _messageMask = 0;
                        }
                    }
                    break;

                case MiniHeaderHeader:
                    for (var i = 1; i <= count; i++)
                    {
                        SlowHeaderByte(_block[i]);
                    }
                    break;

                case MiniHeaderGps:
                    if (_confirmed)
                    {
                        for (var i = 1; i <= count; i++)
                        {
                            GpsByte(_block[i]);
                        }
                    }
                    break;
            }
        }

        // The header copy in the slow data: the last 41 octets received are a header when their CRC matches.
        private void SlowHeaderByte(byte value)
        {
            Array.Copy(_slowHeader, 1, _slowHeader, 0, DStarCodes.HeaderBytes - 1);
            _slowHeader[DStarCodes.HeaderBytes - 1] = value;
            if (_slowHeaderCount < DStarCodes.HeaderBytes)
            {
                _slowHeaderCount++;
            }
            if (_slowHeaderCount == DStarCodes.HeaderBytes && (_headerSource != DStarHeaderSource.Radio || !_confirmed) && DStarCodes.HeaderCrcValid(_slowHeader))
            {
                if (!_confirmed)
                {
                    ClearCall();
                }
                ApplyHeader(_slowHeader, DStarHeaderSource.SlowData);
                if (!_confirmed)
                {
                    Confirm(true);
                }
            }
        }

        // GPS / DPRS data is text in lines (NMEA sentences, DPRS); a line ends at CR or LF.
        private void GpsByte(byte value)
        {
            if (value == 0x0D || value == 0x0A)
            {
                if (_gpsPartLength > 0)
                {
                    Array.Copy(_gpsPart, _gps, _gpsPartLength);
                    _gpsLength = _gpsPartLength;
                    _gpsPartLength = 0;
                }
                return;
            }
            if (value < 0x20 || value > 0x7E)
            {
                return;
            }
            if (_gpsPartLength == DStarStatus.GpsBytes)
            {
                Array.Copy(_gpsPart, _gps, _gpsPartLength);
                _gpsLength = _gpsPartLength;
                _gpsPartLength = 0;
            }
            _gpsPart[_gpsPartLength] = value;
            _gpsPartLength++;
        }

        #endregion

        #region Measurements and status

        // Rolling window of the sync bit errors: the newest count replaces the oldest (Philosophy 5).
        private void AddSyncErrors(int errors)
        {
            _syncErrorSum += errors - _syncErrors[_syncIndex];
            _syncErrors[_syncIndex] = errors;
            if (_syncIndex < SyncWindow - 1)
            {
                _syncIndex++;
            }
            else
            {
                _syncIndex = 0;
            }
            if (_syncCount < SyncWindow)
            {
                _syncCount++;
            }
        }

        private void AddVoiceErrors(int errors)
        {
            _voiceErrorSum += errors - _voiceErrors[_voiceIndex];
            _voiceErrors[_voiceIndex] = errors;
            if (_voiceIndex < VoiceWindow - 1)
            {
                _voiceIndex++;
            }
            else
            {
                _voiceIndex = 0;
            }
            if (_voiceCount < VoiceWindow)
            {
                _voiceCount++;
            }
        }

        private void Publish()
        {
            var status = _statusSlots[_statusSlot];
            status.Locked = _locked;
            status.SyncBitErrorRate = _syncCount > 0 ? (float)_syncErrorSum / (_syncCount * SyncSymbols) : -1.0f;
            status.VoiceCorrections = _voiceCount > 0 ? (float)_voiceErrorSum / _voiceCount : -1.0f;
            status.Activity = _activity;
            status.LastHeard = _lastHeard;
            status.HeaderSource = _headerSource;
            status.Flags = _flags;
            Array.Copy(_myCall, status.MyCall, DStarStatus.CallsignBytes);
            Array.Copy(_mySuffix, status.MySuffix, DStarStatus.SuffixBytes);
            Array.Copy(_yourCall, status.YourCall, DStarStatus.CallsignBytes);
            Array.Copy(_rpt1, status.Rpt1, DStarStatus.CallsignBytes);
            Array.Copy(_rpt2, status.Rpt2, DStarStatus.CallsignBytes);
            status.MessageValid = _messageValid;
            Array.Copy(_message, status.Message, DStarStatus.MessageBytes);
            status.GpsLength = _gpsLength;
            Array.Copy(_gps, status.Gps, _gpsLength);
            status.Created = Environment.TickCount64;
            _lastStatus = status;
            if (_statusSlot < StatusSlotCount - 1)
            {
                _statusSlot++;
            }
            else
            {
                _statusSlot = 0;
            }
        }

        #endregion

        public void Dispose()
        {
            if (_pcm != null)
            {
                _pcm.Dispose();
                _pcm = null;
            }
        }
    }
}
