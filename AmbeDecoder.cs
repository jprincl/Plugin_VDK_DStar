/*
 * Copyright (C) 2010 mbelib Author
 * GPG Key ID: 0xEA5EFE2C (9E7A 5527 9CDC EBF7 BF1B  D772 4F98 E863 EA5E FE2C)
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND ISC DISCLAIMS ALL WARRANTIES WITH
 * REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF MERCHANTABILITY
 * AND FITNESS.  IN NO EVENT SHALL ISC BE LIABLE FOR ANY SPECIAL, DIRECT,
 * INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES WHATSOEVER RESULTING FROM
 * LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION OF CONTRACT, NEGLIGENCE
 * OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR
 * PERFORMANCE OF THIS SOFTWARE.
 */

using System;

namespace SDRSharp.DStar
{
    // AMBE 3600x2400 decoder (the D-STAR vocoder): one 72-bit FEC frame (20 ms) in, 160 samples at 8000 S/s out.
    // Port of mbelib (github.com/szechyjs/mbelib, ambe3600x2400.c, mbelib.c, ecc.c): mbe_processAmbe3600x2400Framef and
    // what it calls, with uvquality 3. One instance per voice stream: it keeps the parameters of the previous frame.
    public unsafe sealed class AmbeDecoder
    {
        public const int FrameBits = 72;
        public const int FrameSamples = 160;
        public const int SampleRate = 8000; // S/s

        private const int UVQuality = 3;
        private const int MaxHarmonics = 58; // mbelib's 57 elements plus one: mbelib reads log2Ml[L + 1] with weight 0 when L = 56
        private const float OutputScale = 7.0f / 32768.0f; // mbe_floattoshort gain (7), then 1 / full scale of a short
        private const float TwoPi = (float)(2.0 * Math.PI); // rad; PSIl wraps in place (mbelib lets it grow, losing float precision in long calls)

        // Position in ambe_fr of each of the 72 bits of a D-STAR voice frame, in transmission order: bit k goes to
        // ambe_fr[FrameW[k], FrameX[k]]. dsd-neo dstar_const.h (dstar_interleave_w / _x).
        private static readonly int[] FrameW = new int[]
        {
            0, 0, 3, 2, 1, 1, 0, 0, 1, 1, 0, 0,
            3, 2, 1, 1, 3, 2, 1, 1, 0, 0, 3, 2,
            0, 0, 3, 2, 1, 1, 0, 0, 1, 1, 0, 0,
            3, 2, 1, 1, 3, 2, 1, 1, 0, 0, 3, 2,
            0, 0, 3, 2, 1, 1, 0, 0, 1, 1, 0, 0,
            3, 2, 1, 1, 3, 3, 2, 1, 0, 0, 3, 3
        };
        private static readonly int[] FrameX = new int[]
        {
            10, 22, 11, 9, 10, 22, 11, 23, 8, 20, 9, 21,
            10, 8, 9, 21, 8, 6, 7, 19, 8, 20, 9, 7,
            6, 18, 7, 5, 6, 18, 7, 19, 4, 16, 5, 17,
            6, 4, 5, 17, 4, 2, 3, 15, 4, 16, 5, 3,
            2, 14, 3, 1, 2, 14, 3, 15, 0, 12, 1, 13,
            2, 0, 1, 13, 0, 12, 10, 11, 0, 12, 1, 13
        };

        private readonly MbeParameters _cur = new MbeParameters();
        private readonly MbeParameters _prev = new MbeParameters();
        private readonly MbeParameters _prevEnhanced = new MbeParameters();
        private readonly byte[,] _frame = new byte[4, 24];
        private readonly byte[] _data = new byte[49];
        private readonly byte[] _golayIn = new byte[23];
        private readonly byte[] _golayOut = new byte[23];
        private readonly int[] _pr = new int[24];
        private readonly float[] _synthesis = new float[FrameSamples];
        private readonly int[] _intkl = new int[MaxHarmonics];
        private readonly float[] _flokl = new float[MaxHarmonics];
        private readonly float[] _deltal = new float[MaxHarmonics];
        private readonly float[] _tl = new float[MaxHarmonics];
        private readonly float[] _gm = new float[9];
        private readonly float[] _ri = new float[9];
        private readonly float[,] _cik = new float[5, 18];
        private readonly int[] _ji = new int[5];
        private readonly float[] _wl = new float[MaxHarmonics];
        private readonly float[] _rphase = new float[64];
        private readonly float[] _rphase2 = new float[64];
        private uint _random = 0x2545F491;
        private int _errors;

        public AmbeDecoder()
        {
            Reset();
        }

        // Bits corrected by the Golay codes of C0 and C1 in the last frame (0 .. 6).
        public int Errors => _errors;

        public void Reset()
        {
            InitParameters();
        }

        // bits: FrameBits values 0 / 1 in transmission order, from offset; pcm: FrameSamples floats, full scale 1.
        public void Decode(byte[] bits, int offset, float* pcm)
        {
            Array.Clear(_frame);
            for (var k = 0; k < FrameBits; k++)
            {
                _frame[FrameW[k], FrameX[k]] = bits[offset + k];
            }

            var errors = EccC0();
            Demodulate();
            var errors2 = errors + EccData();
            _errors = errors2;

            ProcessData(errors2);

            for (var n = 0; n < FrameSamples; n++)
            {
                var sample = _synthesis[n] * OutputScale;
                if (sample > 1.0f)
                {
                    sample = 1.0f;
                }
                else if (sample < -1.0f)
                {
                    sample = -1.0f;
                }
                pcm[n] = sample;
            }
        }

        #region ECC and demodulation (mbe_eccAmbe3600x2400C0, mbe_demodulateAmbe3600x2400Data, mbe_eccAmbe3600x2400Data)

        private int EccC0()
        {
            for (var j = 0; j < 23; j++)
            {
                _golayIn[j] = _frame[0, j + 1];
            }
            var errors = Golay2312(_golayIn, _golayOut);
            for (var j = 0; j < 23; j++)
            {
                _frame[0, j + 1] = _golayOut[j];
            }
            return errors;
        }

        private void Demodulate()
        {
            var foo = 0;
            for (var i = 23; i >= 12; i--)
            {
                foo <<= 1;
                foo |= _frame[0, i];
            }
            _pr[0] = 16 * foo;
            for (var i = 1; i < 24; i++)
            {
                _pr[i] = (173 * _pr[i - 1] + 13849) % 65536;
            }
            for (var i = 1; i < 24; i++)
            {
                _pr[i] = _pr[i] / 32768;
            }

            var k = 1;
            for (var j = 22; j >= 0; j--)
            {
                _frame[1, j] = (byte)(_frame[1, j] ^ _pr[k]);
                k++;
            }
        }

        private int EccData()
        {
            var a = 0;
            for (var j = 23; j > 11; j--)
            {
                _data[a] = _frame[0, j];
                a++;
            }

            for (var j = 0; j < 23; j++)
            {
                _golayIn[j] = _frame[1, j];
            }
            var errors = Golay2312(_golayIn, _golayOut);
            for (var j = 22; j > 10; j--)
            {
                _data[a] = _golayOut[j];
                a++;
            }

            for (var j = 10; j >= 0; j--)
            {
                _data[a] = _frame[2, j];
                a++;
            }

            for (var j = 13; j >= 0; j--)
            {
                _data[a] = _frame[3, j];
                a++;
            }

            return errors;
        }

        // mbe_golay2312: in[0..22] with in[22] the most significant bit; corrects the 12 data bits in[11..22].
        private static int Golay2312(byte[] input, byte[] output)
        {
            var block = 0;
            for (var i = 22; i >= 0; i--)
            {
                block = block << 1;
                block = block + input[i];
            }

            var mask = 0x400000;
            var eccExpected = 0;
            for (var i = 0; i < 12; i++)
            {
                if ((block & mask) != 0)
                {
                    eccExpected ^= AmbeTables.GolayGenerator[i];
                }
                mask = mask >> 1;
            }
            var eccBits = block & 0x7ff;
            var syndrome = eccExpected ^ eccBits;
            var dataBits = (block >> 11) ^ AmbeTables.GolayMatrix[syndrome];

            for (var i = 22; i >= 11; i--)
            {
                output[i] = (byte)((dataBits & 2048) >> 11);
                dataBits = dataBits << 1;
            }
            for (var i = 10; i >= 0; i--)
            {
                output[i] = input[i];
            }

            var errors = 0;
            for (var i = 22; i >= 11; i--)
            {
                if (output[i] != input[i])
                {
                    errors++;
                }
            }
            return errors;
        }

        #endregion

        #region Parameters (mbe_processAmbe2400Dataf, mbe_decodeAmbe2400Parms)

        private void ProcessData(int errors2)
        {
            var bad = DecodeParameters();
            if (bad == 2 || bad == 3)
            {
                _cur.Repeat = 0;
            }
            else if (errors2 > 3)
            {
                _cur.CopyFrom(_prev);
                _cur.Repeat++;
            }
            else
            {
                _cur.Repeat = 0;
            }

            if (bad == 0)
            {
                if (_cur.Repeat <= 3)
                {
                    _prev.CopyFrom(_cur);
                    SpectralAmpEnhance(_cur);
                    SynthesizeSpeech(_cur, _prevEnhanced);
                    _prevEnhanced.CopyFrom(_cur);
                }
                else
                {
                    Array.Clear(_synthesis);
                    InitParameters();
                }
            }
            else
            {
                Array.Clear(_synthesis);
                InitParameters();
            }
        }

        // 0 = voice, 3 = tone (mbelib does not synthesize tones: silence). mbe_decodeAmbe2400Parms has no erasure code.
        private int DecodeParameters()
        {
            var d = _data;
            var cur = _cur;
            var prev = _prev;

            cur.Repeat = prev.Repeat;

            var b0 = (d[0] << 6) | (d[1] << 5) | (d[2] << 4) | (d[3] << 3) | (d[4] << 2) | (d[5] << 1) | d[48];
            if ((b0 & 0x7E) == 0x7E)
            {
                return 3;
            }

            var f0 = MathF.Pow(2.0f, (float)(-4.311767578125 - 2.1336e-2 * (b0 + 0.5f)));
            cur.W0 = f0 * 2.0f * (float)Math.PI;
            var unvc = 0.2046f / MathF.Sqrt(cur.W0);
            var bigL = AmbeTables.L[b0];
            cur.L = bigL;

            var b1 = (d[38] << 3) | (d[39] << 2) | (d[40] << 1) | d[41];
            for (var l = 1; l <= bigL; l++)
            {
                var jl = (int)(l * 16.0f * f0);
                cur.Vl[l] = AmbeTables.Vuv[b1, jl];
            }

            var b2 = (d[6] << 5) | (d[7] << 4) | (d[8] << 3) | (d[9] << 2) | (d[42] << 1) | d[43];
            var deltaGamma = AmbeTables.Dg[b2];
            cur.Gamma = deltaGamma + 0.5f * prev.Gamma;

            var gm = _gm;
            gm[1] = 0.0f;
            var b3 = (d[10] << 8) | (d[11] << 7) | (d[12] << 6) | (d[13] << 5) | (d[14] << 4) | (d[15] << 3) | (d[16] << 2) | (d[44] << 1) | d[45];
            gm[2] = AmbeTables.PRBA24[b3, 0];
            gm[3] = AmbeTables.PRBA24[b3, 1];
            gm[4] = AmbeTables.PRBA24[b3, 2];

            var b4 = (d[17] << 6) | (d[18] << 5) | (d[19] << 4) | (d[20] << 3) | (d[21] << 2) | (d[46] << 1) | d[47];
            gm[5] = AmbeTables.PRBA58[b4, 0];
            gm[6] = AmbeTables.PRBA58[b4, 1];
            gm[7] = AmbeTables.PRBA58[b4, 2];
            gm[8] = AmbeTables.PRBA58[b4, 3];

            var ri = _ri;
            for (var i = 1; i <= 8; i++)
            {
                var sum = 0.0f;
                for (var m = 1; m <= 8; m++)
                {
                    var am = m == 1 ? 1 : 2;
                    sum = sum + am * gm[m] * MathF.Cos((float)Math.PI * (m - 1) * (i - 0.5f) / 8.0f);
                }
                ri[i] = sum;
            }

            var cik = _cik;
            var rconst = 1.0f / (2.0f * (float)Math.Sqrt(2.0));
            cik[1, 1] = 0.5f * (ri[1] + ri[2]);
            cik[1, 2] = rconst * (ri[1] - ri[2]);
            cik[2, 1] = 0.5f * (ri[3] + ri[4]);
            cik[2, 2] = rconst * (ri[3] - ri[4]);
            cik[3, 1] = 0.5f * (ri[5] + ri[6]);
            cik[3, 2] = rconst * (ri[5] - ri[6]);
            cik[4, 1] = 0.5f * (ri[7] + ri[8]);
            cik[4, 2] = rconst * (ri[7] - ri[8]);

            var b5 = (d[22] << 3) | (d[23] << 2) | (d[25] << 1) | d[26];
            var b6 = (d[27] << 3) | (d[28] << 2) | (d[29] << 1) | d[30];
            var b7 = (d[31] << 3) | (d[32] << 2) | (d[33] << 1) | d[34];
            var b8 = (d[35] << 3) | (d[36] << 2) | (d[37] << 1);

            var ji = _ji;
            ji[1] = AmbeTables.Lmprbl[bigL, 0];
            ji[2] = AmbeTables.Lmprbl[bigL, 1];
            ji[3] = AmbeTables.Lmprbl[bigL, 2];
            ji[4] = AmbeTables.Lmprbl[bigL, 3];

            for (var k = 3; k <= ji[1]; k++)
            {
                cik[1, k] = k > 6 ? 0.0f : AmbeTables.HOCb5[b5, k - 3];
            }
            for (var k = 3; k <= ji[2]; k++)
            {
                cik[2, k] = k > 6 ? 0.0f : AmbeTables.HOCb6[b6, k - 3];
            }
            for (var k = 3; k <= ji[3]; k++)
            {
                cik[3, k] = k > 6 ? 0.0f : AmbeTables.HOCb7[b7, k - 3];
            }
            for (var k = 3; k <= ji[4]; k++)
            {
                cik[4, k] = k > 6 ? 0.0f : AmbeTables.HOCb8[b8, k - 3];
            }

            var tl = _tl;
            var index = 1;
            for (var i = 1; i <= 4; i++)
            {
                var jiCount = ji[i];
                for (var j = 1; j <= jiCount; j++)
                {
                    var sum = 0.0f;
                    for (var k = 1; k <= jiCount; k++)
                    {
                        var ak = k == 1 ? 1 : 2;
                        sum = sum + ak * cik[i, k] * MathF.Cos((float)Math.PI * (k - 1) * (j - 0.5f) / jiCount);
                    }
                    tl[index] = sum;
                    index++;
                }
            }

            if (cur.L > prev.L)
            {
                for (var l = prev.L + 1; l <= cur.L; l++)
                {
                    prev.Ml[l] = prev.Ml[prev.L];
                    prev.Log2Ml[l] = prev.Log2Ml[prev.L];
                }
            }
            prev.Log2Ml[0] = prev.Log2Ml[1];
            prev.Ml[0] = prev.Ml[1];

            var flokl = _flokl;
            var intkl = _intkl;
            var deltal = _deltal;
            var sum43 = 0.0f;
            for (var l = 1; l <= cur.L; l++)
            {
                flokl[l] = (float)prev.L / cur.L * l;
                intkl[l] = (int)flokl[l];
                deltal[l] = flokl[l] - intkl[l];
                sum43 = sum43 + (1.0f - deltal[l]) * prev.Log2Ml[intkl[l]] + deltal[l] * prev.Log2Ml[intkl[l] + 1];
            }
            sum43 = 0.65f / cur.L * sum43;

            var sum42 = 0.0f;
            for (var l = 1; l <= cur.L; l++)
            {
                sum42 += tl[l];
            }
            sum42 = sum42 / cur.L;
            var bigGamma = cur.Gamma - (float)(0.5f * (Math.Log(cur.L) / Math.Log(2.0))) - sum42;

            for (var l = 1; l <= cur.L; l++)
            {
                var c1 = 0.65f * (1.0f - deltal[l]) * prev.Log2Ml[intkl[l]];
                var c2 = 0.65f * deltal[l] * prev.Log2Ml[intkl[l] + 1];
                cur.Log2Ml[l] = tl[l] + c1 + c2 - sum43 + bigGamma;
                if (cur.Vl[l] == 1)
                {
                    cur.Ml[l] = (float)Math.Exp(0.693f * cur.Log2Ml[l]);
                }
                else
                {
                    cur.Ml[l] = unvc * (float)Math.Exp(0.693f * cur.Log2Ml[l]);
                }
            }

            return 0;
        }

        private void InitParameters()
        {
            var prev = _prev;
            prev.W0 = 0.09378f;
            prev.L = 30;
            prev.K = 10;
            prev.Gamma = 0.0f;
            for (var l = 0; l < MaxHarmonics; l++)
            {
                prev.Ml[l] = 0.0f;
                prev.Vl[l] = 0;
                prev.Log2Ml[l] = 0.0f;
                prev.PHIl[l] = 0.0f;
                prev.PSIl[l] = (float)Math.PI / 2.0f;
            }
            prev.Repeat = 0;
            _cur.CopyFrom(prev);
            _prevEnhanced.CopyFrom(prev);
        }

        #endregion

        #region Synthesis (mbe_spectralAmpEnhance, mbe_synthesizeSpeechf)

        private void SpectralAmpEnhance(MbeParameters cur)
        {
            var rm0 = 0.0f;
            var rm1 = 0.0f;
            for (var l = 1; l <= cur.L; l++)
            {
                rm0 = rm0 + cur.Ml[l] * cur.Ml[l];
                rm1 = rm1 + cur.Ml[l] * cur.Ml[l] * MathF.Cos(cur.W0 * l);
            }

            var r2m0 = rm0 * rm0;
            var r2m1 = rm1 * rm1;

            for (var l = 1; l <= cur.L; l++)
            {
                if (cur.Ml[l] != 0.0f)
                {
                    _wl[l] = MathF.Sqrt(cur.Ml[l]) * MathF.Pow(0.96f * (float)Math.PI * (r2m0 + r2m1 - 2.0f * rm0 * rm1 * MathF.Cos(cur.W0 * l)) / (cur.W0 * rm0 * (r2m0 - r2m1)), 0.25f);

                    if (8 * l <= cur.L)
                    {
                    }
                    else if (_wl[l] > 1.2f)
                    {
                        cur.Ml[l] = 1.2f * cur.Ml[l];
                    }
                    else if (_wl[l] < 0.5f)
                    {
                        cur.Ml[l] = 0.5f * cur.Ml[l];
                    }
                    else
                    {
                        cur.Ml[l] = _wl[l] * cur.Ml[l];
                    }
                }
            }

            var sum = 0.0f;
            for (var l = 1; l <= cur.L; l++)
            {
                var m = cur.Ml[l];
                if (m < 0.0f)
                {
                    m = -m;
                }
                sum += m * m;
            }
            var gamma = sum == 0.0f ? 1.0f : MathF.Sqrt(rm0 / sum);

            for (var l = 1; l <= cur.L; l++)
            {
                cur.Ml[l] = gamma * cur.Ml[l];
            }
        }

        private void SynthesizeSpeech(MbeParameters cur, MbeParameters prev)
        {
            const int N = FrameSamples;
            var ws = AmbeTables.Ws;
            var ss = _synthesis;

            var uvThreshold = 2700.0f * (float)Math.PI / 4000.0f;
            var uvSine = 1.3591409f * (float)Math.E;
            var uvRand = 2.0f;
            var logUVQuality = (float)(Math.Log(UVQuality) / UVQuality);
            var uvStep = 1.0f / UVQuality;
            var qFactor = logUVQuality;
            var uvOffset = uvStep * (UVQuality - 1) / 2.0f;

            var numUv = 0;
            for (var l = 1; l <= cur.L; l++)
            {
                if (cur.Vl[l] == 0)
                {
                    numUv++;
                }
            }

            var cw0 = cur.W0;
            var pw0 = prev.W0;

            Array.Clear(ss);

            int maxl;
            if (cur.L > prev.L)
            {
                maxl = cur.L;
                for (var l = prev.L + 1; l <= maxl; l++)
                {
                    prev.Ml[l] = 0.0f;
                    prev.Vl[l] = 1;
                }
            }
            else
            {
                maxl = prev.L;
                for (var l = cur.L + 1; l <= maxl; l++)
                {
                    cur.Ml[l] = 0.0f;
                    cur.Vl[l] = 1;
                }
            }

            for (var l = 1; l <= 56; l++)
            {
                cur.PSIl[l] = prev.PSIl[l] + (pw0 + cw0) * ((float)(l * N) / 2.0f);
                cur.PSIl[l] %= TwoPi;
                if (l <= cur.L / 4)
                {
                    cur.PHIl[l] = cur.PSIl[l];
                }
                else
                {
                    cur.PHIl[l] = cur.PSIl[l] + numUv * RandomPhase() / cur.L;
                }
            }

            for (var l = 1; l <= maxl; l++)
            {
                var cw0l = cw0 * l;
                var pw0l = pw0 * l;
                if (cur.Vl[l] == 0 && prev.Vl[l] == 1)
                {
                    for (var i = 0; i < UVQuality; i++)
                    {
                        _rphase[i] = RandomPhase();
                    }
                    for (var n = 0; n < N; n++)
                    {
                        var c1 = ws[n + N] * prev.Ml[l] * MathF.Cos(pw0l * n + prev.PHIl[l]);
                        var c3 = 0.0f;
                        for (var i = 0; i < UVQuality; i++)
                        {
                            c3 = c3 + MathF.Cos(cw0 * n * (l + i * uvStep - uvOffset) + _rphase[i]);
                            if (cw0l > uvThreshold)
                            {
                                c3 = c3 + (cw0l - uvThreshold) * uvRand * RandomUnit();
                            }
                        }
                        c3 = c3 * uvSine * ws[n] * cur.Ml[l] * qFactor;
                        ss[n] = ss[n] + c1 + c3;
                    }
                }
                else if (cur.Vl[l] == 1 && prev.Vl[l] == 0)
                {
                    for (var i = 0; i < UVQuality; i++)
                    {
                        _rphase[i] = RandomPhase();
                    }
                    for (var n = 0; n < N; n++)
                    {
                        var c1 = ws[n] * cur.Ml[l] * MathF.Cos(cw0l * (n - N) + cur.PHIl[l]);
                        var c3 = 0.0f;
                        for (var i = 0; i < UVQuality; i++)
                        {
                            c3 = c3 + MathF.Cos(pw0 * n * (l + i * uvStep - uvOffset) + _rphase[i]);
                            if (pw0l > uvThreshold)
                            {
                                c3 = c3 + (pw0l - uvThreshold) * uvRand * RandomUnit();
                            }
                        }
                        c3 = c3 * uvSine * ws[n + N] * prev.Ml[l] * qFactor;
                        ss[n] = ss[n] + c1 + c3;
                    }
                }
                else if (cur.Vl[l] == 1 || prev.Vl[l] == 1)
                {
                    for (var n = 0; n < N; n++)
                    {
                        var c1 = ws[n + N] * prev.Ml[l] * MathF.Cos(pw0l * n + prev.PHIl[l]);
                        var c2 = ws[n] * cur.Ml[l] * MathF.Cos(cw0l * (n - N) + cur.PHIl[l]);
                        ss[n] = ss[n] + c1 + c2;
                    }
                }
                else
                {
                    for (var i = 0; i < UVQuality; i++)
                    {
                        _rphase[i] = RandomPhase();
                    }
                    for (var i = 0; i < UVQuality; i++)
                    {
                        _rphase2[i] = RandomPhase();
                    }
                    for (var n = 0; n < N; n++)
                    {
                        var c3 = 0.0f;
                        for (var i = 0; i < UVQuality; i++)
                        {
                            c3 = c3 + MathF.Cos(pw0 * n * (l + i * uvStep - uvOffset) + _rphase[i]);
                            if (pw0l > uvThreshold)
                            {
                                c3 = c3 + (pw0l - uvThreshold) * uvRand * RandomUnit();
                            }
                        }
                        c3 = c3 * uvSine * ws[n + N] * prev.Ml[l] * qFactor;
                        var c4 = 0.0f;
                        for (var i = 0; i < UVQuality; i++)
                        {
                            c4 = c4 + MathF.Cos(cw0 * n * (l + i * uvStep - uvOffset) + _rphase2[i]);
                            if (cw0l > uvThreshold)
                            {
                                c4 = c4 + (cw0l - uvThreshold) * uvRand * RandomUnit();
                            }
                        }
                        c4 = c4 * uvSine * ws[n] * cur.Ml[l] * qFactor;
                        ss[n] = ss[n] + c3 + c4;
                    }
                }
            }
        }

        // mbe_rand: uniform in [0, 1]; xorshift32 instead of the C library rand().
        private float RandomUnit()
        {
            var x = _random;
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            _random = x;
            return (x >> 8) * (1.0f / 16777215.0f);
        }

        // mbe_rand_phase: uniform in [-pi, +pi].
        private float RandomPhase()
        {
            return RandomUnit() * ((float)Math.PI * 2.0f) - (float)Math.PI;
        }

        #endregion

        private sealed class MbeParameters
        {
            public float W0;
            public int L;
            public int K;
            public readonly int[] Vl = new int[MaxHarmonics];
            public readonly float[] Ml = new float[MaxHarmonics];
            public readonly float[] Log2Ml = new float[MaxHarmonics];
            public readonly float[] PHIl = new float[MaxHarmonics];
            public readonly float[] PSIl = new float[MaxHarmonics];
            public float Gamma;
            public int Repeat;

            // mbe_moveMbeParms / mbe_useLastMbeParms: every field of source into this.
            public void CopyFrom(MbeParameters source)
            {
                W0 = source.W0;
                L = source.L;
                K = source.K;
                Gamma = source.Gamma;
                Repeat = source.Repeat;
                Array.Copy(source.Vl, Vl, MaxHarmonics);
                Array.Copy(source.Ml, Ml, MaxHarmonics);
                Array.Copy(source.Log2Ml, Log2Ml, MaxHarmonics);
                Array.Copy(source.PHIl, PHIl, MaxHarmonics);
                Array.Copy(source.PSIl, PSIl, MaxHarmonics);
            }
        }
    }
}
