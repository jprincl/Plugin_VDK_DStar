namespace SDRSharp.DStar
{
    // D-STAR coding: radio header (scrambler, interleaver, rate 1/2 K = 3 convolutional code, CRC-16/X.25) and the
    // slow data scrambler. Values from dsd-neo (src/protocol/dstar/dstar_header_utils.c, dstar_slow_data.c), which
    // follows the JARL D-STAR specification.
    public static class DStarCodes
    {
        public const int HeaderCodedBits = 660;
        public const int HeaderInfoBits = 330;
        public const int HeaderBytes = 41; // flags (3), RPT2 (8), RPT1 (8), YOUR (8), MY (8), MY suffix (4), CRC (2)
        public const int SlowDataBytes = 3; // per voice frame

        private const int ScramblerPeriod = 127; // x^7 + x^4 + 1
        private const int States = 4;

        // Slow data scrambler: the first 24 bits of the scrambler sequence as bytes, least significant bit first
        // (dsd-neo sd_d: 0000 1110 1111 0010 1100 1001).
        public static readonly byte[] SlowDataScrambler = new byte[] { 0x70, 0x4F, 0x93 };

        // Header scrambler: 1 = invert the received bit. LFSR x^7 + x^4 + 1 seeded 0000111, output = bit 6.
        private static readonly byte[] Scrambler = MakeScrambler();

        // Received position of each coded bit: coded bit i was transmitted at Deinterleave[i].
        private static readonly int[] Deinterleave = MakeDeinterleave();

        // Viterbi trellis (dsd-neo dstar_viterbi_step_soft): new state s is reached from PreviousState[0, s] or
        // PreviousState[1, s] with the coded pair (ExpectedFirst, ExpectedSecond) of that branch.
        private static readonly int[,] PreviousState = new int[,] { { 0, 0, 1, 1 }, { 2, 2, 3, 3 } };
        private static readonly int[,] ExpectedFirst = new int[,] { { 0, 1, 1, 0 }, { 1, 0, 0, 1 } };
        private static readonly int[,] ExpectedSecond = new int[,] { { 0, 1, 0, 1 }, { 1, 0, 1, 0 } };
        private static readonly byte[] StateBit = new byte[] { 0, 1, 0, 1 };

        private static byte[] MakeScrambler()
        {
            var sequence = new byte[ScramblerPeriod];
            var register = 0x07;
            for (var i = 0; i < ScramblerPeriod; i++)
            {
                var output = (register >> 6) & 1;
                sequence[i] = (byte)output;
                var feedback = output ^ ((register >> 3) & 1);
                register = ((register << 1) & 0x7E) | feedback;
            }
            return sequence;
        }

        // dsd-neo dstar_deinterleave_soft_costs: out[k] = in[i], k advancing by 24 with two wrap rules.
        private static int[] MakeDeinterleave()
        {
            var table = new int[HeaderCodedBits];
            var k = 0;
            for (var i = 0; i < HeaderCodedBits; i++)
            {
                table[k] = i;
                k += 24;
                if (k >= 672)
                {
                    k -= 671;
                }
                else if (k >= 660)
                {
                    k -= 647;
                }
            }
            return table;
        }

        // Decodes the radio header. soft: HeaderCodedBits soft values in transmission order (+1 = bit 1, -1 = bit 0);
        // work: HeaderCodedBits floats; decisions: States x HeaderInfoBits bytes; header: HeaderBytes bytes out.
        // Returns true when the CRC matches.
        public static bool DecodeHeader(float[] soft, float[] work, byte[,] decisions, byte[] header)
        {
            for (var i = 0; i < HeaderCodedBits; i++)
            {
                var position = Deinterleave[i];
                var value = soft[position];
                if (Scrambler[position % ScramblerPeriod] != 0)
                {
                    value = -value;
                }
                work[i] = value;
            }

            // Branch cost: -soft for an expected 1, +soft for an expected 0 (lower = closer).
            var metric0 = 0.0f;
            var metric1 = 0.0f;
            var metric2 = 0.0f;
            var metric3 = 0.0f;
            for (var n = 0; n < HeaderInfoBits; n++)
            {
                var first = work[2 * n];
                var second = work[2 * n + 1];
                var next0 = Survivor(metric0, metric2, first, second, 0, decisions, n);
                var next1 = Survivor(metric0, metric2, first, second, 1, decisions, n);
                var next2 = Survivor(metric1, metric3, first, second, 2, decisions, n);
                var next3 = Survivor(metric1, metric3, first, second, 3, decisions, n);
                metric0 = next0;
                metric1 = next1;
                metric2 = next2;
                metric3 = next3;
            }

            var state = 0;
            var best = metric0;
            if (metric1 < best)
            {
                best = metric1;
                state = 1;
            }
            if (metric2 < best)
            {
                best = metric2;
                state = 2;
            }
            if (metric3 < best)
            {
                state = 3;
            }

            for (var i = 0; i < HeaderBytes; i++)
            {
                header[i] = 0;
            }
            for (var n = HeaderInfoBits - 1; n >= 0; n--)
            {
                if (n < 8 * HeaderBytes && StateBit[state] != 0)
                {
                    header[n >> 3] |= (byte)(1 << (n & 7));
                }
                state = PreviousState[decisions[state, n], state];
            }

            return HeaderCrcValid(header);
        }

        private static float Survivor(float metricA, float metricB, float first, float second, int state, byte[,] decisions, int n)
        {
            var costA = metricA + Cost(first, ExpectedFirst[0, state]) + Cost(second, ExpectedSecond[0, state]);
            var costB = metricB + Cost(first, ExpectedFirst[1, state]) + Cost(second, ExpectedSecond[1, state]);
            if (costA <= costB)
            {
                decisions[state, n] = 0;
                return costA;
            }
            decisions[state, n] = 1;
            return costB;
        }

        private static float Cost(float soft, int expected)
        {
            return expected != 0 ? -soft : soft;
        }

        // CRC-16/X.25 (poly 0x1021 reflected, init 0xFFFF, output inverted) over octets 0 .. 38, sent low octet first
        // in octets 39 and 40.
        public static bool HeaderCrcValid(byte[] header)
        {
            var crc = (ushort)0xFFFF;
            for (var i = 0; i < HeaderBytes - 2; i++)
            {
                crc ^= header[i];
                for (var b = 0; b < 8; b++)
                {
                    if ((crc & 1) != 0)
                    {
                        crc = (ushort)((crc >> 1) ^ 0x8408);
                    }
                    else
                    {
                        crc = (ushort)(crc >> 1);
                    }
                }
            }
            crc = (ushort)~crc;
            return header[HeaderBytes - 2] == (byte)(crc & 0xFF) && header[HeaderBytes - 1] == (byte)(crc >> 8);
        }
    }
}
