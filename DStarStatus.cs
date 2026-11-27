namespace SDRSharp.DStar
{
    // What the D-STAR decoder found, published to the UI through a ring of these (docs\04-streams-threads.md 4.7).
    // Text fields are ASCII bytes as received (the panel converts them).
    public sealed class DStarStatus
    {
        public const int CallsignBytes = 8;
        public const int SuffixBytes = 4;
        public const int MessageBytes = 20;
        public const int GpsBytes = 80;

        public long Created { get; set; }

        public bool Locked { get; set; }

        // Bits of the last sync patterns received in error, fraction 0 .. 1; -1 = no sync yet.
        public float SyncBitErrorRate { get; set; }

        // Bits corrected by the AMBE Golay codes per voice frame, mean over the last frames; -1 = no voice yet.
        public float VoiceCorrections { get; set; }

        public DStarActivity Activity { get; set; }

        // Environment.TickCount64 of the last frame, ms; 0 = never
        public long LastHeard { get; set; }

        // Where the callsigns of the current transmission come from.
        public DStarHeaderSource HeaderSource { get; set; }

        // Flag 1 of the header (data, repeater, interrupted, control signal, urgent, repeater control); -1 = no header
        public int Flags { get; set; }

        public byte[] MyCall { get; } = new byte[CallsignBytes];

        public byte[] MySuffix { get; } = new byte[SuffixBytes];

        public byte[] YourCall { get; } = new byte[CallsignBytes];

        public byte[] Rpt1 { get; } = new byte[CallsignBytes];

        public byte[] Rpt2 { get; } = new byte[CallsignBytes];

        // Last complete slow data text message; MessageValid = false: none received in this transmission
        public bool MessageValid { get; set; }

        public byte[] Message { get; } = new byte[MessageBytes];

        // Last complete line of slow data GPS / DPRS data; GpsLength = 0: none received in this transmission
        public int GpsLength { get; set; }

        public byte[] Gps { get; } = new byte[GpsBytes];
    }

    public enum DStarActivity
    {
        None,
        Voice,
        Data,
        End
    }

    public enum DStarHeaderSource
    {
        None,
        Radio,
        SlowData
    }
}
