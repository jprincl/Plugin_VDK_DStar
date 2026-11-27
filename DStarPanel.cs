using System;
using System.Windows.Forms;

namespace SDRSharp.DStar
{
    // Plugin window: the enable and the D-STAR read-outs in one panel (docked Top, vertical scroll from the host). Polls
    // the decoder's status ring (docs\04-streams-threads.md 4.7).
    public partial class DStarPanel : UserControl
    {
        private const int FlagData = 0x80; // header flag 1, JARL D-STAR specification
        private const int FlagRepeater = 0x40;
        private const int FlagInterrupted = 0x20;
        private const int FlagControl = 0x10;
        private const int FlagUrgent = 0x08;

        private readonly VoiceProcessor _processor;
        private readonly DStarDecoder _decoder;

        public DStarPanel(VoiceProcessor processor, DStarDecoder decoder)
        {
            _processor = processor;
            _decoder = decoder;

            InitializeComponent();

            this.AutoSize = true;
            this.Dock = DockStyle.Top;

            enableCheckBox.Checked = _processor.Enabled;
            enableCheckBox_ValueChanged(null, null);
        }

        public void StopRefresh()
        {
            refreshTimer.Enabled = false;
        }

        private void enableCheckBox_ValueChanged(object sender, EventArgs e)
        {
            _processor.Enabled = enableCheckBox.Checked;
            refreshTimer.Enabled = enableCheckBox.Checked;
        }

        private void refreshTimer_Tick(object sender, EventArgs e)
        {
            if (!_processor.Enabled)
            {
                var failure = _processor.Failure;
                statusLabel.Text = failure != null ? failure : "Disabled";
                return;
            }
            if (_processor.RateTooLow)
            {
                statusLabel.Text = "Rate too low: " + _processor.InputRate.ToString("0") + " S/s, needs " + _processor.MinSampleRate.ToString("0") + " S/s (widen the filter)";
                return;
            }

            var status = _decoder.LastStatus;
            if (status == null)
            {
                statusLabel.Text = "Searching, nothing received yet";
                return;
            }

            var created = status.Created;
            var locked = status.Locked;
            var syncErrorRate = status.SyncBitErrorRate;
            var voiceCorrections = status.VoiceCorrections;
            var activity = status.Activity;
            var lastHeard = status.LastHeard;
            var headerSource = status.HeaderSource;
            var flags = status.Flags;
            var myCall = AsciiText(status.MyCall, DStarStatus.CallsignBytes);
            var mySuffix = AsciiText(status.MySuffix, DStarStatus.SuffixBytes);
            var yourCall = AsciiText(status.YourCall, DStarStatus.CallsignBytes);
            var rpt1 = AsciiText(status.Rpt1, DStarStatus.CallsignBytes);
            var rpt2 = AsciiText(status.Rpt2, DStarStatus.CallsignBytes);
            var message = status.MessageValid ? AsciiText(status.Message, DStarStatus.MessageBytes) : null;
            var gps = AsciiText(status.Gps, Math.Min(status.GpsLength, DStarStatus.GpsBytes));

            var now = Environment.TickCount64;
            var gaps = _processor.GapCount;
            statusLabel.Text = (locked ? "Locked" : "Searching") + ", updated " + ((now - created) * 0.001).ToString("0.0") + " s ago" + (gaps > 0 ? ", input gaps " + gaps : "");
            syncErrorsLabel.Text = syncErrorRate >= 0.0f ? (syncErrorRate * 100.0f).ToString("0.0") + " %" : "-";
            voiceErrorsLabel.Text = voiceCorrections >= 0.0f ? voiceCorrections.ToString("0.00") + " bits / frame" : "-";
            activityLabel.Text = activity == DStarActivity.None || lastHeard == 0 ? "-" : ActivityText(activity) + " (" + ((now - lastHeard) * 0.001).ToString("0.0") + " s ago)";
            myCallLabel.Text = myCall.Length == 0 ? "-" : (mySuffix.Length == 0 ? myCall : myCall + " / " + mySuffix);
            yourCallLabel.Text = yourCall.Length == 0 ? "-" : yourCall;
            rpt1Label.Text = rpt1.Length == 0 ? "-" : rpt1;
            rpt2Label.Text = rpt2.Length == 0 ? "-" : rpt2;
            flagsLabel.Text = flags >= 0 ? FlagsText(flags) : "-";
            headerLabel.Text = HeaderSourceText(headerSource);
            messageLabel.Text = message == null || message.Length == 0 ? "-" : message;
            gpsLabel.Text = gps.Length == 0 ? "-" : gps;
        }

        // Printable ASCII of the first count bytes, trailing spaces removed.
        private static string AsciiText(byte[] bytes, int count)
        {
            var chars = new char[count];
            var length = 0;
            for (var i = 0; i < count; i++)
            {
                var b = bytes[i];
                chars[i] = b >= 0x20 && b <= 0x7E ? (char)b : ' ';
                if (chars[i] != ' ')
                {
                    length = i + 1;
                }
            }
            return new string(chars, 0, length);
        }

        private static string ActivityText(DStarActivity activity)
        {
            switch (activity)
            {
                case DStarActivity.Voice:
                    return "Voice";

                case DStarActivity.Data:
                    return "Data";

                case DStarActivity.End:
                    return "Call end";

                default:
                    return "-";
            }
        }

        private static string HeaderSourceText(DStarHeaderSource source)
        {
            switch (source)
            {
                case DStarHeaderSource.Radio:
                    return "Radio header";

                case DStarHeaderSource.SlowData:
                    return "Slow data copy";

                default:
                    return "-";
            }
        }

        // Flag 1 of the header: bits 7 .. 3 as named, bits 2 .. 0 the repeater control code.
        private static string FlagsText(int flags)
        {
            var text = "";
            if ((flags & FlagData) != 0)
            {
                text += "Data, ";
            }
            if ((flags & FlagRepeater) != 0)
            {
                text += "Repeater, ";
            }
            if ((flags & FlagInterrupted) != 0)
            {
                text += "Interrupted, ";
            }
            if ((flags & FlagControl) != 0)
            {
                text += "Control, ";
            }
            if ((flags & FlagUrgent) != 0)
            {
                text += "Urgent, ";
            }
            return text + "control code " + (flags & 7);
        }
    }
}
