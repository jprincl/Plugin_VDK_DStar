using SDRSharp.Common;
using SDRSharp.Radio;
using System.Windows.Forms;

namespace SDRSharp.DStar
{
    public class DStarPlugin : ISharpPlugin, ICanLazyLoadGui, ISupportStatus, IExtendedNameProvider
    {
        private ISharpControl _control;
        private DStarDecoder _decoder;
        private DecodedAudioProcessor _audio;
        private VoiceProcessor _processor;
        private DStarPanel _configGui;

        public UserControl Gui
        {
            get
            {
                LoadGui();
                return _configGui;
            }
        }

        public bool IsActive => _processor.Enabled;

        public string DisplayName => "D-STAR Decoder";

        public string Category => SharpConstants.CategoryNameAudio;

        public string MenuItemName => "D-STAR Decoder";

        public void Initialize(ISharpControl control)
        {
            _control = control;

            _decoder = new DStarDecoder();
            _audio = new DecodedAudioProcessor();
            _processor = new VoiceProcessor(_decoder, _audio);

            _control.RegisterStreamHook(_processor, ProcessorType.PreIF);
            _control.RegisterStreamHook(_audio, ProcessorType.PreAF);

            _processor.Enabled = Utils.GetBooleanSetting("plugin.dstar.enabled");
        }

        public void Close()
        {
            Utils.SaveSetting("plugin.dstar.enabled", _processor.Enabled);

            _processor.Enabled = false;
            if (_configGui != null)
            {
                _configGui.StopRefresh();
            }

            _processor.Dispose();
            _decoder.Dispose();
        }

        public void LoadGui()
        {
            if (_configGui == null)
            {
                _configGui = new DStarPanel(_processor, _decoder);
            }
        }
    }
}
