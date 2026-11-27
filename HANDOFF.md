# SDRSharp.DStar — handoff

D-STAR digital voice decoder for SDR#, built on the VDK kit with the structure of the DMR plugin (`..\DMR\HANDOFF.md`).
One assembly, `SDRSharp.DStar.dll`, one plugin class. Built 2026-11-19; verified by the user in SDR# the same day
(OK2HF via repeater OK0DH B/G to XLX019BL: locked, sync BER 0.0 %, AMBE corrections 0.00 bits / frame, callsigns
from the slow data header copy, DPRS line decoded, audio clear). The RF-header path (Header = "Radio header") and
the text message were not shown in that test.

## What it does

- Menu entry `Audio : D-STAR Decoder` (`DStarPlugin`). Input hook `PreIF`, output hook `PreAF`.
- While a transmission is locked and confirmed, the decoded voice replaces the host audio; otherwise the host audio
  passes unchanged. The host mode is never switched (as in DMR).
- Panel (`DStarPanel`, read-outs stacked, docked Top): Status, Sync Bit Errors, AMBE Corrections; Activity, My Call
  (MY / suffix), Your Call, RPT1, RPT2, Flags, Header (radio header or slow data copy); slow data Message (20 chars)
  and GPS / DPRS (last text line). Setting: `plugin.dstar.enabled` only.

## Vocoder

`AmbeDecoder.cs` is the DMR project's mbelib port, switched to **AMBE 3600x2400** (the D-STAR vocoder): ECC and
synthesis unchanged; `DecodeParameters` = `mbe_decodeAmbe2400Parms` of mbelib master (github.com/szechyjs/mbelib,
cloned to `C:\SDR\VDK\ref\mbelib`); the 72-bit frame → `ambe_fr` map = dsd-neo `dstar_interleave_w/x`.
`AmbeTables.cs` = `ambe3600x2400_const.h` converted mechanically (the `AmbePlus*` tables; the C `AmbePlusLtable` is a
float table of whole numbers, held as `int[] L`), plus Ws / Golay from the DMR conversion.

## Signal path

```
PreIF VoiceProcessor -> ComplexCircularBuffer -> worker "Voice Decoder":
  GmskDemodulator: IQResampler 48 kS/s -> channel filter 6250 Hz -> FM discriminator (unit = 1200 Hz)
    -> low-pass 0.5 x 4800 Hz (Hamming, 8 symbols) -> SampleHistory (1024 symbols)
  DStarDecoder: sync search, header, frames, AMBE, slow data -> AudioTimeline -> RealResampler -> FIFO
PreAF DecodedAudioProcessor: replaces host audio while Locked
```

`VoiceProcessor`, `DecodedAudioProcessor`, `SampleHistory` are the DMR files; `AudioTimeline` is the DMR one reduced
to one stream; `IVoiceDecoder` has `Deviation` instead of `OuterDeviation`.

## Framing (dsd-neo src/protocol/dstar, JARL spec)

- GMSK 4800 bit/s. Bit 0 = the positive symbol in dsd-neo's orientation (`store_two_level_dibit`); the plugin
  measures the levels of 1 and 0 on every sync (`BitPattern`, `BitSlicer`), so either polarity works.
- Header sync `010101010111011001010000` (end of preamble + 15-bit frame sync), then 660 coded bits: descramble
  (x^7 + x^4 + 1, seed 0000111), deinterleave (dsd-neo rule), soft Viterbi K = 3 (7,5), 41 octets LSB first,
  CRC-16/X.25 over 39 octets (`DStarCodes`).
- Voice frames of 96 bits: 72 AMBE + 24 slow data. Frame 0 of each 21-frame superframe carries the voice sync
  `101010101011010001101000` in its slow data slot; the frame after the header is frame 0.
- Slow data: 3 octets per frame, LSB first, XOR 0x70 0x4F 0x93; frames 2n-1, 2n = a 6-octet block, mini header type
  0x3_ GPS (low nibble = byte count), 0x4_ message (low nibble = segment 0..3, 5 chars each), 0x5_ header copy
  (validated by its CRC over the last 41 octets received).
- Timing: re-found on every voice sync (+/- 2 samples) and tracked per frame from the bit transitions (Gardner).

## Lock and confirmation

- Acquisition needs a sync with <= 1 bit error of 24; tracking allows 3. Lock drops after 2 missed syncs (840 ms).
- A lone voice sync is not trusted (dsd-neo found noise matching it): the lock becomes `Locked` (audio replaced,
  voice decoded, message / GPS accepted) only after a radio header with a good CRC ending at most 22 frames before
  the sync, the next voice sync, or a slow data header copy with a good CRC. Late entry therefore loses up to one
  superframe (420 ms) of voice.
- A header flagged data (flag 1 bit 0x80) decodes no voice.

## Test recording

`IQ\dstar-fixture_851375000Hz.wav`: dsd-neo's test fixture `tests\fixtures\iq\dstar.iq` (cu8, 48 kS/s, 4 s)
converted to 16-bit stereo WAV. Its content (header present or not) is not known.
