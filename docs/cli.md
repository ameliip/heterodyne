# Heterodyne CLI reference

`heterodyne` is the headless command-line receiver. Every feature lands here before the GUI.

> Work in progress: flags and output formats can still change.

## Contents

- [Build and install](#build-and-install)
- [Sources](#sources)
- [Common conventions](#common-conventions)
- [Typical workflow: sim → decode](#typical-workflow-sim--decode)
- Commands
  - Recordings: [sim](#sim) · [presets](#presets) · [info](#info) · [record](#record)
  - Analog: [demod](#demod) · [nr-compare](#nr-compare) · [check](#check)
  - Decoders: [rds](#rds) · [fsk](#fsk) · [pocsag](#pocsag) · [adsb](#adsb) · [aprs](#aprs) ·
    [acars](#acars) · [edacs](#edacs) · [flex](#flex) · [ism](#ism) · [dmr](#dmr) ·
    [tetra](#tetra)
  - Utilities: [devices](#devices) · [bench](#bench)

## Build and install

```bash
cargo build --release -p heterodyne-cli                         # with native RTL-SDR (libusb)
cargo build --release -p heterodyne-cli --no-default-features   # without libusb: rtl_tcp only
```

The binary is `target/release/heterodyne`. Tests run without libusb and without the GUI:

```bash
cargo test --no-default-features
```

## Sources

Commands that read signals take a `<SOURCE>` argument:

| Source | Syntax | Notes |
|---|---|---|
| SigMF recording | `out/pocsag`, `out/pocsag.sigmf-meta` or `.sigmf-data` | `cf32_le` or `cu8`. Tuning options are ignored. |
| IQ WAV | `capture.wav` | 16-bit stereo IQ WAV written by SDR# / SDR++. |
| rtl_tcp | `rtl_tcp`, `rtl_tcp://host`, `rtl_tcp://host:port` | Default `127.0.0.1:1234`, port `1234`. |
| RTL-SDR (USB) | `rtlsdr`, `rtlsdr:N` | Device index `N` from `devices`. Needs the default `rtlsdr` feature. |

Live sources (rtl_tcp, RTL-SDR) default to 2.4 MS/s and need a center frequency. Decoders compute
it as channel + 250 kHz unless `--freq` is given, so the channel stays away from the DC spike.
For recordings, the channel must fall inside the recorded band.

## Common conventions

- **Frequencies and widths** accept the suffixes `k`/`K`, `M`, `G`, or plain Hz:
  `145.425M`, `12.5k`, `433920000`. Lowercase `m` is not accepted.
- **Receiver options** shared by the decoders (live sources only):

  | Option | Type | Default | Meaning |
  |---|---|---|---|
  | `--freq <FREQ>` | frequency | channel + 250 kHz | Receiver center frequency |
  | `--rate <RATE>` | frequency | 2.4M | Receiver sample rate |
  | `--gain <GAIN>` | `auto` or dB | `auto` | Tuner gain |
  | `--ppm <PPM>` | integer, ppm | 0 | Crystal error correction (negative allowed) |
  | `--duration <S>` | seconds | 30 s live, whole file otherwise | Processing time |

- Errors go to stderr and the exit code is non-zero.

## Typical workflow: sim → decode

```bash
heterodyne presets                       # list built-in scenarios
heterodyne sim --preset pocsag           # writes out/pocsag.sigmf-{meta,data} + truth.json
heterodyne info out/pocsag               # inspect the recording
heterodyne pocsag out/pocsag --channel 465.96M   # decode one channel
heterodyne check out/pocsag              # compare all signals against the ground truth
```

All examples below use recordings generated with `heterodyne sim --preset <name>` (default
`--out out`). Signal labels and message texts come from the presets and are in Italian.

---

## sim

Generates a simulated IQ recording (SigMF) plus its ground truth (`<name>.truth.json`).

```
heterodyne sim [OPTIONS] (--preset <PRESET> | --scenario <FILE>)
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--preset <PRESET>` | name | — | Built-in scenario (see [presets](#presets)). Excludes `--scenario`. |
| `--scenario <FILE>` | path | — | Custom scenario in TOML |
| `-o, --out <OUT>` | folder | `out` | Destination folder |
| `--duration <S>` | seconds | from scenario | Override the duration |
| `--seed <SEED>` | integer | from scenario | Override the noise seed |
| `--datatype <T>` | `cf32_le` \| `cu8` | from scenario | Override the sample format |

```console
$ heterodyne sim --preset three-nfm
Scenario   three-nfm
Band       145.500000 MHz, 250 kS/s, 10.0 s, 2500000 samples (cf32_le)
Noise      -50.0 dBFS over the whole band, seed 1
Signals
  nfm-forte              nfm       145.425000 MHz  -20.0 dBFS  BW   7000 Hz    0.00-10.00  s  SNR  45.5 dB
  nfm-medio-due-toni     nfm       145.512500 MHz  -30.0 dBFS  BW   8800 Hz    0.00-10.00  s  SNR  34.5 dB
  nfm-debole-burst       nfm       145.587500 MHz  -40.0 dBFS  BW  10800 Hz    2.00-7.00   s  SNR  23.6 dB
Peak       0.149 (1.0 = full scale)
File
  out/three-nfm.sigmf-meta
  out/three-nfm.sigmf-data
  out/three-nfm.truth.json
```

```console
$ heterodyne sim --preset pocsag --duration 2 --seed 42 --datatype cu8 --out cu8
Scenario   pocsag
Band       466.000000 MHz, 250 kS/s, 2.0 s, 500000 samples (cu8)
Noise      -50.0 dBFS over the whole band, seed 42
...
```

## presets

Lists the built-in scenarios, or prints one as TOML to use as a base for `--scenario`.

```
heterodyne presets [NAME]
```

```console
$ heterodyne presets
three-nfm      Tre canali NFM a livelli diversi, uno a burst, su rumore bianco
mixed-analog   Portante, AM e NFM nella stessa banda
fsk-bursts     Tre burst FSK a 512, 1200 e 2400 baud con preambolo e parola di sincronismo
pocsag         POCSAG a 512, 1200 e 2400 baud: messaggi numerici, alfanumerici, toni
adsb           ADS-B e Mode S: nominativo, posizioni, velocità, quota, squawk, un bit da correggere
aprs           APRS a 1200 baud: posizione, messaggio, stato, meteo; una stazione forte e una debole
aprs-mice      APRS Mic-E: quattro posizioni in emisferi e fasce di longitudine diverse
aprs-objects   APRS: oggetti (vivi, cancellati, compressi, meteo), elementi e telemetria
acars          ACARS a 2400 bit/s su AM: downlink, uplink, squitter, ETB, un errore; ...
flex           FLEX a 1600/2, 3200/2, 3200/4 e 6400/4: alfanumerici, numerici, toni, capcode lunghi
edacs          EDACS a 9600 baud: messaggi del canale di controllo, invertito, con clock +40 ppm e debole
edacs_4800     EDACS a 4800 baud in banda stretta: messaggi del canale di controllo, normale e invertito
edacs-trunk    EDACS: canale di controllo con grant e quattro portanti di traffico NFM
ism            Nexus, Prologue, Rubicson e un telecomando EV1527 a 433,92 MHz, in OOK
dmr            DMR: ripetitore su due slot, terminale e modo diretto, con voce e dati
voice-filters  NFM con CTCSS 88,5 Hz, AM con rumore impulsivo, NFM debole
voice-nr       NFM e AM a sillabe (toni a intermittenza) su rumore, per la riduzione del rumore
```

```console
$ heterodyne presets pocsag > my-pocsag.toml
$ heterodyne presets pocsag
name = "pocsag"
description = "POCSAG a 512, 1200 e 2400 baud: messaggi numerici, alfanumerici, toni"
sample_rate = 250000.0
center_freq = 466000000.0
duration_s = 6.0
seed = 7
noise_dbfs = -50.0
datatype = "cf32_le"

[[signals]]
label = "pocsag-1200"
offset_hz = -40000.0
level_dbfs = -35.0
start_s = 0.3
...
```

## info

Shows the metadata of a SigMF recording.

```
heterodyne info <PATH>
```

`<PATH>`: `.sigmf-meta`, `.sigmf-data` or the base name.

```console
$ heterodyne info out/three-nfm
Format     cf32_le (SigMF 1.2.0)
Samples    2500000 (10.000 s at 250 kS/s)
Center     145.500000 MHz
Descr.     Tre canali NFM a livelli diversi, uno a burst, su rumore bianco
Origin     heterodyne-sim 0.1.0
Annotations
  nfm-forte              145.421500-145.428500 MHz  from sample 0 for 2500000
  nfm-medio-due-toni     145.508100-145.516900 MHz  from sample 0 for 2500000
  nfm-debole-burst       145.582100-145.592900 MHz  from sample 500000 for 1250000
```

## record

Records the wideband of a source to SigMF and prints level statistics. With a recording as
source it copies, trims or converts it.

```
heterodyne record [OPTIONS] --out <OUT> <SOURCE>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `-o, --out <OUT>` | base path | required | Recording to create, e.g. `out/fm` |
| `--freq <FREQ>` | frequency | — | Center frequency (required for a receiver) |
| `--rate <RATE>` | frequency | 2.4M (receiver) | Sample rate |
| `--gain <GAIN>` | `auto` or dB | `auto` | Tuner gain |
| `--ppm <PPM>` | integer | 0 | Crystal correction |
| `--duration <S>` | seconds | 10 s live, whole file otherwise | Length |
| `--datatype <T>` | `cu8` \| `cf32_le` | `cu8` | Output sample format |

```console
$ heterodyne record out/three-nfm --duration 0.5 --datatype cf32_le --out out/copy
Source     three-nfm   145.500000 MHz   250 kS/s
Samples    125000 (0.50 s of signal)
Level      mean -19.6 dBFS, peak 0.138, full scale 0.000%
File
  out/copy.sigmf-meta
  out/copy.sigmf-data
```

Live capture (not run here, needs hardware or an rtl_tcp server):
`heterodyne record rtl_tcp://127.0.0.1:1234 --freq 100.5M --rate 250k --gain 28 --duration 10 --out out/fm`.
Without `--freq` it fails with `a center frequency must be given for a receiver (--freq)`.

## demod

Demodulates one or more channels of a SigMF recording at once; one 48 kHz WAV per channel,
named `<recording>_<Hz>_<mode>.wav`.

```
heterodyne demod [OPTIONS] --vfo <FREQ:MODE[:BW]> <PATH>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--vfo <FREQ:MODE[:BW]>` | repeatable | required | Channel; modes `nfm`, `wfm`, `am`, `usb`, `lsb`, `cw`. Width in Hz (suffixes allowed). |
| `-o, --out <OUT>` | folder | `out` | WAV destination |
| `--squelch <DBFS>` | dBFS | open | Squelch threshold |
| `--deviation <HZ>` | Hz | 5000 | NFM deviation mapped to audio full scale |
| `--stereo` | flag | off | Stereo decoding for `wfm` (two-channel WAV) |
| `--hpf <HZ\|off>` | Hz | 300 nfm, 100 am | Voice high-pass, Butterworth 8th order |
| `--lpf <HZ\|off>` | Hz | 3000 nfm; am: half the width, max 4500 | Voice low-pass, Butterworth 6th order |
| `--deemph <US\|off>` | µs | 750 nfm | De-emphasis, unity gain at 1 kHz |
| `--nb <DB\|off>` | dB | off | Noise blanker on the channel IQ: threshold above the mean power |
| `--nb-width <US>` | µs | 50 | Samples blanked before and after each impulse |
| `--auto-notch` | flag | off | Automatic notch of stable narrow carriers in the NFM channel |
| `--no-voice-filter` | flag | off | Plain demodulator output: no voice processing at all |
| `--nr <off\|spectral\|rnnoise>` | method | off | Noise reduction of the voice (never in `wfm`) |
| `--nr-level <DB>` | dB, 3-40 | 15 | Largest attenuation of the noise reduction |

**Voice processing.** In `nfm`, `am`, `usb`, `lsb` and `cw` the audio goes through a voice chain
that never touches what the decoders read (multiplex, discriminator, wideband IQ):

- band-pass (`--hpf`, `--lpf`; off in `usb`, `lsb`, `cw`, where the channel filter is enough).
  The high-pass removes the CTCSS tones; the highest ones, above 200 Hz, only by 12-25 dB;
- NFM de-emphasis (`--deemph`);
- noise blanker (`--nb`, off by default): samples more than the threshold above the mean power
  (20 ms) are replaced, with `--nb-width` before and after, by the last good sample. It works
  before the channel filter, where impulses are still short;
- AGC on the mean power (tone peaks at -3 dBFS, at most +6 dB in `nfm`, +12 dB in `am`) and a
  soft limiter: the WAV is never clipped;
- squelch tail: the audio is delayed by 50 ms, so the noise burst heard while the squelch is
  deciding to close is dropped; opening and closing fade in 5 ms, without clicks.

`wfm` never has voice processing. `--no-voice-filter` gives the plain demodulator output, as
before the voice chain existed (and can clip).

**Auto notch** (`--auto-notch`, NFM only) works on the channel IQ before the discriminator, so
an in-channel carrier does not produce a beat or a tone in the audio. A 2048-sample FFT looks
for stable narrow lines at least 10 dB above the passband median inside the channel; a line is
notched only after three consecutive frames, up to eight lines per channel, each with a 150 Hz
half-width complex adaptive canceller. Modulation and speech are not tracked. The option is
rejected for modes other than `nfm`.

**Noise reduction** (`--nr`, off by default) works on the 48 kHz audio after the voice chain,
and also with `--no-voice-filter`:

- `spectral`: spectral subtraction with 32 ms windows at 50% overlap; the noise spectrum comes
  from minimum statistics (Martin) over about 1.5 s, the gain is a Wiener gain with the
  decision-directed a-priori SNR, never below `--nr-level` dB of attenuation (against the musical noise);
- `rnnoise`: the RNNoise neural network (`nnnoiseless`, pure Rust), 10 ms frames, crossfaded
  with the original at the level, so it never attenuates more than `--nr-level` either.

The noise estimate follows minima: a sound that never pauses (a steady tone, a carrier beat) is
taken for noise and attenuated too; speech pauses often enough. A sudden rise of the noise is
followed in about 1.5 s. While the squelch is closed the estimate is kept, not reset. RNNoise is
trained on speech: it distorts pure tones, so judge it by ear on real voice. The WAV keeps the
timing of the other channels (the delay of 16 ms or 10 ms is removed), and the soft limiter of
the voice chain is applied again after it, so the WAV is not clipped. Line
`noise reduction:` gives the method, the level and the mean level change of the audio.

```console
$ heterodyne demod out/three-nfm --vfo 145.425M:nfm --vfo 145.5125M:nfm:12.5k --deviation 2500
  145.425000 MHz  nfm  BW  12500 Hz  final level  -20.0 dBFS  out/three-nfm_145425000_nfm.wav
  voice: high-pass 300 Hz, low-pass 3000 Hz, de-emphasis 750 us, AGC max +6 dB, limiter, squelch tail
  145.512500 MHz  nfm  BW  12500 Hz  final level  -30.0 dBFS  out/three-nfm_145512500_nfm.wav
  voice: high-pass 300 Hz, low-pass 3000 Hz, de-emphasis 750 us, AGC max +6 dB, limiter, squelch tail
2 channels, 10.0 s of signal in 0.26 s (38x real time)
```

```console
$ heterodyne demod out/mixed-analog --vfo 120.975M:am --squelch -60 --no-voice-filter
  120.975000 MHz  am   BW  10000 Hz  final level  -21.3 dBFS  out/mixed-analog_120975000_am.wav
  voice: off
  WARNING 1910 audio samples clipped
1 channels, 5.0 s of signal in 0.03 s (147x real time)
```

```console
$ heterodyne demod out/voice-filters --vfo 145.025M:am --nb 10
  145.025000 MHz  am   BW  10000 Hz  final level  -39.5 dBFS  out/voice-filters_145025000_am.wav
  voice: high-pass 100 Hz, low-pass 4500 Hz, noise blanker 10 dB 50 us, AGC max +12 dB, limiter, squelch tail
  noise blanker: 1.37% of the samples blanked
1 channels, 10.0 s of signal in 0.08 s (122x real time)
```

```console
$ heterodyne demod out/voice-nr --vfo 144.95M:nfm --deviation 2500 --nr spectral
  144.950000 MHz  nfm  BW  12500 Hz  final level  -50.0 dBFS  out/voice-nr_144950000_nfm.wav
  voice: high-pass 300 Hz, low-pass 3000 Hz, de-emphasis 750 us, AGC max +6 dB, limiter, squelch tail
  noise reduction: spectral, max 15 dB, mean level change -0.3 dB
1 channels, 10.0 s of signal in 0.17 s (60x real time)
```

The `voice-filters` preset is meant for these filters: `check` reports its AM (impulses) and
weak NFM below the 20 dB threshold, because it measures the plain demodulator output. The
`voice-nr` preset is meant for the noise reduction: its tones pause like syllables.

## nr-compare

Writes the same channels three times, without noise reduction (`off`), with `spectral` and with
`rnnoise`, for an A/B listening test: one 48 kHz WAV each, named
`<recording>_<channel>_<method>.wav`, all aligned in time. The voice chain of the mode is on, as
in `demod`. On a simulated recording, without `--vfo`, it takes the analog signals of the
scenario and also measures them.

```
heterodyne nr-compare [OPTIONS] <PATH>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--vfo <FREQ:MODE[:BW]>` | repeatable | analog signals of a `sim` recording | Channel; required on a real recording |
| `-o, --out <OUT>` | folder | `out` | WAV destination |
| `--squelch <DBFS>` | dBFS | open | Squelch threshold |
| `--deviation <HZ>` | Hz | 5000 | NFM deviation mapped to audio full scale (with `--vfo`) |
| `--nr-level <DB>` | dB, 3-40 | 15 | Largest attenuation of the noise reduction |
| `--settle <S>` | seconds | 2 | Start of each signal skipped by the measurement |

Columns of a simulated recording: `SINAD` and `tones` while the tones are on; `noise` in the
pauses of keyed tones (`keying_s` in the scenario), otherwise everything that is not the tones;
`tones` and `noise` relative to `off`; `level` is the mean level change of the whole audio. On a
real recording only `level` is shown. Steady tones never pause, so there the noise estimate takes
them for noise: with `three-nfm` `spectral` lowers tones and noise by the same 15 dB.

```console
$ heterodyne nr-compare out/voice-nr
signal                 method        SINAD     tones     noise     level
nfm-sillabe            off         22.4 dB         -         -         -
                       spectral    30.9 dB   -0.0 dB  -14.9 dB   -0.3 dB
                       rnnoise      9.5 dB   -3.2 dB  -14.2 dB   -2.5 dB
  out/voice-nr_nfm-sillabe_off.wav
  out/voice-nr_nfm-sillabe_spectral.wav
  out/voice-nr_nfm-sillabe_rnnoise.wav
nfm-sillabe-debole     off         20.4 dB         -         -         -
                       spectral    28.6 dB   -0.1 dB  -14.8 dB   -0.4 dB
                       rnnoise     21.1 dB   -1.0 dB  -14.4 dB   -1.1 dB
...
am-sillabe             off          9.8 dB         -         -         -
                       spectral    20.6 dB   -0.3 dB  -14.6 dB   -1.3 dB
                       rnnoise      9.0 dB   -4.4 dB  -13.1 dB   -4.5 dB
...
```

No preset contains WFM, so `wfm` and `--stereo` are not shown here.

## check

Checks every signal of a `sim` recording against its ground truth: SINAD for analog signals,
bit errors and decoded messages for digital ones. Exits non-zero when a check fails.

```
heterodyne check [OPTIONS] <PATH>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--min-sinad <DB>` | dB | 20 | Minimum SINAD for analog signals |
| `--max-ber <F>` | fraction | 0.001 | Maximum bit error rate for digital signals |
| `--wav <DIR>` | folder | — | Also save the demodulated audio (`<label>.wav`) |

Keyed tones (`keying_s = [on, off]` in an `am` or `nfm` signal of the scenario, like the
`voice-nr` preset) are measured only while they are on, 40 ms from each edge.

```console
$ heterodyne check out/three-nfm
signal                 mode       SNR in     SINAD  result
nfm-forte              nfm       45.5 dB   47.8 dB  ok
nfm-medio-due-toni     nfm       34.5 dB   34.8 dB  ok
nfm-debole-burst       nfm       23.6 dB   34.5 dB  ok
```

```console
$ heterodyne check out/pocsag
signal                 mode       SNR in  bit errors             result
pocsag-1200            pocsag    28.9 dB  0 of 3776              ok
pocsag-512-debole      pocsag    11.2 dB  0 of 2144              ok
pocsag-2400            pocsag    23.4 dB  1 of 2144              ok
signal                 mode    POCSAG messages
pocsag-1200            pocsag  4 of 4 correct  ok
pocsag-512-debole      pocsag  2 of 2 correct  ok
pocsag-2400            pocsag  3 of 3 correct  ok
```

---

## rds

Decodes the RDS of an FM broadcast station: PI, PS name and radiotext.

```
heterodyne rds [OPTIONS] --station <STATION> <SOURCE>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--station <FREQ>` | frequency | required | Station frequency, e.g. `88.9M` |
| `--freq` | frequency | station + 250 kHz | Receiver center |

Plus `--rate`, `--gain`, `--ppm`, `--duration` ([common](#common-conventions)).

Example (live, not run: no simulator preset generates WFM/RDS):
`heterodyne rds rtl_tcp --station 88.9M`.

## fsk

Receives a two-level FSK channel: detects bursts, measures offset, deviation and baud rate,
and searches a sync word (also with inverted polarity).

```
heterodyne fsk [OPTIONS] --channel <CHANNEL> --baud <BAUD> <SOURCE>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--channel <FREQ>` | frequency | required | Channel frequency |
| `--baud <BAUD>` | symbols/s | required | Symbol rate |
| `--bw <BW>` | frequency | 12.5k | Channel filter width |
| `--sync <HEX>` | hex | — | Sync word, 4 bits per digit |
| `--sync-errors <N>` | integer | 0 | Tolerated wrong bits in the sync word |
| `--dump <N>` | bits | 64 | Bits shown after each sync word |
| `--bits <FILE>` | path | — | Save each burst's bits, one line per burst |

Plus the [receiver options](#common-conventions).

```console
$ heterodyne fsk out/fsk-bursts --channel 465.95M --baud 1200 --sync 7CD215D8 --bits bits.txt
Source     fsk-bursts   center 466.0000 MHz   250 kS/s
Channel    465.9500 MHz   width 12.5 kHz   1200 baud   16.0 samples per symbol
   0.480 s  burst
   1.007 s  sync 7CD215D8, 0 errors; following 4283FEFC63F0CD0E
   1.911 s  end after 1.431 s: 1717 bits, offset -13 Hz, deviation 4299 Hz, 1199.73 baud
Duration   4.00 s of signal, 4699 symbols
Bursts     1 (1717 bits)
Sync       1 found
```

## pocsag

Decodes POCSAG pager messages on one channel, at one or more rates in parallel.

```
heterodyne pocsag [OPTIONS] --channel <CHANNEL> <SOURCE>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--channel <FREQ>` | frequency | required | Channel frequency |
| `--baud <LIST>` | comma list | 512,1200,2400 | Rates to receive |
| `--bw <BW>` | frequency | 12.5k | Channel filter width |
| `--mode <M>` | `auto` \| `numeric` \| `alpha` | `auto` | Text decoding (auto = from function bits) |

Plus the [receiver options](#common-conventions).

```console
$ heterodyne pocsag out/pocsag --channel 465.96M
Source     pocsag   center 466.0000 MHz   250 kS/s
Channel    465.9600 MHz   width 12.5 kHz   512, 1200, 2400 baud
   1.554 s  1200  RIC 1234567  F3  ALPHA  Prova Heterodyne: POCSAG 1200
   1.848 s  1200  RIC     200  F0  NUM   0612-345 678
   2.140 s  1200  RIC 2097151  F1  TONE
   3.530 s  1200  RIC 1000003  F3  ALPHA  Messaggio lungo che attraversa piu' batch: ...
Duration   6.00 s of signal
 512 baud  batches 0, words 0 (corrected 0, unreadable 0), messages 0
1200 baud  batches 6, words 96 (corrected 0, unreadable 0), messages 4
2400 baud  batches 0, words 0 (corrected 0, unreadable 0), messages 0
```

```console
$ heterodyne pocsag out/pocsag --channel 466.03M --baud 512 --mode numeric
...
   2.201 s   512  RIC      77  F0  NUM   112
```

## adsb

Decodes ADS-B / Mode S at 1090 MHz and prints an aircraft table.

```
heterodyne adsb [OPTIONS] <SOURCE>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--freq <FREQ>` | frequency | 1090M | Receiver center |
| `--rate <RATE>` | frequency | 2.4M | Sample rate, at least 2M |
| `--quiet` | flag | off | Only the final aircraft table |
| `--hex` | flag | off | Add each message's bytes in hex |

Plus `--gain`, `--ppm`, `--duration`.

```console
$ heterodyne adsb out/adsb
Source     adsb   center 1090.0000 MHz   2400 kS/s
  0.010000 s  DF11  300ABC   -17.7 dBFS 28.3 dB  ALL-CALL  CA 5
  0.015000 s  DF17  4CA2D1   -34.7 dBFS 10.9 dB  IDENT  RYR56XK  [bit 55 corrected]
  0.030000 s  DF17  300ABC   -17.6 dBFS 28.4 dB  IDENT  AZA1234
  ...
  0.070000 s  DF17  300ABC   -17.7 dBFS 28.5 dB  POS  35000 ft  CPR odd  -> 12.10070, 12.20128
  0.075000 s  DF17  4CA2D1   -35.2 dBFS 10.2 dB  VEL  280 kt  track 310.1°  +1536 ft/min
  0.095000 s  DF5   4CA2D1   -36.7 dBFS  8.6 dB  SQUAWK  7000  [address in parity]  [weak bit 37 flipped]
  ...
Duration   0.40 s of signal
ICAO    name      squawk       alt     spd     trk    vrate  position                msg
300ABC  AZA1234     1234  34950 ft  450 kt    135°    -1024  12.1026, 12.2043          8
4CA2D1  RYR56XK     7000  12025 ft  280 kt    310°    +1536  12.5019, 12.6024          5
Messages   13 (DF4 1, DF5 2, DF11 1, DF17 9), corrected 3, weak bits flipped 1; preambles 18, candidates 23
```

## aprs

Decodes APRS (AX.25 over 1200 baud AFSK on NFM): positions, messages, status, weather, Mic-E,
objects.

```
heterodyne aprs [OPTIONS] --channel <CHANNEL> <SOURCE>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--channel <FREQ>` | frequency | required | Channel, e.g. `144.8M` |
| `--bw <BW>` | frequency | 16k | Channel filter width |

Plus the [receiver options](#common-conventions).

```console
$ heterodyne aprs out/aprs --channel 144.8M
Source     aprs   center 144.8500 MHz   250 kS/s
Channel    144.8000 MHz   width 16.0 kHz   AFSK 1200 baud
   0.968 s  IW1ABC-9>APRS,WIDE1-1*,WIDE2-1  POS  12.80400, 12.33200  />  Prova Heterodyne APRS
   2.292 s  IW1ABC-9>APRS,WIDE2-2  MSG  to IW1XYZ-5: Ciao da Heterodyne  #42
   2.661 s  IW1ABC-9>APRS  STATUS  Stazione di prova in ascolto
   3.329 s  IW1WX>APRS,WIDE1-1*  WX  49.05833, -72.02917  wind 220° 6 km/h  gust 8 km/h  25.0 °C  ...
   ...
Duration   9.00 s of signal
Packets    6   (bad FCS 0, aborts 24, invalid addresses 0)
```

```console
$ heterodyne aprs out/aprs-mice --channel 144.8M
...
   0.827 s  IW1ABC-9>Q2RP74,WIDE1-1*,WIDE2-1  MIC-E  12.34567, 12.34567  />  215°  32 kt  [In Service]  Prova Mic-E
   1.108 s  IW1ABC-9>513PPP,WIDE1-1*  MIC-E  51.50000, -0.12750  /k  0 kt  [EMERGENCY]
```

## acars

Decodes ACARS (2400 bit/s MSK over AM) on several channels at once; multi-block (ETB) messages
are reassembled.

```
heterodyne acars [OPTIONS] <SOURCE>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--channel <LIST>` | comma list | 131.525M,131.725M,131.825M | Channel frequencies |
| `--bw <BW>` | frequency | 12.5k | Channel filter width |
| `--freq <FREQ>` | frequency | middle of channels + 250 kHz | Receiver center |
| `--no-reassembly` | flag | off | Print each ETB block separately |

Plus `--rate`, `--gain`, `--ppm`, `--duration`. All channels must fit in the band: on the
250 kS/s `acars` preset the default list fails (`131.825M` is outside), so pass `--channel`.

```console
$ heterodyne acars out/acars --channel 131.525M,131.725M
Source     acars   center 131.6250 MHz   250 kS/s
Channels   131.525, 131.725 MHz   width 12.5 kHz   AM, MSK 2400 bit/s
   0.448 s  131.525 MHz   -40.0 dBFS  I-AAAA   AZ0123  A>T  M2  H1  1  ack !  M01A  #DFB/PROVA HETERODYNE ACARS
   0.522 s  131.725 MHz   -51.8 dBFS  EI-XYZ   -       A>T  M2  _d  5  ack !
   0.915 s  131.525 MHz   -40.0 dBFS  I-AAAA   -       T>A  M2  SA  A  ack 1  0EV1234567V
   ...
   1.908 s  131.525 MHz   -40.0 dBFS  I-AAAA   AZ0123  A>T  M2  80  3  ack !  M02A  3N01 POSRPT\n/POS N12123E012345  [ETB]
            -> POS  12.1230 N  12.3450 E
Duration   3.00 s of signal
131.525 MHz  messages 5   (syncs 5, corrected 1, bad BCS 0, dropped 0)
131.725 MHz  messages 2   (syncs 2, corrected 0, bad BCS 0, dropped 0)
```

## edacs

Decodes an EDACS control channel (9600 or 4800 baud). With `--follow` and an LCN table it
tracks the calls and demodulates analog NFM and ProVoice traffic.

```
heterodyne edacs [OPTIONS] --channel <CHANNEL> <SOURCE>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--channel <FREQ>` | frequency | required | Control channel |
| `--baud <BAUD>` | `9600` \| `4800` | 9600 | Symbol rate |
| `--bw <BW>` | frequency | 12.5k at 9600, 7.5k at 4800 | Channel filter width |
| `--polarity <P>` | `auto` \| `normal` \| `inverted` | `auto` | Accepted polarity |
| `--raw` | flag | off | Also print the raw CCW words |
| `--lcn-map <TABLE>` | `LCN=FREQ,...` | — | Site LCN table, required by `--follow` |
| `--follow` | flag | off | Follow calls and demodulate voice |
| `--wav <DIR>` | folder | — | Save decoded ProVoice (8 kHz WAV, `edacs_lcn<LCN>_<n>.wav`, n = followed-call counter) |

Plus the [receiver options](#common-conventions). Give the LCN frequencies with a unit
(`866.025M`): plain numbers are read as Hz.

```console
$ heterodyne edacs out/edacs --channel 865.96M
Source     edacs   centre 866.0000 MHz   250 kS/s
Channel    865.9600 MHz   width 12.5 kHz   EDACS 9600 baud
   0.357 s  A=2B10102 B=3241234 C=0850064
   ...
   0.357 s  MSG  system id  system 258  site 3  control LCN 1
   0.387 s  MSG  group voice grant  LCN 5  TG 100  caller 200
   0.417 s  MSG  ProVoice grant  LCN 6  TG 101  caller 201  encrypted
   ...
Duration   2.00 s of signal
Frames     7 (inverted 0), words 21 (good 21, corrected 0, unreadable 0)
Messages   14 (one-word 7, two-word 7, unknown 0, incomplete 0)
```

```console
$ heterodyne edacs out/edacs_4800 --channel 865.97M --baud 4800
Source     edacs_4800   centre 866.0000 MHz   100 kS/s
Channel    865.9700 MHz   width 7.5 kHz   EDACS 4800 baud
...
Frames     7 (inverted 0), words 21 (good 20, corrected 1, unreadable 0)
```

```console
$ heterodyne edacs out/edacs-trunk --channel 865.925M --freq 866M \
    --lcn-map 1=866.025M,2=866.0375M,3=866.05M,4=866.0625M --follow --wav wav
Source     edacs-trunk   centre 866.0000 MHz   250 kS/s
Channel    865.9250 MHz   width 12.5 kHz   EDACS 9600 baud
Table      1=866.0250, 2=866.0375, 3=866.0500, 4=866.0625
   ...
   0.262 s  FOLLOW  LCN 1  866.0250 MHz  TG 100  NFM
   0.262 s  FOLLOW  LCN 2  866.0375 MHz  TG 200  NFM
   ...
   0.524 s  FOLLOW  LCN 3  866.0500 MHz  TG 300  PROVOICE
   0.524 s  FOLLOW  LCN 4  866.0625 MHz  TG 400  NFM
Audio      LCN 1  TG 100  866.0250 MHz  RMS 0.393
Audio      LCN 2  TG 200  866.0375 MHz  RMS 0.380
Audio      LCN 3  TG 300  866.0500 MHz  ProVoice  36 frames (0 bad)  RMS 0.507
Audio      LCN 4  TG 400  866.0625 MHz  RMS 0.354
Tracking   4 followed, 4 released, 0 unmapped, 0 without audio
...
```

## flex

Decodes FLEX pager messages (1600/2, 3200/2, 3200/4, 6400/4), detected automatically.

```
heterodyne flex [OPTIONS] --channel <CHANNEL> <SOURCE>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--channel <FREQ>` | frequency | required | Channel frequency |
| `--bw <BW>` | frequency | 20k | Channel filter width |

Plus the [receiver options](#common-conventions).

```console
$ heterodyne flex out/flex --channel 169.65M
Source     flex   center 169.6000 MHz   250 kS/s
Channel    169.6500 MHz   width 20.0 kHz   FLEX 1600/2, 3200/2, 3200/4, 6400/4
   2.176 s  1600/2  03.010A  CAP    1234567  ALFK  Prova Heterodyne: FLEX 1600
   2.176 s  1600/2  03.010A  CAP        200  NUM   0612-345 678
   2.176 s  1600/2  03.010A  CAP         77  TONE
   2.176 s  1600/2  03.010A  CAP       4242  SHORT  911
   2.176 s  1600/2  03.010A  CAP  123456789  ALFK  Capcode lungo  [long capcode]
Duration   4.50 s of signal
Frames     1 (FIW unreadable 0), words 88 (corrected 0, unreadable 0), pages 5 (discarded 0)
```

## ism

Decodes OOK sensors in a wide channel: Nexus, Prologue and Rubicson weather stations,
PT2262/EV1527 remotes.

```
heterodyne ism [OPTIONS] <SOURCE>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--channel <FREQ>` | frequency | 433.92M | Channel center |
| `--bw <BW>` | frequency | 300k | Channel width; channel at the center and width = sample rate uses the whole band |
| `--rate <RATE>` | frequency | 2.4M | Receiver sample rate |
| `--pulses` | flag | off | Also print unread bursts with pulse/gap timings |

Plus `--freq`, `--gain`, `--ppm`, `--duration`.

```console
$ heterodyne ism out/ism
Source     ism   center 433.9200 MHz   250 kS/s
Channel    433.9200 MHz   width 250.0 kHz   OOK: Nexus, Prologue, Rubicson, PT2262/EV1527 remotes
   0.100 s  Nexus-TH              id 23  channel 1  battery ok  21.3 °C  45 %  [-30.0 dBFS, SNR 20 dB, +40.0 kHz]
   1.200 s  Prologue-TH           type 9  id 213  channel 2  battery low  -5.4 °C  button  [-32.0 dBFS, SNR 18 dB, -30.0 kHz]
   2.350 s  Rubicson-Temperature  id 75  channel 3  battery ok  26.8 °C  CRC  [-37.8 dBFS, SNR 12 dB, +75.0 kHz]
   3.400 s  Generic-Remote        id 4660  command 90  tri 0Z0X01Z0ZZXX  [-30.0 dBFS, SNR 20 dB, -60.0 kHz, 8 times]
   4.067 s  Generic-Remote        id 4660  command 165  tri 0Z0X01Z0XXZZ  [-30.0 dBFS, SNR 20 dB, -60.0 kHz, 8 times]
Duration   4.80 s of signal
Transmissions 5 (read 5, unread 0), readings 5
```

```console
$ heterodyne ism out/ism --pulses --duration 1.5
...
   1.200 s  unread                82 pulses in 0.297 s: pulses 548 ×82 µs; gaps 3726 ×44, 1844 ×34, 8432 ×3 µs  [...]
```

## dmr

Reads DMR Tier I/II from IQ or from FM discriminator audio: bursts, slot types, CACH/Short LC,
voice headers and terminators, CSBK (standard, Tier III, Connect Plus, Capacity Plus), embedded
LC, data headers and data blocks (PI header, formats, USBD, MBC and rate 1/2, 3/4, 1). Clear
application payloads are decoded too: text/SMS (ISO-8, ISO-7, UTF-16BE, defined short data),
GPS/NMEA, LRRP and telemetry (`DATA`, `SMS`, `GPS`, `LRRP`, `TELEM`, `MBC`). Proprietary data
headers show `SAP`, `MFID` and the raw payload in hex. Voice is synthesized with the built-in
pure-Rust AMBE+2 3600x2450 vocoder and can be saved per call as 8 kHz WAV.

```
heterodyne dmr [OPTIONS] <SOURCE>
```

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--channel <FREQ>` | frequency | center of the recording | Channel frequency |
| `--bw <BW>` | frequency | 12.5k | Channel filter width |
| `--audio` | flag | off | `<SOURCE>` is a 16-bit discriminator WAV (≥ 8 kHz) |
| `--polarity <P>` | `auto` \| `normal` \| `inverted` | `auto` | Symbol polarity (auto from slot types) |
| `--sync` | flag | off | Print every burst |
| `--wav <DIR>` | folder | - | Write each call's decoded AMBE+2 voice to an 8 kHz WAV (`call_<n>.wav`) |
| `--table <TABLE>` | text | - | Explicit channel table `CHANNEL=FREQUENCY_MHZ`, comma separated (`1=430.1000,2=430.1125`) |
| `--learn` | flag | off | Learn missing channel frequencies from control-channel grants and wideband traffic |

Plus the [receiver options](#common-conventions). Exits non-zero when no DMR sync is found.
`--learn` needs an IQ source and cannot be combined with `--audio`.

With `--wav`, every decoded call is written as `call_<n>.wav` at 8 kHz (the native DMR voice
rate); encrypted calls and calls without decoded frames produce no file. With `--table` and/or
`--learn`, the DMR trunk tracker follows voice/data grants and prints `Table`,
`Learned CH <channel>  <MHz>` and `Traffic    <MHz>` lines; one traffic receiver is opened for
each active voice frequency and shared by simultaneous calls separated by timeslot, and `--wav`
also saves the traffic calls it decodes. `--learn` scans the wideband around the control channel
for candidate traffic carriers; explicit entries in `--table` are never overwritten by learning.

```console
$ heterodyne dmr out/dmr --channel 430.3875M
Source     dmr   centre 430.5000 MHz   300.0 kS/s
Channel    430.3875 MHz   width 12.5 kHz   DMR 4FSK 4800 baud
   0.1197 s  BS   TS1  CSBK  CC  1  Pre_CSBK CSBK group  2 blocks  to 100 from 22
   0.1497 s  BS   TS2  CSBK  CC  1  UU_V_Req  to 2017 from 3002
   0.2097 s  BS         SLC   SLC C_SYS_Parms: Small  network 3 site 5  flag 1
   0.2697 s  BS   TS2  CSBK  CC  1  Con+ voice channel grant group  to 100 from 22  LCN 1 TS 1
   0.1797 s  BS   TS1  CALL  CC  1  group 100 from 22 [LC header]  12 voice bursts  0.78 s  header + terminator  end: terminator
Duration   1.60 s of signal
Polarity   normal (chosen from the slot types)
Level 2    calls 1, CSBK 3, Short LC 1; voice without sync: 10 read from EMB, 0 empty slots; LC and CSBK read 5 (bad 0); embedded LCs 2
Burst      30: data 18 (bad slot type 0, 0 bits corrected), voice 2; out-of-level symbols in the syncs 0; recovered by re-reading 0
Stations   BS 30
CC  1      IDLE 13, CSBK 3, TLC 1, VLC 1
```

```console
$ heterodyne dmr out/dmr --channel 430.625M --sync
...
   0.2684 s  MS        data  sync 0  dev 1609 Hz  off   +14 Hz  CC 13  VLC   private to 2017 from 3002
   0.3885 s  MS        voice  sync 0  dev 1756 Hz  off    -8 Hz  A
   0.4485 s  MS        voice  no sync  dev 1756 Hz  off    -8 Hz  B  EMB CC 13 LCSS 1
   ...
   0.6284 s  MS        voice  no sync  dev 1756 Hz  off    -8 Hz  E  EMB CC 13 LCSS 2  embedded LC: private to 2017 from 3002
   ...
```

Data and proprietary examples (fields are illustrative):

```console
$ heterodyne dmr out/dmr --channel 430.3875M
   1.2500 s  BS   TS1  DATA  CC  1  Udt  to 100 from 22  SAP 0  2 blocks  10 bytes  text "HELLO"
   1.3100 s  BS   TS1  DATA  CC  1  proprietary  SAP 4  MFID 0x68  6 bytes  51 02 00 00 4B 60
   1.3700 s  BS   TS1  SMS   CC  1  to 100 from 22  ISO-8  "HELLO"
```

Trunking example:

```console
$ heterodyne dmr out/trunk --channel 450.425M --table "2=450.5000" --learn --wav calls
Table      2=450.5000
Learned    CH 1  450.5750 MHz
Traffic    450.5750 MHz
Audio      1 calls in calls
```

## tetra

Reads a continuous TETRA downlink: π/4-DQPSK at 18 kbaud, sync and normal bursts, lower MAC
(BSCH, AACH, BNCH/SYSINFO, SCH/HD, SCH/F), upper MAC with LLC and layer 3, calls and traffic,
ACELP voice. Prints a summary with carrier, cell and blocks read.

```
heterodyne tetra [OPTIONS] <SOURCE>
```

Without any option it prints one line per call (`CALL`), per short data message (`SDS`,
D-SDS-DATA: text, LIP position, request or response, location system NMEA sentences, SDS-TL
report), per pre-coded status (`STATUS`, D-STATUS:
emergency, network/user status, SDS-TL short report), per mobility management PDU (`MM`),
per mobile link entity PDU (`MLE`: D-NEW CELL, D-PREPARE FAIL, D-RESTORE ACK/FAIL,
D-CHANNEL RESPONSE, D-NWRK-BROADCAST REMOVE; not the periodic D-NWRK-BROADCAST and
D-NWRK-BROADCAST EXT, which are in `--upper` and in the summary) and per packet data PDU (`SNDCP`: PDP context activation, deactivation and reject, SN-DATA and
SN-UNITDATA with the IP header), then the summary with their count (`Messages   SDS n,
STATUS n, MM n, MLE n, SNDCP n`). The text after the label is the same layer 3 text as the `--upper`
line. Example lines (made-up values):

```
  6.89982 s  slot    487  TN 1 FN 12 MN 11  SDS  D-SDS-DATA  from SSI 1000001  to SSI 2000001  type 4  position 45.0000 N  10.0000 E  altitude 107 m  5 km/h  direction 101°  at day 23 10:05:14  reason 129 (maximum reporting interval exceeded)
  7.10982 s  slot    500  TN 1 FN  9 MN 12  SDS  D-SDS-DATA  from SSI 1000003  to SSI 2000001  type 4  location system NMEA  $GPGLL,1*4D
  7.21649 s  slot    509  TN 1 FN  2 MN 12  STATUS  D-STATUS  from SSI 1000002  to SSI 2000001  status 0x8001 (network/user 32769)
  8.14649 s  slot    575  TN 1 FN 16 MN 12  MM  D-LOCATION UPDATE ACCEPT  roaming  new registered area (type 2 rep 1 18 bits)  groups accepted: GSSI 2000001 attach
  8.40316 s  slot    593  TN 1 FN 15 MN 12  MLE  D-NEW CELL  change channel immediately  | MM D-LOCATION UPDATE COMMAND
  8.51649 s  slot    601  TN 1 FN  5 MN 13  MM  D-AUTHENTICATION DEMAND  challenge and seed present
  8.60649 s  slot    607  TN 1 FN 11 MN 13  MM  D-AUTHENTICATION RESULT  successful
  9.02315 s  slot    637  TN 1 FN  6 MN 13  SNDCP  SN-ACTIVATE PDP CONTEXT ACCEPT  to SSI 1000004  NSAPI 5  IPv4 10.0.1.7 (dynamic)  MTU 1500  priority max 4  ready 10 s  standby 1 h  response wait 1 s
  9.40649 s  slot    664  TN 1 FN 15 MN 13  SNDCP  SN-DATA  to SSI 1000004  NSAPI 5  IPv4 10.0.0.1:5000 -> 10.0.1.7:53  UDP  84 octets
```

An `MLE` line names the PDU and its fields: the channel command of D-NEW CELL, the fail
cause of D-PREPARE FAIL and D-RESTORE FAIL, the outcome, reason and retry delay of
D-CHANNEL RESPONSE, the cells, channel classes and channels of D-NWRK-BROADCAST REMOVE. The
SDU carried by D-NEW CELL and D-PREPARE FAIL (an MM PDU) and by D-RESTORE ACK (a CMCE
D-CALL RESTORE) follows after `|`. D-NWRK-BROADCAST EXT (channel classes of the serving and
neighbour cells, irregular channels) and D-NWRK-BROADCAST-DA are printed only with `--upper`;
the fields of D-NWRK-BROADCAST-DA are not decoded.

The MM security PDUs (D-AUTHENTICATION demand, response, result and reject, D-OTAR,
D-CK CHANGE DEMAND, D-DISABLE, D-ENABLE) show only their type and the fields sent in clear:
which values are present (challenge, seed, response), the outcome, reject reasons, key
identifiers and version numbers, the number of keys provided, the TEI and SSI of a disabling.
Challenges, responses, seeds and sealed keys are skipped, never printed, and nothing is
decrypted. A PDU cut short ends with `(truncated)`; a reserved value is named as such.

An `SNDCP` line names the SN PDU and the terminal it is addressed to (the MAC address),
then its fields: the NSAPI, for an activation accept the IPv4 address (static or dynamic),
MTU, highest PDU priority, READY, STANDBY and RESPONSE_WAIT timers and the optional elements;
for a reject its cause; for a deactivation `all NSAPIs` or the NSAPI. SN-DATA and
SN-UNITDATA without compression show the IP header: version, source and destination (with the
ports for TCP and UDP), protocol, total length, `(fragment)` for a fragment after the first
and `(header checksum error)` if the IPv4 header checksum does not match; with header or data
compression only PCOMP/DCOMP and the length. Only SNDCP carried by the basic link is read:
the segments of the advanced link are not joined.

A LIP long location report shows the altitude in metres (`(user reference)` when it is not
above the WGS84 ellipsoid), the horizontal and vertical speed, the direction of travel, the
time of position (day of the month and UTC time), `ack requested`, the reason for sending (or
`user data`) and the optional elements (message reference, result code, SDS type-1 value,
status value; the others by name and length). The other LIP PDUs print their name, request or
response and fields (`LIP basic location parameters response  result 0 (success)  reporting
on, backlog off  minimum interval 300 s  report type short`). A location system message
(protocol 0x03 or 0x83) prints its NMEA sentences, with `(checksum error)` after a sentence
whose checksum does not match, or the coding scheme and length (RTCM SC-104, proprietary).
In a D-LOCATION UPDATE ACCEPT the group identity location accept shows the outcome and the
groups (`groups accepted: GSSI n attach`).

A `CALL` line also counts the turns of speech (`turns ceased n wait n interrupt n`: D-TX
CEASED, D-TX WAIT, D-TX INTERRUPT, shown when there is at least one) and ends with the
D-RELEASE cause (`closed: ...`), the D-DISCONNECT cause if no D-RELEASE followed
(`disconnecting: ...`) or `still open`. A call that continues under a new identifier (D-INFO,
D-CALL RESTORE) is printed with the new one. With `--upper` every CMCE PDU of the downlink
shows its fields (D-ALERT, D-CALL PROCEEDING, D-CONNECT ACK, D-DISCONNECT with the cause,
D-INFO, D-TX CEASED/CONTINUE/WAIT/INTERRUPT, D-CALL RESTORE). A calling or transmitting party
of type 0 carries no address: D-SDS-DATA and D-STATUS print `from no address`, the other PDUs
leave it out.

| Option | Type | Default | Meaning |
|---|---|---|---|
| `--channel <FREQ>` | frequency | center of the recording | Channel frequency |
| `--bw <BW>` | frequency | 30k | Channel filter width |
| `--bursts` | flag | off | Print every burst (time, timeslot, type, training errors) |
| `--bits` | flag | off | Print each burst's 510 bits in hex (with `--mac`/`--upper`/`--traffic`: also their bits) |
| `--mac` | flag | off | Print every lower-MAC block with TDMA time and CRC |
| `--upper` | flag | off | Print upper-MAC TM-SDUs with LLC and layer 3 (MLE, MM, CMCE, SNDCP) |
| `--traffic` | flag | off | Print traffic stretches, TCH/STCH blocks and channel allocations |
| `--tch <DIR>` | folder | — | Write each call's TCH blocks (one file per call) |
| `--wav <DIR>` | folder | — | Write each call's decoded ACELP audio (8 kHz WAV, `call_<id>.wav`) |
| `--trunk` | flag | off | Follow calls on other carriers (multi-carrier trunk tracker) |

Plus the [receiver options](#common-conventions). The simulator has no TETRA preset, so no
output is shown. Syntax: `heterodyne tetra capture.sigmf-meta --channel 462.25M --mac --wav calls`.

---

## devices

Lists RTL-SDR receivers connected via USB (`rtlsdr:N  <name>`). Requires the `rtlsdr` feature;
a build with `--no-default-features` prints
`Error: this executable was built without native RTL-SDR access`.

```
heterodyne devices
```

## bench

Measures VFO and channelizer throughput on this machine (single thread, 2.4 MS/s input).

```console
$ heterodyne bench
Input: 2.4 MS/s for 2 s. Values above 1x = faster than real time.
Single thread.

   1 independent NFM VFOs                 29.1x
   4 independent NFM VFOs                  7.1x
   8 independent NFM VFOs                  3.6x
  16 independent NFM VFOs                  1.8x
  channelizer 96 channels (25.00 kHz)     77.6x
  channelizer 192 channels (12.50 kHz)    72.4x
  channelizer 384 channels (6.25 kHz)     70.7x
```
