//! Heterodyne command-line interface.
//!
//! Every receiver feature goes through here before reaching the graphical interface.

mod acars;
mod adsb;
mod aprs;
mod dmr;
mod edacs;
mod flex;
mod fsk;
mod ism;
mod nr;
mod pocsag;
mod rds;
mod record;
mod rx;
mod tetra;

use std::path::PathBuf;

use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand};
use heterodyne_core::sigmf::{DataType, Reader};
use heterodyne_sim::{PRESET_NAMES, Scenario, preset, write_recording};
use heterodyne_source::{Gain, SourceSpec, Tuning};

#[derive(Parser)]
#[command(
    name = "heterodyne",
    version,
    about = "SDR receiver: command-line tools"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Generate a simulated IQ recording with its ground truth
    Sim {
        /// Preset scenario (see `presets`)
        #[arg(
            long,
            conflicts_with = "scenario",
            required_unless_present = "scenario"
        )]
        preset: Option<String>,
        /// TOML file with a custom scenario
        #[arg(long)]
        scenario: Option<PathBuf>,
        /// Destination folder
        #[arg(long, short, default_value = "out")]
        out: PathBuf,
        /// Override the scenario duration, in seconds
        #[arg(long)]
        duration: Option<f64>,
        /// Override the noise seed
        #[arg(long)]
        seed: Option<u64>,
        /// Override the sample format: cf32_le or cu8
        #[arg(long)]
        datatype: Option<String>,
    },
    /// List the preset scenarios, or print one in TOML as a base to modify
    Presets {
        /// Name of the scenario to print
        name: Option<String>,
    },
    /// Show the metadata of a SigMF recording
    Info {
        /// Path of the recording (.sigmf-meta, .sigmf-data or base name)
        path: PathBuf,
    },
    /// Demodulate one or more channels at once, one 48 kHz WAV file per channel
    Demod {
        /// Path of the SigMF recording
        path: PathBuf,
        /// Channel to receive: FREQUENCY:MODE[:WIDTH], for example 145.425M:nfm
        /// or 7.1M:lsb:2700. Modes: nfm, wfm, am, usb, lsb, cw. Repeatable.
        #[arg(long = "vfo", required = true, value_name = "FREQ:MODE[:BW]")]
        vfos: Vec<String>,
        /// Destination folder for the WAV files
        #[arg(long, short, default_value = "out")]
        out: PathBuf,
        /// Squelch threshold in dBFS (absent = always open)
        #[arg(long, allow_hyphen_values = true)]
        squelch: Option<f64>,
        /// NFM deviation that corresponds to audio full scale, in Hz
        #[arg(long, default_value_t = 5000.0)]
        deviation: f64,
        /// Decode the stereo of wfm channels: the WAV has two channels
        #[arg(long)]
        stereo: bool,
        /// Voice high-pass cut-off in Hz (8th-order Butterworth), or `off`
        /// [default: 300 in nfm, 100 in am, off in the other modes]
        #[arg(long, value_name = "HZ|off")]
        hpf: Option<rx::Setting>,
        /// Voice low-pass cut-off in Hz (6th-order Butterworth), or `off`
        /// [default: 3000 in nfm, half the channel width up to 4500 in am, off in the other
        /// modes]
        #[arg(long, value_name = "HZ|off")]
        lpf: Option<rx::Setting>,
        /// De-emphasis time constant in µs (unity gain at 1 kHz), or `off`
        /// [default: 750 in nfm, off in the other modes]
        #[arg(long, value_name = "US|off")]
        deemph: Option<rx::Setting>,
        /// Noise blanker on the channel IQ: threshold in dB above the mean power, or `off`
        /// [default: off]
        #[arg(long, value_name = "DB|off")]
        nb: Option<rx::Setting>,
        /// Samples blanked before and after each impulse, in µs
        #[arg(long, value_name = "US", default_value_t = heterodyne_dsp::voice::NB_WIDTH_US)]
        nb_width: f64,
        /// Automatic notch of stable narrow carriers in the NFM channel, before the
        /// demodulator
        #[arg(long)]
        auto_notch: bool,
        /// Turn off all the voice processing (band-pass, de-emphasis, noise blanker, AGC at
        /// -3 dBFS with soft limiter, squelch tail): the audio is the plain demodulator output.
        /// By default it is on in nfm, am, usb, lsb and cw, always off in wfm
        #[arg(long, conflicts_with_all = ["hpf", "lpf", "deemph", "nb"])]
        no_voice_filter: bool,
        /// Noise reduction of the voice: `spectral` (spectral subtraction, minimum
        /// statistics, Wiener gain), `rnnoise` (neural network) or `off`. Never in wfm
        /// [default: off]
        #[arg(long, value_name = "off|spectral|rnnoise")]
        nr: Option<nr::NrChoice>,
        /// Largest attenuation of the noise reduction, in dB (3-40)
        #[arg(long, value_name = "DB", default_value_t = heterodyne_dsp::denoise::NR_LEVEL_DB)]
        nr_level: f64,
    },
    /// Write the same channels without noise reduction, with spectral subtraction and with
    /// RNNoise (one 48 kHz WAV each, voice filters of the mode on) for an A/B listening test;
    /// on a simulated recording also measure SINAD and the change of tones and noise
    NrCompare {
        /// Path of the SigMF recording
        path: PathBuf,
        /// Channel FREQUENCY:MODE[:WIDTH], repeatable. Absent: the analog signals of a
        /// simulated recording
        #[arg(long = "vfo", value_name = "FREQ:MODE[:BW]")]
        vfos: Vec<String>,
        /// Destination folder for the WAV files
        #[arg(long, short, default_value = "out")]
        out: PathBuf,
        /// Squelch threshold in dBFS (absent = always open)
        #[arg(long, allow_hyphen_values = true)]
        squelch: Option<f64>,
        /// NFM deviation that corresponds to audio full scale, in Hz (with --vfo)
        #[arg(long, default_value_t = 5000.0)]
        deviation: f64,
        /// Largest attenuation of the noise reduction, in dB (3-40)
        #[arg(long, value_name = "DB", default_value_t = heterodyne_dsp::denoise::NR_LEVEL_DB)]
        nr_level: f64,
        /// Seconds skipped at the start of each signal before measuring: the noise estimate
        /// needs about 1.5 s
        #[arg(long, value_name = "S", default_value_t = 2.0)]
        settle: f64,
    },
    /// Check all the signals of a simulated recording: SINAD for analog ones, bit errors
    /// for digital ones
    Check {
        /// Path of the recording generated by `sim`
        path: PathBuf,
        /// Minimum accepted SINAD in dB: below this threshold the command fails
        #[arg(long, default_value_t = 20.0)]
        min_sinad: f64,
        /// Also save the demodulated audio in this folder
        #[arg(long)]
        wav: Option<PathBuf>,
        /// Maximum fraction of wrong bits accepted for digital signals
        #[arg(long, default_value_t = 0.001)]
        max_ber: f64,
    },
    /// Record the wideband of a source to a SigMF file and report its statistics
    Record {
        /// Source: `rtlsdr` (USB receiver, `rtlsdr:N` to pick one), `rtl_tcp`
        /// (127.0.0.1:1234), `rtl_tcp://host:port` or a SigMF recording to
        /// copy or convert
        source: String,
        /// Base path of the recording to create, for example out\fm
        #[arg(long, short)]
        out: PathBuf,
        /// Center frequency, for example 100M (required for a receiver)
        #[arg(long)]
        freq: Option<String>,
        /// Sample rate, for example 2.4M (default for a receiver)
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 28
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 10 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
        /// Sample format: cu8 (RTL-SDR native) or cf32_le
        #[arg(long, default_value = "cu8")]
        datatype: String,
    },
    /// Decode the RDS of an FM station: identification, name and text
    Rds {
        /// Source: a SigMF recording, `rtlsdr[:N]`, `rtl_tcp` or `rtl_tcp://host:port`
        source: String,
        /// Station frequency, for example 88.9M
        #[arg(long)]
        station: String,
        /// Receiver center frequency (default: the station one)
        #[arg(long)]
        freq: Option<String>,
        /// Receiver sample rate, for example 2.4M
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 28
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 30 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
    },
    /// Receive a two-level FSK channel: bursts, measurements and sync words
    Fsk {
        /// Source: a SigMF recording, `rtlsdr[:N]`, `rtl_tcp` or `rtl_tcp://host:port`
        source: String,
        /// Channel frequency, for example 466.075M
        #[arg(long)]
        channel: String,
        /// Symbol rate, for example 1200
        #[arg(long)]
        baud: f64,
        /// Channel filter width: must contain the two frequencies and the tuning
        /// error
        #[arg(long, default_value = "12.5k")]
        bw: String,
        /// Sync word to look for, in hexadecimal (four bits per digit), for
        /// example 7CD215D8. It is also recognized with inverted polarity
        #[arg(long)]
        sync: Option<String>,
        /// Wrong bits tolerated in the sync word
        #[arg(long, default_value_t = 0)]
        sync_errors: u32,
        /// Bits to show after each sync word
        #[arg(long, default_value_t = 64)]
        dump: usize,
        /// Save the bits of each burst in this text file, one line each
        #[arg(long)]
        bits: Option<PathBuf>,
        /// Receiver center frequency (default: 250 kHz from the channel)
        #[arg(long)]
        freq: Option<String>,
        /// Receiver sample rate, for example 2.4M
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 28
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 30 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
    },
    /// Decode the POCSAG messages of a channel, at one or more rates together
    Pocsag {
        /// Source: a SigMF recording, `rtlsdr[:N]`, `rtl_tcp` or `rtl_tcp://host:port`
        source: String,
        /// Channel frequency, for example 466.075M
        #[arg(long)]
        channel: String,
        /// Rates to receive, comma separated (default: 512, 1200 and 2400 together)
        #[arg(long, value_delimiter = ',')]
        baud: Vec<f64>,
        /// Channel filter width: must contain the two frequencies and the tuning
        /// error
        #[arg(long, default_value = "12.5k")]
        bw: String,
        /// Text reading: `auto` (according to the function bits), `numeric` or `alpha`
        #[arg(long, default_value = "auto")]
        mode: String,
        /// Receiver center frequency (default: 250 kHz from the channel)
        #[arg(long)]
        freq: Option<String>,
        /// Receiver sample rate, for example 2.4M
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 28
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 30 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
    },
    /// Decode ADS-B and Mode S messages at 1090 MHz and list the aircraft
    Adsb {
        /// Source: a SigMF recording, `rtlsdr[:N]`, `rtl_tcp` or `rtl_tcp://host:port`
        source: String,
        /// Receiver center frequency
        #[arg(long, default_value = "1090M")]
        freq: String,
        /// Receiver sample rate, at least 2M (default 2.4M)
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 40
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 30 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
        /// Print only the final list of aircraft
        #[arg(long)]
        quiet: bool,
        /// Add the bytes of each message in hexadecimal
        #[arg(long)]
        hex: bool,
    },
    /// Decode the APRS packets (AX.25 over 1200 baud AFSK, FM) of a channel
    Aprs {
        /// Source: a SigMF recording, `rtlsdr[:N]`, `rtl_tcp` or `rtl_tcp://host:port`
        source: String,
        /// Channel frequency, for example 144.8M
        #[arg(long)]
        channel: String,
        /// Channel filter width: must contain the narrow FM and the tuning error
        #[arg(long, default_value = "16k")]
        bw: String,
        /// Receiver center frequency (default: 250 kHz from the channel)
        #[arg(long)]
        freq: Option<String>,
        /// Receiver sample rate, for example 2.4M
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 28
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 30 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
    },
    /// Decode the ACARS messages (2400 bit/s MSK over AM) of one or more channels
    Acars {
        /// Source: a SigMF recording, `rtlsdr[:N]`, `rtl_tcp` or `rtl_tcp://host:port`
        source: String,
        /// Channel frequencies, comma separated, for example 131.525M,131.725M
        #[arg(
            long,
            value_delimiter = ',',
            default_value = "131.525M,131.725M,131.825M"
        )]
        channel: Vec<String>,
        /// Channel filter width: must contain the AM and the tuning error
        #[arg(long, default_value = "12.5k")]
        bw: String,
        /// Receiver center frequency (default: 250 kHz from the middle of the channels)
        #[arg(long)]
        freq: Option<String>,
        /// Receiver sample rate, for example 2.4M
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 40
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 30 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
        /// Do not merge the ETB blocks of the same message: each block comes out alone
        #[arg(long)]
        no_reassembly: bool,
    },
    /// Decode the frames of an EDACS control channel, at 9600 or 4800 baud
    Edacs {
        /// Source: a SigMF recording, `rtlsdr[:N]`, `rtl_tcp` or `rtl_tcp://host:port`
        source: String,
        /// Channel frequency, for example 866.04M
        #[arg(long)]
        channel: String,
        /// Symbol rate: 9600 (standard) or 4800 (narrowband)
        #[arg(long, default_value_t = 9600)]
        baud: u32,
        /// Channel filter width (default: 12.5k at 9600 baud, 7.5k at 4800)
        #[arg(long)]
        bw: Option<String>,
        /// Accepted polarity: `auto`, `normal` or `inverted`
        #[arg(long, default_value = "auto")]
        polarity: String,
        /// Receiver center frequency (default: 250 kHz from the channel)
        #[arg(long)]
        freq: Option<String>,
        /// Receiver sample rate, for example 2.4M
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 28
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 30 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
        /// Also show the raw CCW words of each message
        #[arg(long)]
        raw: bool,
        /// Site LCN table for tracking: `1=866.025,2=866.0375,...`
        #[arg(long)]
        lcn_map: Option<String>,
        /// Follow the EDACS calls and demodulate the analog NFM and ProVoice voice
        #[arg(long)]
        follow: bool,
        /// Folder in which to save the decoded ProVoice voice (8 kHz WAV)
        #[arg(long)]
        wav: Option<PathBuf>,
    },
    /// Decode the FLEX messages (1600, 3200 and 6400 bit/s, two or four levels) of a
    /// channel
    Flex {
        /// Source: a SigMF recording, `rtlsdr[:N]`, `rtl_tcp` or `rtl_tcp://host:port`
        source: String,
        /// Channel frequency, for example 169.65M
        #[arg(long)]
        channel: String,
        /// Channel filter width: must contain the levels at ±4800 Hz, the symbols and
        /// the tuning error
        #[arg(long, default_value = "20k")]
        bw: String,
        /// Receiver center frequency (default: 250 kHz from the channel)
        #[arg(long)]
        freq: Option<String>,
        /// Receiver sample rate, for example 2.4M
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 28
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 30 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
    },
    /// Decode the ISM sensors in OOK (Nexus, Prologue, Rubicson weather stations and
    /// PT2262/EV1527 remotes) of a wide channel
    Ism {
        /// Source: a SigMF recording, `rtlsdr[:N]`, `rtl_tcp` or `rtl_tcp://host:port`
        source: String,
        /// Channel frequency
        #[arg(long, default_value = "433.92M")]
        channel: String,
        /// Channel width: must contain the transmitter error, often tens of kHz. With
        /// the channel at the center and the width equal to the sample rate, the whole
        /// band is used, as in rtl_433
        #[arg(long, default_value = "300k")]
        bw: String,
        /// Receiver center frequency (default: 250 kHz from the channel)
        #[arg(long)]
        freq: Option<String>,
        /// Receiver sample rate, for example 1.024M
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 40
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 30 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
        /// Also print the unread bursts, with the pulse and pause durations
        #[arg(long)]
        pulses: bool,
    },
    /// Read DMR (Tier I and II) from an IQ channel or from discriminator audio: repeater,
    /// terminal and direct mode bursts, slot type, CACH with the Short LC, voice headers
    /// and terminators, CSBK, B-F voice bursts with the EMB and the embedded LC; prints
    /// calls (CALL), CSBK and Short LC (SLC) and a summary
    Dmr {
        /// Source: a SigMF recording, an SDR# or SDR++ IQ WAV, `rtlsdr[:N]`,
        /// `rtl_tcp` or `rtl_tcp://host:port`; with `--audio`, a WAV of the
        /// discriminator audio
        source: String,
        /// Channel frequency, for example 430.3875M (default: the center of the
        /// recording)
        #[arg(long)]
        channel: Option<String>,
        /// Channel filter width
        #[arg(long, default_value = "12.5k")]
        bw: String,
        /// The source is the audio of an FM discriminator (16-bit WAV, at least 8 kHz)
        #[arg(long)]
        audio: bool,
        /// Symbol polarity: auto (from the slot types), normal or inverted
        #[arg(long, default_value = "auto")]
        polarity: String,
        /// Also print every burst: those with sync (with slot type and content) and
        /// the B-F voice ones read from the EMB (with the embedded LC)
        #[arg(long)]
        sync: bool,
        /// Write each call's decoded voice (native AMBE+2) to an 8 kHz WAV file
        /// in this directory
        #[arg(long)]
        wav: Option<PathBuf>,
        /// Receiver center frequency (default: 250 kHz from the channel)
        #[arg(long)]
        freq: Option<String>,
        /// Receiver sample rate, for example 1.024M
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 40
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 30 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
        /// DMR channel table: `CHANNEL=FREQUENCY_MHZ`, comma separated
        /// (for example `1=430.1000,2=430.1125`)
        #[arg(long)]
        table: Option<String>,
        /// Learn the DMR channel table from grants and traffic seen on the wideband
        #[arg(long)]
        learn: bool,
    },
    /// Read TETRA (continuous downlink): pi/4-DQPSK modem at 18 kbaud, sync (SB) and
    /// normal (NDB, NDB_SF) bursts from the training sequences, low MAC (BSCH with cell
    /// and time, AACH, BNCH and SYSINFO, SCH/HD, SCH/F), high MAC, calls and carrier
    /// traffic (traffic timeslots per call, slot stealing); prints one line per call
    /// (CALL), per short data message (SDS), per pre-coded status (STATUS), per
    /// mobility management PDU (MM) and per packet data PDU (SNDCP: PDP context, IP
    /// header), then a summary with the carrier, the cell and the blocks read
    Tetra {
        /// Source: a SigMF recording, an SDR# or SDR++ IQ WAV, `rtlsdr[:N]`,
        /// `rtl_tcp` or `rtl_tcp://host:port`
        source: String,
        /// Channel frequency, for example 472.25M (default: the center of the
        /// recording)
        #[arg(long)]
        channel: Option<String>,
        /// Channel filter width
        #[arg(long, default_value = "30k")]
        bw: String,
        /// Print every burst: instant, timeslot, type, training errors
        #[arg(long)]
        bursts: bool,
        /// Print every burst with its 510 bits in hexadecimal (with --mac, also the
        /// information bits of each block)
        #[arg(long)]
        bits: bool,
        /// Print every low MAC block (BSCH, AACH, BNCH, SCH/HD, SCH/F) with the TDMA
        /// time, the CRC result and the content
        #[arg(long)]
        mac: bool,
        /// Print every TM-SDU of the high MAC (address, fragments, channel allocation)
        /// with LLC and layer 3 (MLE, MM, CMCE, SNDCP), and the ACCESS-DEFINEs; with --bits also
        /// the TM-SDU bits
        #[arg(long)]
        upper: bool,
        /// Print the traffic: start of the stretches, TCH and STCH blocks (with --bits
        /// also the descrambled TCH bits) and channel allocations (the TRAFFIC lines at
        /// the end of each stretch are always there)
        #[arg(long)]
        traffic: bool,
        /// Write the TCH blocks of each call to this folder (one file per call)
        #[arg(long)]
        tch: Option<std::path::PathBuf>,
        /// Write each call's decoded ACELP audio (8 kHz WAV) to this directory
        #[arg(long)]
        wav: Option<std::path::PathBuf>,
        /// Follow the calls assigned to another carrier (the multi-carrier trunk tracker):
        /// a VFO is tuned to each traffic carrier and its ACELP voice is decoded per call
        #[arg(long)]
        trunk: bool,
        /// Receiver center frequency (default: 250 kHz from the channel)
        #[arg(long)]
        freq: Option<String>,
        /// Receiver sample rate, for example 1.024M
        #[arg(long)]
        rate: Option<String>,
        /// Tuner gain: `auto` or dB, for example 40
        #[arg(long, default_value = "auto")]
        gain: String,
        /// Quartz error correction in ppm
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        ppm: i32,
        /// Duration in seconds (default: 30 for a receiver, the whole file otherwise)
        #[arg(long)]
        duration: Option<f64>,
    },
    /// List the RTL-SDR receivers connected via USB
    Devices,
    /// Measure the VFO and channelizer processing speed on this machine
    Bench,
}

fn main() -> Result<()> {
    match Cli::parse().command {
        Command::Sim {
            preset,
            scenario,
            out,
            duration,
            seed,
            datatype,
        } => {
            let mut sc = load_scenario(preset, scenario)?;
            if let Some(d) = duration {
                sc.duration_s = d;
            }
            if let Some(s) = seed {
                sc.seed = s;
            }
            if let Some(dt) = datatype {
                sc.datatype = DataType::parse(&dt)?;
            }
            sim(&sc, &out)
        }
        Command::Presets { name } => presets(name),
        Command::Info { path } => info(&path),
        Command::Demod {
            path,
            vfos,
            out,
            squelch,
            deviation,
            stereo,
            hpf,
            lpf,
            deemph,
            nb,
            nb_width,
            auto_notch,
            no_voice_filter,
            nr,
            nr_level,
        } => {
            nr::check_level(nr_level)?;
            let voice = rx::VoiceArgs {
                hpf,
                lpf,
                deemph,
                nb,
                nb_width,
                off: no_voice_filter,
                auto_notch,
                nr: nr::NrArgs {
                    method: nr.and_then(|c| c.0),
                    level_db: nr_level,
                },
            };
            rx::demod(&path, &vfos, &out, squelch, deviation, stereo, &voice)
        }
        Command::NrCompare {
            path,
            vfos,
            out,
            squelch,
            deviation,
            nr_level,
            settle,
        } => nr::compare(&path, &vfos, &out, squelch, deviation, nr_level, settle),
        Command::Check {
            path,
            min_sinad,
            wav,
            max_ber,
        } => rx::check(&path, min_sinad, wav.as_deref(), max_ber),
        Command::Record {
            source,
            out,
            freq,
            rate,
            gain,
            ppm,
            duration,
            datatype,
        } => {
            let tuning = Tuning {
                center_freq: freq.as_deref().map(rx::parse_freq).transpose()?,
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            record::record(
                &SourceSpec::parse(&source),
                &tuning,
                &out,
                duration,
                DataType::parse(&datatype)?,
            )
        }
        Command::Rds {
            source,
            station,
            freq,
            rate,
            gain,
            ppm,
            duration,
        } => {
            let station = rx::parse_freq(&station)?;
            let tuning = Tuning {
                // Without indications the receiver centers 250 kHz from the station, to
                // keep it away from the zero-frequency row.
                center_freq: Some(match freq {
                    Some(freq) => rx::parse_freq(&freq)?,
                    None => station + rds::DEFAULT_CENTER_SHIFT_HZ,
                }),
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            rds::rds(&SourceSpec::parse(&source), &tuning, station, duration)
        }
        Command::Fsk {
            source,
            channel,
            baud,
            bw,
            sync,
            sync_errors,
            dump,
            bits,
            freq,
            rate,
            gain,
            ppm,
            duration,
        } => {
            let channel_hz = rx::parse_freq(&channel)?;
            let tuning = Tuning {
                // As for RDS: the channel is kept away from the zero-frequency row.
                center_freq: Some(match freq {
                    Some(freq) => rx::parse_freq(&freq)?,
                    None => channel_hz + rds::DEFAULT_CENTER_SHIFT_HZ,
                }),
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            let options = fsk::Options {
                channel_hz,
                baud,
                bandwidth_hz: rx::parse_freq(&bw)?,
                sync: sync.as_deref().map(fsk::SyncWord::parse).transpose()?,
                sync_errors,
                dump_bits: dump,
                bits_out: bits,
                duration_s: duration,
            };
            fsk::fsk(&SourceSpec::parse(&source), &tuning, &options)
        }
        Command::Pocsag {
            source,
            channel,
            baud,
            bw,
            mode,
            freq,
            rate,
            gain,
            ppm,
            duration,
        } => {
            let channel_hz = rx::parse_freq(&channel)?;
            let tuning = Tuning {
                center_freq: Some(match freq {
                    Some(freq) => rx::parse_freq(&freq)?,
                    None => channel_hz + rds::DEFAULT_CENTER_SHIFT_HZ,
                }),
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            let options = pocsag::Options {
                channel_hz,
                bauds: if baud.is_empty() {
                    heterodyne_decoders::pocsag::BAUD_RATES.to_vec()
                } else {
                    baud
                },
                bandwidth_hz: rx::parse_freq(&bw)?,
                mode: pocsag::parse_mode(&mode)?,
                duration_s: duration,
            };
            pocsag::pocsag(&SourceSpec::parse(&source), &tuning, &options)
        }
        Command::Adsb {
            source,
            freq,
            rate,
            gain,
            ppm,
            duration,
            quiet,
            hex,
        } => {
            let tuning = Tuning {
                center_freq: Some(rx::parse_freq(&freq)?),
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            let options = adsb::Options {
                duration_s: duration,
                quiet,
                hex,
            };
            adsb::adsb(&SourceSpec::parse(&source), &tuning, &options)
        }
        Command::Aprs {
            source,
            channel,
            bw,
            freq,
            rate,
            gain,
            ppm,
            duration,
        } => {
            let channel_hz = rx::parse_freq(&channel)?;
            let tuning = Tuning {
                center_freq: Some(match freq {
                    Some(freq) => rx::parse_freq(&freq)?,
                    None => channel_hz + rds::DEFAULT_CENTER_SHIFT_HZ,
                }),
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            let options = aprs::Options {
                channel_hz,
                bandwidth_hz: rx::parse_freq(&bw)?,
                duration_s: duration,
            };
            aprs::aprs(&SourceSpec::parse(&source), &tuning, &options)
        }
        Command::Acars {
            source,
            channel,
            bw,
            freq,
            rate,
            gain,
            ppm,
            duration,
            no_reassembly,
        } => {
            let channels_hz = channel
                .iter()
                .map(|c| rx::parse_freq(c))
                .collect::<Result<Vec<_>>>()?;
            let tuning = Tuning {
                center_freq: Some(match freq {
                    Some(freq) => rx::parse_freq(&freq)?,
                    None => acars::default_center(&channels_hz),
                }),
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            let options = acars::Options {
                channels_hz,
                bandwidth_hz: rx::parse_freq(&bw)?,
                duration_s: duration,
                reassemble: !no_reassembly,
            };
            acars::acars(&SourceSpec::parse(&source), &tuning, &options)
        }
        Command::Edacs {
            source,
            channel,
            baud,
            bw,
            polarity,
            freq,
            rate,
            gain,
            ppm,
            duration,
            raw,
            lcn_map,
            follow,
            wav,
        } => {
            let channel_hz = rx::parse_freq(&channel)?;
            let baud_rate = heterodyne_decoders::edacs::EdacsBaudRate::from_baud(baud)
                .with_context(|| format!("unsupported EDACS rate: {baud} baud"))?;
            let bandwidth_hz = match bw {
                Some(bw) => rx::parse_freq(&bw)?,
                None => baud_rate.bandwidth_hz(),
            };
            let tuning = Tuning {
                center_freq: Some(match freq {
                    Some(freq) => rx::parse_freq(&freq)?,
                    None => channel_hz + rds::DEFAULT_CENTER_SHIFT_HZ,
                }),
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            let options = edacs::Options {
                channel_hz,
                baud_rate,
                bandwidth_hz,
                polarity: edacs::parse_polarity(&polarity)?,
                duration_s: duration,
                raw,
                lcn_table: lcn_map.as_deref().map(edacs::parse_lcn_map).transpose()?,
                follow,
                wav_dir: wav,
            };
            edacs::edacs(&SourceSpec::parse(&source), &tuning, &options)
        }
        Command::Flex {
            source,
            channel,
            bw,
            freq,
            rate,
            gain,
            ppm,
            duration,
        } => {
            let channel_hz = rx::parse_freq(&channel)?;
            let tuning = Tuning {
                center_freq: Some(match freq {
                    Some(freq) => rx::parse_freq(&freq)?,
                    None => channel_hz + rds::DEFAULT_CENTER_SHIFT_HZ,
                }),
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            let options = flex::Options {
                channel_hz,
                bandwidth_hz: rx::parse_freq(&bw)?,
                duration_s: duration,
            };
            flex::flex(&SourceSpec::parse(&source), &tuning, &options)
        }
        Command::Ism {
            source,
            channel,
            bw,
            freq,
            rate,
            gain,
            ppm,
            duration,
            pulses,
        } => {
            let channel_hz = rx::parse_freq(&channel)?;
            let tuning = Tuning {
                center_freq: Some(match freq {
                    Some(freq) => rx::parse_freq(&freq)?,
                    None => channel_hz + rds::DEFAULT_CENTER_SHIFT_HZ,
                }),
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            let options = ism::Options {
                channel_hz,
                bandwidth_hz: rx::parse_freq(&bw)?,
                duration_s: duration,
                pulses,
            };
            ism::ism(&SourceSpec::parse(&source), &tuning, &options)
        }
        Command::Dmr {
            source,
            channel,
            bw,
            audio,
            polarity,
            sync,
            wav,
            freq,
            rate,
            gain,
            ppm,
            duration,
            table,
            learn,
        } => {
            let channel_hz = channel.as_deref().map(rx::parse_freq).transpose()?;
            let table = table
                .as_deref()
                .map(heterodyne_trunk::DmrChannelTable::parse)
                .transpose()
                .context("invalid DMR channel table")?;
            let options = dmr::Options {
                channel_hz,
                bandwidth_hz: rx::parse_freq(&bw)?,
                duration_s: duration,
                polarity: dmr::parse_polarity(&polarity)?,
                sync,
                wav_dir: wav,
                table,
                learn,
            };
            if audio {
                return dmr::dmr_audio(&PathBuf::from(source), &options);
            }
            let spec = SourceSpec::parse(&source);
            let center = match (freq, channel_hz) {
                (Some(freq), _) => Some(rx::parse_freq(&freq)?),
                (None, Some(ch)) if spec.is_live() => Some(ch + rds::DEFAULT_CENTER_SHIFT_HZ),
                _ => None,
            };
            let tuning = Tuning {
                center_freq: center,
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            dmr::dmr(&spec, &tuning, &options)
        }
        Command::Tetra {
            source,
            channel,
            bw,
            bursts,
            bits,
            mac,
            upper,
            traffic,
            tch,
            wav,
            trunk,
            freq,
            rate,
            gain,
            ppm,
            duration,
        } => {
            let channel_hz = channel.as_deref().map(rx::parse_freq).transpose()?;
            let options = tetra::Options {
                channel_hz,
                bandwidth_hz: rx::parse_freq(&bw)?,
                duration_s: duration,
                bursts,
                bits,
                mac,
                upper,
                traffic,
                tch_dir: tch,
                wav_dir: wav,
                trunk,
            };
            let spec = SourceSpec::parse(&source);
            let center = match (freq, channel_hz) {
                (Some(freq), _) => Some(rx::parse_freq(&freq)?),
                (None, Some(ch)) if spec.is_live() => Some(ch + rds::DEFAULT_CENTER_SHIFT_HZ),
                _ => None,
            };
            let tuning = Tuning {
                center_freq: center,
                sample_rate: rate.as_deref().map(rx::parse_freq).transpose()?,
                gain: Gain::parse(&gain)
                    .with_context(|| format!("invalid gain: {gain} (auto or dB)"))?,
                ppm,
            };
            tetra::tetra(&spec, &tuning, &options)
        }
        Command::Devices => devices(),
        Command::Bench => rx::bench(),
    }
}

#[cfg(feature = "rtlsdr")]
fn devices() -> Result<()> {
    let found = heterodyne_source::rtlsdr::list_devices()?;
    if found.is_empty() {
        println!("No RTL-SDR receiver found.");
    }
    for device in found {
        println!("rtlsdr:{}  {}", device.index, device.name);
    }
    Ok(())
}

#[cfg(not(feature = "rtlsdr"))]
fn devices() -> Result<()> {
    bail!("this executable was built without native RTL-SDR access")
}

fn load_scenario(preset_name: Option<String>, file: Option<PathBuf>) -> Result<Scenario> {
    if let Some(path) = file {
        let text = std::fs::read_to_string(&path)
            .with_context(|| format!("reading {}", path.display()))?;
        return Scenario::from_toml(&text).with_context(|| format!("in {}", path.display()));
    }
    let name = preset_name.expect("clap guarantees --preset or --scenario");
    match preset(&name) {
        Some(sc) => Ok(sc),
        None => bail!(
            "unknown preset: {name}. Available: {}",
            PRESET_NAMES.join(", ")
        ),
    }
}

fn sim(sc: &Scenario, out: &std::path::Path) -> Result<()> {
    let result = write_recording(sc, out)?;
    let t = &result.truth;
    println!("Scenario   {}", sc.name);
    println!(
        "Band       {:.6} MHz, {:.0} kS/s, {:.1} s, {} samples ({})",
        sc.center_freq / 1e6,
        sc.sample_rate / 1e3,
        sc.duration_s,
        t.total_samples,
        sc.datatype.as_str()
    );
    match sc.noise_dbfs {
        Some(n) => println!(
            "Noise      {n:.1} dBFS over the whole band, seed {}",
            sc.seed
        ),
        None => println!("Noise      absent"),
    }
    if let Some(imp) = &sc.impulse_noise {
        println!(
            "Impulses   {:.0} per second at {:.1} dBFS, {:.0} us each",
            imp.rate_hz, imp.level_dbfs, imp.width_us
        );
    }
    println!("Signals");
    for s in &t.signals {
        let snr = s
            .snr_db
            .map(|v| format!("SNR {v:5.1} dB"))
            .unwrap_or_default();
        println!(
            "  {:<22} {:<7} {:>12.6} MHz {:>6.1} dBFS  BW {:>6.0} Hz  {:>6.2}-{:<6.2} s  {}",
            s.label,
            s.modulation,
            s.frequency_hz / 1e6,
            s.level_dbfs,
            s.occupied_bw_hz,
            s.sample_start as f64 / sc.sample_rate,
            (s.sample_start + s.sample_count) as f64 / sc.sample_rate,
            snr
        );
    }
    println!("Peak       {:.3} (1.0 = full scale)", t.peak_amplitude);
    if t.clipped_samples > 0 {
        println!(
            "WARNING {} samples clipped: lower the levels",
            t.clipped_samples
        );
    }
    println!("File");
    for p in [&result.meta, &result.data, &result.truth_file] {
        println!("  {}", p.display());
    }
    Ok(())
}

fn presets(name: Option<String>) -> Result<()> {
    match name {
        None => {
            for n in PRESET_NAMES {
                let sc = preset(n).expect("name taken from the list");
                println!("{n:<14} {}", sc.description.unwrap_or_default());
            }
        }
        Some(n) => match preset(&n) {
            Some(sc) => print!("{}", sc.to_toml()),
            None => bail!(
                "unknown preset: {n}. Available: {}",
                PRESET_NAMES.join(", ")
            ),
        },
    }
    Ok(())
}

fn info(path: &std::path::Path) -> Result<()> {
    let r = Reader::open(path)?;
    let meta = r.meta();
    let fs = r.sample_rate();
    println!(
        "Format     {} (SigMF {})",
        r.datatype().as_str(),
        meta.global.version
    );
    println!(
        "Samples    {} ({:.3} s at {:.0} kS/s)",
        r.total_samples(),
        r.total_samples() as f64 / fs,
        fs / 1e3
    );
    if let Some(f) = meta.center_freq() {
        println!("Center     {:.6} MHz", f / 1e6);
    }
    if let Some(d) = &meta.global.description {
        println!("Descr.     {d}");
    }
    if let Some(rec) = &meta.global.recorder {
        println!("Origin     {rec}");
    }
    if !meta.annotations.is_empty() {
        println!("Annotations");
        for a in &meta.annotations {
            let edges = match (a.freq_lower_edge, a.freq_upper_edge) {
                (Some(lo), Some(hi)) => format!("{:.6}-{:.6} MHz", lo / 1e6, hi / 1e6),
                _ => String::new(),
            };
            println!(
                "  {:<22} {}  from sample {} for {}",
                a.label.as_deref().unwrap_or("-"),
                edges,
                a.sample_start,
                a.sample_count.map_or("?".to_string(), |c| c.to_string())
            );
        }
    }
    Ok(())
}
