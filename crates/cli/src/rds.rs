//! RDS decoding of an FM station, from a recording or from the receiver.

use anyhow::{Result, bail};
use heterodyne_core::Cf32;
use heterodyne_decoders::rds::RdsDecoder;
use heterodyne_dsp::{Mode, Vfo, VfoConfig};
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};

const BLOCK: usize = 65_536;
/// Default duration for a receiver, which otherwise would never end.
const LIVE_DEFAULT_SECONDS: f64 = 30.0;
/// The text is reported when it has not changed for this time: it arrives in 4-character pieces.
const TEXT_SETTLE_SECONDS: f64 = 1.0;
/// Distance between the receiver center and the station, if the center is not given.
pub const DEFAULT_CENTER_SHIFT_HZ: f64 = 250_000.0;

pub fn rds(
    spec: &SourceSpec,
    tuning: &Tuning,
    station_hz: f64,
    duration_s: Option<f64>,
) -> Result<()> {
    if duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let config = VfoConfig::new(station_hz - info.center_freq, Mode::Wfm);
    if config.offset_hz.abs() + config.bandwidth_hz() / 2.0 >= info.sample_rate / 2.0 {
        bail!(
            "the station at {:.3} MHz is outside the received band: center {:.3} MHz, ±{:.0} kHz",
            station_hz / 1e6,
            info.center_freq / 1e6,
            info.sample_rate / 2e3
        );
    }
    let mut vfo = Vfo::new(info.sample_rate, config);
    vfo.enable_mpx();
    let mut decoder = RdsDecoder::new(vfo.channel_rate());
    println!(
        "Source     {}   center {:.3} MHz   {:.0} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    println!("Station    {:.3} MHz", station_hz / 1e6);

    let seconds = duration_s.or(info.live.then_some(LIVE_DEFAULT_SECONDS));
    let wanted = seconds.map(|s| (s * info.sample_rate).round() as u64);
    let mut block = vec![Cf32::default(); BLOCK];
    let mut audio = Vec::new();
    let mut samples = 0u64;
    let (mut shown_ps, mut shown_rt) = (None, String::new());
    // Last text seen and instant at which it changed.
    let mut latest_rt = (String::new(), 0.0);
    while wanted.is_none_or(|w| samples < w) {
        let room = wanted.map_or(BLOCK as u64, |w| (w - samples).min(BLOCK as u64));
        let n = source.read(&mut block[..room as usize])?;
        if n == 0 {
            break;
        }
        samples += n as u64;
        audio.clear();
        vfo.process(&block[..n], &mut audio);
        if decoder.process(vfo.mpx()) == 0 {
            continue;
        }
        // Every new item is reported as it arrives, with its instant in the signal.
        let at = samples as f64 / info.sample_rate;
        let station = decoder.station();
        let ps = station.ps();
        if ps.is_some() && ps != shown_ps {
            println!("{at:7.2} s  name   \"{}\"", ps.as_deref().unwrap_or(""));
            shown_ps = ps;
        }
        let rt = station.radiotext();
        if rt != latest_rt.0 {
            latest_rt = (rt, at);
        } else if rt != shown_rt && !rt.contains('_') && at - latest_rt.1 >= TEXT_SETTLE_SECONDS {
            println!("{at:7.2} s  text   \"{rt}\"");
            shown_rt = rt;
        }
    }

    let station = decoder.station();
    let (checked, valid) = decoder.sync().block_counts();
    let seconds = samples as f64 / info.sample_rate;
    println!("Duration   {seconds:.2} s of signal");
    if source.dropped_samples() > 0 {
        println!(
            "Dropped    {} samples discarded while receiving",
            source.dropped_samples()
        );
    }
    let expected = seconds * heterodyne_decoders::rds::BIT_RATE / 26.0;
    println!(
        "Blocks     {valid} valid of {checked} checked ({:.1}%), {:.0} transmitted",
        100.0 * valid as f64 / checked.max(1) as f64,
        expected
    );
    if station.groups() == 0 {
        bail!("no RDS group received: station absent, too weak or without RDS");
    }
    let types: Vec<String> = station
        .group_types()
        .iter()
        .map(|(name, count)| format!("{name} {count}"))
        .collect();
    println!("Groups     {} ({})", station.groups(), types.join(", "));
    match station.pi() {
        Some(pi) => println!("PI         {pi:04X}"),
        None => println!("PI         not received"),
    }
    if let Some(pty) = station.pty() {
        println!("PTY        {pty}");
    }
    println!("Name       \"{}\"", station.ps_partial());
    println!("Text       \"{}\"", station.radiotext());
    Ok(())
}
