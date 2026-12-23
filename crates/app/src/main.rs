#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]
//! Heterodyne: graphical interface.
//!
//! Spectrum and waterfall with zoom, a VFO tunable with the mouse and audio output.
//!
//! Usage: `heterodyne-app [SOURCE] [--freq F] [--rate R] [--gain G] [--ppm N]`.
//!
//! The source is a SigMF recording, played back in a loop, or a live receiver:
//! `rtlsdr[:N]` over USB or `rtl_tcp[://host:port]` (in these cases `--freq` is mandatory). With
//! no arguments the app starts idle and the source is opened from the Radio card.

mod acars;
mod acars_run;
mod adsb;
mod adsb_run;
mod aprs;
mod aprs_run;
mod audio;
mod audio_queue;
mod config;
mod dmr;
mod dmr_run;
mod edacs;
mod edacs_run;
mod engine;
mod events;
mod flex;
mod flex_run;
mod iq_history;
mod ism;
mod ism_run;
#[cfg(target_os = "macos")]
mod menu;
mod mixer;
mod rate_control;
mod recording;
mod scope;
mod tetra;
mod tetra_run;
mod ui;
mod update;
mod voice_settings;
mod waterfall;

use anyhow::{Result, anyhow, bail};
use gpui_kit::component::Root;
use gpui_kit::*;
use heterodyne_core::units::parse_hz;
use heterodyne_source::{FileOptions, Gain, Source, SourceSpec, Tuning};
use std::borrow::Cow;
use std::sync::Arc;

use config::Paths;
use engine::Engine;
use ui::workspace::Workspace;

/// Parses the command line: source (if given) and receiver settings.
fn parse_args(args: &[String]) -> Result<(Option<SourceSpec>, Tuning)> {
    let mut spec = None;
    let mut tuning = Tuning::default();
    let mut rest = args.iter();
    while let Some(arg) = rest.next() {
        let mut value = || {
            rest.next()
                .ok_or_else(|| anyhow!("missing value for {arg}"))
        };
        let hz = |text: &String| {
            parse_hz(text).ok_or_else(|| anyhow!("invalid value for {arg}: {text}"))
        };
        match arg.as_str() {
            "--freq" => tuning.center_freq = Some(hz(value()?)?),
            "--rate" => tuning.sample_rate = Some(hz(value()?)?),
            "--gain" => {
                let text = value()?;
                tuning.gain = Gain::parse(text)
                    .ok_or_else(|| anyhow!("invalid gain: {text} (auto or dB)"))?;
            }
            "--ppm" => {
                let text = value()?;
                tuning.ppm = text
                    .parse()
                    .map_err(|_| anyhow!("invalid ppm correction: {text}"))?;
            }
            flag if flag.starts_with("--") => bail!("unknown option: {flag}"),
            _ if spec.is_some() => bail!("only one source can be given"),
            source => spec = Some(SourceSpec::parse(source)),
        }
    }
    Ok((spec, tuning))
}

/// Opens the source requested on the command line; `None` if none is given (the app starts
/// idle and the source is opened from the Radio card).
fn open_source() -> Result<(Option<Box<dyn Source>>, Tuning)> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (spec, tuning) = parse_args(&args)?;
    let Some(spec) = spec else {
        return Ok((None, tuning));
    };
    // A recording behaves like a receiver: real time, without end.
    let playback = FileOptions {
        looped: true,
        realtime: true,
    };
    let source = heterodyne_source::open(&spec, &tuning, playback)?;
    Ok((Some(source), tuning))
}

fn start(paths: &Paths) -> Result<Engine> {
    let (source, tuning) = open_source()?;
    Engine::start_with_paths(
        source,
        tuning,
        Workspace::initial_vfos(),
        Workspace::INITIAL_VOLUME,
        paths.clone(),
    )
}

/// Visible title of a window showing `engine`.
fn window_title(engine: &Engine) -> String {
    let name = &engine.info.name;
    if *name == engine::IDLE_SOURCE_NAME {
        format!("Heterodyne v{}", env!("CARGO_PKG_VERSION"))
    } else {
        format!("Heterodyne v{} - {name}", env!("CARGO_PKG_VERSION"))
    }
}

/// Opens the main window around `engine`.
fn open_main_window(engine: Engine, cx: &mut App) -> Result<WindowHandle<Root>> {
    let title = window_title(&engine);
    // "Nodo Eterodina" icon, embedded at compile time so the binary
    // stays self-contained.
    let icon = image::load_from_memory(include_bytes!("../assets/icon.png"))
        .ok()
        .map(|icon| Arc::new(icon.to_rgba8()));
    cx.open_window(
        WindowOptions {
            titlebar: Some(TitlebarOptions {
                title: Some(title.into()),
                ..Default::default()
            }),
            icon,
            window_min_size: Some(size(px(800.0), px(500.0))),
            ..Default::default()
        },
        |window, cx| {
            let view = cx.new(|cx| Workspace::new(engine, window, cx));
            cx.new(|cx| Root::new(view, window, cx))
        },
    )
}

fn main() -> Result<()> {
    let paths = Paths::platform();
    let _ = paths.ensure_dirs();
    paths.migrate_legacy(&config::app_dir());
    let engine = match start(&paths) {
        Ok(engine) => {
            let _ = std::fs::remove_file(paths.error_log());
            engine
        }
        Err(error) => {
            let _ = std::fs::create_dir_all(&paths.log_dir);
            let _ = std::fs::write(paths.error_log(), format!("{error:#}\n"));
            return Err(error);
        }
    };

    let application = gpui_kit::application().with_assets(gpui_kit::assets::Assets);
    let reopen_paths = paths.clone();
    application.on_reopen(move |cx| {
        // The window was closed while the app stayed alive (macOS Dock click): start a fresh
        // idle engine; the saved settings are loaded into the new workspace.
        match Engine::start_with_paths(
            None,
            Tuning::default(),
            Workspace::initial_vfos(),
            Workspace::INITIAL_VOLUME,
            reopen_paths.clone(),
        ) {
            Ok(engine) => {
                if let Err(error) = open_main_window(engine, cx) {
                    eprintln!("Heterodyne: reopening the window failed: {error:#}");
                }
            }
            Err(error) => eprintln!("Heterodyne: restarting the engine failed: {error:#}"),
        }
    });
    application.run(move |cx| {
        gpui_kit::component::init(cx);
        // The app paints its own dark palette; align the component library
        // (sliders, inputs) with it so their themed widgets do not clash.
        gpui_kit::component::Theme::change(gpui_kit::component::ThemeMode::Dark, None, cx);
        // Install the bundled seven-segment font used by the frequency readout.
        let _ = cx.text_system().add_fonts(vec![
            Cow::Borrowed(include_bytes!(
                "../resources/fonts/DSEG7Classic-Regular.ttf"
            )),
            Cow::Borrowed(include_bytes!("../resources/fonts/DSEG7Classic-Bold.ttf")),
        ]);
        #[cfg(target_os = "macos")]
        menu::init(cx);
        open_main_window(engine, cx).expect("opening the main window");
    });
    Ok(())
}
