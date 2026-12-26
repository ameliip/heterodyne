//! Native macOS menu bar and its actions.
//!
//! The same actions are also installed as global app actions so the menu bar, the window
//! controls and keyboard shortcuts share one implementation.

use std::sync::Arc;

use gpui_kit::component::{Root, WindowExt};
use gpui_kit::*;

use crate::ui::workspace::Workspace;

actions!(
    heterodyne_app,
    [
        About,
        Hide,
        HideOthers,
        ShowAll,
        Quit,
        Minimize,
        Zoom,
        ToggleFullScreen,
        BringAllToFront,
    ]
);

/// Installs the macOS menu bar, the actions it dispatches and their standard shortcuts.
pub fn init(cx: &mut App) {
    cx.on_action(about);
    cx.on_action(hide);
    cx.on_action(hide_others);
    cx.on_action(show_all);
    cx.on_action(quit);
    cx.on_action(minimize);
    cx.on_action(zoom);
    cx.on_action(toggle_full_screen);
    cx.on_action(bring_all_to_front);

    cx.bind_keys([
        KeyBinding::new("cmd-q", Quit, None),
        KeyBinding::new("cmd-h", Hide, None),
        KeyBinding::new("cmd-alt-h", HideOthers, None),
        KeyBinding::new("cmd-m", Minimize, None),
        KeyBinding::new("ctrl-cmd-f", ToggleFullScreen, None),
        // The input widget binds these actions in its own context; the extra global bindings
        // let the native menu bar show and register the standard key equivalents.
        KeyBinding::new("cmd-z", gpui_kit::component::input::Undo, None),
        KeyBinding::new("shift-cmd-z", gpui_kit::component::input::Redo, None),
        KeyBinding::new("cmd-x", gpui_kit::component::input::Cut, None),
        KeyBinding::new("cmd-c", gpui_kit::component::input::Copy, None),
        KeyBinding::new("cmd-v", gpui_kit::component::input::Paste, None),
        KeyBinding::new("cmd-a", gpui_kit::component::input::SelectAll, None),
    ]);

    cx.set_menus([
        Menu::new("Heterodyne").items([
            MenuItem::action("About Heterodyne", About),
            MenuItem::separator(),
            MenuItem::os_submenu("Services", SystemMenuType::Services),
            MenuItem::separator(),
            MenuItem::action("Hide Heterodyne", Hide),
            MenuItem::action("Hide Others", HideOthers),
            MenuItem::action("Show All", ShowAll),
            MenuItem::separator(),
            MenuItem::action("Quit Heterodyne", Quit),
        ]),
        Menu::new("Edit").items([
            MenuItem::os_action("Undo", gpui_kit::component::input::Undo, OsAction::Undo),
            MenuItem::os_action("Redo", gpui_kit::component::input::Redo, OsAction::Redo),
            MenuItem::separator(),
            MenuItem::os_action("Cut", gpui_kit::component::input::Cut, OsAction::Cut),
            MenuItem::os_action("Copy", gpui_kit::component::input::Copy, OsAction::Copy),
            MenuItem::os_action("Paste", gpui_kit::component::input::Paste, OsAction::Paste),
            MenuItem::os_action(
                "Select All",
                gpui_kit::component::input::SelectAll,
                OsAction::SelectAll,
            ),
        ]),
        Menu::new("Window").items([
            MenuItem::action("Minimize", Minimize),
            MenuItem::action("Zoom", Zoom),
            MenuItem::separator(),
            MenuItem::action("Toggle Full Screen", ToggleFullScreen),
            MenuItem::separator(),
            MenuItem::action("Bring All to Front", BringAllToFront),
        ]),
    ]);
}

/// Runs `f` on the active window once the current action dispatch has returned the window to
/// the app. Global action handlers run while the window is borrowed by the dispatch tree, so
/// updating that window synchronously here would fail silently.
fn with_active_window(cx: &mut App, f: impl FnOnce(&mut Window, &mut App) + 'static) {
    cx.defer(move |cx| {
        let Some(window) = cx
            .active_window()
            .or_else(|| cx.windows().into_iter().next())
        else {
            return;
        };
        let _ = window.update(cx, |_, window, cx| f(window, cx));
    });
}

fn about(_: &About, cx: &mut App) {
    let description = format!(
        "Heterodyne SDR receiver\nVersion {}\n\nMIT License",
        env!("CARGO_PKG_VERSION")
    );
    let logo = Arc::new(Image::from_bytes(
        ImageFormat::Png,
        include_bytes!("../assets/icon.png").to_vec(),
    ));
    with_active_window(cx, move |window, cx| {
        let logo = logo.clone();
        window.open_alert_dialog(cx, move |alert, _, _| {
            alert
                .title("Heterodyne")
                .icon(img(logo.clone()).w(px(64.0)).h(px(64.0)))
                .description(description.clone())
        });
        // `open_alert_dialog` repaints Root, but Workspace owns and renders the dialog layer:
        // notify it too so the alert is not left off-screen.
        let view = Root::read(window, cx).view().clone();
        if let Ok(workspace) = view.downcast::<Workspace>() {
            workspace.update(cx, |_, cx| cx.notify());
        }
    });
}

fn hide(_: &Hide, cx: &mut App) {
    cx.hide();
}

fn hide_others(_: &HideOthers, cx: &mut App) {
    cx.hide_other_apps();
}

fn show_all(_: &ShowAll, cx: &mut App) {
    cx.unhide_other_apps();
}

fn quit(_: &Quit, cx: &mut App) {
    cx.quit();
}

fn minimize(_: &Minimize, cx: &mut App) {
    with_active_window(cx, |window, _| window.minimize_window());
}

fn zoom(_: &Zoom, cx: &mut App) {
    with_active_window(cx, |window, _| window.zoom_window());
}

fn toggle_full_screen(_: &ToggleFullScreen, cx: &mut App) {
    with_active_window(cx, |window, _| window.toggle_fullscreen());
}

fn bring_all_to_front(_: &BringAllToFront, cx: &mut App) {
    cx.activate(true);
}
