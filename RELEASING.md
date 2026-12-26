# Building and releasing Heterodyne

This document covers local builds, desktop packaging and the GitHub release procedure.

## Version source and user data

The workspace version in `Cargo.toml` (`[workspace.package] version`) is the single source of
truth for:

- the GUI window title (`CARGO_PKG_VERSION`);
- the macOS `Info.plist` (`CFBundleShortVersionString` and `CFBundleVersion`);
- the Windows installer (`AppVersion`, `VersionInfoVersion`, output filename);
- release asset names and `latest.json`.

User data is stored outside the executable directory:

| Platform | Settings and logs | Recordings |
|---|---|---|
| macOS | `~/Library/Application Support/Heterodyne/heterodyne.toml`, `~/Library/Logs/Heterodyne/` | `~/Library/Application Support/Heterodyne/recordings/` |
| Windows | `%APPDATA%\Heterodyne\heterodyne.toml`, `%APPDATA%\Heterodyne\heterodyne-app.log` | `%LOCALAPPDATA%\Heterodyne\recordings\` |

Existing `heterodyne.toml`, `recordings/` and event logs next to the old executable are
migrated on first start; existing files in the new locations are never overwritten.
Windows recordings live under `%LOCALAPPDATA%` instead of `Documents` because Controlled
Folder Access can block unsigned applications from creating files in the protected Documents
folder.

## Local builds

```bash
cargo build --release -p heterodyne-cli
cargo build --release -p heterodyne-app
```

Verification used by CI:

```bash
cargo fmt --check
cargo clippy --workspace --all-targets --message-format=short -- -D warnings
cargo test -q
cargo test -p heterodyne-app -q
cargo check -p heterodyne-app --message-format=short
```

## macOS app bundle

`scripts/bundle-macos.sh` builds the GUI and CLI and assembles:

```
Heterodyne.app/Contents/
  Info.plist
  PkgInfo
  MacOS/Heterodyne       # GUI executable (CFBundleExecutable)
  MacOS/heterodyne-cli   # CLI bundled in the same signed app
  Resources/AppIcon.icns
```

The CLI is included in the signed bundle instead of shipping a separate archive, so macOS has
one self-contained artifact and one ad-hoc signature covering both executables. It can be run
as `Heterodyne.app/Contents/MacOS/heterodyne-cli`. The `-cli` suffix avoids colliding with the
GUI executable on the default case-insensitive APFS filesystem.

```bash
bash scripts/bundle-macos.sh --target aarch64-apple-darwin --profile release --output dist
```

The script reads the version from `Cargo.toml`, renders `packaging/macos/Info.plist` from its
`@VERSION@` template, validates the plist with `plutil`, signs ad-hoc
(`codesign --force --deep --sign -`) and verifies the signature. No Developer ID certificate,
notarization or paid Apple account is required; arm64 is the only supported macOS target.

`crates/app/assets/AppIcon.icns` is committed. To regenerate it from
`crates/app/assets/icon.png` (requires Pillow):

```bash
python scripts/make-icns.py
```

The release workflow creates the DMG from a staging folder containing `Heterodyne.app` and an
`/Applications` symlink:

```bash
hdiutil create -volname "Heterodyne" -srcfolder dist/dmg -ov -format UDZO \
  dist/Heterodyne-vX.Y.Z-macos-arm64.dmg
```

Normal CI runs only formatting, clippy, tests and `cargo check` on Windows and macOS. The
release workflow builds the release bundle on tags/manual dispatch and verifies executable bits,
icon resource, `Info.plist` version and bundle identifier, `plutil -lint` and
`codesign --verify --deep --strict` before creating the DMG.

## Windows installer and portable archive

The installer script is `packaging/windows/heterodyne.iss` (Inno Setup 6). It installs per-user
without administrator rights into `%LOCALAPPDATA%\Programs\Heterodyne`, uses a stable `AppId`
for in-place upgrades, installs `heterodyne-app.exe`, `heterodyne.exe`, `LICENSE` and
`README.md`, creates a Start menu shortcut (and an optional desktop shortcut), and never
includes settings or recordings. `CloseApplications=yes` asks Windows Restart Manager to close
Heterodyne before replacing binaries; the app flushes settings on close, so the installer does
not touch user data. The setup supports `/VERYSILENT` for future automation.

Build the release binaries and compile the script:

```powershell
cargo build --release -p heterodyne-app -p heterodyne-cli
& "${env:ProgramFiles(x86)}\Inno Setup 6\ISCC.exe" `
  "/DAppVersion=0.5.1" `
  "/DSourceDir=$PWD\target\release" `
  "/DOutputDir=$PWD\dist" `
  "packaging\windows\heterodyne.iss"
```

Without `/DAppVersion`, the script reads `[workspace.package] version` from `Cargo.toml`.
The output is `dist\Heterodyne-Setup-vX.Y.Z-x64.exe`. The portable archive is a zip containing
`heterodyne-app.exe`, `heterodyne.exe`, `LICENSE` and `README.md` only:
`Heterodyne-vX.Y.Z-windows-x64.zip`.

Normal CI does not package. The release workflow compiles the installer with release binaries
on a tag/manual dispatch and verifies that the expected setup file was created.

## Release procedure

The release workflow is `.github/workflows/release.yml`; it runs on tag pushes matching `v*`
and on `workflow_dispatch`. It creates a **draft** GitHub release and never publishes it
automatically.

1. Bump `[workspace.package] version` in `Cargo.toml` (for 0.5.1 it is already `0.5.1`) and
   refresh `Cargo.lock` with `cargo check --workspace` (or any Cargo build).
2. Update `README.md` / `docs` and `localdata/` notes if needed.
3. Commit and push to `main`.
4. Tag the commit and push the tag:

   ```bash
   git tag v0.5.1
   git push origin v0.5.1
   ```

   The workflow verifies that the tag equals `v` + the Cargo.toml version and fails on a
   mismatch. Alternatively run **Release** with `workflow_dispatch` from the matching commit;
   the workflow still derives the tag from `Cargo.toml` and creates it if needed.
5. Wait for the workflow to finish. It builds:

   - `Heterodyne-Setup-vX.Y.Z-x64.exe`
   - `Heterodyne-vX.Y.Z-windows-x64.zip`
   - `Heterodyne-vX.Y.Z-macos-arm64.dmg`
   - `SHA256SUMS`
   - `latest.json`

   The macOS bundle is ad-hoc signed before the DMG is created. On public repositories the
   workflow also attempts GitHub build provenance attestations; that step is non-blocking.
6. Review the draft release on GitHub (notes, checksums, assets) and publish it as a normal
   release. Drafts and pre-releases are not returned by `/releases/latest`, so the in-app
   update check cannot see them before publication. Do not mark a release as a pre-release
   unless you intend to hide it from the stable update channel.

`latest.json` is uploaded with a fixed asset name and is intended to be fetched from:

```
https://github.com/ameliip/heterodyne/releases/latest/download/latest.json
```

Its schema is:

```json
{
  "version": "0.5.1",
  "tag": "v0.5.1",
  "date": "2026-12-24",
  "html_url": "https://github.com/ameliip/heterodyne/releases/tag/v0.5.1",
  "notes": "...",
  "assets": {
    "setup_windows_x64": { "url": "...", "sha256": "..." },
    "portable_windows_x64": { "url": "...", "sha256": "..." },
    "dmg_macos_arm64": { "url": "...", "sha256": "..." }
  }
}
```

If a draft release already exists for the tag, the workflow fails instead of overwriting it:
delete the draft (or bump the version) and re-run.

## Update check in the app

The app performs a notify-only check on a background thread (using `curl`, which ships with
Windows 10+ and macOS) at startup, throttled to at most once every 24 hours by
`[update] last_checked_unix` in `heterodyne.toml`. It compares the manifest `version` with the
running version using semantic versioning, displays a banner with the available version and an
**Open release page** button, and never downloads, executes or installs anything. Network and
parsing errors are ignored silently. The top bar toggle **Updates: On/Off** (or
`[update] check_automatically = false`) disables the automatic check. Unit tests cover
manifest parsing, version comparison and throttling with fixtures and no network access.

## Install notes for users (unsigned builds)

These builds are not code-signed or notarized (no paid certificates are used):

- **Windows SmartScreen**: if a warning appears, choose **More info** and then **Run anyway**.
  Verify the downloaded file against `SHA256SUMS`:
  `Get-FileHash .\Heterodyne-Setup-vX.Y.Z-x64.exe -Algorithm SHA256`.
- **macOS Gatekeeper**: if Finder says the app cannot be opened, right-click (Control-click)
  `Heterodyne.app` and choose **Open**, or remove the quarantine attribute from the installed
  app: `xattr -dr com.apple.quarantine /Applications/Heterodyne.app`. Never disable Gatekeeper
  globally. Verify the DMG checksum with `shasum -a 256 Heterodyne-vX.Y.Z-macos-arm64.dmg`.

Future signing (Developer ID + notarization, Windows Authenticode) and silent auto-update
(Sparkle or equivalent) are intentionally out of scope for 0.5.1.

## Manual verification on Apple Silicon

The macOS UI parts cannot be run on the Windows development machine; verify them manually on a
Mac after opening the ad-hoc signed bundle:

- Finder and Dock show the icon; **Heterodyne > About Heterodyne** shows the icon and version.
- The menu bar has Heterodyne, Edit and Window menus with standard shortcuts. Test Edit actions
  in a text field (cut/copy/paste/select all/undo/redo), Hide/Hide Others/Show All, Quit
  (`Cmd+Q`), Minimize (`Cmd+M`), Zoom, Toggle Full Screen (`Ctrl+Cmd+F`) and Bring All to Front.
- Closing the window keeps the app in the Dock; clicking the Dock icon reopens it with a fresh
  idle workspace.
- In fullscreen, move the pointer to the top edge: the Close, Minimize and Exit Full Screen
  controls and the system menu bar must be usable.
- Edit a setting and close the window or quit; `heterodyne.toml` under
  `~/Library/Application Support/Heterodyne/` must be updated immediately.
- Recordings appear under `~/Library/Application Support/Heterodyne/recordings/` and event logs
  under `~/Library/Logs/Heterodyne/`.
