//! Shared color constants for the UI.

/// Window and scope background.
pub const BACKGROUND: u32 = 0x0b0f14;
/// Panels, toolbar and bars.
pub const PANEL: u32 = 0x141b24;
/// Slightly raised surfaces such as table headers.
pub const SURFACE: u32 = 0x161b22;
/// Alternating table rows.
pub const SURFACE_ALT: u32 = 0x1a222c;
/// Grid lines and inactive button borders.
pub const GRID: u32 = 0x1c2530;
/// Primary text.
pub const TEXT: u32 = 0xc8d1dc;
/// Dimmed text, labels and hints.
pub const TEXT_DIM: u32 = 0x7a8696;
/// Spectrum trace and primary highlight.
pub const TRACE: u32 = 0x5fd7ff;
/// Active flows, decoded data and ongoing calls (SDR cyan).
pub const CYAN: u32 = 0x00bcd4;
/// Frequency digits of the segment-display-style editor (golden yellow).
pub const GOLD: u32 = 0xffc832;
/// Leading zeros of the frequency readout, de-emphasized in light gray.
pub const FREQ_ZERO: u32 = 0x9aa5b1;
/// Active VFO, recordings and destructive actions.
pub const ACCENT: u32 = 0xff5a4f;
/// Secondary VFO marker color.
pub const OTHER_VFO: u32 = 0xe0b040;
/// Locked TETRA cell.
pub const GREEN: u32 = 0x4ade80;
/// TETRA signal present but cell not yet identified; control channel and primary states.
pub const AMBER: u32 = 0xffc107;
