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
/// Recordings and destructive actions.
pub const ACCENT: u32 = 0xff5a4f;
/// Secondary VFO marker color.
pub const OTHER_VFO: u32 = 0xe0b040;
/// Locked TETRA cell.
pub const GREEN: u32 = 0x4ade80;
/// TETRA signal present but cell not yet identified; control channel and primary states.
pub const AMBER: u32 = 0xffc107;

/// VFO colors, in order: orange, magenta, red, light violet, salmon, amber; from the seventh
/// VFO they start again. Warm and violet hues, far from the waterfall scale (dark blue, blue,
/// teal, yellow, white).
pub const VFO_COLORS: [u32; 6] = [0xff8c42, 0xff4fd8, 0xff4d4d, 0xb388ff, 0xff9e9e, 0xd9822b];

/// Color of the VFO at `index` (0 = VFO 1): the same on its pill, marker and band.
pub fn vfo_color(index: usize) -> u32 {
    VFO_COLORS[index % VFO_COLORS.len()]
}

/// `color` (0xRRGGBB) with the given alpha (0 transparent, 255 opaque).
pub fn with_alpha(color: u32, alpha: u8) -> gpui_kit::Rgba {
    gpui_kit::rgba((color << 8) | u32::from(alpha))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vfo_colors_follow_the_order_and_start_again_from_the_seventh() {
        assert_eq!(vfo_color(0), 0xff8c42);
        assert_eq!(vfo_color(1), 0xff4fd8);
        assert_eq!(vfo_color(5), 0xd9822b);
        assert_eq!(vfo_color(6), vfo_color(0));
        assert_eq!(vfo_color(13), vfo_color(1));
    }

    #[test]
    fn with_alpha_keeps_the_color_and_sets_the_alpha() {
        assert_eq!(with_alpha(0xff8c42, 0x33), gpui_kit::rgba(0xff8c4233));
        assert_eq!(with_alpha(0x000000, 0xff), gpui_kit::rgba(0x000000ff));
    }
}
