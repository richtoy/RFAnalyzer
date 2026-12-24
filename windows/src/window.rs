//! Start size and minimum size of the main window, adapted to the monitor it opens on.
//!
//! Windows remembers the un-maximized size of a window and goes back to it on "restore" and when a
//! maximized window is dragged by its title bar. A fixed 1600x950 (in units of the Windows display
//! scaling) doesn't fit on, for example, a 1920x1080 monitor at 125 or 150 %. eframe then cuts it to
//! exactly the size of the monitor, so "restore" gave a window that still covered the whole screen.
//! The fixed 900x600 minimum likewise took up most of such a screen and ruled out half-screen
//! snapping. So both are capped to a share of the monitor here.

use winit::dpi::{PhysicalPosition, PhysicalSize};

/// Window content size on a large enough monitor, in logical pixels (100 % scaling).
pub const PREFERRED: [f32; 2] = [1600.0, 950.0];
/// Smallest content size on a large enough monitor, in logical pixels.
pub const PREFERRED_MIN: [f32; 2] = [900.0, 600.0];
/// The start size takes at most this share of the monitor, so it is clearly smaller than maximized
/// and leaves room for the title bar and the taskbar.
const MAX_SHARE: f64 = 0.75;
/// The minimum size takes at most this share, so the window still snaps to half or a quarter of it.
const MIN_SHARE: f64 = 0.45;

/// `preferred` (logical pixels) in physical pixels, at most `share` of the monitor each way.
fn capped(preferred: [f32; 2], share: f64, monitor: (u32, u32), scale: f64) -> (u32, u32) {
    let cap = |want: f32, have: u32| (want as f64 * scale).min(have as f64 * share).round() as u32;
    (cap(preferred[0], monitor.0), cap(preferred[1], monitor.1))
}

/// Sets the start size and minimum size for the monitor the (still hidden) window is on, and
/// centres the window there. Leaves the window alone if the monitor is unknown.
pub fn fit_to_monitor(window: &winit::window::Window) {
    let Some(monitor) = window.current_monitor() else {
        return;
    };
    let (area, scale) = (monitor.size(), monitor.scale_factor());
    if area.width == 0 || area.height == 0 {
        return;
    }
    let size = capped(PREFERRED, MAX_SHARE, (area.width, area.height), scale);
    let min = capped(PREFERRED_MIN, MIN_SHARE, (area.width, area.height), scale);
    // the minimum first: the old one may be larger than the new size
    window.set_min_inner_size(Some(PhysicalSize::new(min.0, min.1)));
    let _ = window.request_inner_size(PhysicalSize::new(size.0, size.1));
    let origin = monitor.position();
    window.set_outer_position(PhysicalPosition::new(
        origin.x + (area.width - size.0) as i32 / 2,
        origin.y + (area.height - size.1) as i32 / 2,
    ));
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Common monitors: (width, height, display scaling).
    const MONITORS: [(u32, u32, f64); 7] = [
        (1366, 768, 1.0),
        (1920, 1080, 1.0),
        (1920, 1080, 1.25),
        (1920, 1080, 1.5),
        (2560, 1440, 1.5),
        (3840, 2160, 1.5),
        (3840, 2160, 3.0),
    ];

    #[test]
    fn start_size_is_clearly_smaller_than_the_monitor() {
        for (w, h, scale) in MONITORS {
            let size = capped(PREFERRED, MAX_SHARE, (w, h), scale);
            assert!(size.0 * 4 <= w * 3 + 4 && size.1 * 4 <= h * 3 + 4, "{w}x{h} at {scale}: {size:?}");
        }
    }

    #[test]
    fn minimum_size_allows_half_and_quarter_snapping() {
        for (w, h, scale) in MONITORS {
            let min = capped(PREFERRED_MIN, MIN_SHARE, (w, h), scale);
            assert!(min.0 < w / 2 && min.1 < h / 2, "{w}x{h} at {scale}: {min:?}");
        }
    }

    #[test]
    fn large_monitor_keeps_the_preferred_sizes() {
        assert_eq!(capped(PREFERRED, MAX_SHARE, (3840, 2160), 1.0), (1600, 950));
        assert_eq!(capped(PREFERRED_MIN, MIN_SHARE, (3840, 2160), 1.5), (1350, 900));
    }
}
