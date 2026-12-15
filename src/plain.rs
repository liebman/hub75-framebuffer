//! DMA-friendly framebuffer implementation for HUB75 LED panels.
//!
//! **Deprecated:** this threshold-frame layout is kept for legacy drivers
//! whose DMA can stream a single circular buffer but cannot raise interrupts.
//! New designs should use [`bitplane::plain`](crate::bitplane::plain), which
//! scales linearly with color depth instead of exponentially.
//!
//! This module provides a framebuffer implementation with memory
//! layout optimized for efficient transfer to HUB75 LED panels. The data is
//! structured for direct signal mapping, making it ideal for DMA transfers but
//! also suitable for programmatic transfer. It supports RGB color and brightness
//! control through multiple frames using Binary Code Modulation (BCM).
//!
//! # Hardware Requirements
//! This implementation can be used by any microcontroller that has a peripheral
//! capable of outputting a clock signal and 16 bits (though only 14 bits are
//! actually needed) in parallel. The data is structured to directly match the
//! HUB75 connector signals, making it suitable for various parallel output
//! peripherals.
//!
//! # Features
//! - Memory layout optimized for efficient data transfer
//! - Direct signal mapping to HUB75 connector signals
//! - Support for RGB color with brightness control
//! - Multiple frame buffers for Binary Code Modulation (BCM)
//! - Integration with embedded-graphics for easy drawing
//!
//! # Brightness Control
//! Brightness is controlled through Binary Code Modulation (BCM):
//! - The number of brightness levels is determined by the `BITS` parameter
//! - Each additional bit doubles the number of brightness levels
//! - More bits provide better brightness resolution but require more memory
//! - Memory usage grows exponentially with the number of bits: `(2^BITS)-1`
//!   frames
//! - Example: 8 bits = 256 levels, 4 bits = 16 levels
//!
//! # Memory Usage
//! The framebuffer's memory usage is determined by:
//! - Panel size (ROWS × COLS)
//! - Number of brightness bits (BITS)
//! - Memory grows exponentially with bits: `(2^BITS)-1` frames
//! - 16-bit entries provide direct signal mapping but use more memory
//!
//! # Example
//! ```rust,no_run
//! use embedded_graphics::pixelcolor::RgbColor;
//! use embedded_graphics::prelude::*;
//! use embedded_graphics::primitives::Circle;
//! use embedded_graphics::primitives::Rectangle;
//! use hub75_framebuffer::compute_frame_count;
//! use hub75_framebuffer::compute_rows;
//! use hub75_framebuffer::Color;
//! use hub75_framebuffer::plain::DmaFrameBuffer;
//! use embedded_graphics::primitives::PrimitiveStyle;
//!
//! // Create a framebuffer for a 64x32 panel with 3-bit color depth
//! const ROWS: usize = 32;
//! const COLS: usize = 64;
//! const BITS: u8 = 3; // Color depth (8 brightness levels, 7 frames)
//! const NROWS: usize = compute_rows(ROWS); // Number of rows per scan
//! const FRAME_COUNT: usize = compute_frame_count(BITS); // Number of frames for BCM
//!
//! let mut framebuffer = DmaFrameBuffer::<ROWS, COLS, NROWS, BITS, FRAME_COUNT>::new();
//!
//! // Draw a red rectangle
//! Rectangle::new(Point::new(10, 10), Size::new(20, 20))
//!     .into_styled(PrimitiveStyle::with_fill(Color::RED))
//!     .draw(&mut framebuffer)
//!     .unwrap();
//!
//! // Draw a blue circle
//! Circle::new(Point::new(40, 20), 10)
//!     .into_styled(PrimitiveStyle::with_fill(Color::BLUE))
//!     .draw(&mut framebuffer)
//!     .unwrap();
//! ```
//!
//! # Implementation Details
//! The framebuffer is organized to directly match the HUB75 connector signals:
//! - Each 16-bit word maps directly to the HUB75 control signals
//! - Color data (R, G, B) for two sub-pixels is stored in dedicated bits
//! - Control signals (output enable, latch, address) are mapped to specific
//!   bits
//! - Multiple frames are used to achieve Binary Code Modulation (BCM)
//! - DMA transfers the data directly to the panel without any transformation
//!
//! # HUB75 Signal Bit Mapping
//! Each 16-bit `Entry` represents the logic levels that will be driven onto the HUB75
//! bus during a single pixel-clock cycle. Every panel signal—apart from the clock
//! (`CLK`) itself—occupies a dedicated bit, allowing the word to be streamed via DMA
//! with zero run-time manipulation.
//!
//! ```text
//! default (ESP32 I2S / generic)          interstate75 (RP2040/RP2350 PIO)
//! 15 ─ Dummy2   (spare)                  15 ─ (spare)
//! 14 ─ B2       Blue  – lower half       14 ─ (spare)
//! 13 ─ G2       Green – lower half       13 ─ OE    Output-Enable / Blank
//! 12 ─ R2       Red   – lower half       12 ─ LAT   Latch / STB
//! 11 ─ B1       Blue  – upper half       11 ─ Dummy0 (spare)
//! 10 ─ G1       Green – upper half       10 ─ E     Row address
//!  9 ─ R1       Red   – upper half        9 ─ D     Row address
//!  8 ─ OE       Output-Enable / Blank      8 ─ C     Row address
//!  7 ─ Dummy1   (spare)                    7 ─ B     Row address
//!  6 ─ Dummy0   (spare)                    6 ─ A     Row address
//!  5 ─ LAT      Latch / STB                5 ─ B1    Blue  – lower half
//! 4-0 ─ A..E    Row address lines          4 ─ G1    Green – lower half
//!                                          3 ─ R1    Red   – lower half
//!                                          2 ─ B0    Blue  – upper half
//!                                          1 ─ G0    Green – upper half
//!                                          0 ─ R0    Red   – upper half
//! ```
//!
//! The board-specific layout is selected by the `interstate75` feature; see
//! [`crate::pinmap`].
//!
//! The pixel clock is generated by the peripheral that owns the DMA stream and
//! is therefore **not** part of the 16-bit word stored in the framebuffer.
//!
//! # Binary Code Modulation (BCM) Frames
//! Brightness is achieved with Binary-Code-Modulation as outlined in
//! <https://www.batsocks.co.uk/readme/art_bcm_1.htm>. For a colour depth of
//! `BITS`, the driver allocates `FRAME_COUNT = 2^BITS - 1` frames. Frame *n*
//! (0-based) is displayed for a duration proportional to `2^n`, mirroring the
//! weight of that bit in a binary number.
//!
//! When a pixel is written its 8-bit RGB components are compared against a
//! per-frame threshold:
//!
//! ```text
//! brightness_step = 256 / 2^BITS
//! threshold_n     = (n + 1) * brightness_step
//! ```
//!
//! If a channel's value is greater than or equal to `threshold_n` the
//! corresponding colour bit is set in frame *n*. Streaming the frames from the
//! least-significant (shortest) to the most-significant (longest) time-slot
//! produces the correct 8-bit brightness while keeping the refresh routine
//! trivial.
//!
//! # Runtime brightness
//!
//! Dimming narrows the active span at run time via [`BrightnessControl`] and
//! `set_oe_window()`, rewriting only the `OE` bits of every frame's pixel
//! entries, so the threshold levels are unchanged and brightness scales
//! linearly. A change costs `FRAME_COUNT × NROWS × COLS` updates on these
//! layouts.
//!
//! # Safety
//! This implementation uses unsafe code for DMA operations. The framebuffer
//! must be properly aligned in memory and the DMA configuration must match the
//! buffer layout.

use core::convert::Infallible;

use crate::{
    brightness_to_window, map_row_index, slot_addresses, window_to_brightness, BcmLenReps,
    BrightnessControl, FrameBuffer, FrameBufferOperations, MutableFrameBuffer, OeWindow,
    BCM_SEQUENCE_CAPACITY,
};
use bitfield::bitfield;
use embedded_graphics::pixelcolor::RgbColor;
use embedded_graphics::prelude::Point;

use super::Color;
#[cfg(feature = "tail-closes-latch")]
use crate::pinmap::ADDR_MASK;
use crate::pinmap::PINMAP;
use crate::pinmap::{
    ADDR_SHIFT, COLOR0_MASK, COLOR0_SHIFT, COLOR1_MASK, COLOR1_SHIFT, COLOR_MASK, LATCH_BIT, OE_BIT,
};
use crate::INTER_ROW_BLANK;

// NOTE: this module's default OE polarity is the opposite of `bitplane::plain`
// (active-high by default here); see the `invert-oe` feature. Only the bit
// position (`pinmap::OE_BIT`) is shared, never the level.
#[cfg(not(feature = "invert-oe"))]
const OE_ACTIVE: u16 = OE_BIT;
#[cfg(not(feature = "invert-oe"))]
const OE_BLANK: u16 = 0;

#[cfg(feature = "invert-oe")]
const OE_ACTIVE: u16 = 0;
#[cfg(feature = "invert-oe")]
const OE_BLANK: u16 = OE_BIT;

/// Usable on-time of a pixel row in this layout, in pixel clocks.
///
/// The latch rides in the pixel stream as the final entry and is always
/// blanked, so the span stops short of `COLS` (one column plus the `lead-blank-*`
/// and `trail-blank-*` delays). Every plane shares it, so it is also
/// `OE_WINDOW_FULL`.
#[inline]
const fn span<const COLS: usize>() -> usize {
    let (lo, hi) = crate::oe_span(COLS, true, true, true);
    hi - lo
}

/// The `[start, end)` window lit for a given `OE` setting.
///
/// The latch rides in the pixel stream as the final entry and is always
/// blanked, so the span stops one column short of `COLS`. The window is scaled
/// into that span and centred in it, so it can never reach the blanked columns.
/// `OE_WINDOW_FULL` yields the full-brightness span.
#[inline]
const fn oe_window<const COLS: usize>(setting: crate::OeWindow) -> (usize, usize) {
    let (lo, hi) = crate::oe_span(COLS, true, true, true);
    crate::oe_window_range(lo, hi, crate::oe_window_width(setting, hi - lo, hi - lo))
}

/// Creates a pre-computed data template for a row with the specified address.
/// This template contains all the timing and control signals but no pixel data.
/// The address remains constant across all entries (including the latch pixel)
/// so that the address change is deferred to the first pixel of the next row.
///
/// `setting` is the runtime `OE` window folded into the template
/// (`OE_WINDOW_FULL` = full brightness).
#[allow(clippy::absurd_extreme_comparisons)]
#[inline]
const fn make_data_template<const COLS: usize>(
    addr: u8,
    setting: crate::OeWindow,
) -> [Entry; COLS] {
    let mut data = [Entry::new(); COLS];
    // Hoisted out of the loop: the window is constant for the whole row.
    let (start, end) = oe_window::<COLS>(setting);
    let mut i = 0;

    while i < COLS {
        let mut entry = Entry::new();
        entry.0 = ((addr as u16) << ADDR_SHIFT) | OE_BLANK;

        if i == COLS - 1 {
            entry.0 |= LATCH_BIT;
        } else if i >= start && i < end {
            entry.0 = (entry.0 & !OE_BIT) | OE_ACTIVE;
        }

        data[map_index(i)] = entry;
        i += 1;
    }

    data
}

bitfield! {
    /// A 16-bit word representing the HUB75 control signals for a single pixel.
    ///
    /// This structure directly maps to the HUB75 connector signals:
    /// - RGB color data for two sub-pixels (color0 and color1)
    /// - Panel control signals (output enable, latch, address)
    /// - Spare bits for timing alignment
    ///
    /// The exact bit positions are selected per board by [`crate::pinmap`] and
    /// consumed by a single `bitfield!` definition, so the accessors can never
    /// drift out of sync with the DMA templates.
    #[derive(Clone, Copy, Default, PartialEq)]
    #[repr(transparent)]
    struct Entry(u16);
    dummy2, set_dummy2: PINMAP.spare[2];
    blu2, set_blu2: PINMAP.blu1;
    grn2, set_grn2: PINMAP.grn1;
    red2, set_red2: PINMAP.red1;
    blu1, set_blu1: PINMAP.blu0;
    grn1, set_grn1: PINMAP.grn0;
    red1, set_red1: PINMAP.red0;
    output_enable, set_output_enable: PINMAP.oe;
    dummy1, set_dummy1: PINMAP.spare[1];
    dummy0, set_dummy0: PINMAP.spare[0];
    latch, set_latch: PINMAP.latch;
    addr, set_addr: PINMAP.addr_msb(), PINMAP.addr_lsb;
}

impl core::fmt::Debug for Entry {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_tuple("Entry")
            .field(&format_args!("{:#x}", self.0))
            .finish()
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for Entry {
    fn format(&self, f: defmt::Formatter) {
        defmt::write!(f, "Entry({=u16:#x})", self.0);
    }
}

impl Entry {
    const fn new() -> Self {
        Self(OE_BLANK)
    }

    /// Drives the `OE` bit to the active/blank level, leaving every other bit
    /// (colour, address, latch) untouched.
    #[inline]
    const fn set_oe_active(&mut self, active: bool) {
        self.0 = (self.0 & !OE_BIT) | if active { OE_ACTIVE } else { OE_BLANK };
    }

    // Optimized color bit manipulation methods. The bit positions/masks come
    // from `crate::pinmap` so they follow the selected board layout.
    #[inline]
    fn set_color0_bits(&mut self, bits: u8) {
        let bits16 = u16::from(bits) << COLOR0_SHIFT;
        self.0 = (self.0 & !COLOR0_MASK) | (bits16 & COLOR0_MASK);
    }

    #[inline]
    fn set_color1_bits(&mut self, bits: u8) {
        let bits16 = u16::from(bits) << COLOR1_SHIFT;
        self.0 = (self.0 & !COLOR1_MASK) | (bits16 & COLOR1_MASK);
    }
}

/// Represents a single row of pixels in the framebuffer.
///
/// Each row contains a fixed number of columns (`COLS`) and manages the timing
/// and control signals for the HUB75 panel. The row handles:
/// - Output enable timing to prevent ghosting
/// - Latch signal generation for row updates
/// - Row address management
/// - Color data for both sub-pixels
#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(C)]
struct Row<const COLS: usize> {
    data: [Entry; COLS],
    gap: [Entry; INTER_ROW_BLANK],
}

const fn map_index(i: usize) -> usize {
    #[cfg(feature = "esp32-ordering")]
    {
        i ^ 1
    }
    #[cfg(not(feature = "esp32-ordering"))]
    {
        i
    }
}

impl<const COLS: usize> Default for Row<COLS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const COLS: usize> Row<COLS> {
    pub const fn new() -> Self {
        Self {
            data: [Entry::new(); COLS],
            gap: [Entry::new(); INTER_ROW_BLANK],
        }
    }

    fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        let ptr = dst.as_mut_ptr();
        // SAFETY: `dst` points to uninitialized storage for a `Row`, and every
        // field is written before the reference is returned.
        unsafe {
            let data = core::ptr::addr_of_mut!((*ptr).data).cast::<Entry>();
            let mut i = 0;
            while i < COLS {
                data.add(i).write(Entry::new());
                i += 1;
            }
            let gap = core::ptr::addr_of_mut!((*ptr).gap).cast::<Entry>();
            let mut i = 0;
            // INTER_ROW_BLANK is 0 unless an inter-row-blank-* feature is enabled.
            #[allow(clippy::absurd_extreme_comparisons)]
            while i < INTER_ROW_BLANK {
                gap.add(i).write(Entry::new());
                i += 1;
            }
            &mut *ptr
        }
    }

    pub const fn format(&mut self, prev_addr: u8, setting: crate::OeWindow) {
        let template = make_data_template::<COLS>(prev_addr, setting);
        let mut i = 0;
        while i < COLS {
            self.data[i] = template[i];
            i += 1;
        }

        let gap_val = ((prev_addr as u16) << ADDR_SHIFT) | OE_BLANK;
        let mut i = 0;
        // INTER_ROW_BLANK is 0 unless an inter-row-blank-* feature is enabled.
        #[allow(clippy::absurd_extreme_comparisons)]
        while i < INTER_ROW_BLANK {
            self.gap[i].0 = gap_val;
            i += 1;
        }
    }

    /// Fast clear method that preserves timing/control bits while clearing pixel data.
    /// Uses bulk memory operations for maximum performance.
    #[inline]
    pub fn clear_colors(&mut self) {
        // Clear the colour bits while preserving timing/control bits.
        const COLOR_CLEAR_MASK: u16 = !COLOR_MASK;

        for entry in &mut self.data {
            entry.0 &= COLOR_CLEAR_MASK;
        }
    }

    #[inline]
    pub fn set_color0(&mut self, col: usize, r: bool, g: bool, b: bool) {
        let bits = (u8::from(b) << 2) | (u8::from(g) << 1) | u8::from(r);
        let col = map_index(col);
        self.data[col].set_color0_bits(bits);
    }

    #[inline]
    pub fn set_color1(&mut self, col: usize, r: bool, g: bool, b: bool) {
        let bits = (u8::from(b) << 2) | (u8::from(g) << 1) | u8::from(r);
        let col = map_index(col);
        self.data[col].set_color1_bits(bits);
    }

    /// Rewrites only the `OE` bit of this row's pixel entries.
    ///
    /// Colour, address and latch bits and the inter-row gap are untouched.
    /// `OE_WINDOW_FULL` restores the full-brightness template.
    #[inline]
    const fn apply_oe_window(&mut self, setting: crate::OeWindow) {
        // Hoisted out of the loop: the window is constant for the whole row.
        let (start, end) = oe_window::<COLS>(setting);
        let mut i = 0;
        while i < COLS {
            self.data[map_index(i)].set_oe_active(i >= start && i < end);
            i += 1;
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
#[repr(C)]
struct Frame<const ROWS: usize, const COLS: usize, const NROWS: usize> {
    rows: [Row<COLS>; NROWS],
}

impl<const ROWS: usize, const COLS: usize, const NROWS: usize> Frame<ROWS, COLS, NROWS> {
    pub const fn new() -> Self {
        Self {
            rows: [Row::new(); NROWS],
        }
    }

    fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        let ptr = dst.as_mut_ptr();
        // SAFETY: `dst` points to uninitialized storage for a `Frame`, and all
        // rows are initialized below.
        unsafe {
            let rows = core::ptr::addr_of_mut!((*ptr).rows).cast::<Row<COLS>>();
            crate::init_array_in_place(rows, NROWS, |slot| {
                Row::init_in_place(slot);
            });
            &mut *ptr
        }
    }

    pub const fn format(&mut self, setting: crate::OeWindow) {
        let mut slot = 0;
        while slot < NROWS {
            let (prev_addr, _) = slot_addresses::<NROWS>(slot);
            self.rows[slot].format(prev_addr, setting);
            slot += 1;
        }
    }

    /// Fast clear method that preserves timing/control bits while clearing pixel data.
    #[inline]
    pub fn clear_colors(&mut self) {
        for row in &mut self.rows {
            row.clear_colors();
        }
    }

    /// Applies the runtime `OE` window to every row of this frame.
    #[inline]
    const fn apply_oe_window(&mut self, setting: crate::OeWindow) {
        let mut slot = 0;
        while slot < NROWS {
            self.rows[slot].apply_oe_window(setting);
            slot += 1;
        }
    }

    #[inline]
    pub fn set_pixel(&mut self, y: usize, x: usize, red: bool, green: bool, blue: bool) {
        let row_idx = map_row_index::<NROWS>(if y < NROWS { y } else { y - NROWS });
        let row = &mut self.rows[row_idx];
        if y < NROWS {
            row.set_color0(x, red, green, blue);
        } else {
            row.set_color1(x, red, green, blue);
        }
    }
}

impl<const ROWS: usize, const COLS: usize, const NROWS: usize> Default
    for Frame<ROWS, COLS, NROWS>
{
    fn default() -> Self {
        Self::new()
    }
}

/// All BCM frames for this framebuffer, optionally followed by a tail word
/// (see the `tail-closes-latch` feature).
#[derive(Copy, Clone, Debug, PartialEq)]
#[repr(C)]
struct FrameData<const ROWS: usize, const COLS: usize, const NROWS: usize, const FRAME_COUNT: usize>
{
    frames: [Frame<ROWS, COLS, NROWS>; FRAME_COUNT],
    #[cfg(all(feature = "tail-closes-latch", feature = "esp32-ordering"))]
    padding: Entry,
    #[cfg(feature = "tail-closes-latch")]
    tail: Entry,
}

impl<const ROWS: usize, const COLS: usize, const NROWS: usize, const FRAME_COUNT: usize>
    FrameData<ROWS, COLS, NROWS, FRAME_COUNT>
{
    const fn new() -> Self {
        Self {
            frames: [Frame::new(); FRAME_COUNT],
            #[cfg(all(feature = "esp32-ordering", feature = "tail-closes-latch"))]
            padding: Entry::new(),
            #[cfg(feature = "tail-closes-latch")]
            tail: Entry::new(),
        }
    }

    fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        let ptr = dst.as_mut_ptr();
        // SAFETY: `dst` points to uninitialized storage for a `FrameData`; all
        // frames and optional trailer entries are initialized below.
        unsafe {
            let frames = core::ptr::addr_of_mut!((*ptr).frames).cast::<Frame<ROWS, COLS, NROWS>>();
            crate::init_array_in_place(frames, FRAME_COUNT, |slot| {
                Frame::init_in_place(slot);
            });
            #[cfg(feature = "tail-closes-latch")]
            {
                core::ptr::addr_of_mut!((*ptr).tail).write(Entry::new());
                #[cfg(feature = "esp32-ordering")]
                core::ptr::addr_of_mut!((*ptr).padding).write(Entry::new());
            }
            &mut *ptr
        }
    }
}

/// DMA-compatible framebuffer for HUB75 LED panels.
///
/// This is a framebuffer implementation that:
/// - Manages multiple frames for Binary Code Modulation (BCM)
/// - Provides DMA-compatible memory layout
/// - Implements the embedded-graphics `DrawTarget` trait
///
/// # Type Parameters
/// - `ROWS`: Total number of rows in the panel
/// - `COLS`: Number of columns in the panel
/// - `NROWS`: Number of rows per scan (typically half of ROWS)
/// - `BITS`: Color depth (1-8 bits)
/// - `FRAME_COUNT`: Number of frames used for Binary Code Modulation
///
/// # Helper Functions
/// Use these functions to compute the correct values:
/// - `esp_hub75::compute_frame_count(BITS)`: Computes the required number of
///   frames
/// - `esp_hub75::compute_rows(ROWS)`: Computes the number of rows per scan
///
/// # Memory Layout
/// The buffer is aligned to ensure efficient DMA transfers and contains:
/// - A 64-bit alignment field
/// - An array of frames, each containing the full panel data
#[derive(Copy, Clone)]
#[repr(C)]
pub struct DmaFrameBuffer<
    const ROWS: usize,
    const COLS: usize,
    const NROWS: usize,
    const BITS: u8,
    const FRAME_COUNT: usize,
> {
    _align: u64,
    data: FrameData<ROWS, COLS, NROWS, FRAME_COUNT>,
    /// Runtime `OE` window: raw clocks or a normalized level (the initial value,
    /// full brightness). Reused by `format()` so re-initialising keeps it.
    oe: OeWindow,
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > Default for DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    fn default() -> Self {
        Self::new()
    }
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    const fn validate() {
        assert!(BITS <= 8);
        assert!(COLS <= u32::MAX as usize, "COLS must fit in u32");
        #[cfg(feature = "esp32-ordering")]
        assert!(
            COLS.is_multiple_of(2),
            "esp32-ordering feature requires COLS to be even"
        );
    }
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > crate::InitInPlace for DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    #[allow(clippy::used_underscore_binding)]
    fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        Self::validate();
        let ptr = dst.as_mut_ptr();
        // SAFETY: `dst` points to uninitialized storage for a `DmaFrameBuffer`;
        // `_align`, `data`, and `oe` are all initialized before `format()`, and
        // `&mut *ptr` is only created after every field is initialized.
        unsafe {
            core::ptr::addr_of_mut!((*ptr)._align).write(0u64);
            let data = core::ptr::addr_of_mut!((*ptr).data)
                .cast::<core::mem::MaybeUninit<FrameData<ROWS, COLS, NROWS, FRAME_COUNT>>>();
            FrameData::init_in_place(&mut *data);
            core::ptr::addr_of_mut!((*ptr).oe).write(OeWindow::Level(255));
            let fb = &mut *ptr;
            fb.format();
            fb
        }
    }
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    /// Create a new, ready-to-use framebuffer.
    ///
    /// This creates a new framebuffer and automatically formats it with proper timing signals.
    /// The framebuffer is immediately ready for pixel operations and DMA transfers.
    ///
    /// # Panics
    ///
    /// Panics if `BITS` is greater than 8, as only 1-8 bit color depths are
    /// supported. With the `esp32-ordering` feature, also panics if `COLS` is
    /// not even (the ESP32's byte-order swap requires an even column count).
    ///
    /// # Example
    /// ```rust,no_run
    /// use hub75_framebuffer::{Color,plain::DmaFrameBuffer,compute_rows,compute_frame_count};
    ///
    /// const ROWS: usize = 32;
    /// const COLS: usize = 64;
    /// const BITS: u8 = 3; // Color depth (8 brightness levels, 7 frames)
    /// const NROWS: usize = compute_rows(ROWS); // Number of rows per scan
    /// const FRAME_COUNT: usize = compute_frame_count(BITS); // Number of frames for BCM
    ///
    /// let mut framebuffer = DmaFrameBuffer::<ROWS, COLS, NROWS, BITS, FRAME_COUNT>::new();
    /// // No need to call format() - framebuffer is ready to use!
    /// ```
    ///
    /// # Memory placement (⚠️ large buffer)
    ///
    /// This framebuffer is an inline array: one 16-bit word per pixel
    /// clock per frame, for `(2^BITS)-1` frames. For a 64×64 panel at
    /// 3-bit depth that is already tens of kilobytes, and it grows
    /// exponentially with `BITS`. Binding it to a task-local `let` places
    /// the whole buffer on the task stack, which can overflow a small
    /// embedded stack (fine if the stack is large enough).
    ///
    /// For embedded use, give the mutable framebuffer a `'static` home that
    /// hands out `&'static mut`: use `static_cell::ConstStaticCell::new(Self::new())`
    /// for a compile-time image, or `StaticCell::new()` with
    /// [`Self::init_in_place`] for `.bss` storage without a flash image.
    /// Never use `static mut`. See the crate-level **Memory placement**
    /// section for worked examples.
    #[must_use]
    pub const fn new() -> Self {
        Self::validate();

        let mut instance = Self {
            _align: 0,
            data: FrameData::new(),
            oe: OeWindow::Level(255),
        };

        instance.format();
        instance
    }

    /// Creates a framebuffer directly in `dst` without a stack temporary.
    ///
    /// This is the `.bss`-friendly counterpart to [`Self::new`]: it writes
    /// every field directly into the supplied storage, then runs the normal
    /// formatting pass, so the result is identical to `Self::new()` without
    /// ever materialising a framebuffer-sized value on the stack.
    ///
    /// The call is safe; the raw-pointer writes are internal to the crate.
    ///
    /// # Panics
    /// Panics under the same conditions as [`Self::new`].
    ///
    /// # Example
    /// ```rust,no_run
    /// use hub75_framebuffer::plain::DmaFrameBuffer;
    /// use static_cell::StaticCell;
    ///
    /// type Fb = DmaFrameBuffer<32, 64, 16, 3, 7>;
    /// static FB: StaticCell<Fb> = StaticCell::new();
    /// let fb = Fb::init_in_place(FB.uninit());
    /// ```
    #[must_use]
    pub fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        <Self as crate::InitInPlace>::init_in_place(dst)
    }

    /// Returns the number of BCM chunks in this framebuffer (always 1 for
    /// single-plane framebuffers — the entire buffer is one contiguous chunk).
    #[must_use]
    #[deprecated(since = "0.11.0", note = "use BCM_SEQUENCE instead")]
    pub const fn bcm_chunk_count() -> usize {
        1
    }

    /// Returns the byte size of one BCM chunk (for single-plane framebuffers
    /// this equals the total DMA buffer size including the tail word, since BCM
    /// weighting is baked in).
    #[must_use]
    #[deprecated(since = "0.11.0", note = "use BCM_SEQUENCE instead")]
    pub const fn bcm_chunk_bytes() -> usize {
        core::mem::size_of::<FrameData<ROWS, COLS, NROWS, FRAME_COUNT>>()
    }

    /// Perform full formatting of the framebuffer with timing and control signals.
    ///
    /// This sets up all the timing and control signals needed for proper HUB75 operation.
    /// This is automatically called by `new()`, so you typically don't need to call this
    /// unless you want to completely reinitialize the framebuffer.
    ///
    /// # Example
    /// ```rust,no_run
    /// use hub75_framebuffer::{Color,plain::DmaFrameBuffer,compute_rows,compute_frame_count};
    ///
    /// const ROWS: usize = 32;
    /// const COLS: usize = 64;
    /// const BITS: u8 = 3; // Color depth (8 brightness levels, 7 frames)
    /// const NROWS: usize = compute_rows(ROWS); // Number of rows per scan
    /// const FRAME_COUNT: usize = compute_frame_count(BITS); // Number of frames for BCM
    ///
    /// let mut framebuffer = DmaFrameBuffer::<ROWS, COLS, NROWS, BITS, FRAME_COUNT>::new();
    /// framebuffer.format(); // Reinitialize if needed
    /// ```
    /// The current [`BrightnessControl`] window is folded into the same pass, so
    /// re-initialising never resets the brightness to full.
    #[inline]
    pub const fn format(&mut self) {
        let setting = self.oe;
        let mut i = 0;
        while i < FRAME_COUNT {
            self.data.frames[i].format(setting);
            i += 1;
        }
        #[cfg(feature = "tail-closes-latch")]
        {
            self.data.tail.0 = ADDR_MASK | OE_BLANK;
        }
        #[cfg(all(feature = "esp32-ordering", feature = "tail-closes-latch"))]
        {
            self.data.padding.0 = ADDR_MASK | OE_BLANK;
        }
    }

    /// Sets the `OE` window in pixel clocks, measured out of
    /// [`Self::OE_WINDOW_FULL`]: `0` = dark, `1` = dimmest, `OE_WINDOW_FULL` =
    /// full brightness.
    ///
    /// Only the `OE` bit of every pixel entry is rewritten — colour bits, row
    /// addresses, the blanking delays, the inter-row gap and any tail word are
    /// all preserved, and drawing or erasing afterwards leaves the window in
    /// place. The window is scaled into each plane, so every bit-plane is dimmed
    /// by the same fraction and colour balance is preserved.
    ///
    /// Values above [`Self::OE_WINDOW_FULL`] are clamped to it, and
    /// `OE_WINDOW_FULL` reproduces the full-brightness template bit for bit. The
    /// call is absolute and idempotent: applying the same window twice is free.
    ///
    /// # Concurrency
    ///
    /// This takes `&mut self`, so the framebuffer must not be streamed by DMA
    /// while it runs — apply the window to the hidden buffer of a
    /// double-buffered pair, then swap. See [`BrightnessControl`].
    #[inline]
    pub fn set_oe_window(&mut self, on_clocks: usize) {
        let full = span::<COLS>();
        let on_clocks = if on_clocks > full { full } else { on_clocks };
        self.set_setting(OeWindow::Clocks(on_clocks as u32));
    }

    /// Raw `OE` window currently in effect, in pixel clocks.
    #[must_use]
    #[inline]
    pub const fn oe_window(&self) -> usize {
        match self.oe {
            OeWindow::Clocks(on_clocks) => on_clocks as usize,
            OeWindow::Level(level) => brightness_to_window(level, span::<COLS>()),
        }
    }

    /// Window, in pixel clocks, at which the panel reaches full brightness.
    ///
    /// Equal to [`BrightnessControl::OE_WINDOW_FULL`]; provided so the inherent
    /// API is usable without importing the trait. Any `set_oe_window()` value at
    /// or above it renders identically.
    #[must_use]
    #[inline]
    pub const fn oe_window_full() -> usize {
        span::<COLS>()
    }

    /// Sets the **normalized** brightness: `0` = dark, `255` = full.
    ///
    /// Each plane row lights `level`/255 of its usable on-time, so the whole
    /// image is scaled by the same fraction: colour balance is preserved even
    /// when the planes' active spans differ, and the full `0..=255` range stays
    /// usable when `lead-blank-*` / `trail-blank-*` shrink the span below
    /// `COLS`. Brightness is linear in duty cycle; see [`BrightnessControl`]
    /// for the double-buffering contract and the gamma caveat.
    #[inline]
    pub fn set_brightness(&mut self, level: u8) {
        self.set_setting(OeWindow::Level(level));
    }

    /// Normalized brightness level currently in effect.
    #[must_use]
    #[inline]
    pub const fn brightness(&self) -> u8 {
        match self.oe {
            OeWindow::Level(level) => level,
            OeWindow::Clocks(on_clocks) => window_to_brightness(on_clocks as usize, span::<COLS>()),
        }
    }

    /// Stores `setting` and repaints the `OE` bits of every plane row.
    #[inline]
    fn set_setting(&mut self, setting: OeWindow) {
        if self.oe == setting {
            return;
        }
        self.oe = setting;

        for frame in &mut self.data.frames {
            frame.apply_oe_window(setting);
        }
    }

    /// Fast erase operation that clears all pixel data while preserving timing signals.
    ///
    /// This is much faster than `format()` when you just want to clear the display
    /// since it preserves all the timing and control signals that are already set up.
    /// Use this for clearing between frames or when you want to start drawing fresh content.
    ///
    /// # Example
    /// ```rust,no_run
    /// use hub75_framebuffer::{Color,plain::DmaFrameBuffer,compute_rows,compute_frame_count};
    ///
    /// const ROWS: usize = 32;
    /// const COLS: usize = 64;
    /// const BITS: u8 = 3; // Color depth (8 brightness levels, 7 frames)
    /// const NROWS: usize = compute_rows(ROWS); // Number of rows per scan
    /// const FRAME_COUNT: usize = compute_frame_count(BITS); // Number of frames for BCM
    ///
    /// let mut framebuffer = DmaFrameBuffer::<ROWS, COLS, NROWS, BITS, FRAME_COUNT>::new();
    /// framebuffer.erase();
    /// ```
    #[inline]
    pub fn erase(&mut self) {
        for frame in &mut self.data.frames {
            frame.clear_colors();
        }
    }

    /// Set a pixel in the framebuffer.
    /// # Example
    /// ```rust,no_run
    /// use hub75_framebuffer::{Color,plain::DmaFrameBuffer,compute_rows,compute_frame_count};
    /// use embedded_graphics::prelude::*;
    ///
    /// const ROWS: usize = 32;
    /// const COLS: usize = 64;
    /// const BITS: u8 = 3; // Color depth (8 brightness levels, 7 frames)
    /// const NROWS: usize = compute_rows(ROWS); // Number of rows per scan
    /// const FRAME_COUNT: usize = compute_frame_count(BITS); // Number of frames for BCM
    ///
    /// let mut framebuffer = DmaFrameBuffer::<ROWS, COLS, NROWS, BITS, FRAME_COUNT>::new();
    /// framebuffer.set_pixel(Point::new(10, 10), Color::RED);
    /// ```
    pub fn set_pixel(&mut self, p: Point, color: Color) {
        if p.x < 0 || p.y < 0 {
            return;
        }
        self.set_pixel_internal(p.x as usize, p.y as usize, color);
    }

    #[inline]
    fn frames_on(v: u8) -> usize {
        // v / brightness_step but the compiler resolves the shift at build-time
        (v as usize) >> (8 - BITS)
    }

    #[inline]
    fn set_pixel_internal(&mut self, x: usize, y: usize, color: Color) {
        if x >= COLS || y >= ROWS {
            return;
        }

        // Early exit for black pixels - common in UI backgrounds
        // Only enabled when skip-black-pixels feature is active
        #[cfg(feature = "skip-black-pixels")]
        if color == Color::BLACK {
            return;
        }

        // Pre-compute how many frames each channel should be on
        let red_frames = Self::frames_on(color.r());
        let green_frames = Self::frames_on(color.g());
        let blue_frames = Self::frames_on(color.b());

        // Set the pixel in all frames based on pre-computed frame counts
        for (frame_idx, frame) in self.data.frames.iter_mut().enumerate() {
            frame.set_pixel(
                y,
                x,
                frame_idx < red_frames,
                frame_idx < green_frames,
                frame_idx < blue_frames,
            );
        }
    }
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > FrameBufferOperations for DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    #[inline]
    fn erase(&mut self) {
        DmaFrameBuffer::<ROWS, COLS, NROWS, BITS, FRAME_COUNT>::erase(self);
    }

    #[inline]
    fn set_pixel(&mut self, p: Point, color: Color) {
        DmaFrameBuffer::<ROWS, COLS, NROWS, BITS, FRAME_COUNT>::set_pixel(self, p, color);
    }
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > embedded_graphics::prelude::OriginDimensions
    for DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    fn size(&self) -> embedded_graphics::prelude::Size {
        embedded_graphics::prelude::Size::new(COLS as u32, ROWS as u32)
    }
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > embedded_graphics::prelude::OriginDimensions
    for &mut DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    fn size(&self) -> embedded_graphics::prelude::Size {
        embedded_graphics::prelude::Size::new(COLS as u32, ROWS as u32)
    }
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > embedded_graphics::draw_target::DrawTarget
    for DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    type Color = Color;

    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = embedded_graphics::Pixel<Self::Color>>,
    {
        for pixel in pixels {
            if pixel.0.x < 0 || pixel.0.y < 0 {
                continue;
            }
            self.set_pixel_internal(pixel.0.x as usize, pixel.0.y as usize, pixel.1);
        }
        Ok(())
    }
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > core::fmt::Debug for DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let brightness_step = 1 << (8 - BITS);
        let size = core::mem::size_of::<FrameData<ROWS, COLS, NROWS, FRAME_COUNT>>();
        f.debug_struct("DmaFrameBuffer")
            .field("size", &size)
            .field("frame_count", &self.data.frames.len())
            .field("frame_size", &core::mem::size_of_val(&self.data.frames[0]))
            .field("brightness_step", &&brightness_step)
            .field("oe_window", &self.oe_window())
            .field("brightness", &self.brightness())
            .finish_non_exhaustive()
    }
}

#[cfg(feature = "defmt")]
impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > defmt::Format for DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    fn format(&self, f: defmt::Formatter) {
        let brightness_step = 1 << (8 - BITS);
        defmt::write!(
            f,
            "DmaFrameBuffer<{}, {}, {}, {}, {}>",
            ROWS,
            COLS,
            NROWS,
            BITS,
            FRAME_COUNT
        );
        defmt::write!(
            f,
            " size: {}",
            core::mem::size_of::<FrameData<ROWS, COLS, NROWS, FRAME_COUNT>>()
        );
        defmt::write!(
            f,
            " frame_size: {}",
            core::mem::size_of_val(&self.data.frames[0])
        );
        defmt::write!(f, " brightness_step: {}", brightness_step);
        defmt::write!(f, " oe_window: {}", self.oe_window());
        defmt::write!(f, " brightness: {}", self.brightness());
    }
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > FrameBuffer for DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    type Word = u16;

    const BCM_SEQUENCE: [BcmLenReps; BCM_SEQUENCE_CAPACITY] = {
        let mut seq = [BcmLenReps::ZERO; BCM_SEQUENCE_CAPACITY];
        seq[0] = BcmLenReps {
            len: core::mem::size_of::<FrameData<ROWS, COLS, NROWS, FRAME_COUNT>>(),
            reps: 1,
        };
        seq
    };

    const BCM_SEQUENCE_LEN: usize = 1;

    const BCM_SEQUENCE_COUNT: usize = 1;

    fn bcm_segment_ptr(&self, index: usize) -> *const u8 {
        assert!(index == 0, "threshold DmaFrameBuffer has only 1 segment");
        (&raw const self.data).cast::<u8>()
    }
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > MutableFrameBuffer for DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
}

impl<
        const ROWS: usize,
        const COLS: usize,
        const NROWS: usize,
        const BITS: u8,
        const FRAME_COUNT: usize,
    > BrightnessControl for DmaFrameBuffer<ROWS, COLS, NROWS, BITS, FRAME_COUNT>
{
    const OE_WINDOW_FULL: usize = span::<COLS>();

    #[inline]
    fn oe_window(&self) -> usize {
        DmaFrameBuffer::<ROWS, COLS, NROWS, BITS, FRAME_COUNT>::oe_window(self)
    }

    #[inline]
    fn set_oe_window(&mut self, on_clocks: usize) {
        DmaFrameBuffer::<ROWS, COLS, NROWS, BITS, FRAME_COUNT>::set_oe_window(self, on_clocks);
    }

    #[inline]
    fn brightness(&self) -> u8 {
        DmaFrameBuffer::<ROWS, COLS, NROWS, BITS, FRAME_COUNT>::brightness(self)
    }

    #[inline]
    fn set_brightness(&mut self, level: u8) {
        DmaFrameBuffer::<ROWS, COLS, NROWS, BITS, FRAME_COUNT>::set_brightness(self, level);
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::format;
    use std::vec;

    use super::*;
    use crate::{LEAD_BLANK_DELAY, TRAIL_BLANK_DELAY};
    use embedded_graphics::pixelcolor::RgbColor;
    use embedded_graphics::prelude::*;
    use embedded_graphics::primitives::{Circle, PrimitiveStyle, Rectangle};

    const TEST_ROWS: usize = 32;
    const TEST_COLS: usize = if LEAD_BLANK_DELAY + TRAIL_BLANK_DELAY + 2 > 64 {
        128
    } else {
        64
    };
    const TEST_NROWS: usize = TEST_ROWS / 2;
    const TEST_BITS: u8 = 3;
    const TEST_FRAME_COUNT: usize = (1 << TEST_BITS) - 1; // 7 frames for 3-bit depth

    type TestFrameBuffer =
        DmaFrameBuffer<TEST_ROWS, TEST_COLS, TEST_NROWS, TEST_BITS, TEST_FRAME_COUNT>;

    // Helper function to get mapped index for ESP32
    fn get_mapped_index(index: usize) -> usize {
        map_index(index)
    }

    // Helper function to get the physical memory slot for a logical row-pair
    // index (reversed when the `reverse-row-order` feature is enabled)
    fn get_mapped_row(row_idx: usize) -> usize {
        map_row_index::<TEST_NROWS>(row_idx)
    }

    #[test]
    fn test_entry_construction() {
        let entry = Entry::new();
        let expect_oe = cfg!(feature = "invert-oe");
        assert_eq!(entry.dummy2(), false);
        assert_eq!(entry.blu2(), false);
        assert_eq!(entry.grn2(), false);
        assert_eq!(entry.red2(), false);
        assert_eq!(entry.blu1(), false);
        assert_eq!(entry.grn1(), false);
        assert_eq!(entry.red1(), false);
        assert_eq!(entry.output_enable(), expect_oe);
        assert_eq!(entry.dummy1(), false);
        assert_eq!(entry.dummy0(), false);
        assert_eq!(entry.latch(), false);
        assert_eq!(entry.addr(), 0);
    }

    #[test]
    fn test_entry_setters() {
        let mut entry = Entry::new();

        entry.set_dummy2(true);
        assert_eq!(entry.dummy2(), true);

        entry.set_blu2(true);
        assert_eq!(entry.blu2(), true);

        entry.set_grn2(true);
        assert_eq!(entry.grn2(), true);

        entry.set_red2(true);
        assert_eq!(entry.red2(), true);

        entry.set_blu1(true);
        assert_eq!(entry.blu1(), true);

        entry.set_grn1(true);
        assert_eq!(entry.grn1(), true);

        entry.set_red1(true);
        assert_eq!(entry.red1(), true);
        assert_eq!(entry.0 & COLOR0_MASK, COLOR0_MASK);

        entry.set_output_enable(true);
        assert_eq!(entry.output_enable(), true);
        assert_eq!(entry.0 & OE_BIT, OE_BIT);

        entry.set_dummy1(true);
        assert_eq!(entry.dummy1(), true);

        entry.set_dummy0(true);
        assert_eq!(entry.dummy0(), true);

        entry.set_latch(true);
        assert_eq!(entry.latch(), true);
        assert_eq!(entry.0 & LATCH_BIT, LATCH_BIT);

        entry.set_addr(0b11111);
        assert_eq!(entry.addr(), 0b11111);
        assert_eq!(entry.0 & (0x1f_u16 << ADDR_SHIFT), 0x1f_u16 << ADDR_SHIFT);
    }

    #[test]
    fn test_entry_bit_isolation() {
        let mut entry = Entry::new();
        let expect_oe = cfg!(feature = "invert-oe");

        // Test that setting one field doesn't affect others
        entry.set_addr(0b11111);
        entry.set_latch(true);
        assert_eq!(entry.addr(), 0b11111);
        assert_eq!(entry.latch(), true);
        assert_eq!(entry.output_enable(), expect_oe);
        assert_eq!(entry.red1(), false);

        entry.set_red1(true);
        entry.set_grn2(true);
        assert_eq!(entry.addr(), 0b11111);
        assert_eq!(entry.latch(), true);
        assert_eq!(entry.red1(), true);
        assert_eq!(entry.grn2(), true);
        assert_eq!(entry.blu1(), false);
        assert_eq!(entry.red2(), false);
    }

    #[test]
    fn test_entry_set_color0() {
        let mut entry = Entry::new();

        let bits = (u8::from(true) << 2) | (u8::from(false) << 1) | u8::from(true); // b=1, g=0, r=1 = 0b101
        entry.set_color0_bits(bits);
        assert_eq!(entry.red1(), true);
        assert_eq!(entry.grn1(), false);
        assert_eq!(entry.blu1(), true);
        // Check that only the expected bits are set
        assert_eq!(entry.0 & COLOR0_MASK, u16::from(bits) << COLOR0_SHIFT);
    }

    #[test]
    fn test_entry_set_color1() {
        let mut entry = Entry::new();

        let bits = (u8::from(true) << 2) | (u8::from(true) << 1) | u8::from(false); // b=1, g=1, r=0 = 0b110
        entry.set_color1_bits(bits);
        assert_eq!(entry.red2(), false);
        assert_eq!(entry.grn2(), true);
        assert_eq!(entry.blu2(), true);
        // Check that only the expected bits are set
        assert_eq!(entry.0 & COLOR1_MASK, u16::from(bits) << COLOR1_SHIFT);
    }

    /// Nails the exact word layout the Interstate 75 W PIO expects:
    /// `R0 G0 B0 R1 G1 B1 A B C D E - LAT OE` on bits 0..13, with the unused
    /// bit 11 parked at 0. Mirrors `pimoroni-pico/drivers/hub75/hub75.hpp`.
    #[cfg(feature = "interstate75")]
    #[test]
    fn interstate75_word_layout_matches_pinout() {
        // `new()` blanks the panel: the OE bit must be at bit 13 (whichever
        // level `invert-oe` selects) and every other bit must be clear.
        let blanked = Entry::new();
        assert_eq!(blanked.0, OE_BLANK);

        let mut e = Entry::new();
        e.set_red1(true); // R0 → bit 0
        e.set_blu1(true); // B0 → bit 2
        e.set_grn2(true); // G1 → bit 4
        e.set_addr(0b1_0101); // A..E → bits 6..10
        e.set_latch(true); // LAT → bit 12

        let expected = 0b1u16 | (0b1 << 2) | (0b1 << 4) | (0b1_0101 << 6) | (1 << 12) | OE_BLANK;
        assert_eq!(e.0, expected);
        assert_eq!(e.0 & (1 << 11), 0, "unused bit 11 must stay 0");
        assert_eq!(e.0 & (0b11 << 14), 0, "bits 14/15 must stay 0");
    }

    #[test]
    fn test_entry_debug_formatting() {
        let entry = Entry(0x1234);
        let debug_str = format!("{:?}", entry);
        assert_eq!(debug_str, "Entry(0x1234)");

        let entry = Entry(0xabcd);
        let debug_str = format!("{:?}", entry);
        assert_eq!(debug_str, "Entry(0xabcd)");
    }

    #[test]
    fn test_row_construction() {
        let row: Row<TEST_COLS> = Row::new();
        assert_eq!(row.data.len(), TEST_COLS);

        let expected = Entry::new().0;
        for entry in &row.data {
            assert_eq!(entry.0, expected);
        }
    }

    #[test]
    fn test_row_format() {
        let mut row: Row<TEST_COLS> = Row::new();
        let prev_addr = 4;

        row.format(prev_addr, crate::OeWindow::Level(255));

        let oe_active = !cfg!(feature = "invert-oe");

        for (physical_i, entry) in row.data.iter().enumerate() {
            let logical_i = get_mapped_index(physical_i);

            assert_eq!(entry.addr(), u16::from(prev_addr));

            if logical_i == TEST_COLS - 1 {
                assert_eq!(entry.latch(), true);
                assert_eq!(entry.output_enable(), !oe_active);
            } else {
                assert_eq!(entry.latch(), false);
                if logical_i >= TRAIL_BLANK_DELAY && logical_i < TEST_COLS - LEAD_BLANK_DELAY - 1 {
                    assert_eq!(entry.output_enable(), oe_active);
                } else {
                    assert_eq!(entry.output_enable(), !oe_active);
                }
            }
        }
    }

    #[test]
    fn test_row_set_color0() {
        let mut row: Row<TEST_COLS> = Row::new();

        row.set_color0(0, true, false, true);

        let mapped_col_0 = get_mapped_index(0);
        assert_eq!(row.data[mapped_col_0].red1(), true);
        assert_eq!(row.data[mapped_col_0].grn1(), false);
        assert_eq!(row.data[mapped_col_0].blu1(), true);

        // Test another column
        row.set_color0(1, false, true, false);

        let mapped_col_1 = get_mapped_index(1);
        assert_eq!(row.data[mapped_col_1].red1(), false);
        assert_eq!(row.data[mapped_col_1].grn1(), true);
        assert_eq!(row.data[mapped_col_1].blu1(), false);
    }

    #[test]
    fn test_row_set_color1() {
        let mut row: Row<TEST_COLS> = Row::new();

        row.set_color1(0, true, true, false);

        let mapped_col_0 = get_mapped_index(0);
        assert_eq!(row.data[mapped_col_0].red2(), true);
        assert_eq!(row.data[mapped_col_0].grn2(), true);
        assert_eq!(row.data[mapped_col_0].blu2(), false);
    }

    #[test]
    fn test_row_default() {
        let row1: Row<TEST_COLS> = Row::new();
        let row2: Row<TEST_COLS> = Row::default();

        // Both should be equivalent
        assert_eq!(row1, row2);
        assert_eq!(row1.data.len(), row2.data.len());

        let expected = Entry::new().0;
        for (entry1, entry2) in row1.data.iter().zip(row2.data.iter()) {
            assert_eq!(entry1.0, entry2.0);
            assert_eq!(entry1.0, expected);
        }
    }

    #[test]
    fn test_frame_construction() {
        let frame: Frame<TEST_ROWS, TEST_COLS, TEST_NROWS> = Frame::new();
        assert_eq!(frame.rows.len(), TEST_NROWS);
    }

    #[test]
    fn test_frame_format() {
        let mut frame: Frame<TEST_ROWS, TEST_COLS, TEST_NROWS> = Frame::new();

        frame.format(crate::OeWindow::Level(255));

        for slot in 0..TEST_NROWS {
            let (prev_addr, _) = slot_addresses::<TEST_NROWS>(slot);
            let row = &frame.rows[slot];

            let last_pixel_idx = get_mapped_index(TEST_COLS - 1);
            assert_eq!(row.data[last_pixel_idx].addr(), u16::from(prev_addr));
            assert_eq!(row.data[last_pixel_idx].latch(), true);

            let first_pixel_idx = get_mapped_index(0);
            assert_eq!(row.data[first_pixel_idx].addr(), u16::from(prev_addr));
            assert_eq!(row.data[first_pixel_idx].latch(), false);
        }
    }

    #[test]
    fn test_frame_set_pixel() {
        let mut frame: Frame<TEST_ROWS, TEST_COLS, TEST_NROWS> = Frame::new();

        // Test setting pixel in upper half (y < NROWS)
        frame.set_pixel(5, 10, true, false, true);

        let mapped_col_10 = get_mapped_index(10);
        assert_eq!(
            frame.rows[get_mapped_row(5)].data[mapped_col_10].red1(),
            true
        );
        assert_eq!(
            frame.rows[get_mapped_row(5)].data[mapped_col_10].grn1(),
            false
        );
        assert_eq!(
            frame.rows[get_mapped_row(5)].data[mapped_col_10].blu1(),
            true
        );

        // Test setting pixel in lower half (y >= NROWS)
        frame.set_pixel(TEST_NROWS + 5, 15, false, true, false);

        let mapped_col_15 = get_mapped_index(15);
        assert_eq!(
            frame.rows[get_mapped_row(5)].data[mapped_col_15].red2(),
            false
        );
        assert_eq!(
            frame.rows[get_mapped_row(5)].data[mapped_col_15].grn2(),
            true
        );
        assert_eq!(
            frame.rows[get_mapped_row(5)].data[mapped_col_15].blu2(),
            false
        );
    }

    #[test]
    #[cfg(feature = "reverse-row-order")]
    fn test_reverse_row_order() {
        let mut fb = TestFrameBuffer::new();

        // Slot 0 is streamed first and renders the last panel row; while it
        // is shifted the panel still displays row 0 (latched by the previous
        // frame's final slot), so its entries carry prev_addr 0.
        let first = &fb.data.frames[0].rows[0];
        assert_eq!(first.data[get_mapped_index(0)].addr(), 0);
        // The final slot renders panel row 0 and carries prev_addr 1.
        let last = &fb.data.frames[0].rows[TEST_NROWS - 1];
        assert_eq!(last.data[get_mapped_index(0)].addr(), 1);

        // Logical row 0 maps to the last memory slot.
        fb.set_pixel(Point::new(3, 0), Color::RED);
        let col3 = get_mapped_index(3);
        assert!(fb.data.frames[0].rows[TEST_NROWS - 1].data[col3].red1());
        assert!(!fb.data.frames[0].rows[0].data[col3].red1());
    }

    #[test]
    fn test_frame_default() {
        let frame1: Frame<TEST_ROWS, TEST_COLS, TEST_NROWS> = Frame::new();
        let frame2: Frame<TEST_ROWS, TEST_COLS, TEST_NROWS> = Frame::default();

        // Both should be equivalent
        assert_eq!(frame1.rows.len(), frame2.rows.len());

        let expected = Entry::new().0;
        for (row1, row2) in frame1.rows.iter().zip(frame2.rows.iter()) {
            assert_eq!(row1, row2);

            for (entry1, entry2) in row1.data.iter().zip(row2.data.iter()) {
                assert_eq!(entry1.0, entry2.0);
                assert_eq!(entry1.0, expected);
            }
        }
    }

    #[test]
    fn test_dma_framebuffer_construction() {
        let fb = TestFrameBuffer::new();
        assert_eq!(fb.data.frames.len(), TEST_FRAME_COUNT);
        assert_eq!(fb._align, 0);
    }

    #[test]
    #[allow(deprecated)]
    fn test_bcm_chunk_info() {
        let expected_size =
            core::mem::size_of::<FrameData<TEST_ROWS, TEST_COLS, TEST_NROWS, TEST_FRAME_COUNT>>();
        assert_eq!(TestFrameBuffer::bcm_chunk_bytes(), expected_size);
        assert_eq!(TestFrameBuffer::bcm_chunk_count(), 1);
    }

    #[test]
    fn test_dma_framebuffer_erase() {
        let fb = TestFrameBuffer::new();

        for frame in &fb.data.frames {
            for slot in 0..TEST_NROWS {
                let (prev_addr, _) = slot_addresses::<TEST_NROWS>(slot);
                let row = &frame.rows[slot];

                let last_pixel_idx = get_mapped_index(TEST_COLS - 1);
                assert_eq!(row.data[last_pixel_idx].addr(), u16::from(prev_addr));
                assert_eq!(row.data[last_pixel_idx].latch(), true);

                let first_pixel_idx = get_mapped_index(0);
                assert_eq!(row.data[first_pixel_idx].addr(), u16::from(prev_addr));
                assert_eq!(row.data[first_pixel_idx].latch(), false);
            }
        }
    }

    #[test]
    fn test_dma_framebuffer_set_pixel_bounds() {
        let mut fb = TestFrameBuffer::new();

        // Test negative coordinates
        fb.set_pixel(Point::new(-1, 5), Color::RED);
        fb.set_pixel(Point::new(5, -1), Color::RED);

        // Test coordinates out of bounds (should not panic)
        fb.set_pixel(Point::new(TEST_COLS as i32, 5), Color::RED);
        fb.set_pixel(Point::new(5, TEST_ROWS as i32), Color::RED);
    }

    #[test]
    fn test_dma_framebuffer_set_pixel_internal() {
        let mut fb = TestFrameBuffer::new();

        let red_color = Color::RED;
        fb.set_pixel_internal(10, 5, red_color);

        // With 3-bit depth, brightness steps are 32 (256/8)
        // Frames represent thresholds: 32, 64, 96, 128, 160, 192, 224
        // Red value 255 should activate all frames
        for frame in &fb.data.frames {
            // Check upper half pixel
            let mapped_col_10 = get_mapped_index(10);
            assert_eq!(
                frame.rows[get_mapped_row(5)].data[mapped_col_10].red1(),
                true
            );
            assert_eq!(
                frame.rows[get_mapped_row(5)].data[mapped_col_10].grn1(),
                false
            );
            assert_eq!(
                frame.rows[get_mapped_row(5)].data[mapped_col_10].blu1(),
                false
            );
        }
    }

    #[test]
    fn test_dma_framebuffer_brightness_modulation() {
        let mut fb = TestFrameBuffer::new();

        // Test with a medium brightness value
        let brightness_step = 1 << (8 - TEST_BITS); // 32 for 3-bit
        let test_brightness = brightness_step * 3; // 96
        let color = Color::from(embedded_graphics::pixelcolor::Rgb888::new(
            test_brightness,
            0,
            0,
        ));

        fb.set_pixel_internal(0, 0, color);

        // Should activate frames 0, 1, 2 (thresholds 32, 64, 96)
        // but not frames 3, 4, 5, 6 (thresholds 128, 160, 192, 224)
        for (frame_idx, frame) in fb.data.frames.iter().enumerate() {
            let frame_threshold = (frame_idx as u8 + 1) * brightness_step;
            let should_be_active = test_brightness >= frame_threshold;

            let mapped_col_0 = get_mapped_index(0);
            assert_eq!(
                frame.rows[get_mapped_row(0)].data[mapped_col_0].red1(),
                should_be_active
            );
        }
    }

    #[test]
    fn test_origin_dimensions() {
        let fb = TestFrameBuffer::new();
        let size = fb.size();
        assert_eq!(size.width, TEST_COLS as u32);
        assert_eq!(size.height, TEST_ROWS as u32);

        // Test reference
        let size = (&fb).size();
        assert_eq!(size.width, TEST_COLS as u32);
        assert_eq!(size.height, TEST_ROWS as u32);

        // Test mutable reference
        let mut fb = TestFrameBuffer::new();
        let fb_ref = &mut fb;
        let size = fb_ref.size();
        assert_eq!(size.width, TEST_COLS as u32);
        assert_eq!(size.height, TEST_ROWS as u32);
    }

    #[test]
    fn test_draw_target() {
        let mut fb = TestFrameBuffer::new();

        let pixels = vec![
            embedded_graphics::Pixel(Point::new(0, 0), Color::RED),
            embedded_graphics::Pixel(Point::new(1, 1), Color::GREEN),
            embedded_graphics::Pixel(Point::new(2, 2), Color::BLUE),
        ];

        let result = fb.draw_iter(pixels);
        assert!(result.is_ok());

        // Test mutable reference
        let result = (&mut fb).draw_iter(vec![embedded_graphics::Pixel(
            Point::new(3, 3),
            Color::WHITE,
        )]);
        assert!(result.is_ok());
    }

    #[test]
    fn test_draw_iter_pixel_verification() {
        let mut fb = TestFrameBuffer::new();

        // Create test pixels with specific colors and positions
        let pixels = vec![
            // Upper half pixels (y < NROWS) - should set color0
            embedded_graphics::Pixel(Point::new(5, 2), Color::RED), // (5, 2) -> red
            embedded_graphics::Pixel(Point::new(10, 5), Color::GREEN), // (10, 5) -> green
            embedded_graphics::Pixel(Point::new(15, 8), Color::BLUE), // (15, 8) -> blue
            embedded_graphics::Pixel(Point::new(20, 10), Color::WHITE), // (20, 10) -> white
            // Lower half pixels (y >= NROWS) - should set color1
            embedded_graphics::Pixel(Point::new(25, (TEST_NROWS + 3) as i32), Color::RED), // (25, 19) -> red
            embedded_graphics::Pixel(Point::new(30, (TEST_NROWS + 7) as i32), Color::GREEN), // (30, 23) -> green
            embedded_graphics::Pixel(Point::new(35, (TEST_NROWS + 12) as i32), Color::BLUE), // (35, 28) -> blue
            // Edge case: black pixel (should not be visible in first frame)
            embedded_graphics::Pixel(Point::new(40, 1), Color::BLACK), // (40, 1) -> black
        ];

        let result = fb.draw_iter(pixels);
        assert!(result.is_ok());

        // Check the first frame only
        let first_frame = &fb.data.frames[0];
        let brightness_step = 1 << (8 - TEST_BITS); // 32 for 3-bit
        let first_frame_threshold = brightness_step; // 32

        // Test upper half pixels (color0)
        // Red pixel at (5, 2) - should be red in first frame
        let col_idx = get_mapped_index(5);
        assert_eq!(
            first_frame.rows[get_mapped_row(2)].data[col_idx].red1(),
            Color::RED.r() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(2)].data[col_idx].grn1(),
            Color::RED.g() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(2)].data[col_idx].blu1(),
            Color::RED.b() >= first_frame_threshold
        );

        // Green pixel at (10, 5) - should be green in first frame
        let col_idx = get_mapped_index(10);
        assert_eq!(
            first_frame.rows[get_mapped_row(5)].data[col_idx].red1(),
            Color::GREEN.r() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(5)].data[col_idx].grn1(),
            Color::GREEN.g() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(5)].data[col_idx].blu1(),
            Color::GREEN.b() >= first_frame_threshold
        );

        // Blue pixel at (15, 8) - should be blue in first frame
        let col_idx = get_mapped_index(15);
        assert_eq!(
            first_frame.rows[get_mapped_row(8)].data[col_idx].red1(),
            Color::BLUE.r() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(8)].data[col_idx].grn1(),
            Color::BLUE.g() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(8)].data[col_idx].blu1(),
            Color::BLUE.b() >= first_frame_threshold
        );

        // White pixel at (20, 10) - should be white in first frame
        let col_idx = get_mapped_index(20);
        assert_eq!(
            first_frame.rows[get_mapped_row(10)].data[col_idx].red1(),
            Color::WHITE.r() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(10)].data[col_idx].grn1(),
            Color::WHITE.g() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(10)].data[col_idx].blu1(),
            Color::WHITE.b() >= first_frame_threshold
        );

        // Test lower half pixels (color1)
        // Red pixel at (25, TEST_NROWS + 3) -> row 3, color1
        let col_idx = get_mapped_index(25);
        assert_eq!(
            first_frame.rows[get_mapped_row(3)].data[col_idx].red2(),
            Color::RED.r() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(3)].data[col_idx].grn2(),
            Color::RED.g() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(3)].data[col_idx].blu2(),
            Color::RED.b() >= first_frame_threshold
        );

        // Green pixel at (30, TEST_NROWS + 7) -> row 7, color1
        let col_idx = get_mapped_index(30);
        assert_eq!(
            first_frame.rows[get_mapped_row(7)].data[col_idx].red2(),
            Color::GREEN.r() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(7)].data[col_idx].grn2(),
            Color::GREEN.g() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(7)].data[col_idx].blu2(),
            Color::GREEN.b() >= first_frame_threshold
        );

        // Blue pixel at (35, TEST_NROWS + 12) -> row 12, color1
        let col_idx = get_mapped_index(35);
        assert_eq!(
            first_frame.rows[get_mapped_row(12)].data[col_idx].red2(),
            Color::BLUE.r() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(12)].data[col_idx].grn2(),
            Color::BLUE.g() >= first_frame_threshold
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(12)].data[col_idx].blu2(),
            Color::BLUE.b() >= first_frame_threshold
        );

        // Test black pixel - should not be visible in any frame
        let col_idx = get_mapped_index(40);
        assert_eq!(
            first_frame.rows[get_mapped_row(1)].data[col_idx].red1(),
            false
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(1)].data[col_idx].grn1(),
            false
        );
        assert_eq!(
            first_frame.rows[get_mapped_row(1)].data[col_idx].blu1(),
            false
        );
    }

    #[test]
    fn test_embedded_graphics_integration() {
        let mut fb = TestFrameBuffer::new();

        // Draw a rectangle
        let result = Rectangle::new(Point::new(5, 5), Size::new(10, 8))
            .into_styled(PrimitiveStyle::with_fill(Color::RED))
            .draw(&mut fb);
        assert!(result.is_ok());

        // Draw a circle
        let result = Circle::new(Point::new(30, 15), 8)
            .into_styled(PrimitiveStyle::with_fill(Color::BLUE))
            .draw(&mut fb);
        assert!(result.is_ok());
    }

    #[test]
    #[cfg(feature = "skip-black-pixels")]
    fn test_skip_black_pixels_enabled() {
        let mut fb = TestFrameBuffer::new();

        // Set a red pixel first
        fb.set_pixel_internal(10, 5, Color::RED);

        // Verify it's red in the first frame
        let mapped_col_10 = get_mapped_index(10);
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].red1(),
            true
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].grn1(),
            false
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].blu1(),
            false
        );

        // Now set it to black - with skip-black-pixels enabled, this should be ignored
        fb.set_pixel_internal(10, 5, Color::BLACK);

        // The pixel should still be red (black write was skipped)
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].red1(),
            true
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].grn1(),
            false
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].blu1(),
            false
        );
    }

    #[test]
    #[cfg(not(feature = "skip-black-pixels"))]
    fn test_skip_black_pixels_disabled() {
        let mut fb = TestFrameBuffer::new();

        // Set a red pixel first
        fb.set_pixel_internal(10, 5, Color::RED);

        // Verify it's red in the first frame
        let mapped_col_10 = get_mapped_index(10);
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].red1(),
            true
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].grn1(),
            false
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].blu1(),
            false
        );

        // Now set it to black - with skip-black-pixels disabled, this should overwrite
        fb.set_pixel_internal(10, 5, Color::BLACK);

        // The pixel should now be black (all bits false)
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].red1(),
            false
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].grn1(),
            false
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].blu1(),
            false
        );
    }

    #[test]
    fn test_bcm_frame_overwrite() {
        let mut fb = TestFrameBuffer::new();

        // First write a white pixel (255, 255, 255)
        fb.set_pixel_internal(10, 5, Color::WHITE);

        let mapped_col_10 = get_mapped_index(10);

        // Verify white pixel is lit in all frames (255 >= all thresholds)
        for frame in fb.data.frames.iter() {
            // White (255) should be active in all frames since it's >= all thresholds
            assert_eq!(
                frame.rows[get_mapped_row(5)].data[mapped_col_10].red1(),
                true
            );
            assert_eq!(
                frame.rows[get_mapped_row(5)].data[mapped_col_10].grn1(),
                true
            );
            assert_eq!(
                frame.rows[get_mapped_row(5)].data[mapped_col_10].blu1(),
                true
            );
        }

        // Now overwrite with 50% white (128, 128, 128)
        let half_white = Color::from(embedded_graphics::pixelcolor::Rgb888::new(128, 128, 128));
        fb.set_pixel_internal(10, 5, half_white);

        // Verify only the correct frames are lit for 50% white
        // With 3-bit depth: thresholds are 32, 64, 96, 128, 160, 192, 224
        // 128 should activate frames 0, 1, 2, 3 (thresholds 32, 64, 96, 128)
        // but not frames 4, 5, 6 (thresholds 160, 192, 224)
        let brightness_step = 1 << (8 - TEST_BITS); // 32 for 3-bit
        for (frame_idx, frame) in fb.data.frames.iter().enumerate() {
            let frame_threshold = (frame_idx as u8 + 1) * brightness_step;
            let should_be_active = 128 >= frame_threshold;

            assert_eq!(
                frame.rows[get_mapped_row(5)].data[mapped_col_10].red1(),
                should_be_active
            );
            assert_eq!(
                frame.rows[get_mapped_row(5)].data[mapped_col_10].grn1(),
                should_be_active
            );
            assert_eq!(
                frame.rows[get_mapped_row(5)].data[mapped_col_10].blu1(),
                should_be_active
            );
        }

        // Specifically verify the expected pattern for 3-bit depth
        // Frames 0-3 should be active (thresholds 32, 64, 96, 128)
        for frame_idx in 0..4 {
            assert_eq!(
                fb.data.frames[frame_idx].rows[get_mapped_row(5)].data[mapped_col_10].red1(),
                true
            );
        }
        // Frames 4-6 should be inactive (thresholds 160, 192, 224)
        for frame_idx in 4..TEST_FRAME_COUNT {
            assert_eq!(
                fb.data.frames[frame_idx].rows[get_mapped_row(5)].data[mapped_col_10].red1(),
                false
            );
        }
    }

    #[test]
    fn test_debug_formatting() {
        let fb = TestFrameBuffer::new();
        let debug_string = format!("{:?}", fb);
        assert!(debug_string.contains("DmaFrameBuffer"));
        assert!(debug_string.contains("frame_count"));
        assert!(debug_string.contains("frame_size"));
        assert!(debug_string.contains("brightness_step"));
    }

    #[test]
    fn test_default_implementation() {
        let fb1 = TestFrameBuffer::new();
        let fb2 = TestFrameBuffer::default();

        // Both should be equivalent in size, but may differ in content since new() calls format()
        assert_eq!(fb1.data.frames.len(), fb2.data.frames.len());
        assert_eq!(fb1._align, fb2._align);
    }

    #[test]
    fn test_memory_alignment() {
        let fb = TestFrameBuffer::new();
        let ptr = &fb as *const _ as usize;

        // Should be aligned to 64-bit boundary due to the _align field
        assert_eq!(ptr % 8, 0);
    }

    // -----------------------------------------------------------------------
    // Runtime OE window (`set_oe_window` / `set_brightness`)
    // -----------------------------------------------------------------------

    /// Asserts two framebuffers hold the same frame data, row by row.
    fn assert_frames_eq(a: &TestFrameBuffer, b: &TestFrameBuffer) {
        for (frame_a, frame_b) in a.data.frames.iter().zip(b.data.frames.iter()) {
            for (row_a, row_b) in frame_a.rows.iter().zip(frame_b.rows.iter()) {
                assert_eq!(row_a, row_b);
            }
        }
    }

    /// Full brightness must reproduce `new()` bit for bit.
    #[test]
    fn oe_window_full_matches_new() {
        let reference = TestFrameBuffer::new();
        let mut fb = TestFrameBuffer::new();
        fb.set_oe_window(TEST_COLS);
        assert_frames_eq(&fb, &reference);

        fb.set_oe_window(usize::MAX);
        assert_eq!(fb.oe_window(), span::<TEST_COLS>());

        fb.set_brightness(255);
        assert_eq!(fb.brightness(), 255);
        assert_frames_eq(&fb, &reference);
    }

    /// `OE_WINDOW_FULL` is the full-brightness point, and because every plane
    /// shares one span the duty is exactly `request / OE_WINDOW_FULL`.
    #[test]
    fn oe_window_full_is_the_template() {
        let full = span::<TEST_COLS>();
        assert_eq!(<TestFrameBuffer as BrightnessControl>::OE_WINDOW_FULL, full);
        assert_eq!(TestFrameBuffer::oe_window_full(), full);

        let reference = TestFrameBuffer::new();
        let mut fb = TestFrameBuffer::new();

        fb.set_oe_window(full);
        assert_frames_eq(&fb, &reference);

        fb.set_oe_window(usize::MAX);
        assert_eq!(fb.oe_window(), full);
        assert_frames_eq(&fb, &reference);

        // One clock less is a real dim, not a no-op.
        fb.set_oe_window(full - 1);
        assert_eq!(fb.oe_window(), full - 1);
        assert_ne!(fb.data.frames[0].rows[0], reference.data.frames[0].rows[0]);
    }

    /// Every frame row lights `min(w, span)` clocks, never the latch or blanks.
    #[test]
    fn oe_window_counts_active_clocks_per_row() {
        let mut fb = TestFrameBuffer::new();
        let (lo, hi) = crate::oe_span(TEST_COLS, true, true, true);

        for setting in [
            OeWindow::Clocks(0),
            OeWindow::Clocks(1),
            OeWindow::Clocks((TEST_COLS / 2) as u32),
            OeWindow::Clocks(TEST_COLS as u32),
            OeWindow::Level(0),
            OeWindow::Level(1),
            OeWindow::Level(128),
            OeWindow::Level(255),
        ] {
            match setting {
                OeWindow::Clocks(on_clocks) => fb.set_oe_window(on_clocks as usize),
                OeWindow::Level(level) => fb.set_brightness(level),
            }
            let expected = crate::oe_window_width(setting, hi - lo, hi - lo);

            for (frame_idx, frame) in fb.data.frames.iter().enumerate() {
                for (slot, row) in frame.rows.iter().enumerate() {
                    let mut active = 0;
                    for col in 0..TEST_COLS {
                        let entry = &row.data[get_mapped_index(col)];
                        let (start, end) = oe_window::<TEST_COLS>(setting);
                        let want = if col >= start && col < end {
                            OE_ACTIVE
                        } else {
                            OE_BLANK
                        };
                        assert_eq!(
                            entry.0 & OE_BIT,
                            want,
                            "frame {frame_idx} slot {slot} col {col} {setting:?}"
                        );
                        if entry.0 & OE_BIT == OE_ACTIVE {
                            active += 1;
                        }
                    }
                    assert_eq!(
                        active, expected,
                        "frame {frame_idx} slot {slot} {setting:?}"
                    );

                    // The latch entry stays blank and still latches.
                    let latch = &row.data[get_mapped_index(TEST_COLS - 1)];
                    assert_eq!(latch.0 & OE_BIT, OE_BLANK);
                    assert!(latch.latch());
                }
            }
        }
    }

    /// Dimming keeps colour data, and drawing/erasing keeps the window.
    #[test]
    fn oe_window_preserves_colour_and_survives_drawing() {
        let mut fb = TestFrameBuffer::new();
        for y in 0..TEST_ROWS {
            for x in 0..TEST_COLS {
                fb.set_pixel(
                    Point::new(x as i32, y as i32),
                    Color::new((x * 5) as u8, (y * 9) as u8, (x ^ y) as u8),
                );
            }
        }

        let before = fb;
        fb.set_brightness(40);

        for (frame_idx, frame) in fb.data.frames.iter().enumerate() {
            for (slot, row) in frame.rows.iter().enumerate() {
                for col in 0..TEST_COLS {
                    let idx = get_mapped_index(col);
                    let new = row.data[idx].0;
                    let old = before.data.frames[frame_idx].rows[slot].data[idx].0;
                    assert_eq!(new & COLOR_MASK, old & COLOR_MASK);
                    assert_eq!(
                        new & !(OE_BIT | COLOR_MASK),
                        old & !(OE_BIT | COLOR_MASK),
                        "control bits changed at frame {frame_idx} slot {slot} col {col}"
                    );
                }
            }
        }

        let dimmed = fb;
        fb.set_pixel(Point::new(0, 0), Color::RED);
        fb.erase();
        for (frame_idx, frame) in fb.data.frames.iter().enumerate() {
            for (slot, row) in frame.rows.iter().enumerate() {
                for col in 0..TEST_COLS {
                    let idx = get_mapped_index(col);
                    assert_eq!(
                        row.data[idx].0 & OE_BIT,
                        dimmed.data.frames[frame_idx].rows[slot].data[idx].0 & OE_BIT,
                        "window lost at frame {frame_idx} slot {slot} col {col}"
                    );
                }
            }
        }
    }

    /// Brightness 0 blanks every pixel entry.
    #[test]
    fn oe_window_zero_blanks_every_entry() {
        let mut fb = TestFrameBuffer::new();
        fb.set_brightness(0);
        assert_eq!(fb.oe_window(), 0);
        assert_eq!(fb.brightness(), 0);

        for frame in &fb.data.frames {
            for row in &frame.rows {
                for entry in &row.data {
                    assert_eq!(entry.0 & OE_BIT, OE_BLANK);
                }
            }
        }
    }

    /// Windows are absolute and survive `format()`.
    #[test]
    fn oe_window_is_idempotent_and_survives_format() {
        let mut fb = TestFrameBuffer::new();
        fb.set_oe_window(7);
        fb.set_oe_window(13);
        fb.set_oe_window(13);
        fb.format();

        let mut direct = TestFrameBuffer::new();
        direct.set_oe_window(13);

        assert_eq!(fb.oe_window(), direct.oe_window());
        assert_frames_eq(&fb, &direct);
    }

    /// The template path (`format()`) and the runtime pass (`set_oe_window()`)
    /// must produce byte-identical buffers.
    #[test]
    fn format_window_matches_runtime_pass() {
        for setting in [
            OeWindow::Clocks(0),
            OeWindow::Clocks(1),
            OeWindow::Clocks((TEST_COLS / 2) as u32),
            OeWindow::Clocks(TEST_COLS as u32),
            OeWindow::Level(0),
            OeWindow::Level(1),
            OeWindow::Level(128),
            OeWindow::Level(255),
        ] {
            let mut runtime = TestFrameBuffer::new();
            match setting {
                OeWindow::Clocks(on_clocks) => runtime.set_oe_window(on_clocks as usize),
                OeWindow::Level(level) => runtime.set_brightness(level),
            }

            let mut via_format = TestFrameBuffer::new();
            via_format.oe = setting;
            via_format.format();

            assert_frames_eq(&via_format, &runtime);

            // Re-running format() must be idempotent too.
            via_format.format();
            assert_frames_eq(&via_format, &runtime);
        }
    }

    /// The getters report whichever control was used last.
    #[test]
    fn getters_report_both_modes() {
        let mut fb = TestFrameBuffer::new();
        let span = crate::oe_span(TEST_COLS, true, true, true).1
            - crate::oe_span(TEST_COLS, true, true, true).0;

        fb.set_brightness(77);
        assert_eq!(fb.brightness(), 77);
        assert_eq!(fb.oe_window(), brightness_to_window(77, span));

        fb.set_oe_window(9);
        assert_eq!(fb.oe_window(), 9);
        assert_eq!(fb.brightness(), window_to_brightness(9, span));

        // Full brightness round-trips exactly.
        fb.set_brightness(255);
        assert_eq!(fb.brightness(), 255);
        assert_eq!(fb.oe_window(), span);
    }

    /// The trait mirrors the inherent API and reports the row width.
    #[test]
    fn brightness_control_trait_matches_inherent_api() {
        assert_eq!(
            <TestFrameBuffer as BrightnessControl>::OE_WINDOW_FULL,
            span::<TEST_COLS>()
        );

        let mut via_trait = TestFrameBuffer::new();
        BrightnessControl::set_oe_window(&mut via_trait, 11);
        assert_eq!(BrightnessControl::oe_window(&via_trait), 11);
        BrightnessControl::set_brightness(&mut via_trait, 100);

        let mut inherent = TestFrameBuffer::new();
        inherent.set_brightness(100);

        assert_eq!(via_trait.oe_window(), inherent.oe_window());
        assert_eq!(
            BrightnessControl::brightness(&via_trait),
            inherent.brightness()
        );
        assert_frames_eq(&via_trait, &inherent);
    }

    #[test]
    fn test_color_values() {
        let mut fb = TestFrameBuffer::new();

        // Test different color values
        let colors = [
            (Color::RED, (255, 0, 0)),
            (Color::GREEN, (0, 255, 0)),
            (Color::BLUE, (0, 0, 255)),
            (Color::WHITE, (255, 255, 255)),
            (Color::BLACK, (0, 0, 0)),
        ];

        for (i, (color, (r, g, b))) in colors.iter().enumerate() {
            fb.set_pixel(Point::new(i as i32, 0), *color);
            assert_eq!(color.r(), *r);
            assert_eq!(color.g(), *g);
            assert_eq!(color.b(), *b);
        }
    }

    #[test]
    fn test_blanking_delay() {
        let mut row: Row<TEST_COLS> = Row::new();
        let prev_addr = 4;

        row.format(prev_addr, crate::OeWindow::Level(255));

        let oe_active = !cfg!(feature = "invert-oe");

        // Trail blank: indices 0..TRAIL_BLANK_DELAY-1 (DMA start = physical right edge)
        if TRAIL_BLANK_DELAY > 0 {
            let trail_blank_idx = get_mapped_index(TRAIL_BLANK_DELAY - 1);
            assert_eq!(row.data[trail_blank_idx].output_enable(), !oe_active);
        }

        let after_trail_idx = get_mapped_index(TRAIL_BLANK_DELAY);
        assert_eq!(row.data[after_trail_idx].output_enable(), oe_active);

        // Lead blank: indices before latch (DMA end = physical left edge)
        let before_lead_idx = get_mapped_index(TEST_COLS - LEAD_BLANK_DELAY - 2);
        assert_eq!(row.data[before_lead_idx].output_enable(), oe_active);

        let lead_blank_idx = get_mapped_index(TEST_COLS - LEAD_BLANK_DELAY - 1);
        assert_eq!(row.data[lead_blank_idx].output_enable(), !oe_active);
    }

    #[test]
    fn test_esp32_mapping() {
        // Test the ESP32-specific index mapping
        #[cfg(feature = "esp32-ordering")]
        {
            assert_eq!(map_index(0), 1);
            assert_eq!(map_index(1), 0);
            assert_eq!(map_index(2), 3);
            assert_eq!(map_index(3), 2);
            assert_eq!(map_index(4), 5);
            assert_eq!(map_index(5), 4);
        }
        #[cfg(not(feature = "esp32-ordering"))]
        {
            assert_eq!(map_index(0), 0);
            assert_eq!(map_index(1), 1);
            assert_eq!(map_index(2), 2);
            assert_eq!(map_index(3), 3);
        }
    }

    #[test]
    fn test_bits_assertion() {
        // Test that BITS <= 8 assertion is enforced at compile time
        // This test mainly documents the constraint
        assert!(TEST_BITS <= 8);
    }

    #[test]
    fn test_fast_clear_method() {
        let mut fb = TestFrameBuffer::new();

        // Set some pixels
        fb.set_pixel_internal(10, 5, Color::RED);
        fb.set_pixel_internal(20, 10, Color::GREEN);

        // Verify pixels are set
        let mapped_col_10 = get_mapped_index(10);
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].red1(),
            true
        );

        // Clear using fast method
        fb.erase();

        // Verify pixels are cleared but timing signals remain
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].red1(),
            false
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].grn1(),
            false
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mapped_col_10].blu1(),
            false
        );

        // Verify timing signals are still present (check last pixel has latch)
        let last_col = get_mapped_index(TEST_COLS - 1);
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[last_col].latch(),
            true
        );
    }

    // Remove the old `test_draw_char_bottom_right` and replace with a helper + combined test.

    // Constants for FONT_6X10 glyph size
    const CHAR_W: i32 = 6;
    const CHAR_H: i32 = 10;

    /// Draws glyph 'A' at `origin` and validates framebuffer pixels against a reference.
    fn verify_glyph_at(fb: &mut TestFrameBuffer, origin: Point) {
        use embedded_graphics::mock_display::MockDisplay;
        use embedded_graphics::mono_font::ascii::FONT_6X10;
        use embedded_graphics::mono_font::MonoTextStyle;
        use embedded_graphics::text::{Baseline, Text};

        // Draw the glyph
        let style = MonoTextStyle::new(&FONT_6X10, Color::WHITE);
        Text::with_baseline("A", origin, style, Baseline::Top)
            .draw(fb)
            .unwrap();

        // Reference glyph at (0,0)
        let mut reference: MockDisplay<Color> = MockDisplay::new();
        Text::with_baseline("A", Point::zero(), style, Baseline::Top)
            .draw(&mut reference)
            .unwrap();

        for dy in 0..CHAR_H {
            for dx in 0..CHAR_W {
                let expected_on = reference
                    .get_pixel(Point::new(dx, dy))
                    .unwrap_or(Color::BLACK)
                    != Color::BLACK;

                let gx = (origin.x + dx) as usize;
                let gy = (origin.y + dy) as usize;

                // we have computed the origin to be within the panel, so we don't need to check for bounds
                // if gx >= TEST_COLS || gy >= TEST_ROWS {
                //     continue;
                // }

                // Fetch Entry from frame 0
                let frame0 = &fb.data.frames[0];
                let e = if gy < TEST_NROWS {
                    &frame0.rows[get_mapped_row(gy)].data[get_mapped_index(gx)]
                } else {
                    &frame0.rows[get_mapped_row(gy - TEST_NROWS)].data[get_mapped_index(gx)]
                };

                let (r, g, b) = if gy >= TEST_NROWS {
                    (e.red2(), e.grn2(), e.blu2())
                } else {
                    (e.red1(), e.grn1(), e.blu1())
                };

                if expected_on {
                    assert!(r && g && b,);
                } else {
                    assert!(!r && !g && !b);
                }
            }
        }
    }

    #[test]
    fn test_draw_char_corners() {
        let upper_left = Point::new(0, 0);
        let lower_right = Point::new(TEST_COLS as i32 - CHAR_W, TEST_ROWS as i32 - CHAR_H);

        let mut fb = TestFrameBuffer::new();

        verify_glyph_at(&mut fb, upper_left);
        verify_glyph_at(&mut fb, lower_right);
    }

    #[test]
    fn test_framebuffer_operations_trait_erase() {
        let mut fb = TestFrameBuffer::new();

        // Set pixels so erase has work to do
        fb.set_pixel_internal(10, 5, Color::RED);
        fb.set_pixel_internal(20, 10, Color::GREEN);

        // Explicitly call trait method to hit the FrameBufferOperations impl
        <TestFrameBuffer as FrameBufferOperations>::erase(&mut fb);

        // Verify colors cleared on frame 0
        let mc10 = get_mapped_index(10);
        let mc20 = get_mapped_index(20);
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(5)].data[mc10].red1(),
            false
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(10)].data[mc20].grn1(),
            false
        );

        // Timing signals preserved: last pixel should have latch
        let last_col = get_mapped_index(TEST_COLS - 1);
        assert!(fb.data.frames[0].rows[get_mapped_row(0)].data[last_col].latch());
    }

    #[test]
    fn test_framebuffer_operations_trait_set_pixel() {
        let mut fb = TestFrameBuffer::new();

        // Explicitly call trait method to hit the FrameBufferOperations impl
        <TestFrameBuffer as FrameBufferOperations>::set_pixel(
            &mut fb,
            Point::new(8, 3),
            Color::BLUE,
        );

        let idx = get_mapped_index(8);
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(3)].data[idx].blu1(),
            true
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(3)].data[idx].red1(),
            false
        );
        assert_eq!(
            fb.data.frames[0].rows[get_mapped_row(3)].data[idx].grn1(),
            false
        );
    }

    #[test]
    fn test_entry_new_oe_matches_feature() {
        let entry = Entry::new();
        if cfg!(feature = "invert-oe") {
            assert!(entry.output_enable());
        } else {
            assert!(!entry.output_enable());
        }
    }

    #[test]
    fn test_make_data_template_oe_polarity() {
        let mut row = Row::<TEST_COLS>::new();
        row.format(4, crate::OeWindow::Level(255));

        let active_idx = get_mapped_index(TRAIL_BLANK_DELAY);
        let blank_idx = get_mapped_index(TEST_COLS - LEAD_BLANK_DELAY - 1);
        let latch_idx = get_mapped_index(TEST_COLS - 1);

        if cfg!(feature = "invert-oe") {
            assert!(!row.data[active_idx].output_enable());
            assert!(row.data[blank_idx].output_enable());
            assert!(row.data[latch_idx].output_enable());
        } else {
            assert!(row.data[active_idx].output_enable());
            assert!(!row.data[blank_idx].output_enable());
            assert!(!row.data[latch_idx].output_enable());
        }
    }

    static STATIC_FB: TestFrameBuffer = TestFrameBuffer::new();

    #[test]
    fn test_static_construction_is_formatted() {
        let runtime_fb = TestFrameBuffer::new();

        for (fi, frame) in STATIC_FB.data.frames.iter().enumerate() {
            for (ri, row) in frame.rows.iter().enumerate() {
                assert_eq!(
                    row.data, runtime_fb.data.frames[fi].rows[ri].data,
                    "static vs runtime mismatch at frame {fi}, row {ri}"
                );
                assert_eq!(
                    row.gap, runtime_fb.data.frames[fi].rows[ri].gap,
                    "static vs runtime gap mismatch at frame {fi}, row {ri}"
                );
            }
        }
    }

    #[test]
    fn test_format_reinitializes_at_runtime() {
        let mut fb = TestFrameBuffer::new();
        fb.erase();
        fb.format();

        for (fi, frame) in fb.data.frames.iter().enumerate() {
            for (ri, row) in frame.rows.iter().enumerate() {
                assert_eq!(
                    row.data, STATIC_FB.data.frames[fi].rows[ri].data,
                    "re-formatted vs static mismatch at frame {fi}, row {ri}"
                );
            }
        }
    }

    #[test]
    fn bcm_segment_count_is_one() {
        use crate::FrameBuffer;
        let fb = TestFrameBuffer::new();
        assert_eq!(fb.bcm_segment_count(), 1);
    }

    #[test]
    fn bcm_segment_covers_entire_buffer() {
        use crate::FrameBuffer;
        let fb = TestFrameBuffer::new();
        let seg = fb.bcm_segment(0);
        let expected_ptr = (&raw const fb.data).cast::<u8>();
        let expected_len =
            core::mem::size_of::<FrameData<TEST_ROWS, TEST_COLS, TEST_NROWS, TEST_FRAME_COUNT>>();
        assert_eq!(seg.ptr, expected_ptr);
        assert_eq!(seg.len, expected_len);
        assert_eq!(seg.reps, 1);
    }

    #[test]
    #[should_panic(expected = "out of range")]
    fn bcm_segment_panics_for_invalid_index() {
        use crate::FrameBuffer;
        let fb = TestFrameBuffer::new();
        let _ = fb.bcm_segment(1);
    }

    #[test]
    fn bcm_sequence_matches_runtime_segments() {
        use crate::FrameBuffer;
        let fb = TestFrameBuffer::new();
        assert_eq!(
            TestFrameBuffer::BCM_SEGMENT_COUNT,
            TestFrameBuffer::BCM_SEQUENCE_LEN * TestFrameBuffer::BCM_SEQUENCE_COUNT
        );
        assert_eq!(fb.bcm_segment_count(), TestFrameBuffer::BCM_SEGMENT_COUNT);
        for i in 0..TestFrameBuffer::BCM_SEGMENT_COUNT {
            let entry = TestFrameBuffer::BCM_SEQUENCE[i % TestFrameBuffer::BCM_SEQUENCE_LEN];
            let seg = fb.bcm_segment(i);
            assert_eq!((seg.len, seg.reps), (entry.len, entry.reps), "segment {i}");
            assert!(!seg.ptr.is_null(), "segment {i} has null pointer");
        }
        for entry in &TestFrameBuffer::BCM_SEQUENCE[TestFrameBuffer::BCM_SEQUENCE_LEN..] {
            assert_eq!(*entry, crate::BcmLenReps::ZERO, "padding must be zero");
        }
    }

    #[test]
    fn init_in_place_matches_new() {
        let mut storage = core::mem::MaybeUninit::<TestFrameBuffer>::uninit();
        let in_place = TestFrameBuffer::init_in_place(&mut storage);
        let direct = TestFrameBuffer::new();
        assert_eq!(in_place.data, direct.data);
        assert_eq!(in_place.oe, direct.oe);
        assert_eq!(in_place.oe_window(), direct.oe_window());
        assert_eq!(in_place.brightness(), direct.brightness());
    }
}
