//! Plane-major bitplane framebuffer.
//!
//! Stores all rows for one bit-plane contiguously, then the next plane, etc.
//! Memory scales linearly with `PLANES`: the buffer contains `PLANES` copies
//! of the row data (one per bit-plane).
//!
//! Each row is `COLS` 16-bit entries plus an optional inter-row gap, so total
//! size is approximately `PLANES × NROWS × (COLS + INTER_ROW_BLANK) × 2`
//! bytes.
//!
//! Planes are stored **LSB-first**: plane 0 carries the least-significant
//! bit and is displayed once per frame; plane `PLANES-1` carries the MSB and
//! is displayed `2^(PLANES-1)` times per frame.
//!
//! # DMA Descriptor Pattern
//!
//! The planes are contiguous (`repr(C)`), so each BCM segment streams a
//! whole *suffix* of planes: the segment for plane `k` starts at plane `k`
//! and covers planes `k..PLANES`, repeated just enough times to bring plane
//! `k`'s total coverage to `2^k` displays per frame. This halves the number
//! of DMA transfers per frame — `2^(PLANES-1)` instead of `2^PLANES - 1` —
//! while the streamed bytes, and therefore the brightness, are unchanged.
//! The inter-row gap (embedded in each row) and the optional tail word
//! (embedded in each plane) travel inside the coalesced segments
//! automatically.
//!
//! ```text
//! planes 0..PLANES      × 1 rep        → planes[0..]
//! planes 1..PLANES      × 1 rep        → planes[1..]
//! planes 2..PLANES      × 2 reps       → planes[2..]
//! …
//! plane  PLANES-1 (MSB) × 2^(PLANES-2) → planes[PLANES-1]
//! ```
//!
//! # Runtime brightness
//!
//! Dimming narrows the active span at run time via [`BrightnessControl`] and
//! `set_oe_window()`, rewriting only the `OE` bits of the pixel entries, centred
//! inside the blanking span. Every plane keeps its BCM weight.

use core::convert::Infallible;

use embedded_graphics::pixelcolor::RgbColor;
use embedded_graphics::prelude::{DrawTarget, OriginDimensions, Point, Size};

use crate::Color;
use crate::{
    brightness_to_window, window_to_brightness, BrightnessControl, FrameBufferOperations,
    MutableFrameBuffer,
};
use crate::{map_row_index, slot_addresses};
use crate::{BcmLenReps, FrameBuffer, BCM_SEQUENCE_CAPACITY};

#[cfg(feature = "tail-closes-latch")]
use super::ADDR_MASK;
use super::{
    make_data_template, map_index, oe_window_16, span_16, Entry, OeWindow, ADDR_SHIFT, COLOR_MASK,
    INTER_ROW_BLANK, OE_BLANK,
};

#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(C)]
/// A single BCM row payload for 16-bit plain output.
///
/// Row addressing, latch, OE, and pixel colour data are all encoded into the
/// 16-bit `Entry` words -- no separate address bytes are needed.
pub struct Row<const COLS: usize> {
    pub(crate) data: [Entry; COLS],
    pub(crate) gap: [Entry; INTER_ROW_BLANK],
}

impl<const COLS: usize> Row<COLS> {
    /// Creates a zero-initialized row.
    ///
    /// Call [`Self::format`] before first use to populate row control metadata.
    #[must_use]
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

    /// Formats this row for the provided multiplexed row address at full
    /// brightness.
    ///
    /// `prev_addr` is the *previous* scan row's address: it is driven onto
    /// the address lines while this row's pixels are shifted in, so the
    /// panel keeps displaying the previously latched row during the shift.
    ///
    /// Sets up blanking delay, output-enable, latch, and address bits in the
    /// pixel stream template.
    #[inline]
    pub const fn format(&mut self, prev_addr: u8) {
        self.format_with_window(prev_addr, OeWindow::Level(255));
    }

    /// Formats this row and folds the runtime `OE` window into the same pass.
    ///
    /// [`OeWindow::Level(255)`] reproduces [`Self::format`] exactly.
    #[inline]
    pub(crate) const fn format_with_window(&mut self, prev_addr: u8, setting: OeWindow) {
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

    /// Rewrites only the `OE` bit of this row's pixel entries.
    ///
    /// Colour, address and latch bits and the inter-row gap are untouched.
    /// [`OeWindow::Level(255)`] restores the full-brightness template.
    #[inline]
    const fn apply_oe_window(&mut self, setting: OeWindow) {
        // Hoisted out of the loop: the window is constant for the whole row.
        let (start, end) = oe_window_16::<COLS>(setting);
        let mut i = 0;
        while i < COLS {
            self.data[map_index(i)].set_oe_active(i >= start && i < end);
            i += 1;
        }
    }
}

impl<const COLS: usize> Default for Row<COLS> {
    fn default() -> Self {
        Self::new()
    }
}

/// A single bit-plane's DMA payload: all rows for the plane, optionally
/// followed by a tail word (see the `tail-closes-latch` feature).
#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(C)]
pub struct PlaneData<const NROWS: usize, const COLS: usize> {
    pub(crate) rows: [Row<COLS>; NROWS],
    #[cfg(all(feature = "tail-closes-latch", feature = "esp32-ordering"))]
    pub(crate) padding: Entry,
    #[cfg(feature = "tail-closes-latch")]
    pub(crate) tail: Entry,
    #[cfg(all(not(feature = "esp32-ordering"), feature = "tail-closes-latch"))]
    pub(crate) padding: Entry,
}

impl<const NROWS: usize, const COLS: usize> PlaneData<NROWS, COLS> {
    const fn new() -> Self {
        Self {
            rows: [Row::new(); NROWS],
            #[cfg(all(feature = "esp32-ordering", feature = "tail-closes-latch"))]
            padding: Entry::new(),
            #[cfg(feature = "tail-closes-latch")]
            tail: Entry::new(),
            #[cfg(all(not(feature = "esp32-ordering"), feature = "tail-closes-latch"))]
            padding: Entry::new(),
        }
    }

    fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        let ptr = dst.as_mut_ptr();
        // SAFETY: `dst` points to uninitialized storage for a `PlaneData`; the
        // rows and optional trailer entries are all initialized below.
        unsafe {
            let rows = core::ptr::addr_of_mut!((*ptr).rows).cast::<Row<COLS>>();
            crate::init_array_in_place(rows, NROWS, |slot| {
                Row::init_in_place(slot);
            });
            #[cfg(feature = "tail-closes-latch")]
            {
                core::ptr::addr_of_mut!((*ptr).tail).write(Entry::new());
                core::ptr::addr_of_mut!((*ptr).padding).write(Entry::new());
            }
            &mut *ptr
        }
    }
}

/// Coalesced BCM suffix for plane `plane_idx`: returns
/// `(covered_planes, reps)` — how many planes the segment spans (starting at
/// `plane_idx`) and how many times that suffix is streamed. See the
/// module-level "DMA Descriptor Pattern" section for the full scheme.
const fn plane_suffix(plane_idx: usize, planes: usize) -> (usize, usize) {
    let covered = planes - plane_idx;
    let reps = if plane_idx == 0 {
        1
    } else {
        1 << (plane_idx - 1)
    };
    (covered, reps)
}

/// BCM sequence for one complete frame: one entry per plane, each streaming
/// the contiguous plane suffix `plane..PLANES`. Entries past `PLANES` are
/// zero padding.
const fn bcm_sequence<const NROWS: usize, const COLS: usize, const PLANES: usize>(
) -> [BcmLenReps; BCM_SEQUENCE_CAPACITY] {
    assert!(PLANES <= BCM_SEQUENCE_CAPACITY);
    let plane_bytes = core::mem::size_of::<PlaneData<NROWS, COLS>>();
    let mut seq = [BcmLenReps::ZERO; BCM_SEQUENCE_CAPACITY];
    let mut plane = 0usize;
    while plane < PLANES {
        let (covered, reps) = plane_suffix(plane, PLANES);
        seq[plane] = BcmLenReps {
            len: plane_bytes * covered,
            reps,
        };
        plane += 1;
    }
    seq
}

/// Plane-major BCM framebuffer (per-plane storage).
#[derive(Copy, Clone)]
#[repr(C, align(4))]
pub struct DmaFrameBuffer<const NROWS: usize, const COLS: usize, const PLANES: usize> {
    pub(crate) planes: [PlaneData<NROWS, COLS>; PLANES],
    /// Runtime `OE` window: raw clocks or a normalized level (the initial value,
    /// full brightness). Reused by `format()` so re-initialising keeps it.
    pub(crate) oe: OeWindow,
}

impl<const NROWS: usize, const COLS: usize, const PLANES: usize>
    DmaFrameBuffer<NROWS, COLS, PLANES>
{
    const fn validate() {
        assert!(NROWS >= 1 && NROWS <= 32, "NROWS must be within 1..=32");
        assert!(PLANES >= 1 && PLANES <= 8, "PLANES must be within 1..=8");
        assert!(COLS <= u32::MAX as usize, "COLS must fit in u32");
        #[cfg(feature = "esp32-ordering")]
        assert!(
            COLS.is_multiple_of(2),
            "esp32-ordering feature requires COLS to be even"
        );
    }

    /// Creates a new frame buffer, pre-formatted and ready for use.
    ///
    /// # Panics
    /// Panics if `NROWS` is not within `1..=32` (5-bit row address) or
    /// `PLANES` is not within `1..=8` (8-bit color depth). With the
    /// `esp32-ordering` feature, also panics if `COLS` is not even (the
    /// ESP32's byte-order swap requires an even column count). In const
    /// contexts (e.g. `static` framebuffers) this is a compile-time error.
    ///
    /// # Memory placement (⚠️ large buffer)
    ///
    /// This framebuffer is an inline array (roughly
    /// `PLANES × NROWS × (COLS + gap) × 2` bytes). A 64×64 panel at
    /// `PLANES = 8` is tens of kilobytes, which can overflow a small task
    /// stack if bound to a local `let` (fine if the stack is large enough).
    /// For embedded use, give the mutable framebuffer a `'static` home that
    /// hands out `&'static mut`: use
    /// `static_cell::ConstStaticCell::new(Self::new())` for a compile-time
    /// image, or `StaticCell::new()` with [`Self::init_in_place`] for `.bss`
    /// storage without a flash image. Never use `static mut`. See the
    /// crate-level **Memory placement** section for worked examples.
    #[must_use]
    pub const fn new() -> Self {
        Self::validate();
        let mut instance = Self {
            planes: [PlaneData::new(); PLANES],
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
    /// use hub75_framebuffer::bitplane::plain::frame::DmaFrameBuffer;
    /// use static_cell::StaticCell;
    ///
    /// type Fb = DmaFrameBuffer<32, 64, 8>;
    /// static FB: StaticCell<Fb> = StaticCell::new();
    /// let fb = Fb::init_in_place(FB.uninit());
    /// ```
    #[must_use]
    pub fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        <Self as crate::InitInPlace>::init_in_place(dst)
    }

    /// Returns the number of BCM chunks (one per bit-plane).
    #[must_use]
    #[deprecated(since = "0.11.0", note = "use BCM_SEQUENCE instead")]
    pub const fn bcm_chunk_count() -> usize {
        PLANES
    }

    /// Returns the byte size of one BCM chunk (a single bit-plane including tail word).
    #[must_use]
    #[deprecated(since = "0.11.0", note = "use BCM_SEQUENCE instead")]
    pub const fn bcm_chunk_bytes() -> usize {
        core::mem::size_of::<PlaneData<NROWS, COLS>>()
    }

    /// Formats the frame buffer with row addresses and control bits, applying
    /// the current [`BrightnessControl`] window in the same pass.
    ///
    /// Re-initialising therefore never resets the brightness to full.
    #[inline]
    pub const fn format(&mut self) {
        let setting = self.oe;
        let mut p = 0;
        while p < PLANES {
            let mut slot = 0;
            while slot < NROWS {
                let (prev_addr, _) = slot_addresses::<NROWS>(slot);
                self.planes[p].rows[slot].format_with_window(prev_addr, setting);
                slot += 1;
            }
            #[cfg(feature = "tail-closes-latch")]
            {
                self.planes[p].tail.0 = ADDR_MASK | OE_BLANK;
                self.planes[p].padding.0 = ADDR_MASK | OE_BLANK;
            }
            p += 1;
        }
    }

    /// Sets the `OE` window in pixel clocks, measured out of
    /// [`Self::OE_WINDOW_FULL`]: `0` = dark, `1` = dimmest, `OE_WINDOW_FULL` =
    /// full brightness.
    ///
    /// Only the `OE` bit of every pixel entry is rewritten — colour, address
    /// and latch bits, the blanking delays, the inter-row gap and the tail word
    /// are all preserved, and drawing or erasing afterwards leaves the window
    /// in place. The window is scaled into each plane, so every bit-plane is
    /// dimmed by the same fraction and colour balance is preserved.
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
        let full = span_16::<COLS>();
        let on_clocks = if on_clocks > full { full } else { on_clocks };
        self.set_setting(OeWindow::Clocks(on_clocks as u32));
    }

    /// Raw `OE` window currently in effect, in pixel clocks.
    #[must_use]
    #[inline]
    pub const fn oe_window(&self) -> usize {
        match self.oe {
            OeWindow::Clocks(on_clocks) => on_clocks as usize,
            OeWindow::Level(level) => brightness_to_window(level, span_16::<COLS>()),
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
        span_16::<COLS>()
    }

    /// Sets the **normalized** brightness: `0` = dark, `255` = full.
    ///
    /// Each plane row lights `level`/255 of its usable on-time, so the whole
    /// image is scaled by the same fraction and the full `0..=255` range stays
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
            OeWindow::Clocks(on_clocks) => {
                window_to_brightness(on_clocks as usize, span_16::<COLS>())
            }
        }
    }

    /// Stores `setting` and repaints the `OE` bits of every plane row.
    #[inline]
    fn set_setting(&mut self, setting: OeWindow) {
        if self.oe == setting {
            return;
        }
        self.oe = setting;

        for plane in &mut self.planes {
            for row in &mut plane.rows {
                row.apply_oe_window(setting);
            }
        }
    }

    /// Erase pixel colors while preserving row control data.
    #[inline]
    pub fn erase(&mut self) {
        const MASK: u16 = !COLOR_MASK; // clear the colour bits
        for plane in &mut self.planes {
            for row in &mut plane.rows {
                for entry in &mut row.data {
                    entry.0 &= MASK;
                }
            }
        }
    }

    /// Set a pixel in the framebuffer.
    #[inline]
    pub fn set_pixel(&mut self, p: Point, color: Color) {
        if p.x < 0 || p.y < 0 {
            return;
        }
        self.set_pixel_internal(p.x as usize, p.y as usize, color);
    }

    #[inline]
    fn set_pixel_internal(&mut self, x: usize, y: usize, color: Color) {
        if x >= COLS || y >= NROWS * 2 {
            return;
        }

        // Early exit for black pixels - common in UI backgrounds
        // Only enabled when skip-black-pixels feature is active
        #[cfg(feature = "skip-black-pixels")]
        if color == Color::BLACK {
            return;
        }

        let row_idx = map_row_index::<NROWS>(if y < NROWS { y } else { y - NROWS });
        let is_top = y < NROWS;
        let red = color.r();
        let green = color.g();
        let blue = color.b();

        // Bit index of the LSB plane, so plane `p` carries bit `lsb_bit + p`.
        let lsb_bit = 8 - PLANES;
        let col_idx = map_index(x);
        for (plane_idx, plane) in self.planes.iter_mut().enumerate() {
            let bit = (lsb_bit + plane_idx) as u32;
            let bits = ((u8::from(((blue >> bit) & 1) != 0)) << 2)
                | ((u8::from(((green >> bit) & 1) != 0)) << 1)
                | u8::from(((red >> bit) & 1) != 0);
            let entry = &mut plane.rows[row_idx].data[col_idx];
            if is_top {
                entry.set_color0_bits(bits);
            } else {
                entry.set_color1_bits(bits);
            }
        }
    }
}

impl<const NROWS: usize, const COLS: usize, const PLANES: usize> Default
    for DmaFrameBuffer<NROWS, COLS, PLANES>
{
    fn default() -> Self {
        Self::new()
    }
}

impl<const NROWS: usize, const COLS: usize, const PLANES: usize> crate::InitInPlace
    for DmaFrameBuffer<NROWS, COLS, PLANES>
{
    fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        Self::validate();
        let ptr = dst.as_mut_ptr();
        // SAFETY: `dst` points to uninitialized storage for a `DmaFrameBuffer`;
        // every plane and the `oe` field are initialized before `format()`, and
        // `&mut *ptr` is only created after all fields are initialized.
        unsafe {
            let planes = core::ptr::addr_of_mut!((*ptr).planes).cast::<PlaneData<NROWS, COLS>>();
            crate::init_array_in_place(planes, PLANES, |slot| {
                PlaneData::init_in_place(slot);
            });
            core::ptr::addr_of_mut!((*ptr).oe).write(OeWindow::Level(255));
            let fb = &mut *ptr;
            fb.format();
            fb
        }
    }
}

impl<const NROWS: usize, const COLS: usize, const PLANES: usize> core::fmt::Debug
    for DmaFrameBuffer<NROWS, COLS, PLANES>
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("DmaFrameBuffer")
            .field("size", &core::mem::size_of_val(&self.planes))
            .field("plane_count", &self.planes.len())
            .field("plane_size", &core::mem::size_of_val(&self.planes[0]))
            .field("oe_window", &self.oe_window())
            .field("brightness", &self.brightness())
            .finish_non_exhaustive()
    }
}

#[cfg(feature = "defmt")]
impl<const NROWS: usize, const COLS: usize, const PLANES: usize> defmt::Format
    for DmaFrameBuffer<NROWS, COLS, PLANES>
{
    fn format(&self, f: defmt::Formatter) {
        defmt::write!(f, "DmaFrameBuffer<{}, {}, {}>", NROWS, COLS, PLANES);
        defmt::write!(f, " size: {}", core::mem::size_of_val(&self.planes));
        defmt::write!(
            f,
            " plane_size: {}",
            core::mem::size_of_val(&self.planes[0])
        );
        defmt::write!(f, " oe_window: {}", self.oe_window());
        defmt::write!(f, " brightness: {}", self.brightness());
    }
}

impl<const NROWS: usize, const COLS: usize, const PLANES: usize> FrameBuffer
    for DmaFrameBuffer<NROWS, COLS, PLANES>
{
    type Word = u16;

    const BCM_SEQUENCE: [BcmLenReps; BCM_SEQUENCE_CAPACITY] = bcm_sequence::<NROWS, COLS, PLANES>();

    const BCM_SEQUENCE_LEN: usize = PLANES;

    const BCM_SEQUENCE_COUNT: usize = 1;

    fn bcm_segment_ptr(&self, index: usize) -> *const u8 {
        assert!(
            index < PLANES,
            "segment index {index} out of range for {PLANES} planes"
        );
        (&raw const self.planes[index]).cast::<u8>()
    }
}

impl<const NROWS: usize, const COLS: usize, const PLANES: usize> FrameBufferOperations
    for DmaFrameBuffer<NROWS, COLS, PLANES>
{
    #[inline]
    fn erase(&mut self) {
        DmaFrameBuffer::<NROWS, COLS, PLANES>::erase(self);
    }

    #[inline]
    fn set_pixel(&mut self, p: Point, color: Color) {
        DmaFrameBuffer::<NROWS, COLS, PLANES>::set_pixel(self, p, color);
    }
}

impl<const NROWS: usize, const COLS: usize, const PLANES: usize> MutableFrameBuffer
    for DmaFrameBuffer<NROWS, COLS, PLANES>
{
}

impl<const NROWS: usize, const COLS: usize, const PLANES: usize> BrightnessControl
    for DmaFrameBuffer<NROWS, COLS, PLANES>
{
    const OE_WINDOW_FULL: usize = span_16::<COLS>();

    #[inline]
    fn oe_window(&self) -> usize {
        DmaFrameBuffer::<NROWS, COLS, PLANES>::oe_window(self)
    }

    #[inline]
    fn set_oe_window(&mut self, on_clocks: usize) {
        DmaFrameBuffer::<NROWS, COLS, PLANES>::set_oe_window(self, on_clocks);
    }

    #[inline]
    fn brightness(&self) -> u8 {
        DmaFrameBuffer::<NROWS, COLS, PLANES>::brightness(self)
    }

    #[inline]
    fn set_brightness(&mut self, level: u8) {
        DmaFrameBuffer::<NROWS, COLS, PLANES>::set_brightness(self, level);
    }
}

impl<const NROWS: usize, const COLS: usize, const PLANES: usize> OriginDimensions
    for DmaFrameBuffer<NROWS, COLS, PLANES>
{
    fn size(&self) -> Size {
        Size::new(COLS as u32, (NROWS * 2) as u32)
    }
}

impl<const NROWS: usize, const COLS: usize, const PLANES: usize> DrawTarget
    for DmaFrameBuffer<NROWS, COLS, PLANES>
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

#[cfg(test)]
mod tests {
    extern crate std;

    use super::super::{OE_ACTIVE, OE_BIT};
    use super::*;
    use crate::{LEAD_BLANK_DELAY, TRAIL_BLANK_DELAY};
    use embedded_graphics::prelude::*;
    use std::format;

    const TEST_COLS: usize = if LEAD_BLANK_DELAY + TRAIL_BLANK_DELAY + 2 > 64 {
        128
    } else {
        64
    };
    type TestBuffer = DmaFrameBuffer<16, TEST_COLS, 8>;

    #[test]
    fn row_format_sets_address_and_control_bits() {
        let mut row = Row::<TEST_COLS>::new();
        row.format(4);

        let last_idx = map_index(TEST_COLS - 1);
        assert_eq!(row.data[last_idx].latch(), true);
        assert_eq!(row.data[last_idx].addr(), 4);

        let first_idx = map_index(0);
        assert_eq!(row.data[first_idx].addr(), 4);
        assert_eq!(row.data[first_idx].latch(), false);
    }

    #[test]
    fn format_sets_expected_row_addresses_for_all_rows() {
        let mut fb = TestBuffer::new();
        fb.format();

        for plane_idx in 0..8 {
            for slot in 0..16 {
                let (prev_addr, _) = slot_addresses::<16>(slot);
                let last_col = map_index(TEST_COLS - 1);
                assert_eq!(
                    fb.planes[plane_idx].rows[slot].data[last_col].addr(),
                    u16::from(prev_addr)
                );
                assert_eq!(fb.planes[plane_idx].rows[slot].data[last_col].latch(), true);
            }
        }
    }

    #[test]
    fn set_pixel_maps_top_half_bits_per_plane() {
        let mut fb = TestBuffer::new();
        let color = Color::new(0b1010_0101, 0b0101_1010, 0b1111_0000);
        fb.set_pixel(Point::new(2, 3), color);

        for plane_idx in 0..8 {
            let bit = plane_idx;
            let entry = fb.planes[plane_idx].rows[map_row_index::<16>(3)].data[map_index(2)];
            assert_eq!(entry.red1(), ((color.r() >> bit) & 1) != 0);
            assert_eq!(entry.grn1(), ((color.g() >> bit) & 1) != 0);
            assert_eq!(entry.blu1(), ((color.b() >> bit) & 1) != 0);
        }
    }

    #[test]
    fn set_pixel_maps_bottom_half_bits_per_plane() {
        let mut fb = TestBuffer::new();
        let color = Color::new(0b1100_0011, 0b0011_1100, 0b1001_0110);
        fb.set_pixel(Point::new(4, 20), color);

        for plane_idx in 0..8 {
            let bit = plane_idx;
            let entry = fb.planes[plane_idx].rows[map_row_index::<16>(4)].data[map_index(4)];
            assert_eq!(entry.red2(), ((color.r() >> bit) & 1) != 0);
            assert_eq!(entry.grn2(), ((color.g() >> bit) & 1) != 0);
            assert_eq!(entry.blu2(), ((color.b() >> bit) & 1) != 0);
        }
    }

    #[test]
    #[cfg(feature = "reverse-row-order")]
    fn reverse_row_order_stores_rows_back_to_front() {
        let mut fb = TestBuffer::new();

        // Slot 0 is streamed first and renders the last panel row; while it
        // is shifted the panel still displays row 0 (latched by the previous
        // frame's final slot), so its entries carry prev_addr 0.
        assert_eq!(fb.planes[0].rows[0].data[map_index(0)].addr(), 0);
        // The final slot renders panel row 0 and carries prev_addr 1.
        assert_eq!(fb.planes[0].rows[15].data[map_index(0)].addr(), 1);

        // Logical row 0 maps to the last memory slot.
        fb.set_pixel(Point::new(2, 0), Color::RED);
        let col2 = map_index(2);
        assert!(fb.planes[7].rows[15].data[col2].red1());
        assert!(!fb.planes[7].rows[0].data[col2].red1());
    }

    #[test]
    fn erase_clears_only_color_bits() {
        let mut fb = TestBuffer::new();
        let oe_before =
            fb.planes[0].rows[map_row_index::<16>(0)].data[map_index(1)].output_enable();
        fb.set_pixel(Point::new(0, 0), Color::WHITE);
        fb.erase();

        for plane in &fb.planes {
            for row in &plane.rows {
                for entry in &row.data {
                    assert!(!entry.red1());
                    assert!(!entry.grn1());
                    assert!(!entry.blu1());
                    assert!(!entry.red2());
                    assert!(!entry.grn2());
                    assert!(!entry.blu2());
                }
            }
        }

        assert_eq!(
            fb.planes[0].rows[map_row_index::<16>(0)].data[map_index(1)].output_enable(),
            oe_before
        );
    }

    #[test]
    fn draw_target_iter_sets_pixels() {
        let mut fb = TestBuffer::new();
        let pixels = [Pixel(Point::new(1, 1), Color::RED)];
        let result = fb.draw_iter(pixels);
        assert!(result.is_ok());

        for plane_idx in 0..8 {
            let bit = plane_idx;
            let entry = fb.planes[plane_idx].rows[map_row_index::<16>(1)].data[map_index(1)];
            assert_eq!(entry.red1(), ((Color::RED.r() >> bit) & 1) != 0);
            assert!(!entry.grn1());
            assert!(!entry.blu1());
        }
    }

    #[test]
    fn set_pixel_ignores_out_of_bounds_and_negative() {
        let mut fb = TestBuffer::new();
        let before = fb.planes;
        fb.set_pixel(Point::new(-1, 0), Color::WHITE);
        fb.set_pixel(Point::new(0, -1), Color::WHITE);
        fb.set_pixel(Point::new(TEST_COLS as i32, 0), Color::WHITE);
        fb.set_pixel(Point::new(0, 32), Color::WHITE);
        assert_eq!(fb.planes, before);
    }

    #[test]
    #[cfg(feature = "skip-black-pixels")]
    fn test_skip_black_pixels_enabled() {
        let mut fb = TestBuffer::new();

        // Set a red pixel first
        fb.set_pixel_internal(10, 5, Color::RED);

        // Verify it's red in the first plane
        let mapped_col_10 = map_index(10);
        assert!(fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].red1());
        assert!(!fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].grn1());
        assert!(!fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].blu1());

        // Now set it to black - with skip-black-pixels enabled, this should be ignored
        fb.set_pixel_internal(10, 5, Color::BLACK);

        // The pixel should still be red (black write was skipped)
        assert!(fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].red1());
        assert!(!fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].grn1());
        assert!(!fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].blu1());
    }

    #[test]
    #[cfg(not(feature = "skip-black-pixels"))]
    fn test_skip_black_pixels_disabled() {
        let mut fb = TestBuffer::new();

        // Set a red pixel first
        fb.set_pixel_internal(10, 5, Color::RED);

        // Verify it's red in the first plane
        let mapped_col_10 = map_index(10);
        assert!(fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].red1());
        assert!(!fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].grn1());
        assert!(!fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].blu1());

        // Now set it to black - with skip-black-pixels disabled, this should overwrite
        fb.set_pixel_internal(10, 5, Color::BLACK);

        // The pixel should now be black (all bits false)
        assert!(!fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].red1());
        assert!(!fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].grn1());
        assert!(!fb.planes[0].rows[map_row_index::<16>(5)].data[mapped_col_10].blu1());
    }

    #[test]
    #[should_panic(expected = "NROWS must be within 1..=32")]
    fn new_panics_for_too_many_rows() {
        let _ = DmaFrameBuffer::<33, TEST_COLS, 8>::new();
    }

    #[test]
    #[should_panic(expected = "PLANES must be within 1..=8")]
    fn new_panics_for_too_many_planes() {
        let _ = DmaFrameBuffer::<16, TEST_COLS, 9>::new();
    }

    #[test]
    #[allow(deprecated)]
    fn bcm_chunk_info_for_common_panel() {
        assert_eq!(TestBuffer::bcm_chunk_count(), 8);
        assert_eq!(
            TestBuffer::bcm_chunk_bytes(),
            core::mem::size_of::<PlaneData<16, TEST_COLS>>()
        );
    }

    #[test]
    fn origin_dimensions_match_panel_geometry() {
        let fb = TestBuffer::new();
        assert_eq!(fb.size(), Size::new(TEST_COLS as u32, 32));
    }

    #[test]
    fn debug_impl_includes_shape_information() {
        let fb = TestBuffer::new();
        let s = format!("{fb:?}");
        assert!(s.contains("DmaFrameBuffer"));
        assert!(s.contains("plane_count"));
        assert!(s.contains("plane_size"));
    }

    #[test]
    fn row_format_sets_expected_blank_and_latch_positions() {
        let mut row = Row::<TEST_COLS>::new();
        row.format(4);

        let oe_active = cfg!(feature = "invert-oe");

        let idx_active = map_index(TRAIL_BLANK_DELAY);
        assert_eq!(row.data[idx_active].output_enable(), oe_active);
        assert_eq!(row.data[idx_active].addr(), 4);

        let idx_blank = map_index(TEST_COLS - LEAD_BLANK_DELAY - 1);
        assert_eq!(row.data[idx_blank].output_enable(), !oe_active);

        let idx_last = map_index(TEST_COLS - 1);
        assert!(row.data[idx_last].latch());
        assert_eq!(row.data[idx_last].addr(), 4);
    }

    #[test]
    fn default_constructors_match_new() {
        let row_default = Row::<TEST_COLS>::default();
        let row_new = Row::<TEST_COLS>::new();
        assert_eq!(row_default, row_new);

        let fb_default = TestBuffer::default();
        let fb_new = TestBuffer::new();
        assert_eq!(fb_default.planes, fb_new.planes);
    }

    #[test]
    fn framebuffer_operations_trait_delegates_correctly() {
        let mut fb = TestBuffer::new();
        FrameBufferOperations::set_pixel(&mut fb, Point::new(3, 5), Color::GREEN);

        assert!(fb.planes[0].rows[map_row_index::<16>(5)].data[map_index(3)].grn1());

        FrameBufferOperations::erase(&mut fb);
        for plane in &fb.planes {
            for row in &plane.rows {
                for entry in &row.data {
                    assert!(!entry.red1());
                    assert!(!entry.grn1());
                    assert!(!entry.blu1());
                    assert!(!entry.red2());
                    assert!(!entry.grn2());
                    assert!(!entry.blu2());
                }
            }
        }
    }

    #[test]
    fn entry_debug_shows_hex_value() {
        let mut entry = Entry::new();
        entry.set_red1(true);
        let s = format!("{entry:?}");
        assert!(s.contains("Entry"));
        assert!(s.contains("0x"));
    }

    #[test]
    fn entry_new_oe_matches_feature() {
        let entry = Entry::new();
        // `Entry::new()` starts blanked, so its OE bit reflects OE_BLANK.
        assert_eq!(entry.output_enable(), !cfg!(feature = "invert-oe"));
    }

    #[test]
    fn make_data_template_oe_polarity() {
        let mut row = Row::<TEST_COLS>::new();
        row.format(4);

        let oe_active = cfg!(feature = "invert-oe");
        let active_idx = map_index(TRAIL_BLANK_DELAY);
        let blank_idx = map_index(TEST_COLS - LEAD_BLANK_DELAY - 1);
        let latch_idx = map_index(TEST_COLS - 1);

        assert_eq!(row.data[active_idx].output_enable(), oe_active);
        assert_eq!(row.data[blank_idx].output_enable(), !oe_active);
        assert_eq!(row.data[latch_idx].output_enable(), !oe_active);
    }

    static STATIC_FB: TestBuffer = TestBuffer::new();

    #[test]
    fn test_static_construction_is_formatted() {
        let runtime_fb = TestBuffer::new();

        for (pi, plane) in STATIC_FB.planes.iter().enumerate() {
            for (ri, row) in plane.rows.iter().enumerate() {
                assert_eq!(
                    row.data, runtime_fb.planes[pi].rows[ri].data,
                    "static vs runtime mismatch at plane {pi}, row {ri}"
                );
                assert_eq!(
                    row.gap, runtime_fb.planes[pi].rows[ri].gap,
                    "static vs runtime gap mismatch at plane {pi}, row {ri}"
                );
            }
        }
    }

    #[test]
    fn test_format_reinitializes_at_runtime() {
        let mut fb = TestBuffer::new();
        fb.erase();
        fb.format();

        for (pi, plane) in fb.planes.iter().enumerate() {
            for (ri, row) in plane.rows.iter().enumerate() {
                assert_eq!(
                    row.data, STATIC_FB.planes[pi].rows[ri].data,
                    "re-formatted vs static mismatch at plane {pi}, row {ri}"
                );
            }
        }
    }

    #[test]
    fn bcm_segment_count_equals_planes() {
        let fb = TestBuffer::new();
        assert_eq!(fb.bcm_segment_count(), 8);
    }

    #[test]
    fn bcm_segments_per_group_is_one() {
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        assert_eq!(fb.bcm_segments_per_group(), 1);
    }

    #[test]
    fn bcm_segments_have_correct_reps() {
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        for i in 0..8 {
            let seg = fb.bcm_segment(i);
            let expected = if i == 0 { 1 } else { 1 << (i - 1) };
            assert_eq!(seg.reps, expected, "wrong reps for segment {i}");
        }
    }

    #[test]
    fn bcm_segments_point_to_plane_data() {
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        let plane_len = core::mem::size_of::<PlaneData<16, TEST_COLS>>();
        for i in 0..8 {
            let seg = fb.bcm_segment(i);
            let expected_ptr = (&raw const fb.planes[i]).cast::<u8>();
            assert_eq!(seg.ptr, expected_ptr, "wrong ptr for segment {i}");
            assert_eq!(seg.len, plane_len * (8 - i), "wrong len for segment {i}");
        }
    }

    #[test]
    fn bcm_segment_total_reps_is_halved_by_coalescing() {
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        let total: usize = (0..fb.bcm_segment_count())
            .map(|i| fb.bcm_segment(i).reps)
            .sum();
        assert_eq!(total, 1 << (8 - 1));
    }

    #[test]
    fn bcm_segment_plane_coverage_matches_bcm_weights() {
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        let plane_bytes = core::mem::size_of::<PlaneData<16, TEST_COLS>>();

        for plane in 0..8usize {
            // Sum the reps of every segment that spans this plane: the
            // segment for plane `first` covers `len / plane_bytes`
            // consecutive planes starting at `first`.
            let mut coverage = 0;
            for first in 0..=plane {
                let seg = fb.bcm_segment(first);
                if first + seg.len / plane_bytes > plane {
                    coverage += seg.reps;
                }
            }
            assert_eq!(coverage, 1 << plane, "plane {plane} coverage wrong");
        }
    }

    #[test]
    #[should_panic(expected = "out of range")]
    fn bcm_segment_panics_for_invalid_index() {
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        let _ = fb.bcm_segment(8);
    }

    #[test]
    fn bcm_sequence_matches_runtime_segments() {
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        assert_eq!(
            TestBuffer::BCM_SEGMENT_COUNT,
            TestBuffer::BCM_SEQUENCE_LEN * TestBuffer::BCM_SEQUENCE_COUNT
        );
        assert_eq!(fb.bcm_segment_count(), TestBuffer::BCM_SEGMENT_COUNT);
        assert_eq!(
            fb.bcm_segments_per_group(),
            TestBuffer::BCM_SEGMENTS_PER_GROUP
        );
        assert_eq!(
            TestBuffer::BCM_SEQUENCE_LEN % TestBuffer::BCM_SEGMENTS_PER_GROUP,
            0
        );
        for i in 0..TestBuffer::BCM_SEGMENT_COUNT {
            let entry = TestBuffer::BCM_SEQUENCE[i % TestBuffer::BCM_SEQUENCE_LEN];
            let seg = fb.bcm_segment(i);
            assert_eq!((seg.len, seg.reps), (entry.len, entry.reps), "segment {i}");
            assert!(!seg.ptr.is_null(), "segment {i} has null pointer");
        }
        for entry in &TestBuffer::BCM_SEQUENCE[TestBuffer::BCM_SEQUENCE_LEN..] {
            assert_eq!(*entry, crate::BcmLenReps::ZERO, "padding must be zero");
        }
    }

    // -----------------------------------------------------------------------
    // Runtime OE window (`set_oe_window` / `set_brightness`)
    // -----------------------------------------------------------------------

    /// `OE` bit level expected at `col` for `setting`.
    fn expected_oe(col: usize, setting: OeWindow) -> u16 {
        let (start, end) = oe_window_16::<TEST_COLS>(setting);
        if col >= start && col < end {
            OE_ACTIVE
        } else {
            OE_BLANK
        }
    }

    /// Number of lit clocks in one plane row for `setting`.
    fn expected_active(setting: OeWindow) -> usize {
        let (start, end) = oe_window_16::<TEST_COLS>(setting);
        end - start
    }

    /// Full brightness must reproduce `new()` bit for bit.
    #[test]
    fn full_oe_window_matches_new() {
        let reference = TestBuffer::new();
        let mut fb = TestBuffer::new();
        fb.set_oe_window(TEST_COLS);
        assert_eq!(fb.planes, reference.planes, "COLS window must equal new()");

        fb.set_oe_window(usize::MAX);
        assert_eq!(
            fb.planes, reference.planes,
            "clamped window must equal new()"
        );
        assert_eq!(fb.oe_window(), span_16::<TEST_COLS>());

        fb.set_brightness(255);
        assert_eq!(
            fb.planes, reference.planes,
            "brightness 255 must equal new()"
        );
        assert_eq!(fb.brightness(), 255);
    }

    /// `OE_WINDOW_FULL` is the full-brightness point, and because every plane
    /// shares one span the duty is exactly `request / OE_WINDOW_FULL`.
    #[test]
    fn oe_window_full_is_the_template() {
        let full = span_16::<TEST_COLS>();
        assert_eq!(<TestBuffer as BrightnessControl>::OE_WINDOW_FULL, full);
        assert_eq!(TestBuffer::oe_window_full(), full);

        let reference = TestBuffer::new();
        let mut fb = TestBuffer::new();

        fb.set_oe_window(full);
        assert_eq!(fb.planes, reference.planes, "full window must equal new()");
        fb.set_oe_window(usize::MAX);
        assert_eq!(
            fb.planes, reference.planes,
            "clamped window must equal new()"
        );
        assert_eq!(fb.oe_window(), full);
        fb.set_oe_window(full - 1);
        assert_ne!(fb.planes, reference.planes, "one clock less must dim");
    }

    /// Each plane row lights `min(w, span)` clocks, never the latch or blanks.
    #[test]
    fn oe_window_counts_active_clocks_per_plane() {
        let mut fb = TestBuffer::new();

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
            let expected = expected_active(setting);

            for (plane_idx, plane) in fb.planes.iter().enumerate() {
                for (slot, row) in plane.rows.iter().enumerate() {
                    let mut active = 0;
                    for col in 0..TEST_COLS {
                        let entry = row.data[map_index(col)];
                        assert_eq!(
                            entry.0 & OE_BIT,
                            expected_oe(col, setting),
                            "plane {plane_idx} slot {slot} col {col} {setting:?}"
                        );
                        if entry.0 & OE_BIT == OE_ACTIVE {
                            active += 1;
                        }
                    }
                    assert_eq!(
                        active, expected,
                        "plane {plane_idx} slot {slot} {setting:?}: \
                         {active} lit clocks, expected {expected}"
                    );

                    // Latch and gap entries are never touched.
                    let latch_idx = map_index(TEST_COLS - 1);
                    assert_eq!(row.data[latch_idx].0 & OE_BIT, OE_BLANK);
                    assert!(row.data[latch_idx].latch());
                    for entry in &row.gap {
                        assert_eq!(entry.0 & OE_BIT, OE_BLANK);
                    }
                }
            }
        }
    }

    /// The compile-time lead/trail blanks survive any window.
    #[test]
    fn oe_window_preserves_lead_and_trail_blank() {
        let mut fb = TestBuffer::new();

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

            for row in &fb.planes[0].rows {
                for col in 0..TRAIL_BLANK_DELAY {
                    assert_eq!(
                        row.data[map_index(col)].0 & OE_BIT,
                        OE_BLANK,
                        "col {col} must stay trail blank at {setting:?}"
                    );
                }
                for col in TEST_COLS - LEAD_BLANK_DELAY - 1..TEST_COLS {
                    assert_eq!(
                        row.data[map_index(col)].0 & OE_BIT,
                        OE_BLANK,
                        "col {col} must stay lead blank at {setting:?}"
                    );
                }
            }
        }
    }

    /// Windows are absolute and survive `format()`.
    #[test]
    fn oe_window_is_idempotent_and_survives_format() {
        let mut stepwise = TestBuffer::new();
        stepwise.set_oe_window(7);
        stepwise.set_oe_window(13);
        stepwise.set_oe_window(13);
        stepwise.format();

        let mut direct = TestBuffer::new();
        direct.set_oe_window(13);

        assert_eq!(stepwise.planes, direct.planes);

        stepwise.set_oe_window(TEST_COLS);
        assert_eq!(stepwise.planes, TestBuffer::new().planes);
    }

    /// Brightness 0 blanks every pixel entry.
    #[test]
    fn brightness_zero_blanks_every_entry() {
        let mut fb = TestBuffer::new();
        fb.set_brightness(0);
        assert_eq!(fb.oe_window(), 0);
        assert_eq!(fb.brightness(), 0);

        for plane in &fb.planes {
            for row in &plane.rows {
                for entry in &row.data {
                    assert_eq!(entry.0 & OE_BIT, OE_BLANK);
                }
            }
        }
    }

    /// Dimming keeps colour data and non-OE control bits intact, and drawing
    /// or erasing afterwards leaves the window alone.
    #[test]
    fn oe_window_preserves_colour_and_survives_drawing() {
        let mut fb = TestBuffer::new();
        for y in 0..32 {
            for x in 0..TEST_COLS {
                fb.set_pixel(
                    Point::new(x as i32, y as i32),
                    Color::new((x * 5) as u8, (y * 9) as u8, (x ^ y) as u8),
                );
            }
        }

        let before = fb;
        fb.set_brightness(40);

        for (plane_idx, plane) in fb.planes.iter().enumerate() {
            for (slot, row) in plane.rows.iter().enumerate() {
                for col in 0..TEST_COLS {
                    let idx = map_index(col);
                    let new = row.data[idx].0;
                    let old = before.planes[plane_idx].rows[slot].data[idx].0;
                    assert_eq!(new & COLOR_MASK, old & COLOR_MASK);
                    assert_eq!(
                        new & !(OE_BIT | COLOR_MASK),
                        old & !(OE_BIT | COLOR_MASK),
                        "control bits changed at plane {plane_idx} slot {slot} col {col}"
                    );
                }
            }
        }

        let dimmed = fb;

        fb.erase();
        for (plane_idx, plane) in fb.planes.iter().enumerate() {
            for (slot, row) in plane.rows.iter().enumerate() {
                for col in 0..TEST_COLS {
                    let idx = map_index(col);
                    assert_eq!(
                        row.data[idx].0 & OE_BIT,
                        dimmed.planes[plane_idx].rows[slot].data[idx].0 & OE_BIT,
                        "window lost at plane {plane_idx} slot {slot} col {col}"
                    );
                }
            }
        }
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
            let mut runtime = TestBuffer::new();
            match setting {
                OeWindow::Clocks(on_clocks) => runtime.set_oe_window(on_clocks as usize),
                OeWindow::Level(level) => runtime.set_brightness(level),
            }

            let mut via_format = TestBuffer::new();
            via_format.oe = setting;
            via_format.format();

            assert_eq!(
                via_format.planes, runtime.planes,
                "format() and set_oe_window() disagree at {setting:?}"
            );

            // Re-running format() must be idempotent too.
            via_format.format();
            assert_eq!(via_format.planes, runtime.planes);
        }
    }

    /// The getters report whichever control was used last.
    #[test]
    fn getters_report_both_modes() {
        let mut fb = TestBuffer::new();
        let span = span_16::<TEST_COLS>();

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
            <TestBuffer as BrightnessControl>::OE_WINDOW_FULL,
            span_16::<TEST_COLS>()
        );

        let mut via_trait = TestBuffer::new();
        BrightnessControl::set_oe_window(&mut via_trait, 11);
        assert_eq!(BrightnessControl::oe_window(&via_trait), 11);
        BrightnessControl::set_brightness(&mut via_trait, 100);

        let mut inherent = TestBuffer::new();
        inherent.set_brightness(100);

        assert_eq!(via_trait.planes, inherent.planes);
        assert_eq!(
            BrightnessControl::brightness(&via_trait),
            inherent.brightness()
        );

        // The raw trait setter matches the inherent one too.
        BrightnessControl::set_oe_window(&mut via_trait, 7);
        inherent.set_oe_window(7);
        assert_eq!(via_trait.planes, inherent.planes);
    }

    #[test]
    fn init_in_place_matches_new() {
        let mut storage = core::mem::MaybeUninit::<TestBuffer>::uninit();
        let in_place = TestBuffer::init_in_place(&mut storage);
        let direct = TestBuffer::new();
        assert_eq!(in_place.planes, direct.planes);
        assert_eq!(in_place.oe, direct.oe);
        assert_eq!(in_place.oe_window(), direct.oe_window());
        assert_eq!(in_place.brightness(), direct.brightness());
    }
}
