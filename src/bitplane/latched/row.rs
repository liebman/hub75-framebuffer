//! Row-major bitplane framebuffer for an 8-bit latched HUB75 interface.
//!
//! Unlike the plane-major [`super::frame::DmaFrameBuffer`] which stores all
//! rows for one bit-plane together, this framebuffer groups all bit-planes
//! for a single row contiguously. This layout is optimized for row-by-row
//! BCM rendering where the DMA driver replays each plane's pixel data
//! multiple times (for brightness weighting) before moving to the next row.
//!
//! # Memory Layout
//!
//! ```text
//! DmaFrameBuffer<NROWS, COLS, PLANES>
//! ├── rows: [RowData<COLS, PLANES>; NROWS]
//! │   └── RowData
//! │       ├── planes: [PlaneRow<COLS>; PLANES]   -- LSB-first
//! │       │   └── PlaneRow
//! │       │       ├── data: [Entry; COLS]
//! │       │       └── address: [Address; 4]
//! │       └── gap: [Entry; INTER_ROW_BLANK]      -- inter-row blanking gap
//! ```
//!
//! The gap is stored after the planes but is *streamed* between plane 0
//! and plane 1: each BCM segment carries its own pointer, so streaming
//! order is independent of storage order.
//!
//! Planes are stored **LSB-first**: plane 0 carries the least-significant
//! bit and is displayed once per row; plane `PLANES-1` carries the MSB and
//! is displayed `2^(PLANES-1)` times per row. This ordering means the stale
//! display during the first plane after a row change has minimal visual
//! weight (a single rep at LSB weight), eliminating the need for a separate
//! primer segment.
//!
//! # Addressing and Blanking
//!
//! Every plane's pixel data is followed by its four address bytes, which are
//! always blanked and pulse LAT — so OE is guaranteed to be blank during
//! every latch without any per-plane blanking. The row address changes
//! exactly once per scan row, inside plane 0's address bytes (i.e. after
//! plane 0's pixel data has been shifted out): the external latch holds the
//! previous row's address throughout plane 0's shift, so every plane simply
//! carries the *current* row address. Unlike the plain row-major layout
//! there is no `prev_addr` handling.
//!
//! Blanking is applied only around that single address change, mirroring the
//! plain row-major layout:
//!
//! - **Plane 0** (LSB, first): `LEAD_BLANK_DELAY` trailing blanked entries —
//!   its address bytes change the row address.
//! - **Inter-row gap** (with an `inter-row-blank-*` feature): blanked dead
//!   entries streamed immediately after plane 0's address bytes, giving slow
//!   row drivers extra blanked time right at the latch and address change.
//! - **Plane 1** (second): `TRAIL_BLANK_DELAY` leading blanked entries — it
//!   immediately follows the address change (and the gap).
//! - **Plane PLANES-1** (MSB, last): runs full-width like the middle planes;
//!   its address bytes are followed by the next row's plane 0, and no
//!   address change occurs there.
//! - **PLANES == 1**: the single plane both precedes and follows the address
//!   change, so it gets both the lead and the trail blank. The gap is
//!   streamed after the single plane's address bytes.
//! - All other planes run a full-width OE window.
//!
//! `LEAD_BLANK_DELAY` and `TRAIL_BLANK_DELAY` default to 0 for latched
//! framebuffers (the four blanked address bytes already cover the latch);
//! enable the `lead-blank-*` / `trail-blank-*` features for panels that need
//! more settling time around the latch and address change.
//!
//! The inter-row gap appears only once per scan row — streamed between
//! plane 0 (whose address bytes latch the data and change the row address)
//! and plane 1 — rather than once per plane as in the plane-major layout.
//!
//! # DMA Descriptor Pattern
//!
//! The plane rows of a row are contiguous (`repr(C)`), so each BCM segment
//! streams a whole *suffix* of planes (address bytes included): the segment
//! for plane `k` starts at plane `k` and covers planes `k..PLANES`, repeated
//! just enough times to bring plane `k`'s total coverage to `2^k` displays
//! per row. This halves the number of DMA transfers per row —
//! `2^(PLANES-1)` instead of `2^PLANES - 1` — while the streamed bytes, and
//! therefore the brightness, are unchanged.
//!
//! In [`FrameBuffer`] terms, one row's segments form
//! one *sequence* — which is also one *group* (a single DMA transfer per
//! row); one refresh is that sequence repeated `NROWS` times.
//!
//! For each row the driver builds descriptors like (no inter-row gap):
//!
//! ```text
//! planes 0..PLANES      × 1 rep        → rows[r].planes[0..]
//! planes 1..PLANES      × 1 rep        → rows[r].planes[1..]
//! planes 2..PLANES      × 2 reps       → rows[r].planes[2..]
//! …
//! plane  PLANES-1 (MSB) × 2^(PLANES-2) → rows[r].planes[PLANES-1]
//! ```
//!
//! With an `inter-row-blank-*` feature enabled, plane 0 stands alone so the
//! gap can be streamed right after its address bytes (where the row address
//! changes), and plane 1's segment gets a second rep to preserve its weight:
//!
//! ```text
//! plane 0 (LSB)         × 1 rep        → rows[r].planes[0]
//! inter-row gap         × 1            → rows[r].gap
//! planes 1..PLANES      × 2 reps       → rows[r].planes[1..]
//! planes 2..PLANES      × 2 reps       → rows[r].planes[2..]
//! …
//! plane  PLANES-1 (MSB) × 2^(PLANES-2) → rows[r].planes[PLANES-1]
//! ```
//!
//! # Runtime brightness
//!
//! The blanking spans above double as the brightness window: dimming narrows it
//! at run time via [`BrightnessControl`] and `set_oe_window()`, rewriting only
//! the `OE` bits of the pixel entries in the centre of each plane's active span.
//! Because plane 0 carries the lead blank and plane 1 the trail blank, their
//! spans differ, so one request is scaled into each plane separately
//! (`round(request * span / OE_WINDOW_FULL)`) — that keeps every plane dimmed by
//! the same fraction. Every plane keeps its BCM weight, so the geometry
//! described here is never violated.

use core::convert::Infallible;

use embedded_graphics::pixelcolor::RgbColor;
use embedded_graphics::prelude::{DrawTarget, OriginDimensions, Point, Size};

use super::{
    map_index, oe_span, oe_window_8_row, Address, Entry, OeWindow, ADDR_TABLE, INTER_ROW_BLANK,
    OE_ACTIVE, OE_BLANK,
};
use crate::Color;
use crate::{
    brightness_to_window, window_to_brightness, BrightnessControl, FrameBufferOperations,
    MutableFrameBuffer,
};
use crate::{map_row_index, slot_addresses};
use crate::{BcmLenReps, FrameBuffer, BCM_SEQUENCE_CAPACITY};

/// One bit-plane's payload for a single scan row: `COLS` pixel bytes
/// followed by the four address bytes that latch the shifted data and select
/// the row.
#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(C)]
pub struct PlaneRow<const COLS: usize> {
    pub(crate) data: [Entry; COLS],
    pub(crate) address: [Address; 4],
}

impl<const COLS: usize> PlaneRow<COLS> {
    const fn new() -> Self {
        Self {
            data: [Entry::new(); COLS],
            address: [Address::new(); 4],
        }
    }

    fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        let ptr = dst.as_mut_ptr();
        // SAFETY: `dst` points to uninitialized storage for a `PlaneRow`, and
        // every field is written before the reference is returned.
        unsafe {
            let data = core::ptr::addr_of_mut!((*ptr).data).cast::<Entry>();
            let mut i = 0;
            while i < COLS {
                data.add(i).write(Entry::new());
                i += 1;
            }
            let address = core::ptr::addr_of_mut!((*ptr).address).cast::<Address>();
            let mut i = 0;
            while i < 4 {
                address.add(i).write(Address::new());
                i += 1;
            }
            &mut *ptr
        }
    }
}

/// Byte size of the inter-row blanking gap segment (streamed between
/// plane 0 and plane 1).
const GAP_BYTES: usize = INTER_ROW_BLANK * core::mem::size_of::<Entry>();

/// Whether this configuration has a non-empty inter-row gap segment.
#[allow(clippy::absurd_extreme_comparisons)]
const HAS_GAP: bool = GAP_BYTES > 0;

/// Coalesced BCM suffix for plane `plane_idx`: returns
/// `(covered_planes, reps)` — how many planes the segment spans (starting at
/// `plane_idx`) and how many times that suffix is streamed. See the
/// module-level "DMA Descriptor Pattern" section for the full scheme.
///
/// With an inter-row gap, plane 0 stands alone (the gap segment is streamed
/// between plane 0 and plane 1), so plane 1's segment needs 2 reps to
/// preserve its weight.
const fn plane_suffix(plane_idx: usize, planes: usize) -> (usize, usize) {
    let covered = if HAS_GAP && plane_idx == 0 {
        1
    } else {
        planes - plane_idx
    };
    let reps = if plane_idx == 0 {
        1
    } else if HAS_GAP && plane_idx == 1 {
        2
    } else {
        1 << (plane_idx - 1)
    };
    (covered, reps)
}

/// BCM sequence for one row: one entry per plane (each streaming the
/// contiguous plane suffix `plane..PLANES`), plus the inter-row gap segment
/// when enabled. Entries past the sequence are zero padding.
#[allow(clippy::absurd_extreme_comparisons)]
const fn bcm_sequence<const COLS: usize, const PLANES: usize>(
) -> [BcmLenReps; BCM_SEQUENCE_CAPACITY] {
    let gap = HAS_GAP as usize;
    let seq_len = PLANES + gap;
    assert!(seq_len <= BCM_SEQUENCE_CAPACITY);
    let plane_bytes = core::mem::size_of::<PlaneRow<COLS>>();
    let mut seq = [BcmLenReps::ZERO; BCM_SEQUENCE_CAPACITY];
    let mut within = 0usize;
    while within < seq_len {
        let entry = if within == 0 {
            let (covered, reps) = plane_suffix(0, PLANES);
            BcmLenReps {
                len: plane_bytes * covered,
                reps,
            }
        } else if HAS_GAP && within == 1 {
            BcmLenReps {
                len: GAP_BYTES,
                reps: 1,
            }
        } else {
            let (covered, reps) = plane_suffix(within - gap, PLANES);
            BcmLenReps {
                len: plane_bytes * covered,
                reps,
            }
        };
        seq[within] = entry;
        within += 1;
    }
    seq
}

/// `(trail_blank, lead_blank)` flags for plane `p`.
///
/// Plane 0 is shifted out on the current row address and its address bytes
/// perform the address change, so it takes the lead blank; plane 1 follows
/// that change and takes the trail blank. With a single plane both apply.
///
/// Shared by [`RowData::format`] and the runtime OE window so the two can never
/// disagree about which columns belong to which blanking region.
#[inline]
const fn plane_blanking(p: usize, planes: usize) -> (bool, bool) {
    let trail = p == 1 || (p == 0 && planes == 1);
    let lead = p == 0;
    (trail, lead)
}

/// Widest usable on-time across the planes of this layout.
///
/// Used to report a raw window when the buffer is in normalized mode.
#[inline]
const fn max_span<const COLS: usize, const PLANES: usize>() -> usize {
    let mut p = 0;
    let mut max = 0;
    while p < PLANES {
        let (trail, lead) = plane_blanking(p, PLANES);
        let (lo, hi) = oe_span(COLS, trail, lead, false);
        if hi - lo > max {
            max = hi - lo;
        }
        p += 1;
    }
    max
}

/// The `[start, end)` window lit for plane `p`'s blanking flags.
///
/// The width is clamped to the plane's active span and centred in it, so it can
/// never reach the blanked columns or the address bytes. [`OeWindow::Level`] is
/// scaled against this plane's own span, so every plane is dimmed by the same
/// fraction even though plane 0 carries the lead blank and plane 1 the trail
/// blank.
#[inline]
const fn oe_window<const COLS: usize, const PLANES: usize>(
    setting: OeWindow,
    trail_blank: bool,
    lead_blank: bool,
) -> (usize, usize) {
    oe_window_8_row::<COLS>(setting, trail_blank, lead_blank, max_span::<COLS, PLANES>())
}

/// Builds a per-plane pixel template for the row-major layout.
///
/// Blanking is applied only around the single address change, which happens
/// inside plane 0's address bytes (mirroring the plain row-major layout).
/// The address bytes themselves are always blanked, so blank-during-latch
/// needs no help from the pixel stream.
///
/// - `trail_blank`: blank the `TRAIL_BLANK_DELAY` leading entries — used by
///   the plane that immediately follows the address change (plane 1, or
///   plane 0 when `PLANES == 1`).
/// - `lead_blank`: blank the `LEAD_BLANK_DELAY` trailing entries — used by
///   plane 0, whose address bytes change the row address.
/// - `setting`: runtime `OE` window folded into the template
///   (`OE_WINDOW_FULL` = full brightness).
#[inline]
#[allow(clippy::absurd_extreme_comparisons)]
const fn make_row_plane_template<const COLS: usize, const PLANES: usize>(
    trail_blank: bool,
    lead_blank: bool,
    setting: OeWindow,
) -> [Entry; COLS] {
    let mut data = [Entry::new(); COLS];
    // Hoisted out of the loop: the window is constant for the whole row.
    let (start, end) = oe_window::<COLS, PLANES>(setting, trail_blank, lead_blank);
    let mut i = 0;
    while i < COLS {
        data[map_index(i)].0 = if i >= start && i < end {
            OE_ACTIVE
        } else {
            OE_BLANK
        };
        i += 1;
    }
    data
}

/// One scan row's complete data: all bit-planes (LSB-first), each with its
/// own address bytes, followed by the inter-row blanking gap.
///
/// The gap is stored after the planes but is *streamed* between plane 0
/// (whose address bytes change the row address) and plane 1.
///
/// Every plane carries the *current* row address; the external latch holds
/// the previous row's address throughout plane 0's shift, so the previously
/// latched plane displays on the correct row during every shift window.
#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(C)]
pub struct RowData<const COLS: usize, const PLANES: usize> {
    pub(crate) planes: [PlaneRow<COLS>; PLANES],
    pub(crate) gap: [Entry; INTER_ROW_BLANK],
}

impl<const COLS: usize, const PLANES: usize> RowData<COLS, PLANES> {
    const fn new() -> Self {
        Self {
            planes: [PlaneRow::new(); PLANES],
            gap: [Entry::new(); INTER_ROW_BLANK],
        }
    }

    fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        let ptr = dst.as_mut_ptr();
        // SAFETY: `dst` points to uninitialized storage for a `RowData`; every
        // plane and the gap are initialized below.
        unsafe {
            let planes = core::ptr::addr_of_mut!((*ptr).planes).cast::<PlaneRow<COLS>>();
            crate::init_array_in_place(planes, PLANES, |slot| {
                PlaneRow::init_in_place(slot);
            });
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

    /// Format control signals for this row.
    ///
    /// `addr` is the current row address, carried by every plane's address
    /// bytes. The address change happens inside plane 0's address bytes, so
    /// plane 0 gets the lead blank and plane 1 gets the trail blank (plane 0
    /// gets both when `PLANES == 1`). All other planes run full-width.
    ///
    /// `setting` is the runtime `OE` window folded into the templates.
    const fn format(&mut self, addr: u8, setting: OeWindow) {
        let src_addr = ADDR_TABLE[addr as usize];

        let mut p = 0;
        while p < PLANES {
            let (trail_blank, lead_blank) = plane_blanking(p, PLANES);
            let template =
                make_row_plane_template::<COLS, PLANES>(trail_blank, lead_blank, setting);
            let mut c = 0;
            while c < COLS {
                self.planes[p].data[c] = template[c];
                c += 1;
            }
            self.planes[p].address[0] = src_addr[0];
            self.planes[p].address[1] = src_addr[1];
            self.planes[p].address[2] = src_addr[2];
            self.planes[p].address[3] = src_addr[3];
            p += 1;
        }

        let mut i = 0;
        // INTER_ROW_BLANK is 0 unless an inter-row-blank-* feature is enabled.
        #[allow(clippy::absurd_extreme_comparisons)]
        while i < INTER_ROW_BLANK {
            self.gap[i].0 = OE_BLANK;
            i += 1;
        }
    }

    /// Rewrites only the `OE` bit of every pixel entry for `setting`.
    ///
    /// Colour bits, the address bytes and the inter-row gap are untouched.
    /// [`OeWindow::Level(255)`] restores the full-brightness template.
    const fn apply_oe_window(&mut self, setting: OeWindow) {
        let mut p = 0;
        while p < PLANES {
            let (trail_blank, lead_blank) = plane_blanking(p, PLANES);
            // Hoisted out of the column loop: constant for the whole plane row.
            let (start, end) = oe_window::<COLS, PLANES>(setting, trail_blank, lead_blank);

            let mut c = 0;
            while c < COLS {
                self.planes[p].data[map_index(c)].set_oe_active(c >= start && c < end);
                c += 1;
            }

            p += 1;
        }
    }
}

/// Row-major BCM framebuffer for row-by-row Binary Code Modulation.
///
/// See the [module-level documentation](self) for layout details and DMA
/// descriptor patterns.
///
/// # Type Parameters
/// - `NROWS`: number of multiplexed row pairs (panel height / 2)
/// - `COLS`: number of columns (panel width)
/// - `PLANES`: number of bit-planes (typically 8 for full 8-bit colour)
#[derive(Copy, Clone)]
#[repr(C, align(4))]
pub struct DmaFrameBuffer<const NROWS: usize, const COLS: usize, const PLANES: usize> {
    pub(crate) rows: [RowData<COLS, PLANES>; NROWS],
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
            COLS.is_multiple_of(4),
            "esp32-ordering feature requires COLS to be divisible by 4"
        );
    }

    /// Creates a new framebuffer, pre-formatted and ready for use.
    ///
    /// # Panics
    /// Panics if `NROWS` is not within `1..=32` (5-bit row address) or
    /// `PLANES` is not within `1..=8` (8-bit color depth). With the
    /// `esp32-ordering` feature, also panics if `COLS` is not divisible
    /// by 4 (the ESP32's byte-order rearrangement requires column counts
    /// that are multiples of 4). In const contexts (e.g. `static`
    /// framebuffers) this is a compile-time error.
    ///
    /// # Memory placement (⚠️ large buffer)
    ///
    /// This framebuffer is an inline array (roughly
    /// `PLANES × NROWS × (COLS + gap)` bytes). A 64×64 panel at `PLANES = 8`
    /// is tens of kilobytes, which can overflow a small task stack if bound
    /// to a local `let` (fine if the stack is large enough). For embedded
    /// use, give the mutable framebuffer a `'static` home that hands out
    /// `&'static mut`: use
    /// `static_cell::ConstStaticCell::new(Self::new())` for a compile-time
    /// image, or `StaticCell::new()` with [`Self::init_in_place`] for `.bss`
    /// storage without a flash image. Never use `static mut`. See the
    /// crate-level **Memory placement** section for worked examples.
    #[must_use]
    pub const fn new() -> Self {
        Self::validate();
        let mut instance = Self {
            rows: [RowData::new(); NROWS],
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
    /// use hub75_framebuffer::bitplane::latched::row::DmaFrameBuffer;
    /// use static_cell::StaticCell;
    ///
    /// type Fb = DmaFrameBuffer<16, 64, 4>;
    /// static FB: StaticCell<Fb> = StaticCell::new();
    /// let fb = Fb::init_in_place(FB.uninit());
    /// ```
    #[must_use]
    pub fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        <Self as crate::InitInPlace>::init_in_place(dst)
    }

    /// Number of bit-planes.
    #[must_use]
    #[deprecated(since = "0.11.0", note = "use BCM_SEQUENCE instead")]
    pub const fn bcm_chunk_count() -> usize {
        PLANES
    }

    /// Byte size of one plane's payload for a single row (pixel data plus
    /// its four address bytes).
    #[must_use]
    #[deprecated(since = "0.11.0", note = "use BCM_SEQUENCE instead")]
    pub const fn bcm_chunk_bytes() -> usize {
        core::mem::size_of::<PlaneRow<COLS>>()
    }

    /// Number of multiplexed scan rows.
    #[must_use]
    pub const fn bcm_row_count() -> usize {
        NROWS
    }

    /// Byte size of the per-row inter-row blanking gap.
    #[must_use]
    pub const fn bcm_row_bytes() -> usize {
        GAP_BYTES
    }

    /// Formats the framebuffer with row addresses and control bits.
    ///
    /// Every plane carries the current row address; blanking is applied
    /// around the plane0→plane1 address change. See the module-level
    /// documentation for the exact distribution.
    ///
    /// The current [`BrightnessControl`] window is folded into the same pass, so
    /// re-initialising never resets the brightness to full.
    #[inline]
    pub const fn format(&mut self) {
        let setting = self.oe;
        let mut slot = 0;
        while slot < NROWS {
            let (_, addr) = slot_addresses::<NROWS>(slot);
            self.rows[slot].format(addr, setting);
            slot += 1;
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
        let full = max_span::<COLS, PLANES>();
        let on_clocks = if on_clocks > full { full } else { on_clocks };
        self.set_setting(OeWindow::Clocks(on_clocks as u32));
    }

    /// Raw `OE` window currently in effect, in pixel clocks.
    #[must_use]
    #[inline]
    pub const fn oe_window(&self) -> usize {
        match self.oe {
            OeWindow::Clocks(on_clocks) => on_clocks as usize,
            OeWindow::Level(level) => brightness_to_window(level, max_span::<COLS, PLANES>()),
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
        max_span::<COLS, PLANES>()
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
            OeWindow::Clocks(on_clocks) => {
                window_to_brightness(on_clocks as usize, max_span::<COLS, PLANES>())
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

        for row in &mut self.rows {
            row.apply_oe_window(setting);
        }
    }

    /// Erase pixel colours while preserving row control data.
    #[inline]
    pub fn erase(&mut self) {
        const MASK: u8 = !crate::pinmap::LATCHED_COLOR_MASK;
        for row in &mut self.rows {
            for plane in &mut row.planes {
                for entry in &mut plane.data {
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
        for (plane_idx, plane) in self.rows[row_idx].planes.iter_mut().enumerate() {
            let bit = (lsb_bit + plane_idx) as u32;
            let bits = ((u8::from(((blue >> bit) & 1) != 0)) << 2)
                | ((u8::from(((green >> bit) & 1) != 0)) << 1)
                | u8::from(((red >> bit) & 1) != 0);
            let entry = &mut plane.data[col_idx];
            if is_top {
                entry.set_color0_bits(bits);
            } else {
                entry.set_color1_bits(bits);
            }
        }
    }

    /// Returns a pointer and byte length for a plane's payload (pixel data
    /// plus its four address bytes) within a single row.
    ///
    /// # Panics
    /// Panics if `row_idx >= NROWS` or `plane_idx >= PLANES`.
    #[must_use]
    pub fn pixel_row_ptr_len(&self, row_idx: usize, plane_idx: usize) -> (*const u8, usize) {
        assert!(
            row_idx < NROWS,
            "row_idx {row_idx} out of range for {NROWS} rows"
        );
        assert!(
            plane_idx < PLANES,
            "plane_idx {plane_idx} out of range for {PLANES} planes"
        );
        let ptr = (&raw const self.rows[row_idx].planes[plane_idx]).cast::<u8>();
        let len = core::mem::size_of::<PlaneRow<COLS>>();
        (ptr, len)
    }

    /// Returns a pointer and byte length for a row's inter-row blanking gap.
    ///
    /// The gap is streamed between plane 0 (whose address bytes latch the
    /// data and change the row address) and plane 1. Returns length 0 when
    /// no `inter-row-blank-*` feature is enabled.
    ///
    /// # Panics
    /// Panics if `row_idx >= NROWS`.
    #[must_use]
    pub fn gap_ptr_len(&self, row_idx: usize) -> (*const u8, usize) {
        assert!(
            row_idx < NROWS,
            "row_idx {row_idx} out of range for {NROWS} rows"
        );
        let ptr = (&raw const self.rows[row_idx].gap).cast::<u8>();
        (ptr, GAP_BYTES)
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
        // every row and the `oe` field are initialized before `format()`, and
        // `&mut *ptr` is only created after all fields are initialized.
        unsafe {
            let rows = core::ptr::addr_of_mut!((*ptr).rows).cast::<RowData<COLS, PLANES>>();
            crate::init_array_in_place(rows, NROWS, |slot| {
                RowData::init_in_place(slot);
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
            .field("size", &core::mem::size_of_val(self))
            .field("row_count", &NROWS)
            .field("planes", &PLANES)
            .field("cols", &COLS)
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
        defmt::write!(f, " size: {}", core::mem::size_of_val(self));
        defmt::write!(f, " oe_window: {}", self.oe_window());
        defmt::write!(f, " brightness: {}", self.brightness());
    }
}

impl<const NROWS: usize, const COLS: usize, const PLANES: usize> FrameBuffer
    for DmaFrameBuffer<NROWS, COLS, PLANES>
{
    type Word = u8;

    const BCM_SEQUENCE: [BcmLenReps; BCM_SEQUENCE_CAPACITY] = bcm_sequence::<COLS, PLANES>();

    const BCM_SEQUENCE_LEN: usize = PLANES + HAS_GAP as usize;

    const BCM_SEQUENCE_COUNT: usize = NROWS;

    const BCM_SEGMENTS_PER_GROUP: usize = PLANES + HAS_GAP as usize;

    fn bcm_segment_ptr(&self, index: usize) -> *const u8 {
        let gap = usize::from(HAS_GAP);
        let segments_per_row = PLANES + gap;
        assert!(
            index < NROWS * segments_per_row,
            "segment index {index} out of range"
        );
        let row_idx = index / segments_per_row;
        let within_row = index % segments_per_row;
        if within_row == 0 {
            let (ptr, _) = self.pixel_row_ptr_len(row_idx, 0);
            ptr
        } else if HAS_GAP && within_row == 1 {
            let (ptr, _) = self.gap_ptr_len(row_idx);
            ptr
        } else {
            let plane_idx = within_row - gap;
            let (ptr, _) = self.pixel_row_ptr_len(row_idx, plane_idx);
            ptr
        }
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
    const OE_WINDOW_FULL: usize = max_span::<COLS, PLANES>();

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

    use super::super::{LATCHED_OE_BIT, OE_ACTIVE};
    use super::*;
    use crate::{LEAD_BLANK_DELAY, TRAIL_BLANK_DELAY};
    use embedded_graphics::prelude::*;
    use std::format;

    const TEST_COLS: usize = if LEAD_BLANK_DELAY + TRAIL_BLANK_DELAY + 2 > 64 {
        128
    } else {
        64
    };
    const TEST_PLANES: usize = 8;
    type TestBuffer = DmaFrameBuffer<16, TEST_COLS, TEST_PLANES>;

    #[test]
    fn format_sets_current_row_address_for_all_planes() {
        let fb = TestBuffer::new();

        for slot in 0..16 {
            let (_, addr) = slot_addresses::<16>(slot);
            for plane_idx in 0..TEST_PLANES {
                let plane = &fb.rows[slot].planes[plane_idx];
                assert_eq!(
                    plane.address[map_index(0)].addr(),
                    addr,
                    "slot {slot} plane {plane_idx} addr byte 0 should be the current row"
                );
                assert_eq!(
                    plane.address[map_index(1)].addr(),
                    addr,
                    "slot {slot} plane {plane_idx} addr byte 1 should be the current row"
                );
                assert_eq!(
                    plane.address[map_index(2)].addr(),
                    addr,
                    "slot {slot} plane {plane_idx} addr byte 2 should be the current row"
                );
                assert_eq!(
                    plane.address[map_index(3)].0,
                    OE_BLANK,
                    "slot {slot} plane {plane_idx} addr byte 3 should be blanked with addr 0"
                );
            }
        }
    }

    #[test]
    fn address_bytes_have_two_latch_pulses() {
        let fb = TestBuffer::new();

        for row in &fb.rows {
            for plane in &row.planes {
                let latch_count = plane.address.iter().filter(|a| a.latch()).count();
                assert_eq!(latch_count, 2, "expected exactly two latch pulses");
                assert!(plane.address[map_index(0)].latch());
                assert!(plane.address[map_index(1)].latch());
            }
        }
    }

    #[test]
    fn planes_match_row_plane_template() {
        let fb = TestBuffer::new();

        for row_idx in 0..16 {
            for p in 0..TEST_PLANES {
                let expected = make_row_plane_template::<TEST_COLS, TEST_PLANES>(
                    p == 1,
                    p == 0,
                    OeWindow::Level(255),
                );
                assert_eq!(
                    fb.rows[row_idx].planes[p].data, expected,
                    "row {row_idx} plane {p} doesn't match template"
                );
            }
        }
    }

    #[test]
    fn first_plane_has_lead_blank_only() {
        let fb = TestBuffer::new();
        let oe_active = !cfg!(feature = "invert-oe");

        for row in &fb.rows {
            let plane = &row.planes[0];

            // No trail blank: plane 0 follows the previous row's last plane
            // and its (blanked) address bytes; no address change happens at
            // its start.
            let first_idx = map_index(0);
            assert_eq!(
                plane.data[first_idx].output_enable(),
                oe_active,
                "plane 0: first pixel should have OE active (no trail blank)"
            );

            // Lead blank: plane 0's address bytes change the row address.
            for i in (TEST_COLS - LEAD_BLANK_DELAY)..TEST_COLS {
                assert_eq!(
                    plane.data[map_index(i)].output_enable(),
                    !oe_active,
                    "plane 0: lead blank entry {i} should have OE blank"
                );
            }
            let active_idx = map_index(TEST_COLS - LEAD_BLANK_DELAY - 1);
            assert_eq!(
                plane.data[active_idx].output_enable(),
                oe_active,
                "plane 0: entry before the lead blank should have OE active"
            );
        }
    }

    #[test]
    fn second_plane_has_trail_blank_only() {
        let fb = TestBuffer::new();
        let oe_active = !cfg!(feature = "invert-oe");

        for row in &fb.rows {
            let plane = &row.planes[1];

            // Trail blank: plane 1 immediately follows the address change.
            for i in 0..TRAIL_BLANK_DELAY {
                assert_eq!(
                    plane.data[map_index(i)].output_enable(),
                    !oe_active,
                    "plane 1: trail blank entry {i} should have OE blank"
                );
            }
            let active_idx = map_index(TRAIL_BLANK_DELAY);
            assert_eq!(
                plane.data[active_idx].output_enable(),
                oe_active,
                "plane 1: entry after the trail blank should have OE active"
            );

            // No lead blank on plane 1: its address bytes do not change the
            // row address.
            let last_idx = map_index(TEST_COLS - 1);
            assert_eq!(
                plane.data[last_idx].output_enable(),
                oe_active,
                "plane 1: last pixel should have OE active (no lead blank)"
            );
        }
    }

    #[test]
    fn middle_planes_have_full_width_window() {
        let fb = TestBuffer::new();
        let oe_active = !cfg!(feature = "invert-oe");

        // Middle planes are 2..PLANES-1 (plane 0 has the lead blank, plane 1
        // the trail blank).
        for row in &fb.rows {
            for plane in row.planes.iter().take(TEST_PLANES - 1).skip(2) {
                let first_idx = map_index(0);
                assert_eq!(
                    plane.data[first_idx].output_enable(),
                    oe_active,
                    "middle plane: first pixel should have OE active"
                );
                let last_idx = map_index(TEST_COLS - 1);
                assert_eq!(
                    plane.data[last_idx].output_enable(),
                    oe_active,
                    "middle plane: last pixel should have OE active"
                );
            }
        }
    }

    #[test]
    fn last_plane_has_full_width_window() {
        let fb = TestBuffer::new();
        let oe_active = !cfg!(feature = "invert-oe");
        let last = TEST_PLANES - 1;

        for row in &fb.rows {
            let plane = &row.planes[last];

            // No lead blank on the last plane: its address bytes do not
            // change the row address, and panels that need more setup time
            // use the lead-blank-* features instead.
            let last_idx = map_index(TEST_COLS - 1);
            assert_eq!(
                plane.data[last_idx].output_enable(),
                oe_active,
                "last plane: last pixel should have OE active (no lead blank)"
            );

            // No trail blank on the last plane.
            let first_idx = map_index(0);
            assert_eq!(
                plane.data[first_idx].output_enable(),
                oe_active,
                "last plane: first pixel should have OE active (no trail blank)"
            );
        }
    }

    #[test]
    fn oe_window_sizes_match_template() {
        let fb = TestBuffer::new();
        let oe_active = !cfg!(feature = "invert-oe");

        for row in &fb.rows {
            for (p, plane) in row.planes.iter().enumerate() {
                let trail = if p == 1 { TRAIL_BLANK_DELAY } else { 0 };
                let lead = if p == 0 { LEAD_BLANK_DELAY } else { 0 };
                let expected_active = TEST_COLS.saturating_sub(trail + lead);
                let active = plane
                    .data
                    .iter()
                    .filter(|e| e.output_enable() == oe_active)
                    .count();
                assert_eq!(active, expected_active, "plane {p} active window size");
            }
        }
    }

    #[test]
    fn single_plane_has_trail_and_lead_blank() {
        type OnePlane = DmaFrameBuffer<16, TEST_COLS, 1>;
        let fb = OnePlane::new();

        for slot in 0..16 {
            let (_, addr) = slot_addresses::<16>(slot);
            let plane = &fb.rows[slot].planes[0];
            assert_eq!(
                plane.address[map_index(0)].addr(),
                addr,
                "single plane slot {slot}: should use the current row address"
            );

            // The single plane both precedes and follows the address change,
            // so it gets both the trail blank and the lead blank.
            let expected =
                make_row_plane_template::<TEST_COLS, TEST_PLANES>(true, true, OeWindow::Level(255));
            assert_eq!(
                plane.data, expected,
                "single plane slot {slot}: template mismatch"
            );
        }
    }

    #[test]
    fn set_pixel_maps_top_half_bits_per_plane() {
        let mut fb = TestBuffer::new();
        let color = Color::new(0b1010_0101, 0b0101_1010, 0b1111_0000);
        fb.set_pixel(Point::new(2, 3), color);

        for plane_idx in 0..TEST_PLANES {
            let bit = 8 - TEST_PLANES + plane_idx;
            let entry = fb.rows[map_row_index::<16>(3)].planes[plane_idx].data[map_index(2)];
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

        for plane_idx in 0..TEST_PLANES {
            let bit = 8 - TEST_PLANES + plane_idx;
            let entry = fb.rows[map_row_index::<16>(4)].planes[plane_idx].data[map_index(4)];
            assert_eq!(entry.red2(), ((color.r() >> bit) & 1) != 0);
            assert_eq!(entry.grn2(), ((color.g() >> bit) & 1) != 0);
            assert_eq!(entry.blu2(), ((color.b() >> bit) & 1) != 0);
        }
    }

    #[test]
    #[cfg(feature = "reverse-row-order")]
    fn reverse_row_order_stores_rows_back_to_front() {
        let mut fb = TestBuffer::new();

        // Slot 0 is streamed first and renders the last panel row; the final
        // slot renders panel row 0. The address bytes carry the slot's own
        // row address.
        assert_eq!(fb.rows[0].planes[0].address[map_index(0)].addr(), 15);
        assert_eq!(fb.rows[15].planes[0].address[map_index(0)].addr(), 0);

        // Logical row 0 maps to the last memory slot.
        fb.set_pixel(Point::new(2, 0), Color::RED);
        let col2 = map_index(2);
        assert!(fb.rows[15].planes[TEST_PLANES - 1].data[col2].red1());
        assert!(!fb.rows[0].planes[TEST_PLANES - 1].data[col2].red1());
    }

    #[test]
    fn erase_clears_only_color_bits() {
        let mut fb = TestBuffer::new();
        let oe_before =
            fb.rows[map_row_index::<16>(0)].planes[0].data[map_index(1)].output_enable();
        let addr_before = fb.rows[map_row_index::<16>(3)].planes[2].address;
        fb.set_pixel(Point::new(0, 0), Color::WHITE);
        fb.erase();

        for row in &fb.rows {
            for plane in &row.planes {
                for entry in &plane.data {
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
            fb.rows[map_row_index::<16>(0)].planes[0].data[map_index(1)].output_enable(),
            oe_before
        );
        assert_eq!(
            fb.rows[map_row_index::<16>(3)].planes[2].address,
            addr_before
        );
    }

    #[test]
    fn draw_target_iter_sets_pixels() {
        let mut fb = TestBuffer::new();
        let pixels = [Pixel(Point::new(1, 1), Color::RED)];
        let result = fb.draw_iter(pixels);
        assert!(result.is_ok());

        for plane_idx in 0..TEST_PLANES {
            let bit = 8 - TEST_PLANES + plane_idx;
            let entry = fb.rows[map_row_index::<16>(1)].planes[plane_idx].data[map_index(1)];
            assert_eq!(entry.red1(), ((Color::RED.r() >> bit) & 1) != 0);
            assert!(!entry.grn1());
            assert!(!entry.blu1());
        }
    }

    #[test]
    fn set_pixel_ignores_out_of_bounds_and_negative() {
        let mut fb = TestBuffer::new();
        let before = fb.rows;
        fb.set_pixel(Point::new(-1, 0), Color::WHITE);
        fb.set_pixel(Point::new(0, -1), Color::WHITE);
        fb.set_pixel(Point::new(TEST_COLS as i32, 0), Color::WHITE);
        fb.set_pixel(Point::new(0, 32), Color::WHITE);
        assert_eq!(fb.rows, before);
    }

    #[test]
    #[cfg(feature = "skip-black-pixels")]
    fn test_skip_black_pixels_enabled() {
        let mut fb = TestBuffer::new();

        // Set a red pixel first
        fb.set_pixel_internal(10, 5, Color::RED);

        // Verify it's red in the first plane
        let mapped_col_10 = map_index(10);
        assert!(fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].red1());
        assert!(!fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].grn1());
        assert!(!fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].blu1());

        // Now set it to black - with skip-black-pixels enabled, this should be ignored
        fb.set_pixel_internal(10, 5, Color::BLACK);

        // The pixel should still be red (black write was skipped)
        assert!(fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].red1());
        assert!(!fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].grn1());
        assert!(!fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].blu1());
    }

    #[test]
    #[cfg(not(feature = "skip-black-pixels"))]
    fn test_skip_black_pixels_disabled() {
        let mut fb = TestBuffer::new();

        // Set a red pixel first
        fb.set_pixel_internal(10, 5, Color::RED);

        // Verify it's red in the first plane
        let mapped_col_10 = map_index(10);
        assert!(fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].red1());
        assert!(!fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].grn1());
        assert!(!fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].blu1());

        // Now set it to black - with skip-black-pixels disabled, this should overwrite
        fb.set_pixel_internal(10, 5, Color::BLACK);

        // The pixel should now be black (all bits false)
        assert!(!fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].red1());
        assert!(!fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].grn1());
        assert!(!fb.rows[map_row_index::<16>(5)].planes[0].data[mapped_col_10].blu1());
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
    fn pixel_row_ptr_len_returns_correct_pointers() {
        let fb = TestBuffer::new();
        let (ptr, len) = fb.pixel_row_ptr_len(0, 0);
        assert_eq!(len, core::mem::size_of::<PlaneRow<TEST_COLS>>());
        assert_eq!(ptr, (&raw const fb.rows[0].planes[0]).cast::<u8>());
    }

    #[test]
    fn gap_ptr_len_returns_correct_pointers() {
        let fb = TestBuffer::new();
        let (ptr, len) = fb.gap_ptr_len(0);
        assert_eq!(len, GAP_BYTES);
        assert_eq!(ptr, (&raw const fb.rows[0].gap).cast::<u8>());
    }

    #[test]
    #[should_panic(expected = "out of range")]
    fn pixel_row_ptr_len_panics_for_invalid_row() {
        let fb = TestBuffer::new();
        let _ = fb.pixel_row_ptr_len(16, 0);
    }

    #[test]
    #[should_panic(expected = "out of range")]
    fn pixel_row_ptr_len_panics_for_invalid_plane() {
        let fb = TestBuffer::new();
        let _ = fb.pixel_row_ptr_len(0, TEST_PLANES);
    }

    #[test]
    #[should_panic(expected = "out of range")]
    fn gap_ptr_len_panics_for_invalid_row() {
        let fb = TestBuffer::new();
        let _ = fb.gap_ptr_len(16);
    }

    #[test]
    fn origin_dimensions_match_panel_geometry() {
        let fb = TestBuffer::new();
        assert_eq!(fb.size(), Size::new(TEST_COLS as u32, 32));
    }

    #[test]
    fn default_matches_new() {
        let fb_default = TestBuffer::default();
        let fb_new = TestBuffer::new();
        assert_eq!(fb_default.rows, fb_new.rows);
    }

    #[test]
    fn debug_impl_includes_shape_information() {
        let fb = TestBuffer::new();
        let s = format!("{fb:?}");
        assert!(s.contains("DmaFrameBuffer"));
        assert!(s.contains("row_count"));
        assert!(s.contains("planes"));
    }

    static STATIC_FB: TestBuffer = TestBuffer::new();

    #[test]
    fn static_construction_is_formatted() {
        let runtime_fb = TestBuffer::new();

        for (ri, row) in STATIC_FB.rows.iter().enumerate() {
            assert_eq!(
                row.planes, runtime_fb.rows[ri].planes,
                "static vs runtime plane mismatch at row {ri}"
            );
            assert_eq!(
                row.gap, runtime_fb.rows[ri].gap,
                "static vs runtime gap mismatch at row {ri}"
            );
        }
    }

    #[test]
    fn format_reinitializes_at_runtime() {
        let mut fb = TestBuffer::new();
        fb.erase();
        fb.format();

        for (ri, row) in fb.rows.iter().enumerate() {
            assert_eq!(
                row.planes, STATIC_FB.rows[ri].planes,
                "re-formatted vs static plane mismatch at row {ri}"
            );
            assert_eq!(
                row.gap, STATIC_FB.rows[ri].gap,
                "re-formatted vs static gap mismatch at row {ri}"
            );
        }
    }

    #[test]
    fn framebuffer_operations_trait_delegates_correctly() {
        let mut fb = TestBuffer::new();
        FrameBufferOperations::set_pixel(&mut fb, Point::new(3, 5), Color::GREEN);

        // Plane 7 (MSB) carries bit 7; GREEN = 0xFF so bit 7 is set
        assert!(fb.rows[map_row_index::<16>(5)].planes[TEST_PLANES - 1].data[map_index(3)].grn1());

        FrameBufferOperations::erase(&mut fb);
        for row in &fb.rows {
            for plane in &row.planes {
                for entry in &plane.data {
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
    fn row_data_size_matches_expected_layout() {
        let expected_planes = core::mem::size_of::<PlaneRow<TEST_COLS>>() * TEST_PLANES;
        assert_eq!(
            core::mem::size_of::<RowData<TEST_COLS, TEST_PLANES>>(),
            expected_planes + GAP_BYTES
        );
    }

    #[test]
    fn bcm_segment_count_equals_rows_times_planes_plus_gap() {
        let fb = TestBuffer::new();
        let gap = if HAS_GAP { 1 } else { 0 };
        assert_eq!(fb.bcm_segment_count(), 16 * (TEST_PLANES + gap));
    }

    #[test]
    fn bcm_segments_per_group_equals_planes_plus_gap() {
        let fb = TestBuffer::new();
        let gap = if HAS_GAP { 1 } else { 0 };
        assert_eq!(fb.bcm_segments_per_group(), TEST_PLANES + gap);
        assert_eq!(
            fb.bcm_segment_count() % fb.bcm_segments_per_group(),
            0,
            "segment count must be divisible by segments_per_group"
        );
    }

    #[test]
    fn bcm_segments_interleave_pixel_and_gap() {
        let fb = TestBuffer::new();
        let gap = if HAS_GAP { 1 } else { 0 };
        let segments_per_row = TEST_PLANES + gap;

        for row in 0..16usize {
            // Plane 0 (LSB) comes first; without a gap it covers all planes.
            let seg = fb.bcm_segment(row * segments_per_row);
            let (ptr, plane_len) = fb.pixel_row_ptr_len(row, 0);
            let covered0 = if HAS_GAP { 1 } else { TEST_PLANES };
            assert_eq!(seg.ptr, ptr, "wrong ptr at row {row} plane 0");
            assert_eq!(
                seg.len,
                plane_len * covered0,
                "wrong len at row {row} plane 0"
            );
            assert_eq!(seg.reps, 1, "wrong reps at row {row} plane 0");

            // The inter-row gap (if any) is streamed between plane 0 and 1.
            if HAS_GAP {
                let seg = fb.bcm_segment(row * segments_per_row + 1);
                let (ptr, len) = fb.gap_ptr_len(row);
                assert_eq!(seg.ptr, ptr, "wrong gap ptr at row {row}");
                assert_eq!(seg.len, len, "wrong gap len at row {row}");
                assert_eq!(seg.reps, 1, "gap reps must be 1 at row {row}");
            }

            // Planes 1.. follow the gap; each streams the remaining suffix.
            for plane in 1..TEST_PLANES {
                let idx = row * segments_per_row + plane + gap;
                let seg = fb.bcm_segment(idx);
                let (ptr, plane_len) = fb.pixel_row_ptr_len(row, plane);
                let expected_reps = if HAS_GAP && plane == 1 {
                    2
                } else {
                    1 << (plane - 1)
                };
                assert_eq!(seg.ptr, ptr, "wrong ptr at row {row} plane {plane}");
                assert_eq!(
                    seg.len,
                    plane_len * (TEST_PLANES - plane),
                    "wrong len at row {row} plane {plane}"
                );
                assert_eq!(
                    seg.reps, expected_reps,
                    "wrong reps at row {row} plane {plane}"
                );
            }
        }
    }

    #[test]
    fn bcm_segment_total_reps_per_row() {
        let fb = TestBuffer::new();
        let gap = if HAS_GAP { 1 } else { 0 };
        let segments_per_row = TEST_PLANES + gap;

        for row in 0..16usize {
            // Suffix coalescing halves the per-row transfer count to
            // 2^(PLANES-1); with an inter-row gap, plane 0 stands alone and
            // plane 1's extra rep adds one more.
            let mut pixel_reps = 0;
            for plane in 0..TEST_PLANES {
                // Plane 0 is at offset 0, planes 1.. at offset 1 + gap.
                let offset = if plane == 0 { 0 } else { plane + gap };
                pixel_reps += fb.bcm_segment(row * segments_per_row + offset).reps;
            }
            let expected = if HAS_GAP {
                (1 << (TEST_PLANES - 1)) + 1
            } else {
                1 << (TEST_PLANES - 1)
            };
            assert_eq!(pixel_reps, expected, "total pixel reps wrong for row {row}");
        }
    }

    #[test]
    fn bcm_segment_plane_coverage_matches_bcm_weights() {
        let fb = TestBuffer::new();
        let gap = if HAS_GAP { 1 } else { 0 };
        let segments_per_row = TEST_PLANES + gap;
        let plane_bytes = core::mem::size_of::<PlaneRow<TEST_COLS>>();

        for row in 0..16usize {
            for plane in 0..TEST_PLANES {
                // Sum the reps of every pixel segment that spans this plane:
                // the segment for plane `first` covers `len / plane_bytes`
                // consecutive planes starting at `first`.
                let mut coverage = 0;
                for first in 0..=plane {
                    // Plane 0 is at offset 0, planes 1.. at offset 1 + gap.
                    let offset = if first == 0 { 0 } else { first + gap };
                    let seg = fb.bcm_segment(row * segments_per_row + offset);
                    if first + seg.len / plane_bytes > plane {
                        coverage += seg.reps;
                    }
                }
                assert_eq!(
                    coverage,
                    1 << plane,
                    "plane {plane} coverage wrong for row {row}"
                );
            }
        }
    }

    #[test]
    #[should_panic(expected = "out of range")]
    fn bcm_segment_panics_for_invalid_index() {
        let fb = TestBuffer::new();
        let gap = if HAS_GAP { 1 } else { 0 };
        let segments_per_row = TEST_PLANES + gap;
        let _ = fb.bcm_segment(16 * segments_per_row);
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

    #[test]
    fn bcm_segment_data_contains_written_pixels() {
        const TRINITY_COLS: usize = if LEAD_BLANK_DELAY + TRAIL_BLANK_DELAY + 2 > 64 {
            128
        } else {
            64
        };
        type TrinityBuf = DmaFrameBuffer<32, TRINITY_COLS, 5>;
        let mut fb = TrinityBuf::new();

        fb.set_pixel(Point::new(10, 0), Color::WHITE);

        let col_idx = map_index(10);
        let gap = usize::from(HAS_GAP);
        // Physical slot holding logical row 0 (reversed by reverse-row-order).
        let row0_base = map_row_index::<32>(0) * (5 + gap);

        for plane_idx in 0..5usize {
            // Row 0: plane 0 is the slot's first segment, planes 1+ follow the
            // gap segment.
            let seg = fb.bcm_segment(if plane_idx == 0 {
                row0_base
            } else {
                row0_base + plane_idx + gap
            });

            let data = unsafe { core::slice::from_raw_parts(seg.ptr, TRINITY_COLS) };
            let raw = data[col_idx];
            let entry = Entry(raw);

            let bit = 8 - 5 + plane_idx; // LSB-first
            let expect_r = (0xFF >> bit) & 1 != 0;
            let expect_g = (0xFF >> bit) & 1 != 0;
            let expect_b = (0xFF >> bit) & 1 != 0;
            assert_eq!(
                entry.red1(),
                expect_r,
                "plane {plane_idx} (bit {bit}) R1 mismatch: raw={raw:#04x}"
            );
            assert_eq!(
                entry.grn1(),
                expect_g,
                "plane {plane_idx} (bit {bit}) G1 mismatch: raw={raw:#04x}"
            );
            assert_eq!(
                entry.blu1(),
                expect_b,
                "plane {plane_idx} (bit {bit}) B1 mismatch: raw={raw:#04x}"
            );
        }
    }

    #[test]
    fn bcm_segment_data_contains_gradient_pixels() {
        const TRINITY_COLS: usize = if LEAD_BLANK_DELAY + TRAIL_BLANK_DELAY + 2 > 64 {
            128
        } else {
            64
        };
        type TrinityBuf = DmaFrameBuffer<32, TRINITY_COLS, 5>;
        let mut fb = TrinityBuf::new();

        let step: u8 = (256 / TRINITY_COLS) as u8;
        for x in 0..TRINITY_COLS {
            let brightness = (x as u8).wrapping_mul(step);
            fb.set_pixel(Point::new(x as i32, 0), Color::new(brightness, 0, 0));
        }

        let mut any_nonzero = false;
        let gap = usize::from(HAS_GAP);
        // Physical slot holding logical row 0 (reversed by reverse-row-order).
        let row0_base = map_row_index::<32>(0) * (5 + gap);
        for plane_idx in 0..5usize {
            // Row 0: plane 0 is the slot's first segment, planes 1+ follow the
            // gap segment.
            let seg = fb.bcm_segment(if plane_idx == 0 {
                row0_base
            } else {
                row0_base + plane_idx + gap
            });
            let data = unsafe { core::slice::from_raw_parts(seg.ptr, TRINITY_COLS) };

            for x in 0..TRINITY_COLS {
                let col_idx = map_index(x);
                let entry = Entry(data[col_idx]);
                let brightness = (x as u8).wrapping_mul(step);
                let bit = 8 - 5 + plane_idx; // LSB-first
                let expect_r = (brightness >> bit) & 1 != 0;
                assert_eq!(
                    entry.red1(),
                    expect_r,
                    "x={x} plane={plane_idx} bit={bit} brightness={brightness} \
                     raw={:#04x}",
                    data[col_idx]
                );
                if expect_r {
                    any_nonzero = true;
                }
            }
        }
        assert!(
            any_nonzero,
            "gradient should produce at least some non-zero color bits"
        );
    }

    // -----------------------------------------------------------------------
    // Runtime OE window (`set_oe_window` / `set_brightness`)
    // -----------------------------------------------------------------------

    /// `OE` bit level expected at `col` for plane `p` with `on_clocks`.
    /// The `[start, end)` window plane `p` should have for `setting`.
    fn expected_latched_window(p: usize, setting: OeWindow) -> (usize, usize) {
        let (trail, lead) = plane_blanking(p, TEST_PLANES);
        oe_window::<TEST_COLS, TEST_PLANES>(setting, trail, lead)
    }

    fn expected_oe(p: usize, col: usize, setting: OeWindow) -> u8 {
        let (trail, lead) = plane_blanking(p, TEST_PLANES);
        let (start, end) = oe_window::<TEST_COLS, TEST_PLANES>(setting, trail, lead);
        if col >= start && col < end {
            OE_ACTIVE
        } else {
            OE_BLANK
        }
    }

    /// Full brightness must reproduce `new()` bit for bit.
    #[test]
    fn full_oe_window_matches_new() {
        let reference = TestBuffer::new();
        let mut fb = TestBuffer::new();
        fb.set_oe_window(TEST_COLS);
        assert_eq!(fb.rows, reference.rows, "COLS window must equal new()");

        fb.set_oe_window(usize::MAX);
        assert_eq!(fb.rows, reference.rows, "clamped window must equal new()");
        assert_eq!(fb.oe_window(), max_span::<TEST_COLS, TEST_PLANES>());

        fb.set_brightness(255);
        assert_eq!(fb.rows, reference.rows, "brightness 255 must equal new()");
        assert_eq!(fb.brightness(), 255);
    }

    /// `OE_WINDOW_FULL` is the full-brightness point, and a raw request dims
    /// every plane by the same fraction of its own span.
    #[test]
    fn oe_window_full_and_proportional_dim() {
        let full = max_span::<TEST_COLS, TEST_PLANES>();
        assert_eq!(<TestBuffer as BrightnessControl>::OE_WINDOW_FULL, full);
        assert_eq!(TestBuffer::oe_window_full(), full);

        let reference = TestBuffer::new();
        let mut fb = TestBuffer::new();

        for request in [0usize, 1, full / 4, full / 2, full - 1, full] {
            let setting = OeWindow::Clocks(request as u32);
            fb.set_oe_window(request);
            assert_eq!(fb.oe_window(), request);

            let mut min_fraction = f32::MAX;
            let mut max_fraction = 0.0f32;
            let mut min_span = usize::MAX;

            for (slot, row) in fb.rows.iter().enumerate() {
                for p in 0..TEST_PLANES {
                    let (start, end) = expected_latched_window(p, setting);
                    let mut active = 0;

                    for col in 0..TEST_COLS {
                        let entry = row.planes[p].data[map_index(col)];
                        let want = if col >= start && col < end {
                            OE_ACTIVE
                        } else {
                            OE_BLANK
                        };
                        assert_eq!(
                            entry.0 & LATCHED_OE_BIT,
                            want,
                            "slot {slot} plane {p} col {col} request {request}"
                        );
                        if want == OE_ACTIVE {
                            active += 1;
                        }
                    }
                    assert_eq!(active, end - start);

                    let (trail, lead) = plane_blanking(p, TEST_PLANES);
                    let (lo, hi) = crate::oe_span(TEST_COLS, trail, lead, false);
                    let span = hi - lo;
                    let fraction = active as f32 / span as f32;
                    min_fraction = min_fraction.min(fraction);
                    max_fraction = max_fraction.max(fraction);
                    min_span = min_span.min(span);
                }
            }

            // Whole-clock rounding is the only deviation allowed.
            if request > 0 {
                assert!(
                    max_fraction - min_fraction <= 1.5 / min_span as f32,
                    "request {request}: plane fractions span {min_fraction}..{max_fraction}"
                );
            }
        }

        // Full brightness is bit-identical to `new()`; one clock less is not.
        fb.set_oe_window(full);
        assert_eq!(fb.rows, reference.rows, "full window must equal new()");
        fb.set_oe_window(usize::MAX);
        assert_eq!(fb.rows, reference.rows, "clamped window must equal new()");
        assert_eq!(fb.oe_window(), full);
        fb.set_oe_window(full - 1);
        assert_ne!(fb.rows, reference.rows, "one clock less must dim");
    }

    /// Each plane row lights `min(w, span)` clocks, and the address bytes (which
    /// carry the latch) always stay blanked.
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

            for (slot, row) in fb.rows.iter().enumerate() {
                let (_, addr) = slot_addresses::<16>(slot);

                for p in 0..TEST_PLANES {
                    let plane = &row.planes[p];
                    let mut active = 0;

                    for col in 0..TEST_COLS {
                        let entry = plane.data[map_index(col)];
                        assert_eq!(
                            entry.0 & LATCHED_OE_BIT,
                            expected_oe(p, col, setting),
                            "slot {slot} plane {p} col {col} {setting:?}"
                        );
                        if entry.0 & LATCHED_OE_BIT == OE_ACTIVE {
                            active += 1;
                        }
                    }

                    let (trail, lead) = plane_blanking(p, TEST_PLANES);
                    let (lo, hi) = crate::oe_span(TEST_COLS, trail, lead, false);
                    let full = max_span::<TEST_COLS, TEST_PLANES>();
                    let expected = crate::oe_window_width(setting, hi - lo, full);
                    assert_eq!(
                        active, expected,
                        "slot {slot} plane {p} {setting:?}: \
                         {active} lit clocks, expected {expected}"
                    );

                    // Address bytes are untouched (they carry the latch).
                    let expected = ADDR_TABLE[addr as usize];
                    for (i, address) in plane.address.iter().enumerate() {
                        assert_eq!(
                            address.0, expected[i].0,
                            "slot {slot} plane {p} address word {i} changed"
                        );
                    }
                }
            }
        }
    }

    /// Windows are absolute, keep the drawn colours and survive `format()`.
    #[test]
    fn oe_window_is_idempotent_and_preserves_colour() {
        fn draw(fb: &mut TestBuffer) {
            for y in 0..32 {
                for x in 0..TEST_COLS {
                    fb.set_pixel(
                        Point::new(x as i32, y as i32),
                        Color::new((x * 3) as u8, (y * 5) as u8, (x ^ y) as u8),
                    );
                }
            }
        }

        let mut fb = TestBuffer::new();
        draw(&mut fb);
        let full = fb;

        fb.set_oe_window(7);
        fb.set_oe_window(13);
        fb.set_oe_window(13);

        let mut direct = TestBuffer::new();
        draw(&mut direct);
        direct.set_oe_window(13);
        assert_eq!(fb.rows, direct.rows, "windows must be absolute");

        // Colour bits are untouched by the window.
        const COLOUR: u8 = crate::pinmap::LATCHED_COLOR_MASK;
        for (slot, row) in fb.rows.iter().enumerate() {
            for p in 0..TEST_PLANES {
                for col in 0..TEST_COLS {
                    let idx = map_index(col);
                    assert_eq!(
                        row.planes[p].data[idx].0 & COLOUR,
                        full.rows[slot].planes[p].data[idx].0 & COLOUR,
                        "colour changed at slot {slot} plane {p} col {col}"
                    );
                }
            }
        }

        // Growing back to full restores the buffer exactly.
        fb.set_oe_window(TEST_COLS);
        assert_eq!(fb.rows, full.rows);

        // `format()` rebuilds the templates with the window folded in.
        let mut reformatted = TestBuffer::new();
        reformatted.set_oe_window(5);
        reformatted.format();

        let mut reference = TestBuffer::new();
        reference.set_oe_window(5);
        assert_eq!(reformatted.rows, reference.rows);
    }

    /// Brightness 0 blanks every pixel entry, and drawing/erasing keeps it.
    #[test]
    fn brightness_zero_blanks_every_entry_and_survives_drawing() {
        let mut fb = TestBuffer::new();
        fb.set_brightness(0);
        assert_eq!(fb.oe_window(), 0);
        assert_eq!(fb.brightness(), 0);

        for row in &fb.rows {
            for p in 0..TEST_PLANES {
                for entry in &row.planes[p].data {
                    assert_eq!(entry.0 & LATCHED_OE_BIT, OE_BLANK);
                }
            }
        }

        fb.set_oe_window(9);
        let windowed = fb;
        fb.set_pixel(Point::new(0, 0), Color::RED);
        fb.erase();

        for (slot, row) in fb.rows.iter().enumerate() {
            for p in 0..TEST_PLANES {
                for col in 0..TEST_COLS {
                    let idx = map_index(col);
                    assert_eq!(
                        row.planes[p].data[idx].0 & LATCHED_OE_BIT,
                        windowed.rows[slot].planes[p].data[idx].0 & LATCHED_OE_BIT,
                        "window lost at slot {slot} plane {p} col {col}"
                    );
                }
            }
        }
    }

    /// `(start, end)` expected for plane `p` at normalized `level`.
    fn expected_brightness_window(p: usize, level: u8) -> (usize, usize) {
        let (trail, lead) = plane_blanking(p, TEST_PLANES);
        let (lo, hi) = oe_span(TEST_COLS, trail, lead, false);
        let span = hi - lo;
        let width = brightness_to_window(level, span);
        let start = lo + (span - width) / 2;
        (start, start + width)
    }

    /// Normalized brightness scales *each* plane by the same fraction, so the
    /// rendered colour balance survives even when the planes' spans differ
    /// (plane 0 carries the lead blank, plane 1 the trail blank).
    #[test]
    fn brightness_scales_each_plane_proportionally() {
        let mut fb = TestBuffer::new();

        for level in [0u8, 1, 32, 64, 128, 200, 254, 255] {
            fb.set_brightness(level);
            assert_eq!(fb.brightness(), level);

            let mut min_fraction = f32::MAX;
            let mut max_fraction = 0.0f32;
            let mut min_span = usize::MAX;

            for (slot, row) in fb.rows.iter().enumerate() {
                for p in 0..TEST_PLANES {
                    let (start, end) = expected_brightness_window(p, level);
                    let plane = &row.planes[p];
                    let mut active = 0;

                    for col in 0..TEST_COLS {
                        let entry = plane.data[map_index(col)];
                        let want = if col >= start && col < end {
                            OE_ACTIVE
                        } else {
                            OE_BLANK
                        };
                        assert_eq!(
                            entry.0 & LATCHED_OE_BIT,
                            want,
                            "slot {slot} plane {p} col {col} level {level}"
                        );
                        if entry.0 & LATCHED_OE_BIT == OE_ACTIVE {
                            active += 1;
                        }
                    }
                    assert_eq!(active, end - start);

                    let (trail, lead) = plane_blanking(p, TEST_PLANES);
                    let (lo, hi) = oe_span(TEST_COLS, trail, lead, false);
                    let span = hi - lo;
                    let fraction = active as f32 / span as f32;
                    min_fraction = min_fraction.min(fraction);
                    max_fraction = max_fraction.max(fraction);
                    min_span = min_span.min(span);
                }
            }

            // Whole-clock rounding is the only deviation allowed.
            assert!(
                max_fraction - min_fraction <= 1.5 / min_span as f32,
                "level {level}: plane fractions span {min_fraction}..{max_fraction}"
            );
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
                via_format.rows, runtime.rows,
                "format() and set_oe_window() disagree at {setting:?}"
            );

            // Re-running format() must be idempotent too.
            via_format.format();
            assert_eq!(via_format.rows, runtime.rows);
        }
    }

    /// The getters report whichever control was used last.
    #[test]
    fn getters_report_both_modes() {
        let mut fb = TestBuffer::new();
        let span = max_span::<TEST_COLS, TEST_PLANES>();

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
            max_span::<TEST_COLS, TEST_PLANES>()
        );

        let mut via_trait = TestBuffer::new();
        BrightnessControl::set_oe_window(&mut via_trait, 11);
        assert_eq!(BrightnessControl::oe_window(&via_trait), 11);
        BrightnessControl::set_brightness(&mut via_trait, 100);

        let mut inherent = TestBuffer::new();
        inherent.set_brightness(100);

        assert_eq!(via_trait.rows, inherent.rows);
        assert_eq!(
            BrightnessControl::brightness(&via_trait),
            inherent.brightness()
        );

        // The raw trait setter matches the inherent one too.
        BrightnessControl::set_oe_window(&mut via_trait, 7);
        inherent.set_oe_window(7);
        assert_eq!(via_trait.rows, inherent.rows);
    }

    #[test]
    fn init_in_place_matches_new() {
        let mut storage = core::mem::MaybeUninit::<TestBuffer>::uninit();
        let in_place = TestBuffer::init_in_place(&mut storage);
        let direct = TestBuffer::new();
        assert_eq!(in_place.rows, direct.rows);
        assert_eq!(in_place.oe, direct.oe);
        assert_eq!(in_place.oe_window(), direct.oe_window());
        assert_eq!(in_place.brightness(), direct.brightness());
    }
}
