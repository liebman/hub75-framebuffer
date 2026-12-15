//! Row-major bitplane framebuffer.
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
//! │       ├── plane0: PixelPlane<COLS>             -- plane 0 (head, duplicate)
//! │       │   └── data: [Entry; COLS]
//! │       ├── gap: [Entry; INTER_ROW_BLANK]        -- inter-row blanking gap
//! │       ├── planes: [PixelPlane<COLS>; PLANES]   -- planes 0..PLANES-1
//! │       │   └── PixelPlane
//! │       │       └── data: [Entry; COLS]
//! │       ├── [padding: Entry]                     -- if esp32-ordering + tail-closes-latch
//! │       ├── [tail: Entry]                        -- if tail-closes-latch
//! │       └── [padding: Entry]                     -- if not esp32-ordering + tail-closes-latch
//! ```
//!
//! `plane0` duplicates `planes[0]`: it sits before the gap so plane 0's gap
//! segment can stream `plane0 + gap` (the gap's LATCH=0 entries close plane 0's
//! latch before the DMA stops). Without a gap, plane 0's segment streams
//! `planes[0..] + tail` from the array instead. Each later plane suffix ends on
//! the tail word stored after the last plane.
//!
//! Planes are stored **LSB-first**: plane 0 carries the least-significant
//! bit and is displayed once per row; plane `PLANES-1` carries the MSB and
//! is displayed `2^(PLANES-1)` times per row. This ordering means the first
//! plane after an address change displays stale data for only 1 rep (minimal
//! visual weight), eliminating the need for a separate primer segment.
//!
//! Each plane's pixel row contains COLS entries with a latch at the very
//! last pixel; the latch entry is always blanked. In steady state the row
//! address changes at exactly one place — the plane0→plane1 boundary within
//! a scan row — so blanking (OE HIGH) is applied only around that boundary;
//! anywhere else would be dead time that only dims the panel:
//!
//! - **Plane 0** (LSB, 1 rep): uses `prev_addr`, lead blank at end
//!   (the address changes to the current row right after this plane and
//!   the inter-row gap).
//!   No trail blank is needed at its start: the previous row's planes 1+
//!   (and the tail word) all carry the same `prev_addr`, so no address
//!   change occurs there.
//! - **Inter-row gap** (with an `inter-row-blank-*` feature): dead entries
//!   holding `prev_addr` with OE blank, streamed as the tail of plane 0's
//!   segment (right after plane 0's latch, before the address change). They
//!   give slow row drivers extra blanked time before the address lines move
//!   and they close plane 0's latch.
//! - **Plane 1** (first current-addr plane): trail blank at start
//!   (the address changes from plane 0's `prev_addr` at its first pixel).
//! - **Planes 2..PLANES-2** (middle): OE active on all entries except
//!   latch — no address change, so no blanking needed.
//! - **Plane PLANES-1** (MSB, most reps): no lead blank — the tail
//!   and next row's plane 0 all keep this row's address, so no address
//!   change follows.
//! - **PLANES == 1**: the single plane uses `prev_addr` with both trail
//!   and lead blank, because in that configuration the address does change
//!   at every row boundary. The gap is streamed after the single plane
//!   and the address changes at the next row's plane 0 first pixel.
//!
//! When `tail-closes-latch` is enabled, a tail word (LATCH=0, OE=BLANK) is
//! appended to the end of each plane suffix segment so every DMA transfer ends
//! with the latch de-asserted (plane 0's latch is closed by the gap instead,
//! when one is present). This prevents peripherals that continue clocking after
//! DMA completion (or between per-segment transfers) from re-latching stale
//! data.
//!
//! The inter-row gap appears only once per scan row — as the tail of
//! plane 0's segment, before the address change — rather than once per
//! plane as in the plane-major layout.
//!
//! # DMA Descriptor Pattern
//!
//! The plane rows of a row are contiguous (`repr(C)`), so each BCM segment
//! streams a whole *suffix* of planes: the segment for plane `k` starts at
//! plane `k` and covers planes `k..PLANES`, repeated just enough times to
//! bring plane `k`'s total coverage to `2^k` displays per row. This halves
//! the number of DMA transfers per row — `2^(PLANES-1)` instead of
//! `2^PLANES - 1` — while the streamed bytes, and therefore the brightness,
//! are unchanged.
//!
//! In [`FrameBuffer`] terms, one row's segments form
//! one *sequence* — which is also one *group* (a single DMA transfer per
//! row); one refresh is that sequence repeated `NROWS` times.
//!
//! For each row the driver builds descriptors like (no inter-row gap):
//!
//! ```text
//! plane 0..PLANES-1 + tail  × 1 rep        → rows[r].planes[0..] + tail   (plane 0: prev_addr)
//! plane 1..PLANES-1 + tail  × 1 rep        → rows[r].planes[1..] + tail   (addr)
//! plane 2..PLANES-1 + tail  × 2 reps       → rows[r].planes[2..] + tail
//! …
//! plane PLANES-1 + tail     × 2^(PLANES-2) → rows[r].planes[PLANES-1] + tail (addr)
//! ```
//!
//! With an `inter-row-blank-*` feature enabled, plane 0 streams the gap right
//! after its latch (the gap closes the latch) and plane 1's segment gets a
//! second rep to preserve its weight:
//!
//! ```text
//! plane 0 + gap          × 1 rep        → rows[r].plane0 + gap  (prev_addr)
//! planes 1..PLANES + tail × 2 reps      → rows[r].planes[1..] + tail (addr)
//! planes 2..PLANES + tail × 2 reps      → rows[r].planes[2..] + tail
//! …
//! plane  PLANES-1 + tail × 2^(PLANES-2) → rows[r].planes[PLANES-1] + tail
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

use crate::Color;
use crate::{
    brightness_to_window, oe_span, oe_window_range, oe_window_width, window_to_brightness,
    BrightnessControl, FrameBufferOperations, MutableFrameBuffer, OeWindow,
};
use crate::{map_row_index, slot_addresses};
use crate::{BcmLenReps, FrameBuffer, BCM_SEQUENCE_CAPACITY};

use super::{
    map_index, Entry, ADDR_SHIFT, COLOR_MASK, INTER_ROW_BLANK, LATCH_BIT, OE_ACTIVE, OE_BLANK,
};

/// One bit-plane's pixel data for a single row.
#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(C)]
pub struct PixelPlane<const COLS: usize> {
    pub(crate) data: [Entry; COLS],
}

impl<const COLS: usize> PixelPlane<COLS> {
    const fn new() -> Self {
        Self {
            data: [Entry::new(); COLS],
        }
    }

    fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        let ptr = dst.as_mut_ptr();
        // SAFETY: `dst` points to uninitialized storage for a `PixelPlane`, and
        // the whole `data` array is initialized below.
        unsafe {
            let data = core::ptr::addr_of_mut!((*ptr).data).cast::<Entry>();
            let mut i = 0;
            while i < COLS {
                data.add(i).write(Entry::new());
                i += 1;
            }
            &mut *ptr
        }
    }
}

/// Byte size of the inter-row blanking gap (streamed as the tail of
/// plane 0's segment, closing its latch before the address change).
const GAP_BYTES: usize = INTER_ROW_BLANK * core::mem::size_of::<Entry>();

/// Byte size of the tail word appended to each plane suffix segment
/// (optional padding + optional tail).
const TRAILER_BYTES: usize = {
    #[cfg(feature = "tail-closes-latch")]
    let tail = core::mem::size_of::<Entry>() * 2;
    #[cfg(not(feature = "tail-closes-latch"))]
    let tail = 0;

    tail
};

/// Coalesced BCM suffix for plane `plane_idx`: returns
/// `(covered_planes, reps)` — how many planes the segment spans (starting at
/// `plane_idx`) and how many times that suffix is streamed. See the
/// module-level "DMA Descriptor Pattern" section for the full scheme.
///
/// With an inter-row gap, plane 0 stands alone (its segment streams just
/// plane 0 plus the inter-row gap), so plane 1's segment needs 2 reps to
/// preserve its weight.
const fn plane_suffix(plane_idx: usize, planes: usize) -> (usize, usize) {
    let covered = if cfg!(feature = "inter-row-blank") && plane_idx == 0 {
        1
    } else {
        planes - plane_idx
    };
    let reps = if plane_idx == 0 {
        1
    } else if cfg!(feature = "inter-row-blank") && plane_idx == 1 {
        2
    } else {
        1 << (plane_idx - 1)
    };
    (covered, reps)
}

/// BCM sequence for one row: one entry per plane. Plane 0 streams its own
/// plane (plus the inter-row gap when enabled — the gap closes its latch);
/// each later plane streams the contiguous suffix `plane..PLANES` followed by
/// the tail word when enabled. Entries past the sequence are zero padding.
#[allow(clippy::absurd_extreme_comparisons)]
const fn bcm_sequence<const COLS: usize, const PLANES: usize>(
) -> [BcmLenReps; BCM_SEQUENCE_CAPACITY] {
    let seq_len = PLANES;
    assert!(seq_len <= BCM_SEQUENCE_CAPACITY);
    let plane_bytes = COLS * core::mem::size_of::<Entry>();
    let mut seq = [BcmLenReps::ZERO; BCM_SEQUENCE_CAPACITY];
    let mut within = 0usize;
    while within < seq_len {
        let entry = if within == 0 {
            // Plane 0 (LSB, 1 rep): with an inter-row gap it streams the gap
            // right after its latch (the gap closes the latch); without a gap
            // it covers every plane and ends on the tail word.
            let len = if cfg!(feature = "inter-row-blank") {
                plane_bytes + GAP_BYTES
            } else {
                plane_bytes * PLANES + TRAILER_BYTES
            };
            BcmLenReps { len, reps: 1 }
        } else {
            let (covered, reps) = plane_suffix(within, PLANES);
            BcmLenReps {
                len: plane_bytes * covered + TRAILER_BYTES,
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
/// Plane 0 (LSB) is shifted out *before* the address change, so it takes the
/// lead blank; plane 1 follows the change, so it takes the trail blank. With a
/// single plane the address changes at every row boundary, so both apply.
///
/// Shared by [`RowData::format`] and the runtime OE window so the two can never
/// disagree about which columns belong to which blanking region.
#[inline]
const fn plane_blanking(p: usize, planes: usize) -> (bool, bool) {
    let trail = p == 1 || (p == 0 && planes == 1);
    let lead = p == 0;
    (trail, lead)
}

/// The `[start, end)` window lit for plane `p`'s blanking flags under `setting`.
///
/// The width is clamped to the plane's active span and centred in it, so it can
/// never reach the blanked columns. A [`OeWindow::Level`] is scaled against this
/// plane's own span, so every plane is dimmed by the same fraction and colour
/// balance is preserved even when the spans differ (`plane 0` has the lead
/// blank, `plane 1` the trail blank).
///
/// Shared by [`make_row_plane_template`] and [`RowData::apply_oe_window`] so the
/// two can never disagree.
#[inline]
const fn plane_window<const COLS: usize, const PLANES: usize>(
    setting: OeWindow,
    trail_blank: bool,
    lead_blank: bool,
) -> (usize, usize) {
    let (lo, hi) = oe_span(COLS, trail_blank, lead_blank, true);
    let span = hi - lo;
    let full = max_span::<COLS, PLANES>();
    oe_window_range(lo, hi, oe_window_width(setting, span, full))
}

/// Widest usable on-time across the planes of this layout.
///
/// Ties each plane's span to `plane_blanking`; used to report a raw window when
/// the buffer is in normalized mode.
#[inline]
const fn max_span<const COLS: usize, const PLANES: usize>() -> usize {
    let mut p = 0;
    let mut max = 0;
    while p < PLANES {
        let (trail, lead) = plane_blanking(p, PLANES);
        let (lo, hi) = oe_span(COLS, trail, lead, true);
        if hi - lo > max {
            max = hi - lo;
        }
        p += 1;
    }
    max
}

/// Builds a per-plane pixel template for the row-major layout.
///
/// - `trail_blank`: if true, first `TRAIL_BLANK_DELAY` entries have OE blanked
///   (address just changed from the previous row).
/// - `lead_blank`: if true, last `LEAD_BLANK_DELAY + 1` entries have OE blanked
///   (address change to next row follows).
/// - `setting`: runtime `OE` window folded into the template
///   ([`OeWindow::Level(255)`] = full brightness).
/// - The latch entry (last pixel) always has OE blanked — many HUB75 driver ICs
///   require OE to be inactive during latch for reliable data transfer.
#[allow(clippy::absurd_extreme_comparisons)]
#[inline]
const fn make_row_plane_template<const COLS: usize, const PLANES: usize>(
    addr: u8,
    trail_blank: bool,
    lead_blank: bool,
    setting: OeWindow,
) -> [Entry; COLS] {
    let mut data = [Entry::new(); COLS];
    // Hoisted out of the loop: the window is constant for the whole row.
    let (start, end) = plane_window::<COLS, PLANES>(setting, trail_blank, lead_blank);
    let mut i = 0;

    while i < COLS {
        let is_last = i == COLS - 1;

        let oe = if i >= start && i < end {
            OE_ACTIVE
        } else {
            OE_BLANK
        };
        let mut val = ((addr as u16) << ADDR_SHIFT) | oe;
        if is_last {
            val |= LATCH_BIT;
        }

        data[map_index(i)] = Entry::from_raw(val);
        i += 1;
    }

    data
}

/// One scan row's complete data: pixel entries for all bit-planes (LSB-first),
/// the inter-row blanking gap, and an optional tail word.
///
/// The gap is stored between plane 0 and planes 1.. and is *streamed* as the
/// tail of plane 0's segment (see the module-level DMA descriptor pattern).
///
/// Blanking is applied only around the single address change (the
/// plane0→plane1 boundary); see the module-level documentation:
/// - Plane 0 (LSB): `prev_addr`, lead blank (+ trail blank iff `PLANES == 1`)
/// - Gap: `prev_addr`, OE blank — defers the address change to plane 1's
///   first pixel
/// - Plane 1: current addr, trail blank (address just changed from plane 0)
/// - Middle and last planes: current addr, OE active everywhere except latch
#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(C)]
pub struct RowData<const COLS: usize, const PLANES: usize> {
    #[cfg(feature = "inter-row-blank")]
    pub(crate) plane0: PixelPlane<COLS>,
    #[cfg(feature = "inter-row-blank")]
    pub(crate) gap: [Entry; INTER_ROW_BLANK],
    pub(crate) planes: [PixelPlane<COLS>; PLANES],
    #[cfg(all(feature = "esp32-ordering", feature = "tail-closes-latch"))]
    pub(crate) padding: Entry,
    #[cfg(feature = "tail-closes-latch")]
    pub(crate) tail: Entry,
    #[cfg(all(not(feature = "esp32-ordering"), feature = "tail-closes-latch"))]
    pub(crate) padding: Entry,
}

impl<const COLS: usize, const PLANES: usize> RowData<COLS, PLANES> {
    const fn new() -> Self {
        Self {
            #[cfg(feature = "inter-row-blank")]
            plane0: PixelPlane::new(),
            #[cfg(feature = "inter-row-blank")]
            gap: [Entry::new(); INTER_ROW_BLANK],
            planes: [PixelPlane::new(); PLANES],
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
        // SAFETY: `dst` points to uninitialized storage for a `RowData`; every
        // feature-gated field and every plane is initialized below.
        unsafe {
            #[cfg(feature = "inter-row-blank")]
            {
                let plane0 = core::ptr::addr_of_mut!((*ptr).plane0)
                    .cast::<core::mem::MaybeUninit<PixelPlane<COLS>>>();
                PixelPlane::init_in_place(&mut *plane0);
                let gap = core::ptr::addr_of_mut!((*ptr).gap).cast::<Entry>();
                let mut i = 0;
                while i < INTER_ROW_BLANK {
                    gap.add(i).write(Entry::new());
                    i += 1;
                }
            }
            let planes = core::ptr::addr_of_mut!((*ptr).planes).cast::<PixelPlane<COLS>>();
            crate::init_array_in_place(planes, PLANES, |slot| {
                PixelPlane::init_in_place(slot);
            });
            #[cfg(feature = "tail-closes-latch")]
            {
                core::ptr::addr_of_mut!((*ptr).tail).write(Entry::new());
                core::ptr::addr_of_mut!((*ptr).padding).write(Entry::new());
            }
            &mut *ptr
        }
    }

    /// Indexes the logical plane array (`0` → plane 0, `1..` → planes 1..).
    #[cfg(test)]
    #[inline]
    const fn plane(&self, p: usize) -> &PixelPlane<COLS> {
        &self.planes[p]
    }

    /// Mutable counterpart of the `plane` accessor.
    #[inline]
    const fn plane_mut(&mut self, p: usize) -> &mut PixelPlane<COLS> {
        &mut self.planes[p]
    }

    /// Copies plane 0 into the dedicated head field that prefixes the
    /// inter-row gap (the two must always agree).
    #[cfg(feature = "inter-row-blank")]
    #[inline]
    const fn sync_plane0(&mut self) {
        self.plane0 = self.planes[0];
    }

    /// Format control signals for this row.
    ///
    /// - `prev_addr`: previous row address (used by plane 0 / LSB and the gap).
    /// - `addr`: current row address (used by planes 1+ and the tail).
    ///
    /// Plane 0 (LSB, 1 rep) uses `prev_addr` with the lead blank (and the trail
    /// blank when `PLANES == 1`, where the address changes at every row
    /// boundary); planes 1+ use `addr`, with the trail blank on plane 1 because
    /// the address has just changed there. See [`plane_blanking`].
    ///
    /// `setting` is the runtime `OE` window folded into the templates.
    const fn format(&mut self, prev_addr: u8, addr: u8, setting: OeWindow) {
        let mut p = 0;
        while p < PLANES {
            let (trail, lead) = plane_blanking(p, PLANES);
            let plane_addr = if p == 0 { prev_addr } else { addr };
            let template =
                make_row_plane_template::<COLS, PLANES>(plane_addr, trail, lead, setting);

            let mut c = 0;
            while c < COLS {
                self.plane_mut(p).data[c] = template[c];
                c += 1;
            }

            p += 1;
        }

        // Plane 0 is duplicated into the gap-prefix head, so the gap segment
        // streams `plane0 + gap`.
        #[cfg(feature = "inter-row-blank")]
        {
            self.sync_plane0();
        }

        // The gap is streamed between plane 0 (shifted out with `prev_addr`)
        // and plane 1 (whose first pixel changes the address): it keeps the
        // previous row address with OE blank, deferring the address change
        // until after the gap. With `PLANES == 1` the gap is streamed after
        // the single plane and the address changes at the next row's plane 0
        // first pixel instead.
        #[cfg(feature = "inter-row-blank")]
        {
            let gap_entry = Entry::from_raw(((prev_addr as u16) << ADDR_SHIFT) | OE_BLANK);
            let mut i = 0;
            while i < INTER_ROW_BLANK {
                self.gap[i] = gap_entry;
                i += 1;
            }
        }

        #[cfg(feature = "tail-closes-latch")]
        {
            self.tail = Entry::from_raw(((addr as u16) << ADDR_SHIFT) | OE_BLANK);
            self.padding = Entry::from_raw(((addr as u16) << ADDR_SHIFT) | OE_BLANK);
        }
    }

    /// Rewrites only the `OE` bit of every pixel entry for `setting`.
    ///
    /// Colour, address and latch bits are preserved, so drawing, erasing and
    /// the blanking geometry are unaffected. The gap-prefix head is refreshed
    /// too, so it keeps matching `planes[0]`.
    ///
    /// [`OeWindow::Level(255)`] restores the full-brightness template.
    const fn apply_oe_window(&mut self, setting: OeWindow) {
        let mut p = 0;
        while p < PLANES {
            let (trail, lead) = plane_blanking(p, PLANES);
            // Hoisted out of the column loop: constant for the whole plane row.
            let (start, end) = plane_window::<COLS, PLANES>(setting, trail, lead);

            let mut c = 0;
            while c < COLS {
                self.plane_mut(p).data[map_index(c)].set_oe_active(c >= start && c < end);
                c += 1;
            }

            p += 1;
        }

        #[cfg(feature = "inter-row-blank")]
        {
            self.sync_plane0();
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
            COLS.is_multiple_of(2),
            "esp32-ordering feature requires COLS to be even"
        );
    }

    /// Creates a new framebuffer, pre-formatted and ready for use.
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
    /// use hub75_framebuffer::bitplane::plain::row::DmaFrameBuffer;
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

    /// Byte size of one plane's pixel row.
    #[must_use]
    #[deprecated(since = "0.11.0", note = "use BCM_SEQUENCE instead")]
    pub const fn bcm_chunk_bytes() -> usize {
        COLS * core::mem::size_of::<Entry>()
    }

    /// Number of multiplexed scan rows.
    #[must_use]
    pub const fn bcm_row_count() -> usize {
        NROWS
    }

    /// Byte size of the per-row overhead (inter-row gap + optional tail).
    #[must_use]
    pub const fn bcm_row_bytes() -> usize {
        GAP_BYTES + TRAILER_BYTES
    }

    /// Formats the framebuffer with row addresses and control bits.
    ///
    /// Plane 0 (LSB, 1 rep) uses `prev_addr` so the brief display of
    /// stale data from the previous row has minimal visual weight.
    /// Planes 1+ use the current row address. Blanking is applied only
    /// around the plane0→plane1 address change (plus plane 0's trail
    /// blank when `PLANES == 1`); see the module-level documentation for
    /// the exact distribution.
    ///
    /// The current [`BrightnessControl`] window is folded into the same pass, so
    /// re-initialising never resets the brightness to full.
    #[inline]
    pub const fn format(&mut self) {
        let setting = self.oe;
        let mut slot = 0;
        while slot < NROWS {
            let (prev_addr, addr) = slot_addresses::<NROWS>(slot);
            self.rows[slot].format(prev_addr, addr, setting);
            slot += 1;
        }
    }

    /// Sets the `OE` window in pixel clocks, measured out of
    /// [`Self::OE_WINDOW_FULL`]: `0` = dark, `1` = dimmest, `OE_WINDOW_FULL` =
    /// full brightness.
    ///
    /// Only the `OE` bit of every pixel entry is rewritten — colour, address
    /// and latch bits, the blanking delays, the inter-row gap and the tail word
    /// are all preserved, and drawing or erasing afterwards leaves the window
    /// in place. The window is scaled into each plane — plane 0 carries the lead
    /// blank and plane 1 the trail blank, so their spans differ — which keeps
    /// every bit-plane dimmed by the same fraction and colour balance intact.
    ///
    /// Values above [`Self::OE_WINDOW_FULL`] are clamped to it, and
    /// `OE_WINDOW_FULL` reproduces the full-brightness template bit for bit. The
    /// call is absolute and idempotent: applying the same window twice is free.
    ///
    /// # Panics
    ///
    /// Never panics.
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
    /// Each plane row lights `level`/255 of *its own* usable on-time, so the
    /// whole image is scaled by the same fraction: colour balance is preserved
    /// even when the planes' active spans differ, and the full `0..=255` range
    /// stays usable when `lead-blank-*` / `trail-blank-*` shrink the span below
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
        const MASK: u16 = !COLOR_MASK; // clear the colour bits
        for row in &mut self.rows {
            for p in 0..PLANES {
                for entry in &mut row.plane_mut(p).data {
                    entry.mask_raw(MASK);
                }
            }
            #[cfg(feature = "inter-row-blank")]
            {
                row.sync_plane0();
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

        let col_idx = map_index(x);
        for (plane_idx, plane) in self.rows[row_idx].planes.iter_mut().enumerate() {
            let bit = (8 - PLANES + plane_idx) as u32;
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
        // Mirror just the touched column into the gap-prefix head (format and
        // erase keep the two copies fully in sync, so only this one entry can
        // have changed here).
        #[cfg(feature = "inter-row-blank")]
        {
            self.rows[row_idx].plane0.data[col_idx] = self.rows[row_idx].planes[0].data[col_idx];
        }
    }

    /// Returns a pointer and byte length for a plane's pixel row.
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
        let len = COLS * core::mem::size_of::<Entry>();
        (ptr, len)
    }

    /// Returns a pointer and byte length for a row's inter-row blanking gap.
    ///
    /// The gap is streamed as the tail of plane 0's segment (LSB) and holds
    /// the previous row address with OE blank, deferring the address change
    /// until after the gap. Returns length 0 when no `inter-row-blank-*`
    /// feature is enabled.
    ///
    /// # Panics
    /// Panics if `row_idx >= NROWS`.
    #[must_use]
    pub fn gap_ptr_len(&self, row_idx: usize) -> (*const u8, usize) {
        assert!(
            row_idx < NROWS,
            "row_idx {row_idx} out of range for {NROWS} rows"
        );
        #[cfg(feature = "inter-row-blank")]
        let ptr = (&raw const self.rows[row_idx].gap).cast::<u8>();
        #[cfg(not(feature = "inter-row-blank"))]
        let ptr = (&raw const self.rows[row_idx].planes[0]).cast::<u8>();
        (ptr, GAP_BYTES)
    }

    /// Returns a pointer and byte length for a row's end-of-row trailer (the
    /// optional padding and `tail-closes-latch` word).
    ///
    /// Returns length 0 when the `tail-closes-latch` feature is disabled.
    ///
    /// # Panics
    /// Panics if `row_idx >= NROWS`.
    #[must_use]
    pub fn trailer_ptr_len(&self, row_idx: usize) -> (*const u8, usize) {
        assert!(
            row_idx < NROWS,
            "row_idx {row_idx} out of range for {NROWS} rows"
        );
        #[cfg(all(feature = "esp32-ordering", feature = "tail-closes-latch"))]
        let ptr = (&raw const self.rows[row_idx].padding).cast::<u8>();
        #[cfg(all(feature = "tail-closes-latch", not(feature = "esp32-ordering")))]
        let ptr = (&raw const self.rows[row_idx].tail).cast::<u8>();
        #[cfg(not(feature = "tail-closes-latch"))]
        let ptr = (&raw const self.rows[row_idx].planes[0]).cast::<u8>();
        (ptr, TRAILER_BYTES)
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
    type Word = u16;

    const BCM_SEQUENCE: [BcmLenReps; BCM_SEQUENCE_CAPACITY] = bcm_sequence::<COLS, PLANES>();

    const BCM_SEQUENCE_LEN: usize = PLANES;

    const BCM_SEQUENCE_COUNT: usize = NROWS;

    const BCM_SEGMENTS_PER_GROUP: usize = PLANES;

    fn bcm_segment_ptr(&self, index: usize) -> *const u8 {
        let segments_per_row = PLANES;
        assert!(
            index < NROWS * segments_per_row,
            "segment index {index} out of range"
        );
        let row_idx = index / segments_per_row;
        let plane_idx = index % segments_per_row;
        #[cfg(feature = "inter-row-blank")]
        {
            if plane_idx == 0 {
                // Plane 0's gap segment streams the dedicated head (`plane0`)
                // followed by the gap.
                return (&raw const self.rows[row_idx].plane0).cast::<u8>();
            }
        }
        let (ptr, _) = self.pixel_row_ptr_len(row_idx, plane_idx);
        ptr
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
    const TEST_PLANES: usize = 8;
    type TestBuffer = DmaFrameBuffer<16, TEST_COLS, TEST_PLANES>;

    #[test]
    fn format_sets_addresses_per_plane() {
        let fb = TestBuffer::new();

        for slot in 0..16 {
            let (prev_addr, addr) = slot_addresses::<16>(slot);
            let prev_addr = u16::from(prev_addr);

            // Plane 0 (LSB): prev_addr
            for col in 0..TEST_COLS {
                let entry = fb.rows[slot].plane(0).data[col];
                assert_eq!(
                    entry.addr(),
                    prev_addr,
                    "slot {slot} plane 0 col {col} should use prev_addr"
                );
            }

            // Planes 1+: current addr
            for plane_idx in 1..TEST_PLANES {
                for col in 0..TEST_COLS {
                    let entry = fb.rows[slot].plane(plane_idx).data[col];
                    assert_eq!(
                        entry.addr(),
                        u16::from(addr),
                        "slot {slot} plane {plane_idx} col {col} should use current addr"
                    );
                }
            }
        }
    }

    #[test]
    fn planes_match_row_plane_template() {
        let fb = TestBuffer::new();

        for slot in 0..16 {
            let (prev_addr, addr) = slot_addresses::<16>(slot);

            // Plane 0 (LSB): prev_addr, lead blank only (no address change
            // at its start, so no trail blank)
            let expected = make_row_plane_template::<TEST_COLS, TEST_PLANES>(
                prev_addr,
                false,
                true,
                OeWindow::Level(255),
            );
            assert_eq!(
                fb.rows[slot].plane(0).data,
                expected,
                "slot {slot} plane 0 doesn't match template"
            );

            // Planes 1+: current addr, trail blank on plane 1 only, no lead blank
            for p in 1..TEST_PLANES {
                let expected = make_row_plane_template::<TEST_COLS, TEST_PLANES>(
                    addr,
                    p == 1,
                    false,
                    OeWindow::Level(255),
                );
                assert_eq!(
                    fb.rows[slot].plane(p).data,
                    expected,
                    "slot {slot} plane {p} doesn't match template"
                );
            }
        }
    }

    #[test]
    fn pixel_rows_have_latch_at_last_entry() {
        let fb = TestBuffer::new();

        for row in &fb.rows {
            for p in 0..TEST_PLANES {
                let plane = row.plane(p);
                let last_idx = map_index(TEST_COLS - 1);
                assert!(
                    plane.data[last_idx].latch(),
                    "last pixel must have latch set"
                );
            }
        }
    }

    #[test]
    fn first_plane_has_lead_blank_only() {
        let fb = TestBuffer::new();
        let oe_active = cfg!(feature = "invert-oe");

        for row in &fb.rows {
            let plane = row.plane(0);

            // No trail blank: the previous row's planes and trailer all carry
            // the same prev_addr, so no address change occurs at plane 0's start.
            let first_idx = map_index(0);
            assert_eq!(
                plane.data[first_idx].output_enable(),
                oe_active,
                "plane 0: first pixel should have OE active (no trail blank)"
            );

            let active_idx = map_index(TRAIL_BLANK_DELAY);
            assert_eq!(
                plane.data[active_idx].output_enable(),
                oe_active,
                "plane 0: pixel after trail blank position should have OE active"
            );

            let lead_idx = map_index(TEST_COLS - LEAD_BLANK_DELAY - 1);
            assert_eq!(
                plane.data[lead_idx].output_enable(),
                !oe_active,
                "plane 0: lead blank should have OE blank"
            );

            let latch_idx = map_index(TEST_COLS - 1);
            assert_eq!(
                plane.data[latch_idx].output_enable(),
                !oe_active,
                "plane 0: latch should have OE blank"
            );
        }
    }

    #[test]
    fn last_plane_blanks_only_at_latch() {
        let fb = TestBuffer::new();
        let oe_active = cfg!(feature = "invert-oe");
        let last = TEST_PLANES - 1;

        for row in &fb.rows {
            let plane = row.plane(last);

            let first_idx = map_index(0);
            assert_eq!(
                plane.data[first_idx].output_enable(),
                oe_active,
                "last plane: first pixel should have OE active (no trail blank)"
            );

            // No lead blank: the trailer and the next row's plane 0 keep this
            // row's address, so no address change follows the MSB plane.
            if LEAD_BLANK_DELAY > 0 {
                let lead_idx = map_index(TEST_COLS - LEAD_BLANK_DELAY - 1);
                assert_eq!(
                    plane.data[lead_idx].output_enable(),
                    oe_active,
                    "last plane: near-end pixel should have OE active (no lead blank)"
                );
            }

            let latch_idx = map_index(TEST_COLS - 1);
            assert_eq!(
                plane.data[latch_idx].output_enable(),
                !oe_active,
                "last plane: latch should have OE blank"
            );
        }
    }

    #[test]
    fn middle_planes_have_oe_active_except_latch() {
        let fb = TestBuffer::new();
        let oe_active = cfg!(feature = "invert-oe");

        // Middle planes are 2..PLANES-2 (plane 1 has trail blank, last has lead blank)
        for row in &fb.rows {
            for plane_idx in 2..TEST_PLANES - 1 {
                for col in 0..TEST_COLS {
                    let entry = row.plane(plane_idx).data[col];
                    if col == map_index(TEST_COLS - 1) {
                        assert_eq!(
                            entry.output_enable(),
                            !oe_active,
                            "middle plane {plane_idx}: latch should have OE blank"
                        );
                    } else {
                        assert_eq!(
                            entry.output_enable(),
                            oe_active,
                            "middle plane {plane_idx} col {col} should have OE active"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn plane_1_has_trail_blank_only() {
        let fb = TestBuffer::new();
        let oe_active = cfg!(feature = "invert-oe");

        for row in &fb.rows {
            let plane = row.plane(1);

            if TRAIL_BLANK_DELAY > 0 {
                let trail_idx = map_index(0);
                assert_eq!(
                    plane.data[trail_idx].output_enable(),
                    !oe_active,
                    "plane 1: trail blank should have OE blank"
                );
            }

            let active_idx = map_index(TRAIL_BLANK_DELAY);
            assert_eq!(
                plane.data[active_idx].output_enable(),
                oe_active,
                "plane 1: pixel after trail blank should have OE active"
            );

            let near_end = map_index(TEST_COLS - 2);
            assert_eq!(
                plane.data[near_end].output_enable(),
                oe_active,
                "plane 1: near-end pixel should have OE active (no lead blank)"
            );

            let latch_idx = map_index(TEST_COLS - 1);
            assert_eq!(
                plane.data[latch_idx].output_enable(),
                !oe_active,
                "plane 1: latch should have OE blank"
            );
        }
    }

    #[test]
    fn single_plane_buffer_has_both_blanks_with_prev_addr() {
        type OnePlane = DmaFrameBuffer<16, TEST_COLS, 1>;
        let fb = OnePlane::new();
        let oe_active = cfg!(feature = "invert-oe");

        for slot in 0..16 {
            let (prev_addr, _) = slot_addresses::<16>(slot);
            let prev_addr = u16::from(prev_addr);
            let plane = fb.rows[slot].plane(0);

            // Single plane uses prev_addr
            assert_eq!(
                plane.data[map_index(0)].addr(),
                prev_addr,
                "single plane slot {slot}: should use prev_addr"
            );

            if TRAIL_BLANK_DELAY > 0 {
                let trail_idx = map_index(0);
                assert_eq!(
                    plane.data[trail_idx].output_enable(),
                    !oe_active,
                    "single plane: trail blank should have OE blank"
                );
            }

            if LEAD_BLANK_DELAY > 0 {
                let lead_idx = map_index(TEST_COLS - LEAD_BLANK_DELAY - 1);
                assert_eq!(
                    plane.data[lead_idx].output_enable(),
                    !oe_active,
                    "single plane: lead blank should have OE blank"
                );
            }

            let active_idx = map_index(TRAIL_BLANK_DELAY);
            assert_eq!(
                plane.data[active_idx].output_enable(),
                oe_active,
                "single plane: active pixel should have OE active"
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
            let entry = fb.rows[map_row_index::<16>(3)].plane(plane_idx).data[map_index(2)];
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
            let entry = fb.rows[map_row_index::<16>(4)].plane(plane_idx).data[map_index(4)];
            assert_eq!(entry.red2(), ((color.r() >> bit) & 1) != 0);
            assert_eq!(entry.grn2(), ((color.g() >> bit) & 1) != 0);
            assert_eq!(entry.blu2(), ((color.b() >> bit) & 1) != 0);
        }
    }

    #[test]
    #[cfg(feature = "reverse-row-order")]
    fn reverse_row_order_stores_rows_back_to_front() {
        let mut fb = TestBuffer::new();

        // Slot 0 is streamed first and renders the last panel row: plane 0
        // carries prev_addr 0 (row 0 is displayed while it is shifted) and
        // planes 1+ carry the slot's own address 15.
        assert_eq!(fb.rows[0].plane(0).data[map_index(0)].addr(), 0);
        assert_eq!(fb.rows[0].plane(1).data[map_index(0)].addr(), 15);
        // The final slot renders panel row 0: prev_addr 1, own address 0.
        assert_eq!(fb.rows[15].plane(0).data[map_index(0)].addr(), 1);
        assert_eq!(fb.rows[15].plane(1).data[map_index(0)].addr(), 0);

        // Logical row 0 maps to the last memory slot.
        fb.set_pixel(Point::new(2, 0), Color::RED);
        let col2 = map_index(2);
        assert!(fb.rows[15].plane(TEST_PLANES - 1).data[col2].red1());
        assert!(!fb.rows[0].plane(TEST_PLANES - 1).data[col2].red1());
    }

    #[test]
    fn erase_clears_only_color_bits() {
        let mut fb = TestBuffer::new();
        let oe_before = fb.rows[map_row_index::<16>(0)].plane(0).data[map_index(1)].output_enable();
        fb.set_pixel(Point::new(0, 0), Color::WHITE);
        fb.erase();

        for row in &fb.rows {
            for p in 0..TEST_PLANES {
                let plane = row.plane(p);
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
            fb.rows[map_row_index::<16>(0)].plane(0).data[map_index(1)].output_enable(),
            oe_before
        );
    }

    #[test]
    fn erase_preserves_latch_and_oe_pattern() {
        let fb_fresh = TestBuffer::new();
        let mut fb = TestBuffer::new();
        fb.set_pixel(Point::new(0, 0), Color::WHITE);
        fb.erase();

        for row_idx in 0..16 {
            for plane_idx in 0..TEST_PLANES {
                for col in 0..TEST_COLS {
                    let entry = fb.rows[row_idx].plane(plane_idx).data[col];
                    let fresh = fb_fresh.rows[row_idx].plane(plane_idx).data[col];
                    assert_eq!(
                        entry.output_enable(),
                        fresh.output_enable(),
                        "OE mismatch at row {row_idx} plane {plane_idx} col {col}"
                    );
                    assert_eq!(
                        entry.latch(),
                        fresh.latch(),
                        "latch mismatch at row {row_idx} plane {plane_idx} col {col}"
                    );
                    assert_eq!(
                        entry.addr(),
                        fresh.addr(),
                        "addr mismatch at row {row_idx} plane {plane_idx} col {col}"
                    );
                }
            }
        }
    }

    #[cfg(feature = "inter-row-blank")]
    #[test]
    fn erase_preserves_gap() {
        let fb_fresh = TestBuffer::new();
        let mut fb = TestBuffer::new();
        fb.set_pixel(Point::new(0, 0), Color::WHITE);
        fb.erase();

        for row_idx in 0..16 {
            assert_eq!(
                fb.rows[row_idx].gap, fb_fresh.rows[row_idx].gap,
                "gap mismatch at row {row_idx}"
            );
        }
    }

    #[cfg(feature = "inter-row-blank")]
    #[test]
    fn gap_entries_hold_prev_addr_and_oe_blank() {
        let fb = TestBuffer::new();
        for (slot, row) in fb.rows.iter().enumerate() {
            let (prev_addr, _) = slot_addresses::<16>(slot);
            let prev_addr = u16::from(prev_addr);
            for entry in &row.gap {
                assert_eq!(
                    entry.addr(),
                    prev_addr,
                    "gap entry should hold prev_addr at slot {slot}"
                );
                assert_eq!(
                    entry.0 & OE_BIT,
                    OE_BLANK,
                    "gap entry should have OE blank at slot {slot}"
                );
                assert!(!entry.latch(), "gap entry must not latch at slot {slot}");
            }
        }
    }

    #[test]
    #[allow(deprecated)]
    fn bcm_const_fns_return_expected_values() {
        assert_eq!(TestBuffer::bcm_chunk_count(), TEST_PLANES);
        assert_eq!(
            TestBuffer::bcm_chunk_bytes(),
            TEST_COLS * core::mem::size_of::<Entry>()
        );
        assert_eq!(TestBuffer::bcm_row_count(), 16);
        assert_eq!(TestBuffer::bcm_row_bytes(), GAP_BYTES + TRAILER_BYTES);
    }

    #[test]
    fn draw_target_iter_sets_pixels() {
        let mut fb = TestBuffer::new();
        let pixels = [Pixel(Point::new(1, 1), Color::RED)];
        let result = fb.draw_iter(pixels);
        assert!(result.is_ok());

        for plane_idx in 0..TEST_PLANES {
            let bit = 8 - TEST_PLANES + plane_idx;
            let entry = fb.rows[map_row_index::<16>(1)].plane(plane_idx).data[map_index(1)];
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
        assert!(fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].red1());
        assert!(!fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].grn1());
        assert!(!fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].blu1());

        // Now set it to black - with skip-black-pixels enabled, this should be ignored
        fb.set_pixel_internal(10, 5, Color::BLACK);

        // The pixel should still be red (black write was skipped)
        assert!(fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].red1());
        assert!(!fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].grn1());
        assert!(!fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].blu1());
    }

    #[test]
    #[cfg(not(feature = "skip-black-pixels"))]
    fn test_skip_black_pixels_disabled() {
        let mut fb = TestBuffer::new();

        // Set a red pixel first
        fb.set_pixel_internal(10, 5, Color::RED);

        // Verify it's red in the first plane
        let mapped_col_10 = map_index(10);
        assert!(fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].red1());
        assert!(!fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].grn1());
        assert!(!fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].blu1());

        // Now set it to black - with skip-black-pixels disabled, this should overwrite
        fb.set_pixel_internal(10, 5, Color::BLACK);

        // The pixel should now be black (all bits false)
        assert!(!fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].red1());
        assert!(!fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].grn1());
        assert!(!fb.rows[map_row_index::<16>(5)].plane(0).data[mapped_col_10].blu1());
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
        assert_eq!(len, TEST_COLS * core::mem::size_of::<Entry>());
        assert_eq!(ptr, (&raw const fb.rows[0].planes[0]).cast::<u8>());
    }

    #[test]
    fn gap_ptr_len_returns_correct_pointers() {
        let fb = TestBuffer::new();
        let (ptr, len) = fb.gap_ptr_len(0);
        assert_eq!(len, GAP_BYTES);
        #[cfg(feature = "inter-row-blank")]
        assert_eq!(ptr, (&raw const fb.rows[0].gap).cast::<u8>());
        #[cfg(not(feature = "inter-row-blank"))]
        assert_eq!(ptr, (&raw const fb.rows[0].planes[0]).cast::<u8>());
    }

    #[test]
    fn trailer_ptr_len_returns_correct_pointers() {
        let fb = TestBuffer::new();
        let (ptr, len) = fb.trailer_ptr_len(0);
        assert_eq!(len, TRAILER_BYTES);
        #[cfg(all(feature = "esp32-ordering", feature = "tail-closes-latch"))]
        assert_eq!(ptr, (&raw const fb.rows[0].padding).cast::<u8>());
        #[cfg(all(feature = "tail-closes-latch", not(feature = "esp32-ordering")))]
        assert_eq!(ptr, (&raw const fb.rows[0].tail).cast::<u8>());
        #[cfg(not(feature = "tail-closes-latch"))]
        assert_eq!(ptr, (&raw const fb.rows[0].planes[0]).cast::<u8>());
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
        let _ = fb.pixel_row_ptr_len(0, 8);
    }

    #[test]
    #[should_panic(expected = "out of range")]
    fn trailer_ptr_len_panics_for_invalid_row() {
        let fb = TestBuffer::new();
        let _ = fb.trailer_ptr_len(16);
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
            #[cfg(feature = "inter-row-blank")]
            {
                assert_eq!(
                    row.plane0, runtime_fb.rows[ri].plane0,
                    "static vs runtime plane0 mismatch at row {ri}"
                );
                assert_eq!(
                    row.gap, runtime_fb.rows[ri].gap,
                    "static vs runtime gap mismatch at row {ri}"
                );
            }
            assert_eq!(
                row.planes, runtime_fb.rows[ri].planes,
                "static vs runtime planes mismatch at row {ri}"
            );
        }
    }

    #[test]
    fn format_reinitializes_at_runtime() {
        let mut fb = TestBuffer::new();
        fb.erase();
        fb.format();

        for (ri, row) in fb.rows.iter().enumerate() {
            #[cfg(feature = "inter-row-blank")]
            {
                assert_eq!(
                    row.plane0, STATIC_FB.rows[ri].plane0,
                    "re-formatted vs static plane0 mismatch at row {ri}"
                );
                assert_eq!(
                    row.gap, STATIC_FB.rows[ri].gap,
                    "re-formatted vs static gap mismatch at row {ri}"
                );
            }
            assert_eq!(
                row.planes, STATIC_FB.rows[ri].planes,
                "re-formatted vs static planes mismatch at row {ri}"
            );
        }
    }

    #[test]
    fn framebuffer_operations_trait_delegates_correctly() {
        let mut fb = TestBuffer::new();
        FrameBufferOperations::set_pixel(&mut fb, Point::new(3, 5), Color::GREEN);

        // Plane 7 (MSB) carries bit 7; GREEN = 0xFF so bit 7 is set
        assert!(fb.rows[map_row_index::<16>(5)].plane(TEST_PLANES - 1).data[map_index(3)].grn1());

        FrameBufferOperations::erase(&mut fb);
        for row in &fb.rows {
            for p in 0..TEST_PLANES {
                let plane = row.plane(p);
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
        let expected_pixels = core::mem::size_of::<PixelPlane<TEST_COLS>>()
            * (TEST_PLANES + usize::from(cfg!(feature = "inter-row-blank")));
        let expected_overhead = GAP_BYTES + TRAILER_BYTES;
        assert_eq!(
            core::mem::size_of::<RowData<TEST_COLS, 8>>(),
            expected_pixels + expected_overhead
        );
    }

    #[test]
    fn bcm_segment_count_equals_rows_times_planes() {
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        assert_eq!(fb.bcm_segment_count(), 16 * TEST_PLANES);
    }

    #[test]
    fn bcm_segments_per_group_equals_planes() {
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        assert_eq!(fb.bcm_segments_per_group(), TEST_PLANES);
        assert_eq!(
            fb.bcm_segment_count() % fb.bcm_segments_per_group(),
            0,
            "segment count must be divisible by segments_per_group"
        );
    }

    #[test]
    fn bcm_segments_interleave_pixel_and_gap() {
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        let segments_per_row = TEST_PLANES;

        for row in 0..16usize {
            // Plane 0 (LSB) comes first. With a gap it streams plane 0 plus
            // the gap (whose LATCH=0 entries close plane 0's latch); without
            // a gap it covers every plane and ends on the tail word.
            let seg = fb.bcm_segment(row * segments_per_row);
            let plane_len = TEST_COLS * core::mem::size_of::<Entry>();
            let len0 = if cfg!(feature = "inter-row-blank") {
                plane_len + GAP_BYTES
            } else {
                plane_len * TEST_PLANES + TRAILER_BYTES
            };
            #[cfg(feature = "inter-row-blank")]
            {
                // With a gap, plane 0's segment streams the dedicated head
                // (plane0) rather than the array copy.
                assert_eq!(
                    seg.ptr,
                    (&raw const fb.rows[row].plane0).cast::<u8>(),
                    "wrong ptr at row {row} plane 0"
                );
            }
            #[cfg(not(feature = "inter-row-blank"))]
            {
                let (ptr, _) = fb.pixel_row_ptr_len(row, 0);
                assert_eq!(seg.ptr, ptr, "wrong ptr at row {row} plane 0");
            }
            assert_eq!(seg.len, len0, "wrong len at row {row} plane 0");
            assert_eq!(seg.reps, 1, "wrong reps at row {row} plane 0");

            // Planes 1.. each stream the remaining suffix plus the tail word.
            for plane in 1..TEST_PLANES {
                let seg = fb.bcm_segment(row * segments_per_row + plane);
                let (ptr, plane_len) = fb.pixel_row_ptr_len(row, plane);
                let expected_reps = if cfg!(feature = "inter-row-blank") && plane == 1 {
                    2
                } else {
                    1 << (plane - 1)
                };
                assert_eq!(seg.ptr, ptr, "wrong ptr at row {row} plane {plane}");
                assert_eq!(
                    seg.len,
                    plane_len * (TEST_PLANES - plane) + TRAILER_BYTES,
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
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        let segments_per_row = TEST_PLANES;

        for row in 0..16usize {
            // Suffix coalescing halves the per-row transfer count to
            // 2^(PLANES-1); with an inter-row gap, plane 0 stands alone and
            // plane 1's extra rep adds one more.
            let mut pixel_reps = 0;
            for plane in 0..TEST_PLANES {
                pixel_reps += fb.bcm_segment(row * segments_per_row + plane).reps;
            }
            let expected = if cfg!(feature = "inter-row-blank") {
                (1 << (TEST_PLANES - 1)) + 1
            } else {
                1 << (TEST_PLANES - 1)
            };
            assert_eq!(pixel_reps, expected, "total pixel reps wrong for row {row}");
        }
    }

    #[test]
    fn bcm_segment_plane_coverage_matches_bcm_weights() {
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        let segments_per_row = TEST_PLANES;

        for row in 0..16usize {
            for plane in 0..TEST_PLANES {
                // Sum the reps of every pixel segment that spans this plane:
                // the segment for plane `first` covers `plane_suffix` planes
                // starting at `first`.
                let mut coverage = 0;
                for first in 0..=plane {
                    let seg = fb.bcm_segment(row * segments_per_row + first);
                    let (covered, _) = plane_suffix(first, TEST_PLANES);
                    if first + covered > plane {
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
        use crate::FrameBuffer;
        let fb = TestBuffer::new();
        let _ = fb.bcm_segment(16 * TEST_PLANES);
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
        use crate::FrameBuffer;

        const TRINITY_COLS: usize = if LEAD_BLANK_DELAY + TRAIL_BLANK_DELAY + 2 > 64 {
            128
        } else {
            64
        };
        type TrinityBuf = DmaFrameBuffer<32, TRINITY_COLS, 5>;
        let mut fb = TrinityBuf::new();

        fb.set_pixel(Point::new(10, 0), Color::WHITE);

        let col_idx = map_index(10);
        // Physical slot holding logical row 0 (reversed by reverse-row-order).
        let row0_base = map_row_index::<32>(0) * 5;

        for plane_idx in 0..5usize {
            // Row 0: plane 0 is the slot's first segment, planes 1+ follow it.
            let seg = fb.bcm_segment(row0_base + plane_idx);

            let data = unsafe { core::slice::from_raw_parts(seg.ptr as *const u16, TRINITY_COLS) };
            let raw = data[col_idx];
            let entry = Entry::from_raw(raw);

            let bit = 8 - 5 + plane_idx; // LSB-first
            let expect_r = (0xFF >> bit) & 1 != 0;
            let expect_g = (0xFF >> bit) & 1 != 0;
            let expect_b = (0xFF >> bit) & 1 != 0;
            assert_eq!(
                entry.red1(),
                expect_r,
                "plane {plane_idx} (bit {bit}) R1 mismatch: raw={raw:#06x}"
            );
            assert_eq!(
                entry.grn1(),
                expect_g,
                "plane {plane_idx} (bit {bit}) G1 mismatch: raw={raw:#06x}"
            );
            assert_eq!(
                entry.blu1(),
                expect_b,
                "plane {plane_idx} (bit {bit}) B1 mismatch: raw={raw:#06x}"
            );
        }
    }

    #[test]
    fn bcm_segment_data_contains_gradient_pixels() {
        use crate::FrameBuffer;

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
        // Physical slot holding logical row 0 (reversed by reverse-row-order).
        let row0_base = map_row_index::<32>(0) * 5;
        for plane_idx in 0..5usize {
            // Row 0: plane 0 is the slot's first segment, planes 1+ follow it.
            let seg = fb.bcm_segment(row0_base + plane_idx);
            let data = unsafe { core::slice::from_raw_parts(seg.ptr as *const u16, TRINITY_COLS) };

            for x in 0..TRINITY_COLS {
                let col_idx = map_index(x);
                let entry = Entry::from_raw(data[col_idx]);
                let brightness = (x as u8).wrapping_mul(step);
                let bit = 8 - 5 + plane_idx; // LSB-first
                let expect_r = (brightness >> bit) & 1 != 0;
                assert_eq!(
                    entry.red1(),
                    expect_r,
                    "x={x} plane={plane_idx} bit={bit} brightness={brightness} \
                     raw={:#06x}",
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

    #[test]
    fn make_row_plane_template_both_false_blanks_only_latch() {
        let t = make_row_plane_template::<TEST_COLS, TEST_PLANES>(
            5,
            false,
            false,
            OeWindow::Level(255),
        );
        for i in 0..TEST_COLS {
            let entry = t[map_index(i)];
            assert_eq!(entry.addr(), 5);
            if i == TEST_COLS - 1 {
                assert!(entry.latch(), "last entry must latch");
                assert_eq!(entry.0 & OE_BIT, OE_BLANK, "latch should be OE blank");
            } else {
                assert!(!entry.latch(), "col {i} must not latch");
                assert_eq!(entry.0 & OE_BIT, OE_ACTIVE, "col {i} should be OE active");
            }
        }
    }

    #[test]
    fn make_row_plane_template_trail_only() {
        let t =
            make_row_plane_template::<TEST_COLS, TEST_PLANES>(5, true, false, OeWindow::Level(255));
        for i in 0..TEST_COLS {
            let entry = t[map_index(i)];
            if i < TRAIL_BLANK_DELAY || i == TEST_COLS - 1 {
                assert_eq!(entry.0 & OE_BIT, OE_BLANK, "col {i} should be OE blank");
            } else {
                assert_eq!(entry.0 & OE_BIT, OE_ACTIVE, "col {i} should be OE active");
            }
        }
    }

    #[test]
    fn make_row_plane_template_lead_only() {
        let t =
            make_row_plane_template::<TEST_COLS, TEST_PLANES>(5, false, true, OeWindow::Level(255));
        for i in 0..TEST_COLS {
            let entry = t[map_index(i)];
            if i >= TEST_COLS.saturating_sub(LEAD_BLANK_DELAY + 1) {
                assert_eq!(entry.0 & OE_BIT, OE_BLANK, "col {i} should be lead blank");
            } else {
                assert_eq!(entry.0 & OE_BIT, OE_ACTIVE, "col {i} should be OE active");
            }
        }
    }

    /// Bit-exact check of the Interstate 75 W word layout for the bitplane
    /// framebuffer (same format as `plain`): `R0 G0 B0 R1 G1 B1 A B C D E -
    /// LAT OE` on bits 0..13, with the unused bit 11 parked at 0.
    #[cfg(feature = "interstate75")]
    #[test]
    fn interstate75_entry_layout() {
        // `new()` blanks the panel: the OE bit must be at bit 13.
        let blanked = Entry::new();
        assert_eq!(blanked.raw() & OE_BIT, OE_BLANK);
        assert_eq!(blanked.raw(), OE_BLANK);

        let mut e = Entry::new();
        e.set_color0_bits(0b101); // R0 + B0
        e.set_color1_bits(0b110); // G1 + B1
        e.set_addr(0b1_0101); // A..E → bits 6..10
        e.set_latch(true); // LAT → bit 12

        let expected = 0b101u16 | (0b110 << 3) | (0b1_0101 << 6) | (1 << 12) | OE_BLANK;
        assert_eq!(e.raw(), expected);
        assert_eq!(e.raw() & (1 << 11), 0, "unused bit 11 must stay 0");
    }

    // -----------------------------------------------------------------------
    // Runtime OE window (`set_oe_window` / `set_brightness`)
    // -----------------------------------------------------------------------

    /// The `[start, end)` window plane `p` should have for a raw clock `setting`.
    fn expected_window(p: usize, setting: OeWindow) -> (usize, usize) {
        let (trail, lead) = plane_blanking(p, TEST_PLANES);
        let (lo, hi) = oe_span(TEST_COLS, trail, lead, true);
        let full = max_span::<TEST_COLS, TEST_PLANES>();
        oe_window_range(lo, hi, oe_window_width(setting, hi - lo, full))
    }

    /// `OE` bit level of column `col` for plane `p` at a raw clock `setting`.
    fn expected_oe(p: usize, col: usize, setting: OeWindow) -> u16 {
        let (start, end) = expected_window(p, setting);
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

        // Out-of-range windows clamp to the same full-brightness state.
        fb.set_oe_window(usize::MAX);
        assert_eq!(fb.rows, reference.rows, "clamped window must equal new()");
        assert_eq!(fb.oe_window(), max_span::<TEST_COLS, TEST_PLANES>());

        // And so does the 8-bit convenience API at full scale.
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
                    let (start, end) = expected_window(p, setting);
                    let mut active = 0;

                    for col in 0..TEST_COLS {
                        let entry = row.plane(p).data[map_index(col)];
                        let want = if col >= start && col < end {
                            OE_ACTIVE
                        } else {
                            OE_BLANK
                        };
                        assert_eq!(
                            entry.0 & OE_BIT,
                            want,
                            "slot {slot} plane {p} col {col} request {request}"
                        );
                        if want == OE_ACTIVE {
                            active += 1;
                        }
                    }
                    assert_eq!(active, end - start);

                    let (trail, lead) = plane_blanking(p, TEST_PLANES);
                    let (lo, hi) = oe_span(TEST_COLS, trail, lead, true);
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

    /// Every plane row lights for exactly `min(w, span)` clocks, in the middle
    /// of its blanking span and never on the latch, lead or trail entries.
    #[test]
    fn oe_window_counts_active_clocks_per_plane() {
        let mut fb = TestBuffer::new();
        let windows = [0usize, 1, 2, 3, TEST_COLS / 2, TEST_COLS - 1, TEST_COLS];

        for on_clocks in windows {
            fb.set_oe_window(on_clocks);
            assert_eq!(
                fb.oe_window(),
                on_clocks.min(max_span::<TEST_COLS, TEST_PLANES>())
            );

            for (slot, row) in fb.rows.iter().enumerate() {
                for p in 0..TEST_PLANES {
                    let plane = row.plane(p);
                    let setting = OeWindow::Clocks(on_clocks as u32);
                    let (start, end) = expected_window(p, setting);
                    let mut active = 0;

                    for col in 0..TEST_COLS {
                        let entry = plane.data[map_index(col)];
                        assert_eq!(
                            entry.0 & OE_BIT,
                            expected_oe(p, col, setting),
                            "slot {slot} plane {p} col {col} window {on_clocks}"
                        );
                        if entry.0 & OE_BIT == OE_ACTIVE {
                            active += 1;
                        }
                    }

                    assert_eq!(
                        active,
                        end - start,
                        "slot {slot} plane {p} should light {} clocks, not {active}, \
                         for window {on_clocks}",
                        end - start
                    );
                }
            }
        }
    }

    /// The window never reaches the latch entry, and respects lead/trail blank.
    #[test]
    fn oe_window_preserves_latch_and_blanking() {
        let mut fb = TestBuffer::new();

        for on_clocks in [0usize, 1, 2, TEST_COLS / 2, TEST_COLS - 1, TEST_COLS] {
            fb.set_oe_window(on_clocks);

            for slot in 0..16 {
                let (prev_addr, addr) = slot_addresses::<16>(slot);

                for p in 0..TEST_PLANES {
                    let plane = fb.rows[slot].plane(p);

                    // The latch entry is always blank and still latches.
                    let latch_idx = map_index(TEST_COLS - 1);
                    assert_eq!(plane.data[latch_idx].0 & OE_BIT, OE_BLANK);
                    assert!(plane.data[latch_idx].latch());

                    // Addresses are untouched by the window.
                    let expected_addr = u16::from(if p == 0 { prev_addr } else { addr });
                    for col in 0..TEST_COLS {
                        assert_eq!(plane.data[map_index(col)].addr(), expected_addr);
                    }

                    // Structural blanking: plane 0's lead blank, plane 1's trail
                    // blank (and both for a single plane).
                    let (trail, lead) = plane_blanking(p, TEST_PLANES);
                    if lead {
                        for col in TEST_COLS - LEAD_BLANK_DELAY - 1..TEST_COLS {
                            assert_eq!(
                                plane.data[map_index(col)].0 & OE_BIT,
                                OE_BLANK,
                                "slot {slot} plane {p} col {col} must stay lead blank"
                            );
                        }
                    }
                    if trail {
                        for col in 0..TRAIL_BLANK_DELAY {
                            assert_eq!(
                                plane.data[map_index(col)].0 & OE_BIT,
                                OE_BLANK,
                                "slot {slot} plane {p} col {col} must stay trail blank"
                            );
                        }
                    }
                }
            }
        }
    }

    /// Dimming must not disturb the drawn colour data.
    #[test]
    fn oe_window_preserves_colour_bits() {
        let mut fb = TestBuffer::new();
        for y in 0..32 {
            for x in 0..TEST_COLS {
                let color = Color::new((x * 3) as u8, (y * 7) as u8, (x + y) as u8);
                fb.set_pixel(Point::new(x as i32, y as i32), color);
            }
        }

        let reference = fb;
        fb.set_brightness(60);

        for (slot, row) in fb.rows.iter().enumerate() {
            for p in 0..TEST_PLANES {
                for col in 0..TEST_COLS {
                    let idx = map_index(col);
                    assert_eq!(
                        row.plane(p).data[idx].0 & COLOR_MASK,
                        reference.rows[slot].plane(p).data[idx].0 & COLOR_MASK,
                        "colour data changed at slot {slot} plane {p} col {col}"
                    );
                    assert_eq!(
                        row.plane(p).data[idx].0 & !(OE_BIT | COLOR_MASK),
                        reference.rows[slot].plane(p).data[idx].0 & !(OE_BIT | COLOR_MASK),
                        "non-OE control bits changed at slot {slot} plane {p} col {col}"
                    );
                }
            }
        }
    }

    /// The window is absolute: re-applying it, or another one, converges.
    #[test]
    fn oe_window_is_idempotent() {
        let mut stepwise = TestBuffer::new();
        stepwise.set_oe_window(7);
        stepwise.set_oe_window(13);
        stepwise.set_oe_window(13);

        let mut direct = TestBuffer::new();
        direct.set_oe_window(13);

        assert_eq!(stepwise.rows, direct.rows, "windows must be absolute");

        // Growing back to full restores the original buffer exactly.
        stepwise.set_oe_window(TEST_COLS / 2);
        stepwise.set_oe_window(TEST_COLS);
        assert_eq!(stepwise.rows, TestBuffer::new().rows);
    }

    /// `format()` re-applies the stored window instead of resetting it.
    #[test]
    fn format_keeps_oe_window() {
        let mut fb = TestBuffer::new();
        fb.set_oe_window(5);
        fb.format();

        let mut reference = TestBuffer::new();
        reference.set_oe_window(5);
        assert_eq!(fb.rows, reference.rows);
    }

    /// Brightness 0 blanks every pixel entry; 255 restores full brightness.
    #[test]
    fn brightness_zero_blanks_every_entry() {
        let mut fb = TestBuffer::new();
        fb.set_brightness(0);
        assert_eq!(fb.oe_window(), 0);
        assert_eq!(fb.brightness(), 0);

        for row in &fb.rows {
            for p in 0..TEST_PLANES {
                for entry in &row.plane(p).data {
                    assert_eq!(
                        entry.0 & OE_BIT,
                        OE_BLANK,
                        "window 0 must blank every pixel entry"
                    );
                }
            }
        }
    }

    /// Drawing and erasing leave the window in place.
    #[test]
    fn drawing_and_erase_keep_oe_window() {
        let mut fb = TestBuffer::new();
        fb.set_oe_window(11);
        let windowed = fb;

        fb.set_pixel(Point::new(0, 0), Color::RED);
        fb.set_pixel(Point::new(1, 1), Color::BLUE);
        fb.set_pixel(Point::new(TEST_COLS as i32 - 1, 31), Color::GREEN);
        fb.erase();

        for (slot, row) in fb.rows.iter().enumerate() {
            for p in 0..TEST_PLANES {
                for col in 0..TEST_COLS {
                    let idx = map_index(col);
                    assert_eq!(
                        row.plane(p).data[idx].0 & OE_BIT,
                        windowed.rows[slot].plane(p).data[idx].0 & OE_BIT,
                        "window lost at slot {slot} plane {p} col {col}"
                    );
                }
            }
        }
    }

    /// With an inter-row gap, the gap-prefix head follows the window and the
    /// gap itself stays blank.
    #[cfg(feature = "inter-row-blank")]
    #[test]
    fn oe_window_updates_gap_prefix_head() {
        let mut fb = TestBuffer::new();
        fb.set_oe_window(3);

        for (slot, row) in fb.rows.iter().enumerate() {
            assert_eq!(
                row.plane0, row.planes[0],
                "slot {slot}: gap-prefix head must mirror plane 0"
            );
            for entry in &row.gap {
                assert_eq!(
                    entry.0 & OE_BIT,
                    OE_BLANK,
                    "slot {slot}: gap must stay blank"
                );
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
            OeWindow::Clocks((TEST_COLS / 4) as u32),
            OeWindow::Clocks(TEST_COLS as u32),
            OeWindow::Level(0),
            OeWindow::Level(64),
            OeWindow::Level(255),
        ] {
            let mut runtime = TestBuffer::new();
            match setting {
                OeWindow::Clocks(c) => runtime.set_oe_window(c as usize),
                OeWindow::Level(l) => runtime.set_brightness(l),
            }

            let mut via_format = TestBuffer::new();
            via_format.oe = setting;
            via_format.format();

            assert_eq!(
                via_format.rows, runtime.rows,
                "format() and the runtime pass disagree for {setting:?}"
            );

            // Re-running format() must be idempotent too.
            via_format.format();
            assert_eq!(via_format.rows, runtime.rows);
        }
    }

    /// `(start, end)` expected for plane `p` at normalized `level`.
    fn expected_brightness_window(p: usize, level: u8) -> (usize, usize) {
        let (trail, lead) = plane_blanking(p, TEST_PLANES);
        let (lo, hi) = oe_span(TEST_COLS, trail, lead, true);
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
                    let plane = row.plane(p);
                    let mut active = 0;

                    for col in 0..TEST_COLS {
                        let entry = plane.data[map_index(col)];
                        let want = if col >= start && col < end {
                            OE_ACTIVE
                        } else {
                            OE_BLANK
                        };
                        assert_eq!(
                            entry.0 & OE_BIT,
                            want,
                            "slot {slot} plane {p} col {col} level {level}"
                        );
                        if entry.0 & OE_BIT == OE_ACTIVE {
                            active += 1;
                        }
                    }
                    assert_eq!(active, end - start);

                    // Every plane lights the same fraction of its own span, so
                    // `2^p * active` (its BCM contribution) is scaled by the
                    // same factor on every plane.
                    let (trail, lead) = plane_blanking(p, TEST_PLANES);
                    let (lo, hi) = oe_span(TEST_COLS, trail, lead, true);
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
            BrightnessControl::oe_window(&via_trait),
            inherent.oe_window()
        );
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
