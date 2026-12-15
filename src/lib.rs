//! Framebuffer implementation for HUB75 LED matrix displays.
//!
//! ## How HUB75 LED Displays Work
//!
//! HUB75 RGB LED matrix panels are scanned, time-multiplexed displays that behave like a long
//! daisy-chained shift register rather than a random-access framebuffer.
//!
//! ### Signal names
//! - **R1 G1 B1 / R2 G2 B2** – Serial colour data for the upper and lower halves of the active scan line
//! - **CLK** – Shift-register clock; every rising edge pushes the six colour bits one pixel to the right
//! - **LAT / STB** – Latch; copies the shift-register contents to the LED drivers for the row currently selected by the address lines
//! - **OE** – Output-Enable (active LOW): LEDs are lit while OE is LOW and blanked when it is HIGH
//! - **A B C D (E)** – Row-address select lines (choose which pair of rows is lit)
//! - **VCC & GND** – 5 V power for panel logic and LED drivers
//!
//! ### Row-pair scanning workflow (e.g., 1/16-scan panel)
//! 1. While the panel is still displaying row pair N − 1, the controller shifts the six-bit colour data for row pair N into the chain (OE remains LOW so row N − 1 stays visible).
//! 2. After the last pixel is clocked in, the controller raises OE HIGH to blank the LEDs.
//! 3. With the panel blanked, it first changes the address lines to select row pair N, lets them settle for a few nanoseconds, and **then** pulses LAT to latch the freshly shifted data into the output drivers for that newly selected row.
//! 4. OE is immediately driven LOW again, lighting row pair N.
//! 5. Steps 1–4 repeat for every row pair fast enough (hundreds of Hz) that the human eye sees a steady image.
//!    - If the first row pair is being shifted, the panel continues showing the last row pair of the previous frame until the first blank-address-latch sequence occurs.
//!
//! ### Brightness and colour depth (Binary Code Modulation)
//! - Full colour is typically achieved using **Binary Code Modulation (BCM)**, also known as *Bit-Angle Modulation (BAM)*. Each bit-plane is displayed for a duration proportional to its binary weight (1, 2, 4, 8 …), yielding 2ⁿ intensity levels per channel. See [Batsocks – LED dimming using Binary Code Modulation](https://www.batsocks.co.uk/readme/art_bcm_1.htm) for a deeper explanation.
//! - Because each LED is on for only a fraction of the total frame time, the driver can use relatively high peak currents without overheating while average brightness is preserved.
//!
//! ### Implications for software / hardware drivers
//! - You don't simply "write a pixel" once; you must continuously stream the complete refresh data at MHz-range clock rates.
//! - Precise timing of CLK, OE, address lines, and LAT is critical—especially the order: blank (OE HIGH) → set address → latch → un-blank (OE LOW).
//! - Microcontrollers typically employ DMA, PIO, or parallel GPIO tricks, and FPGAs use dedicated logic, to sustain the data throughput while leaving processing resources free.
//!
//! In short: a HUB75 panel is a high-speed shift-register chain that relies on rapid row-pair scanning and **Binary Code Modulation (BCM)** to create a bright, full-colour image. Keeping OE LOW almost all the time—blanking only long enough to change the address and pulse LAT—maximises brightness without visible artefacts.
//!
//! ## Framebuffer Implementations
//!
//! Four framebuffer layouts are provided, covering two hardware variants and
//! two BCM strategies:
//!
//! | Module | Word size | External latch? | BCM strategy |
//! |--------|-----------|-----------------|--------------|
//! | [`bitplane::plain`] | 16-bit | No | True bitplane |
//! | [`bitplane::latched`] | 8-bit | Yes | True bitplane |
//! | [`plain`] *(deprecated)* | 16-bit | No | Threshold frames |
//! | [`latched`] *(deprecated)* | 8-bit | Yes | Threshold frames |
//!
//! ### Plain vs. Latched
//! - **Plain** packs all HUB75 signals (address, latch, OE, colour) into each
//!   16-bit word. No extra hardware beyond a parallel output peripheral.
//! - **Latched** uses 8-bit words with a separate external latch circuit to
//!   hold the row address and gate the pixel clock, halving per-entry memory.
//!
//! ### Threshold Frames vs. True Bitplane
//! The two BCM strategies differ in how they store colour data and how the
//! DMA stream must be driven to render it. **The bitplane layouts are
//! recommended for new designs**; the threshold layouts are deprecated.
//!
//! **True bitplane** (`bitplane::plain`, `bitplane::latched`) -- each of
//! `PLANES` planes (typically 8) stores one bit of every colour channel
//! directly. To render, stream each plane's data a number of times equal to
//! its bit-weight (the MSB plane 128 times, the LSB plane once), either with
//! a DMA descriptor chain or by reprogramming the DMA registers per segment.
//! Memory scales linearly with the number of planes. Each module offers a
//! plane-major (`frame`) and a row-major (`row`) layout — both LSB-first
//! with suffix-coalesced BCM segments; see their documentation for the exact
//! scan order.
//!
//! **Threshold frames** (`plain`, `latched`) -- **deprecated.** The driver
//! compares each channel's 8-bit value against per-frame thresholds and
//! stores the resulting on/off bits. For a colour depth of `BITS`, this
//! produces `2^BITS - 1` frames. Frame *n* is displayed for a duration
//! proportional to `2^n`. Memory grows exponentially with colour depth, but
//! the whole refresh is one contiguous buffer that even interrupt-less
//! circular DMA can stream.
//!
//! All four variants have configurable row and column dimensions, support
//! `embedded-graphics` via the `DrawTarget` trait, and expose their BCM
//! scan sequence through the [`FrameBuffer`] trait.
//!
//! ## Memory placement (⚠️ large buffers)
//!
//! Every framebuffer is a large inline array sized from its const generic
//! parameters. Rough sizes:
//!
//! - `bitplane::plain`: `PLANES × NROWS × (COLS + gap) × 2` bytes.
//! - `bitplane::latched`: `PLANES × NROWS × (COLS + gap)` bytes.
//! - `plain`: `(2^BITS - 1) × NROWS × COLS × 2` bytes.
//! - `latched`: `(2^BITS - 1) × NROWS × (COLS + 4)` bytes.
//!
//! For example, a 64×64 panel at 8-bit colour depth is already tens of
//! kilobytes. Binding a framebuffer to a task-local `let` stores the whole
//! buffer on that task's stack, which can overflow a small embedded task
//! stack; if the stack is large enough (or you are on a host), a local
//! framebuffer is fine. For embedded use, a `'static` home is usually better.
//!
//! Framebuffers are **mutable** (drawing takes `&mut self`), so they need a
//! `'static` home that hands out `&'static mut` **without** `unsafe`.
//! `static mut` is *not* an option. There are two recommended ways to provide
//! that home.
//!
//! ### Compile-time initialization with `ConstStaticCell` (simplest)
//!
//! [`bitplane::plain::frame::DmaFrameBuffer::new`] is a
//! `const fn`, so `static_cell::ConstStaticCell` can compute the fully
//! formatted framebuffer at compile time. This uses no runtime stack temporary,
//! but the formatted buffer is not all-zero, so it occupies an initialized
//! `.data` image in flash as well as RAM:
//!
//! ```rust,no_run
//! use embedded_graphics::pixelcolor::RgbColor;
//! use embedded_graphics::prelude::Point;
//! use hub75_framebuffer::bitplane::plain::frame::DmaFrameBuffer;
//! use hub75_framebuffer::Color;
//! use static_cell::ConstStaticCell;
//!
//! const COLS: usize = 64;
//! const NROWS: usize = 32;
//! const PLANES: usize = 8;
//! type Fb = DmaFrameBuffer<NROWS, COLS, PLANES>;
//!
//! static FB: ConstStaticCell<Fb> = ConstStaticCell::new(Fb::new());
//! let fb = FB.take();
//!
//! fb.set_pixel(Point::new(0, 0), Color::RED);
//! ```
//!
//! ### Runtime initialization in `.bss` with `init_in_place` (no flash image)
//!
//! When flash image size matters (large panels or several framebuffers), use
//! `StaticCell::uninit()` together with the in-place constructor. It writes
//! directly into the uninitialized `.bss` storage and never creates a
//! framebuffer-sized temporary on the stack:
//!
//! ```rust,no_run
//! use embedded_graphics::pixelcolor::RgbColor;
//! use embedded_graphics::prelude::Point;
//! use hub75_framebuffer::bitplane::plain::frame::DmaFrameBuffer;
//! use hub75_framebuffer::Color;
//! use static_cell::StaticCell;
//!
//! const COLS: usize = 64;
//! const NROWS: usize = 32;
//! const PLANES: usize = 8;
//! type Fb = DmaFrameBuffer<NROWS, COLS, PLANES>;
//!
//! static FB: StaticCell<Fb> = StaticCell::new();
//! let fb = Fb::init_in_place(FB.uninit());
//!
//! fb.set_pixel(Point::new(0, 0), Color::RED);
//! ```
//!
//! Do **not** use `StaticCell::init(Fb::new())`,
//! `StaticCell::init_with(Fb::new)` or `FB.uninit().write(Fb::new())` for
//! large framebuffers: `Fb::new()` returns `Self` by value at runtime, so the
//! compiler builds the whole buffer on the stack and copies it into the cell.
//! Rust does not guarantee copy elision; an ESP32-C6 measurement for an
//! 8,200-byte framebuffer used about 26.7 KB of stack with those forms.
//!
//! ## Driving the Panel (DMA Integration)
//!
//! This crate is **buffer-only**: it builds the memory image and describes
//! exactly what to stream via the [`FrameBuffer`] trait — writing the
//! peripheral driver (the refresh loop) is up to you. A driver only needs
//! two things from a framebuffer:
//!
//! - [`FrameBuffer::Word`] — the stream element type: `u16` for the `plain`
//!   variants, `u8` for the `latched` ones. The peripheral must output this
//!   many bits in parallel and generates the pixel clock (`CLK`) itself.
//! - [`FrameBuffer::BCM_SEQUENCE`] and [`FrameBuffer::bcm_segment`] — the
//!   ordered `(ptr, len, reps)` segments that make up one complete panel
//!   refresh.
//!
//! The framebuffer must live in DMA-capable memory and outlive the transfer:
//! place it in a `static` (or a DMA RAM section on chips that require one)
//! and apply whatever alignment and cache maintenance your MCU needs.
//!
//! ### DMA with descriptor chains (least CPU)
//!
//! The bitplane stream is non-uniform: each segment must be output `reps`
//! times (the MSB plane up to `2^(PLANES-2)` times). This maps naturally
//! onto DMA descriptor chains (e.g. ESP32 GPDMA linked-list mode) — use
//! [`FrameBuffer::BCM_SEQUENCE`] / [`bcm_rep_count`] to size the descriptor
//! table at compile time and [`FrameBuffer::bcm_segment`] to populate it; a
//! segment whose `len` exceeds the DMA's maximum transfer size is simply
//! split across several descriptors. Link the chain into a loop and the
//! panel refreshes forever with zero CPU involvement. For free-running
//! loops, consider the `tail-closes-latch` feature so `LAT` is not left
//! asserted when the chain wraps.
//!
//! ### Simple DMA (registers only, no descriptors)
//!
//! If your DMA is just *source address + length* registers with a
//! transfer-complete interrupt, walk the segments in the ISR: on each
//! interrupt, program the address/length registers from
//! [`FrameBuffer::bcm_segment`], re-arm the transfer, and re-issue the same
//! segment until its `reps` count is exhausted before advancing. The cadence
//! is modest — the plane-major (`frame`) layouts raise only `PLANES`
//! interrupts per panel refresh (8 at full color depth); the row-major
//! (`row`) layouts raise one per segment of every row
//! ([`FrameBuffer::BCM_SEGMENT_COUNT`] per refresh).
//!
//! If the DMA cannot interrupt at all — truly circular-only hardware — the
//! deprecated threshold framebuffers ([`plain`], [`latched`]) remain an
//! option: their entire refresh is one contiguous buffer
//! ([`FrameBuffer::BCM_SEQUENCE_LEN`] is `1`, `reps == 1`) with all BCM
//! timing baked into the memory image, at an exponential memory cost.
//!
//! ## Runtime brightness (OE window)
//!
//! Every framebuffer word carries an `OE` bit, and the templates set it from a
//! compile-time blanking window. [`BrightnessControl`] lets you narrow that
//! window at run time instead of scaling colour values: each bit-plane keeps
//! its BCM weight, so colour depth and colour balance survive any brightness.
//! A `PLANES = 4` panel keeps all 16 levels per channel even at 5 % duty cycle.
//!
//! ```rust,no_run
//! use embedded_graphics::prelude::{Point, RgbColor};
//! use hub75_framebuffer::bitplane::plain::row::DmaFrameBuffer;
//! use hub75_framebuffer::{BrightnessControl, Color};
//! use static_cell::StaticCell;
//!
//! const COLS: usize = 64;
//! const NROWS: usize = 16;
//! const PLANES: usize = 4;
//! type Fb = DmaFrameBuffer<NROWS, COLS, PLANES>;
//!
//! static FB: StaticCell<Fb> = StaticCell::new();
//! let fb = Fb::init_in_place(FB.uninit());
//!
//! fb.set_pixel(Point::new(0, 0), Color::WHITE);
//!
//! fb.set_brightness(32);      // normalized: 0 = dark, 255 = full
//! assert_eq!(fb.brightness(), 32);
//!
//! fb.set_oe_window(COLS / 8); // ...or a raw window in pixel clocks
//! assert_eq!(fb.oe_window(), 8);
//! ```
//!
//! * **Two entry points, one rule** — [`BrightnessControl::set_brightness`]
//!   takes `0..=255`, [`BrightnessControl::set_oe_window`] takes pixel clocks up
//!   to [`BrightnessControl::OE_WINDOW_FULL`], and both scale *every* plane by
//!   the same fraction. Colour balance therefore survives even where the plane
//!   spans differ (`plane 0` carries the lead blank, `plane 1` the trail blank),
//!   and the whole range stays usable when `lead-blank-*` / `trail-blank-*`
//!   shrink the lit span below `COLS`.
//! * **What changes** — only the `OE` bit of each pixel entry. Colour data,
//!   row addresses, the latch entry, `lead-blank-*` / `trail-blank-*`, the
//!   `inter-row-blank-*` gap and the `tail-closes-latch` word are untouched, so
//!   ghosting behaviour is identical and drawing/erasing afterwards leaves the
//!   window in place.
//! * **What does not change** — [`FrameBuffer::BCM_SEQUENCE`], the segment
//!   lengths and the refresh cadence. Drivers need no changes; only the buffer
//!   contents differ.
//! * **Resolution** — one pixel clock per step, i.e. `1 / OE_WINDOW_FULL` of
//!   full scale (≈ 1.6 % on a 64-column panel with no blanking, coarser when the
//!   blanking delays shrink the span). `0` is dark, `1` is the dimmest setting,
//!   [`BrightnessControl::OE_WINDOW_FULL`] (or more) is full brightness.
//! * **Linear in duty cycle, not perception** — for smooth fades pre-apply a
//!   gamma curve (to the level, or via [`BrightnessControl::set_oe_window`]).
//! * **Whole panel** — a HUB75 panel has one `OE` line for both halves, so
//!   brightness is global.
//! * **Concurrency** — like [`FrameBufferOperations::set_pixel`], the setters
//!   borrow the buffer mutably, so they must not run while it is being
//!   streamed. With two framebuffers, apply the level to the hidden one before
//!   swapping and to the other afterwards; the calls are absolute and
//!   idempotent, so the second is free.
//!

//!
//! ## Multiple Panels / Scan-Pattern Remapping
//! Use [`tiling::RemappedFrameBuffer`] to drive several HUB75 panels as one
//! large virtual display, or to remap pixels for non-standard scan patterns
//! (e.g. 1/16-scan on 64×64 panels). It works with all four framebuffer types
//! and only requires two generic parameters (`F` and `M`).
//!
//! Combine it with a [`tiling::PixelRemapper`] implementation such as
//! [`tiling::ChainTopRightDown`] (tiling) or [`tiling::QuarterScan`] (1/16-scan).
//! The wrapper exposes a single `embedded-graphics` canvas, so for example a
//! 3 × 3 stack of 64 × 32 panels simply looks like a 192 × 96 screen while
//! all coordinate translation happens transparently.
//!
//! The older [`tiling::TiledFrameBuffer`] is still available but deprecated.
//!
//! ## Available Feature Flags
//!
//! ### `skip-black-pixels` Feature (disabled by default)
//! When enabled, calls to `set_pixel()` with `Color::BLACK` return early without
//! writing to the framebuffer. This provides a significant performance boost for
//! UI applications that frequently draw black pixels (backgrounds, clearing, etc.)
//! by assuming the framebuffer was already cleared.
//!
//! **Important**: This optimization assumes that black pixels represent "no change"
//! rather than "explicitly set to black". By default, black pixels are written
//! normally to ensure correct overwrite behavior. To enable the optimization:
//!
//! ```toml
//! [dependencies]
//! hub75-framebuffer = { version = "0.14.1", features = ["skip-black-pixels"] }
//! ```
//!
//! ### `esp32-ordering` Feature (required for original ESP32 only)
//! **Required** when targeting the original ESP32 chip (not ESP32-S3 or other variants).
//! This feature adjusts byte ordering to accommodate the quirky requirements of the
//! ESP32's I²S peripheral in 8-bit and 16-bit modes. The original ESP32 has different
//! byte ordering requirements compared to other ESP32 variants (S2, S3, C3, etc.),
//! which do **not** need this feature.
//!
//! ```toml
//! [dependencies]
//! hub75-framebuffer = { version = "0.14.1", features = ["esp32-ordering"] }
//! ```
//!
//! ### `interstate75` Feature (Pimoroni Interstate 75 / 75 W only)
//! Selects the 16-bit pin layout of the Pimoroni Interstate 75 and
//! Interstate 75 W (`RP2040` / `RP2350`). The DMA word is pre-aligned to the
//! board's contiguous GPIO mapping (`GPIO0..GPIO13`) so a PIO `out pins, 16`
//! stream can clock out the panel with no run-time bit shuffling:
//!
//! ```text
//! bit  13  12    11     10..6      5..3        2..0
//!      OE  LAT  (spare)  E D C B A  B1 G1 R1   B0 G0 R0
//! ```
//!
//! Bit 11 is unused by this crate and always left at 0.
//!
//! Applies to the 16-bit [`plain`] and [`bitplane::plain`] framebuffers only;
//! the 8-bit `latched` framebuffers are unaffected. Mutually exclusive with
//! `esp32-ordering`.
//!
//! ```toml
//! [dependencies]
//! hub75-framebuffer = { version = "0.14.1", features = ["interstate75"] }
//! ```
//!
//! ### `tail-closes-latch` Feature (plain framebuffers only)
//! Appends a single extra "tail" word at the end of the DMA buffer that drives the
//! LATCH signal LOW (de-asserted) on the final clock edge. Without this feature the
//! last word in each row asserts LATCH HIGH to latch shifted data into the LED
//! drivers, and the GPIO pins remain in that state after the DMA transfer completes.
//! Some hardware configurations (e.g. free-running DMA loops or peripherals that
//! continue clocking after the descriptor chain ends) can re-latch stale data or
//! glitch if LATCH is left asserted.
//!
//! Enabling `tail-closes-latch` adds one 16-bit `Entry` (for `plain`) or one entry
//! per bit-plane (for `bitplane::plain`) that parks the bus with LATCH=0 and
//! OE=BLANK, cleanly terminating the transfer. The cost is a single extra word per
//! DMA chunk, which is negligible compared to the frame data.
//!
//! ```toml
//! [dependencies]
//! hub75-framebuffer = { version = "0.14.1", features = ["tail-closes-latch"] }
//! ```
//!
//! ### `reverse-row-order` Feature (disabled by default)
//! Stores the rows of every framebuffer layout in reverse scan order so that
//! the DMA stream renders the last panel row first and row 0 last. The rows
//! are physically reversed in the buffer (row addresses are written
//! back-to-front while keeping the deferred address-change timing intact) and
//! the pixel-setting paths map logical rows to the reversed slots, so logical
//! coordinates are unchanged — only the scan order changes.
//!
//! ```toml
//! [dependencies]
//! hub75-framebuffer = { version = "0.14.1", features = ["reverse-row-order"] }
//! ```
//!
//! ### Blanking delay features (`lead-blank-*` / `trail-blank-*`)
//!
//! Control the number of pixel-clock cycles of blanking (`OE` HIGH) inserted
//! around row-address changes. The lead blank controls how many cycles the
//! output is blanked *before* the row address is changed, and the trail blank
//! controls blanking *after* the row address is changed. Together they give
//! the address lines time to settle and prevent ghosting or "bleeding"
//! artifacts caused by the panel briefly displaying data on the wrong row
//! during the transition.
//!
//! | Feature          | Blanking cycles | Position              |
//! |------------------|-----------------|-----------------------|
//! | *(none)*         | 1 (default)     | before & after change |
//! | `lead-blank-1`   | 1               | before address change |
//! | `lead-blank-2`   | 2               | before address change |
//! | `lead-blank-4`   | 4               | before address change |
//! | `lead-blank-8`   | 8               | before address change |
//! | `lead-blank-16`  | 16              | before address change |
//! | `trail-blank-1`  | 1               | after address change  |
//! | `trail-blank-2`  | 2               | after address change  |
//! | `trail-blank-4`  | 4               | after address change  |
//! | `trail-blank-8`  | 8               | after address change  |
//! | `trail-blank-16` | 16              | after address change  |
//!
//! Higher values reduce ghosting at the cost of slightly less brightness (the
//! LEDs are on for less time per scan line). Start with the default and increase
//! only if you observe row-transition artifacts on your particular panel
//! hardware.
//!
//! ```toml
//! [dependencies]
//! hub75-framebuffer = { version = "0.14.1", features = ["lead-blank-4", "trail-blank-2"] }
//! ```
//!
//! **Note:** At most one `lead-blank-*` and one `trail-blank-*` feature may be
//! enabled at a time. If multiple are enabled for the same edge, compile-time cfg
//! conflicts will result.
//!
//! ### Inter-row blanking features (`inter-row-blank-*`)
//!
//! Insert additional dead clock cycles at the row transition, between the
//! latch and the address-line change. In plain framebuffers the gap entries
//! hold the previous row address with `OE` HIGH (blank), deferring the
//! address change to the first pixel after the gap and giving slow panels
//! more time to finish blanking before the address lines move. In latched
//! framebuffers the latch and address change are inseparable in hardware,
//! so the gap simply adds extra blanked cycles after the address change.
//! Row-major bitplane framebuffers stream the gap between plane 0 (shifted
//! out before the address change) and plane 1 (shifted out at/after it);
//! all other framebuffers place it at the end of each row, between that
//! row's latch and the next row's first pixel. The gap entries are
//! invisible to all drawing primitives — they only appear in the DMA
//! stream.
//!
//! | Feature              | Gap cycles | RAM cost per row       |
//! |----------------------|------------|------------------------|
//! | *(none)*             | 0          | 0 bytes                |
//! | `inter-row-blank-4`  | 4          | 8 bytes (16-bit) / 4 bytes (8-bit) |
//! | `inter-row-blank-8`  | 8          | 16 bytes / 8 bytes     |
//! | `inter-row-blank-16` | 16         | 32 bytes / 16 bytes    |
//! | `inter-row-blank-32` | 32         | 64 bytes / 32 bytes    |
//!
//! ```toml
//! [dependencies]
//! hub75-framebuffer = { version = "0.14.1", features = ["inter-row-blank-8"] }
//! ```
//!
//! **Note:** At most one `inter-row-blank-*` feature may be enabled at a time.
//! The `inter-row-blank` feature (no number) is an internal umbrella that is
//! enabled automatically by any `inter-row-blank-*` feature — do not enable it
//! directly.
//! These are independent of the `lead-blank-*` / `trail-blank-*` features and
//! can be combined with them.
//!
//! ### `defmt` Feature
//! Implements `defmt::Format` for framebuffer types so they can be emitted with
//! the `defmt` logging framework. No functional changes; purely adds a trait impl.
//!
//! ### `doc-images` Feature
//! Embeds documentation images when building docs on docs.rs. Not needed for
//! normal usage.
#![no_std]
#![warn(missing_docs)]
#![warn(clippy::all)]
#![warn(clippy::pedantic)]
#![allow(clippy::cast_possible_truncation)]
#![allow(clippy::cast_sign_loss)]

use embedded_graphics::draw_target::DrawTarget;
use embedded_graphics::pixelcolor::Rgb888;
use embedded_graphics::prelude::Point;

/// Compile-time HUB75-signal → DMA-word bit mapping.
///
/// Exposes [`pinmap::PINMAP`] and [`pinmap::LATCHED_PINMAP`] so a driver crate
/// can validate at compile time that its own board wiring matches the bit
/// assignments this crate assumes.
pub mod pinmap;

pub mod bitplane;
pub mod latched;
pub mod plain;
pub mod tiling;

/// Color type used in the framebuffer
pub type Color = Rgb888;

/// Construct a framebuffer directly in its final storage.
///
/// Implemented by every framebuffer and by the tiling wrappers. Calling
/// [`Self::init_in_place`] initializes `dst` in place and returns a mutable
/// reference to it, so large buffers can be constructed directly in a
/// `StaticCell`'s `.bss` storage without a framebuffer-sized stack temporary.
///
/// See the crate-level **Memory placement** section for the recommended
/// patterns and their trade-offs.
pub trait InitInPlace: Sized {
    /// Initializes `dst` and returns a mutable reference to the initialized
    /// value.
    ///
    /// This function is safe to call: it writes every field of `Self` before
    /// returning the reference. `dst` should point to uninitialized storage,
    /// such as the reference returned by `static_cell::StaticCell::uninit()` or
    /// a local [`core::mem::MaybeUninit`]. Passing storage that already holds
    /// an initialized value overwrites it without dropping it.
    fn init_in_place(dst: &mut core::mem::MaybeUninit<Self>) -> &mut Self;
}

/// Initializes `count` contiguous values in place.
///
/// # Safety
///
/// `dst` must point to `count` consecutive, properly aligned, uninitialized
/// `T` slots, and `init` must fully initialize each slot.
#[inline]
pub(crate) unsafe fn init_array_in_place<T>(
    dst: *mut T,
    count: usize,
    mut init: impl FnMut(&mut core::mem::MaybeUninit<T>),
) {
    let mut i = 0;
    while i < count {
        let slot = dst.add(i).cast::<core::mem::MaybeUninit<T>>();
        // SAFETY: the caller guarantees each slot is valid for writing.
        init(unsafe { &mut *slot });
        i += 1;
    }
}

/// Word size configuration for the framebuffer
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WordSize {
    /// 8-bit word size
    Eight,
    /// 16-bit word size
    Sixteen,
}

/// Computes the NROWS value from ROWS for `DmaFrameBuffer`
///
/// # Arguments
///
/// * `rows` - Total number of rows in the display
///
/// # Returns
///
/// Number of rows needed internally for `DmaFrameBuffer`
#[must_use]
pub const fn compute_rows(rows: usize) -> usize {
    rows / 2
}

/// Computes the number of frames needed for a given bit depth
///
/// This is used to determine how many frames are needed to achieve
/// the desired color depth through Binary Code Modulation (BCM).
///
/// # Arguments
///
/// * `bits` - Number of bits per color channel
///
/// # Returns
///
/// Number of frames required for the given bit depth
#[must_use]
pub const fn compute_frame_count(bits: u8) -> usize {
    (1usize << bits) - 1
}

/// Maps a logical row-pair index to its physical memory slot.
///
/// With the `reverse-row-order` feature the rows are stored back-to-front so
/// that the DMA stream renders the last panel row first and row 0 last; the
/// pixel-setting paths use this to compensate, keeping logical coordinates
/// unchanged. Without the feature this is the identity mapping.
#[inline]
pub(crate) const fn map_row_index<const NROWS: usize>(row_idx: usize) -> usize {
    #[cfg(feature = "reverse-row-order")]
    {
        NROWS - 1 - row_idx
    }
    #[cfg(not(feature = "reverse-row-order"))]
    {
        row_idx
    }
}

/// Returns the `(prev_addr, addr)` row addresses for the row stored in
/// physical memory slot `slot` (slots are streamed in order `0..NROWS`).
///
/// `addr` is the panel row address rendered from that slot and `prev_addr` is
/// the address of the row rendered immediately before it (the row displayed
/// while this slot's data is shifted in). With the `reverse-row-order`
/// feature the scan order is reversed: slot 0 renders row `NROWS - 1` first
/// and the last slot renders row 0 last, so each slot's `prev_addr` is the
/// *next* higher address (wrapping to 0 for slot 0, which follows the
/// previous frame's final slot rendering row 0).
#[inline]
pub(crate) const fn slot_addresses<const NROWS: usize>(slot: usize) -> (u8, u8) {
    #[cfg(feature = "reverse-row-order")]
    {
        let addr = (NROWS - 1 - slot) as u8;
        let prev_addr = if slot == 0 { 0 } else { (NROWS - slot) as u8 };
        (prev_addr, addr)
    }
    #[cfg(not(feature = "reverse-row-order"))]
    {
        let addr = slot as u8;
        let prev_addr = if slot == 0 {
            NROWS as u8 - 1
        } else {
            slot as u8 - 1
        };
        (prev_addr, addr)
    }
}

/// Half-open column range `[lo, hi)` in which a scan row may drive `OE` active.
///
/// This is the single source of truth for the blanking geometry shared by the
/// bitplane and threshold templates: `trail_blank` reserves the first
/// [`TRAIL_BLANK_DELAY`] columns, `lead_blank` reserves the last
/// [`LEAD_BLANK_DELAY`] columns, and `reserve_latch` reserves one further
/// trailing column for the latch entry. Layouts whose latch travels inside the
/// pixel stream always keep that entry blanked; the latched row-major layout
/// keeps its latch in the separate address bytes instead and therefore does
/// not reserve a column.
#[inline]
pub(crate) const fn oe_span(
    cols: usize,
    trail_blank: bool,
    lead_blank: bool,
    reserve_latch: bool,
) -> (usize, usize) {
    let lo = if trail_blank { TRAIL_BLANK_DELAY } else { 0 };
    // `reserve_latch` covers layouts whose latch word rides in the pixel
    // stream (always blanked); the latched row-major layout has no such entry.
    let tail = (reserve_latch as usize) + if lead_blank { LEAD_BLANK_DELAY } else { 0 };
    let hi = cols.saturating_sub(tail);
    if lo >= hi {
        (0, 0)
    } else {
        (lo, hi)
    }
}

/// Narrows the OE-active span `[lo, hi)` to `on_clocks` columns, centred.
///
/// Returns the half-open range `[start, end)` that stays lit. An `on_clocks`
/// value at or above the span width yields the span itself, so a full-width
/// window reproduces the compile-time template exactly.
#[inline]
pub(crate) const fn oe_window_range(lo: usize, hi: usize, on_clocks: usize) -> (usize, usize) {
    let span = hi - lo;
    let width = if on_clocks > span { span } else { on_clocks };
    let start = lo + (span - width) / 2;
    (start, start + width)
}

/// Static `(len, reps)` pair describing one BCM segment without a pointer.
///
/// [`FrameBuffer::BCM_SEQUENCE`] is a compile-time array of these, one per
/// segment in the repeating period. Drivers use it to size DMA descriptor
/// tables and compute timing without a framebuffer instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BcmLenReps {
    /// Byte length of the segment.
    pub len: usize,
    /// BCM repetition count: how many times the driver streams this segment
    /// before advancing to the next one.
    pub reps: usize,
}

impl BcmLenReps {
    /// A zero-valued entry used for padding unused slots in
    /// [`FrameBuffer::BCM_SEQUENCE`].
    pub const ZERO: Self = Self { len: 0, reps: 0 };
}

/// Capacity of the [`FrameBuffer::BCM_SEQUENCE`] array.
///
/// Sized for the worst case sequence: 8 bit-planes plus an inter-row gap
/// plus an end-of-row trailer.
pub const BCM_SEQUENCE_CAPACITY: usize = 10;

// ---------------------------------------------------------------------------
// Feature-gated blanking-delay constants (shared across all framebuffer types)
// ---------------------------------------------------------------------------

// Compile‑time assertion: at most one lead-blank-* feature enabled.
const _: () = assert!(
    (cfg!(feature = "lead-blank-1") as usize)
        + (cfg!(feature = "lead-blank-2") as usize)
        + (cfg!(feature = "lead-blank-4") as usize)
        + (cfg!(feature = "lead-blank-8") as usize)
        + (cfg!(feature = "lead-blank-16") as usize)
        + (cfg!(feature = "lead-blank-32") as usize)
        <= 1,
    "lead-blank-* features are mutually exclusive"
);

#[cfg(feature = "lead-blank-1")]
pub(crate) const LEAD_BLANK_DELAY: usize = 1;
#[cfg(feature = "lead-blank-2")]
pub(crate) const LEAD_BLANK_DELAY: usize = 2;
#[cfg(feature = "lead-blank-4")]
pub(crate) const LEAD_BLANK_DELAY: usize = 4;
#[cfg(feature = "lead-blank-8")]
pub(crate) const LEAD_BLANK_DELAY: usize = 8;
#[cfg(feature = "lead-blank-16")]
pub(crate) const LEAD_BLANK_DELAY: usize = 16;
#[cfg(feature = "lead-blank-32")]
pub(crate) const LEAD_BLANK_DELAY: usize = 32;

#[cfg(not(any(
    feature = "lead-blank-1",
    feature = "lead-blank-2",
    feature = "lead-blank-4",
    feature = "lead-blank-8",
    feature = "lead-blank-16",
    feature = "lead-blank-32"
)))]
pub(crate) const LEAD_BLANK_DELAY: usize = 0;

// Compile‑time assertion: at most one trail-blank-* feature enabled.
const _: () = assert!(
    (cfg!(feature = "trail-blank-1") as usize)
        + (cfg!(feature = "trail-blank-2") as usize)
        + (cfg!(feature = "trail-blank-4") as usize)
        + (cfg!(feature = "trail-blank-8") as usize)
        + (cfg!(feature = "trail-blank-16") as usize)
        + (cfg!(feature = "trail-blank-32") as usize)
        <= 1,
    "trail-blank-* features are mutually exclusive"
);

#[cfg(feature = "trail-blank-1")]
pub(crate) const TRAIL_BLANK_DELAY: usize = 1;
#[cfg(feature = "trail-blank-2")]
pub(crate) const TRAIL_BLANK_DELAY: usize = 2;
#[cfg(feature = "trail-blank-4")]
pub(crate) const TRAIL_BLANK_DELAY: usize = 4;
#[cfg(feature = "trail-blank-8")]
pub(crate) const TRAIL_BLANK_DELAY: usize = 8;
#[cfg(feature = "trail-blank-16")]
pub(crate) const TRAIL_BLANK_DELAY: usize = 16;
#[cfg(feature = "trail-blank-32")]
pub(crate) const TRAIL_BLANK_DELAY: usize = 32;

#[cfg(not(any(
    feature = "trail-blank-1",
    feature = "trail-blank-2",
    feature = "trail-blank-4",
    feature = "trail-blank-8",
    feature = "trail-blank-16",
    feature = "trail-blank-32"
)))]
pub(crate) const TRAIL_BLANK_DELAY: usize = 0;

// Compile‑time assertion: at most one inter-row-blank-* feature enabled.
const _: () = assert!(
    (cfg!(feature = "inter-row-blank-4") as usize)
        + (cfg!(feature = "inter-row-blank-8") as usize)
        + (cfg!(feature = "inter-row-blank-16") as usize)
        + (cfg!(feature = "inter-row-blank-32") as usize)
        <= 1,
    "inter-row-blank-* features are mutually exclusive"
);

// The `inter-row-blank` feature is an internal umbrella enabled by any
// `inter-row-blank-*` feature; it must not be enabled on its own.
#[cfg(all(
    feature = "inter-row-blank",
    not(any(
        feature = "inter-row-blank-4",
        feature = "inter-row-blank-8",
        feature = "inter-row-blank-16",
        feature = "inter-row-blank-32"
    ))
))]
compile_error!("enable an inter-row-blank-* feature (4/8/16/32), not `inter-row-blank` directly");

// `interstate75` selects an RP2xxx/PIO pin layout; `esp32-ordering` compensates
// for the original ESP32's I²S byte order. The two target different boards and
// cannot both be correct.
#[cfg(all(feature = "interstate75", feature = "esp32-ordering"))]
compile_error!(
    "`interstate75` and `esp32-ordering` are mutually exclusive: they select \
     different board pin/byte layouts"
);

#[cfg(feature = "inter-row-blank-4")]
pub(crate) const INTER_ROW_BLANK: usize = 4;
#[cfg(feature = "inter-row-blank-8")]
pub(crate) const INTER_ROW_BLANK: usize = 8;
#[cfg(feature = "inter-row-blank-16")]
pub(crate) const INTER_ROW_BLANK: usize = 16;
#[cfg(feature = "inter-row-blank-32")]
pub(crate) const INTER_ROW_BLANK: usize = 32;

#[cfg(not(any(
    feature = "inter-row-blank-4",
    feature = "inter-row-blank-8",
    feature = "inter-row-blank-16",
    feature = "inter-row-blank-32"
)))]
pub(crate) const INTER_ROW_BLANK: usize = 0;

/// A single segment of the BCM scan sequence.
///
/// The driver walks an ordered sequence of segments, sending each one `reps`
/// times, to produce correct BCM brightness weighting without needing to know
/// the framebuffer's internal memory layout. See the [`FrameBuffer`]
/// documentation for the segment/sequence terminology.
///
/// # Pointer validity
///
/// The [`ptr`](Self::ptr) field is a raw pointer borrowed from the
/// framebuffer it was obtained from. It carries no lifetime, so the borrow
/// checker cannot enforce the following requirements — the driver **must**:
///
/// - keep the source framebuffer borrowed (and **unmutated**) for the entire
///   duration `ptr` is used by the DMA/PIO/parallel peripheral;
/// - ensure the framebuffer is **not moved** while the transfer is live
///   (allocate it in `static` memory, or an embassy `StaticCell`/`Mutex`);
/// - treat `ptr` as aligned for the framebuffer's [`FrameBuffer::Word`], and
///   read at most `len` bytes from it.
#[derive(Debug, Clone, Copy)]
pub struct BcmSegment {
    /// Pointer to the segment data. See the [pointer validity
    /// contract](Self#pointer-validity) before handing this to a DMA
    /// peripheral.
    pub ptr: *const u8,
    /// Byte length of this segment.
    pub len: usize,
    /// BCM repetition count: how many times the driver streams this segment
    /// before advancing to the next one.
    pub reps: usize,
}

/// Framebuffer that exposes its BCM scan sequence as an ordered series of
/// segments.
///
/// # Terminology
///
/// - **Segment** — the atomic unit, a [`BcmSegment`]: `len` bytes at
///   `ptr`, streamed `reps` times before the driver advances to the next
///   segment.
/// - **Sequence** — the repeating period of the scan:
///   [`BCM_SEQUENCE_LEN`](Self::BCM_SEQUENCE_LEN) consecutive segments
///   whose `len` and `reps` are given by
///   [`BCM_SEQUENCE`](Self::BCM_SEQUENCE). One complete panel refresh
///   consists of this sequence repeated
///   [`BCM_SEQUENCE_COUNT`](Self::BCM_SEQUENCE_COUNT) times.
/// - **Group** — an optional driver hint:
///   [`BCM_SEGMENTS_PER_GROUP`](Self::BCM_SEGMENTS_PER_GROUP) consecutive
///   segments that a driver *may* chain into a single DMA transfer.
///   Groups never straddle a sequence boundary.
///
/// ```text
/// one refresh  = BCM_SEGMENT_COUNT segments
///              = BCM_SEQUENCE_COUNT repetitions of one sequence
/// one sequence = BCM_SEQUENCE_LEN segments (BCM_SEQUENCE)
/// one segment  = len bytes, streamed reps times
/// ```
///
/// | Layout | One sequence is… | `BCM_SEQUENCE_LEN` | `BCM_SEQUENCE_COUNT` |
/// |--------|------------------|--------------------|----------------------|
/// | Frame-major bitplane | the whole frame | `PLANES` | `1` |
/// | Row-major bitplane | one row's BCM cycle | `PLANES + has_gap + has_tail` | `NROWS` |
/// | Threshold (`plain` / `latched`) | the whole frame | `1` | `1` |
///
/// Row-major framebuffers repeat the same `(len, reps)` pattern `NROWS`
/// times, so `BCM_SEQUENCE` holds one row's worth of entries instead of
/// the whole frame's.
///
/// # Segment Ordering
///
/// **Frame-major** (bitplane) framebuffers describe the whole frame in a
/// single sequence of `PLANES` segments (`BCM_SEQUENCE_LEN == PLANES`,
/// `BCM_SEQUENCE_COUNT == 1`). Planes are **LSB-first** and stored
/// contiguously, so each segment streams a whole *suffix* of planes: the
/// segment for plane `k` starts at plane `k`, covers the remaining planes,
/// and is repeated just enough times to bring plane `k`'s total coverage
/// to `2^k`:
///
/// ```text
/// segment 0: (plane0_ptr, PLANES*plane_bytes, 1)      // LSB; all planes
/// segment 1: (plane1_ptr, (PLANES-1)*plane_bytes, 1)
/// segment 2: (plane2_ptr, (PLANES-2)*plane_bytes, 2)
/// …
/// segment N: (planeN_ptr, plane_bytes, 2^(PLANES-2))  // MSB
/// ```
///
/// **Row-major** framebuffers repeat one sequence per row
/// (`BCM_SEQUENCE_COUNT == NROWS`). Planes are **LSB-first** within each
/// row and stored contiguously. The inter-row gap segment sits between
/// plane 0 and plane 1 — the point where the row address changes; with a
/// gap enabled, plane 0 stands alone and plane 1's segment gets 2 reps:
///
/// ```text
/// sequence 0 (row 0):
///   (row0_plane0_ptr, PLANES*pixel_bytes, 1)
///   (row0_gap_ptr, gap_bytes, 1)                    // if enabled
///   (row0_plane1_ptr, (PLANES-1)*pixel_bytes, 1|2)  // 2 reps if gap
///   …
///   (row0_planeN_ptr, pixel_bytes, 2^(PLANES-2))
///   (row0_trailer_ptr, trailer_bytes, 1)            // if enabled
/// sequence 1 (row 1):
///   …
/// ```
///
/// **Threshold-based** framebuffers produce a single segment with
/// `reps = 1` covering the entire buffer.
pub trait FrameBuffer {
    /// The DMA word type used by this framebuffer (`u8` for latched, `u16`
    /// for direct-drive). Driver implementations can use this to enforce that pin
    /// configurations match the framebuffer at compile time.
    type Word;

    /// Static `(len, reps)` of the segments in one **sequence**, in scan
    /// order.
    ///
    /// This is instance-free data: `len` is the byte length of a segment
    /// and `reps` is how many times it is streamed before advancing to the
    /// next one. Drivers can use it at compile time to size transfer
    /// resources (for example DMA descriptor tables) without needing a
    /// framebuffer instance.
    ///
    /// Only the first [`BCM_SEQUENCE_LEN`](Self::BCM_SEQUENCE_LEN) entries
    /// are meaningful; the remaining entries are
    /// [`BcmLenReps::ZERO`] padding (stable Rust does not allow the array
    /// length to be computed from the implementor's const generics).
    const BCM_SEQUENCE: [BcmLenReps; BCM_SEQUENCE_CAPACITY];

    /// Number of BCM segments in one **sequence**, i.e. the number of
    /// meaningful entries in [`BCM_SEQUENCE`](Self::BCM_SEQUENCE).
    const BCM_SEQUENCE_LEN: usize;

    /// Number of times the sequence repeats in one complete panel refresh:
    /// `NROWS` for **row-major** framebuffers (one sequence per row), `1`
    /// for **frame-major** and threshold framebuffers (the sequence covers
    /// the whole frame).
    const BCM_SEQUENCE_COUNT: usize;

    /// Total number of BCM segments streamed for one complete panel
    /// refresh (all rows, all planes).
    ///
    /// The default implementation is
    /// `BCM_SEQUENCE_LEN * BCM_SEQUENCE_COUNT`.
    const BCM_SEGMENT_COUNT: usize = Self::BCM_SEQUENCE_LEN * Self::BCM_SEQUENCE_COUNT;

    /// Number of consecutive segments that a driver may chain into a
    /// single DMA transfer. Must divide
    /// [`BCM_SEQUENCE_LEN`](Self::BCM_SEQUENCE_LEN): groups never straddle
    /// a sequence boundary.
    ///
    /// - **Frame-major** framebuffers use `1` (each plane is its own group).
    /// - **Row-major** framebuffers use `PLANES + has_gap + has_tail` (all
    ///   segments for one row form a single transfer).
    const BCM_SEGMENTS_PER_GROUP: usize = 1;

    /// Total number of BCM segments streamed for one complete panel
    /// refresh.
    ///
    /// The default implementation returns [`Self::BCM_SEGMENT_COUNT`].
    fn bcm_segment_count(&self) -> usize {
        Self::BCM_SEGMENT_COUNT
    }

    /// Returns the byte pointer for the `index`-th BCM segment.
    ///
    /// The `len` and `reps` for this segment come from
    /// [`BCM_SEQUENCE`](Self::BCM_SEQUENCE)`[index %`
    /// [`BCM_SEQUENCE_LEN`](Self::BCM_SEQUENCE_LEN)`]`.
    ///
    /// # Pointer validity
    ///
    /// The returned pointer borrows from `self` but escapes as a raw pointer,
    /// so the compiler cannot enforce how long it stays valid. The caller
    /// **must** ensure that:
    ///
    /// - `self` stays borrowed and is **not mutated** for the whole time the
    ///   pointer is used by the peripheral (hold the borrow — e.g. an embassy
    ///   `Mutex<StaticCell<_>>` guarding a `&mut` — across the transfer);
    /// - the framebuffer is **not moved** while the transfer is live, so it
    ///   must live in `static`/`StaticCell` memory, never on a task stack;
    /// - the pointer is aligned to `align_of::<Self::Word>()` before casting
    ///   to `*const Self::Word` (a framebuffer in `static` memory satisfies
    ///   this), and at most `len` bytes are read from it.
    ///
    /// [`bcm_segment`](Self::bcm_segment) wraps this together with the static
    /// `(len, reps)` and is the preferred entry point.
    ///
    /// # Panics
    /// Panics if `index >= BCM_SEGMENT_COUNT`.
    fn bcm_segment_ptr(&self, index: usize) -> *const u8;

    /// Returns the `index`-th BCM segment.
    ///
    /// The provided implementation combines
    /// [`bcm_segment_ptr`](Self::bcm_segment_ptr) with the static
    /// `(len, reps)` from [`BCM_SEQUENCE`](Self::BCM_SEQUENCE). The returned
    /// [`BcmSegment`] inherits the [pointer validity
    /// contract](Self::bcm_segment_ptr) of `bcm_segment_ptr`.
    ///
    /// # Panics
    /// Panics if `index >= BCM_SEGMENT_COUNT`.
    fn bcm_segment(&self, index: usize) -> BcmSegment {
        assert!(
            index < Self::BCM_SEGMENT_COUNT,
            "segment index {index} out of range for {} segments",
            Self::BCM_SEGMENT_COUNT
        );
        let BcmLenReps { len, reps } = Self::BCM_SEQUENCE[index % Self::BCM_SEQUENCE_LEN];
        BcmSegment {
            ptr: self.bcm_segment_ptr(index),
            len,
            reps,
        }
    }

    /// Number of consecutive segments that form one transfer group.
    ///
    /// The default implementation returns
    /// [`Self::BCM_SEGMENTS_PER_GROUP`].
    fn bcm_segments_per_group(&self) -> usize {
        Self::BCM_SEGMENTS_PER_GROUP
    }
}

/// Sum of `reps` across one complete panel refresh.
///
/// Useful for sizing DMA descriptor tables when the hardware uses one
/// descriptor per repetition (e.g. esp32 DMA and stm32 GPDMA linked-list mode).
#[must_use]
pub const fn bcm_rep_count<FB: FrameBuffer>() -> usize {
    let mut total = 0;
    let mut seq = 0;
    while seq < FB::BCM_SEQUENCE_COUNT {
        let mut i = 0;
        while i < FB::BCM_SEQUENCE_LEN {
            total += FB::BCM_SEQUENCE[i].reps;
            i += 1;
        }
        seq += 1;
    }
    total
}

/// Runtime brightness control by narrowing the per-pixel-clock `OE` window.
///
/// Every framebuffer word already carries an `OE` bit, so dimming reclaims
/// on-time *inside* each scan row instead of scaling colour values. All
/// bit-planes keep their BCM weights, so colour depth and colour balance are
/// preserved at any brightness: a panel with `PLANES = 4` keeps all 16 levels
/// per channel even at 5 % duty cycle, where scaling the stored colours would
/// collapse them to one or two.
///
/// The window is always intersected with the compile-time blanking geometry
/// (`lead-blank-*`, `trail-blank-*`, the latch entry, the `inter-row-blank-*`
/// gap and the `tail-closes-latch` word), so ghosting behaviour is unchanged
/// and only the lit portion of each scan row shrinks. Peak current and refresh
/// rate are unchanged, and no extra work is added to the refresh loop — the
/// BCM segment lengths never change, only the `OE` bits inside the buffer.
///
/// # Two controls
///
/// * [`Self::set_brightness`] — **normalized**. `0..=255` maps onto *each
///   plane's own usable on-time*, so every plane is dimmed by the same
///   fraction: colour balance is preserved exactly and the full `0..=255`
///   range stays usable even when `lead-blank-*` / `trail-blank-*` shrink the
///   lit span below `COLS`.
/// * [`Self::set_oe_window`] — **raw**. A literal count of pixel clocks lit in
///   every plane row, clamped to each plane's span. Use it when you want a
///   specific duty cycle (e.g. from your own gamma table); planes with a
///   shorter span saturate first, so this one can shift colour balance near
///   full brightness.
///
/// # Resolution
///
/// The window moves in whole pixel clocks, so a normalized step is `1 / span`
/// of full scale — about 1.6 % on a 64-column panel with no blanking, a little
/// coarser when `lead-blank-*` / `trail-blank-*` shrink the span.
/// [`Self::set_brightness`] rounds to nearest and nudges any non-zero level up
/// to at least one clock, so a level can never silently go dark.
///
/// # Concurrency
///
/// Like [`FrameBufferOperations::set_pixel`], the setters take `&mut self`, so
/// the framebuffer must not be streamed by DMA while they run — see the
/// [pointer validity contract](FrameBuffer::bcm_segment_ptr). With two
/// framebuffers, apply the level to the *hidden* buffer before swapping and to
/// the now-hidden one after; the calls are absolute and idempotent, so the
/// second one is free:
///
/// ```rust,no_run
/// # use hub75_framebuffer::BrightnessControl;
/// # fn swap_dma_source() {}
/// fn set_brightness<F: BrightnessControl>(front: &mut F, back: &mut F, level: u8) {
///     back.set_brightness(level); // not being streamed yet
///     swap_dma_source();          // driver-specific
///     front.set_brightness(level); // now idle; no-op if already equal
/// }
/// ```
///
/// # Perceptual response
///
/// Brightness is linear in duty cycle, not in perceived brightness. Use
/// [`Self::set_brightness`] for day/night steps, and [`Self::set_oe_window`]
/// with your own gamma curve for smooth fades.
pub trait BrightnessControl {
    /// Window at which the panel is at **full brightness**.
    ///
    /// This is the usable on-time of the widest plane, in pixel clocks: the row
    /// width minus the blanking delays and the latch column — 63 on a
    /// 64-column panel with no `lead-blank-*` / `trail-blank-*` feature, 43
    /// with `lead-blank-4,trail-blank-16`. Requesting it (or more) reproduces
    /// the compile-time template bit for bit, so dimming is exactly
    /// `oe_window() / OE_WINDOW_FULL`.
    ///
    /// It is `0` only for degenerate blanking that consumes the whole row.
    const OE_WINDOW_FULL: usize;

    /// `OE` window currently in effect, in pixel clocks.
    ///
    /// Always within `0..=OE_WINDOW_FULL`: `0` is dark, `OE_WINDOW_FULL` is
    /// full brightness. After [`Self::set_brightness`] it is the width applied
    /// to the widest plane.
    fn oe_window(&self) -> usize;

    /// Sets the `OE` window in pixel clocks: `0` = dark, `1` = dimmest setting,
    /// [`Self::OE_WINDOW_FULL`] = full brightness.
    ///
    /// Values above [`Self::OE_WINDOW_FULL`] are clamped to it. The window is
    /// scaled into every plane (`round(on_clocks * span / OE_WINDOW_FULL)`), so
    /// all bit-planes are dimmed by the same fraction and colour balance is
    /// preserved — including the row-major layouts, where plane 0 carries the
    /// lead blank and plane 1 the trail blank, giving the planes different
    /// usable on-times.
    fn set_oe_window(&mut self, on_clocks: usize);

    /// Sets a normalized brightness level: `0` = dark, `255` = full.
    ///
    /// Each plane row lights `level`/255 of *its own* usable on-time, so the
    /// rendered image is scaled uniformly and colour balance is untouched.
    fn set_brightness(&mut self, level: u8);

    /// Returns the normalized brightness level that reproduces the current
    /// window.
    fn brightness(&self) -> u8;
}

/// How the runtime `OE` window is configured.
///
/// Stored alongside the buffer so `format()` can reproduce it while it rebuilds
/// the templates, and so `set_oe_window()` (pixel clocks) and
/// `set_brightness()` (8-bit level) can both report back exactly what was set.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum OeWindow {
    /// Window in pixel clocks, relative to `OE_WINDOW_FULL`.
    Clocks(u32),
    /// Normalized brightness: `level`/255 of each plane's usable on-time.
    Level(u8),
}

/// Window width in pixel clocks for plane span `span`, where `full` is the
/// widest plane's usable on-time ([`BrightnessControl::OE_WINDOW_FULL`]).
///
/// Both variants scale proportionally: `full` lights the whole span, `full / 2`
/// lights half of it, and any non-zero request lights at least one clock. One
/// request therefore dims a short and a long plane span by the same fraction,
/// which is what keeps colour balance intact.
#[inline]
pub(crate) const fn oe_window_width(setting: OeWindow, span: usize, full: usize) -> usize {
    match setting {
        OeWindow::Clocks(on_clocks) => scale_to_span(on_clocks as usize, span, full),
        OeWindow::Level(level) => brightness_to_window(level, span),
    }
}

/// Converts `request` out of `full` clocks into a width within `span`.
///
/// Rounds to nearest and clamps to the span; a non-zero request lights at least
/// one clock, so a dim plane can never silently go dark.
#[inline]
const fn scale_to_span(request: usize, span: usize, full: usize) -> usize {
    if request == 0 || span == 0 || full == 0 {
        return 0;
    }
    let width = (request * span + full / 2) / full;
    if width == 0 {
        1
    } else if width > span {
        span
    } else {
        width
    }
}

/// Maps an 8-bit brightness level onto a window width, in pixel clocks, within
/// `span` usable clocks.
///
/// Rounds to nearest, so `255` maps to `span` (the full-brightness window) and
/// `128` to half of it. Any non-zero level is nudged up to at least one clock,
/// so a level can never silently go dark.
#[must_use]
#[inline]
pub const fn brightness_to_window(level: u8, span: usize) -> usize {
    let window = (level as usize * span + 127) / 255;
    if window == 0 && level != 0 {
        1
    } else {
        window
    }
}

/// Maps a window width, in pixel clocks, back onto an 8-bit brightness level
/// relative to `span` usable clocks.
///
/// Rounds to nearest, so `span` (the full-brightness window) maps to `255`.
#[must_use]
#[inline]
pub const fn window_to_brightness(on_clocks: usize, span: usize) -> u8 {
    if span == 0 {
        0
    } else {
        let window = if on_clocks > span { span } else { on_clocks };
        ((window * 255 + span / 2) / span) as u8
    }
}

/// Trait for mutable framebuffers that support `embedded_graphics` drawing.
pub trait MutableFrameBuffer:
    FrameBuffer + DrawTarget<Color = Color, Error = core::convert::Infallible>
{
}

/// Trait for all operations a user may want to call on a framebuffer.
pub trait FrameBufferOperations: FrameBuffer {
    /// Erase pixel colors while preserving control bits.
    /// This is much faster than `format()` and is the typical way to clear the display.
    fn erase(&mut self);

    /// Set a pixel in the framebuffer.
    fn set_pixel(&mut self, p: Point, color: Color);
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::format;

    use super::*;
    use embedded_graphics::pixelcolor::RgbColor;

    #[test]
    fn test_compute_rows() {
        // Test typical panel sizes
        assert_eq!(compute_rows(32), 16);
        assert_eq!(compute_rows(64), 32);
        assert_eq!(compute_rows(16), 8);
        assert_eq!(compute_rows(128), 64);

        // Test edge cases
        assert_eq!(compute_rows(2), 1);
        assert_eq!(compute_rows(0), 0);

        // Test that it always divides by 2
        for rows in [8, 16, 24, 32, 48, 64, 96, 128, 256] {
            assert_eq!(compute_rows(rows), rows / 2);
        }
    }

    #[test]
    fn test_compute_frame_count() {
        // Test common bit depths
        assert_eq!(compute_frame_count(1), 1); // 2^1 - 1 = 1
        assert_eq!(compute_frame_count(2), 3); // 2^2 - 1 = 3
        assert_eq!(compute_frame_count(3), 7); // 2^3 - 1 = 7
        assert_eq!(compute_frame_count(4), 15); // 2^4 - 1 = 15
        assert_eq!(compute_frame_count(5), 31); // 2^5 - 1 = 31
        assert_eq!(compute_frame_count(6), 63); // 2^6 - 1 = 63
        assert_eq!(compute_frame_count(7), 127); // 2^7 - 1 = 127
        assert_eq!(compute_frame_count(8), 255); // 2^8 - 1 = 255

        // Test the formula: (2^bits) - 1
        for bits in 1..=8 {
            let expected = (1usize << bits) - 1;
            assert_eq!(compute_frame_count(bits), expected);
        }
    }

    #[test]
    #[cfg(not(feature = "reverse-row-order"))]
    fn test_map_row_index_forward() {
        for r in 0..16 {
            assert_eq!(map_row_index::<16>(r), r);
        }
    }

    #[test]
    #[cfg(feature = "reverse-row-order")]
    fn test_map_row_index_reversed() {
        for r in 0..16 {
            assert_eq!(map_row_index::<16>(r), 15 - r);
        }
    }

    #[test]
    #[cfg(not(feature = "reverse-row-order"))]
    fn test_slot_addresses_forward() {
        // Slot j renders panel row j; while it is shifted the panel displays
        // row j-1 (wrapping to the previous frame's last row for slot 0).
        for slot in 0..16usize {
            let (prev_addr, addr) = slot_addresses::<16>(slot);
            assert_eq!(addr, slot as u8);
            assert_eq!(
                prev_addr,
                if slot == 0 { 15 } else { slot as u8 - 1 },
                "prev_addr for slot {slot}"
            );
        }
    }

    #[test]
    #[cfg(feature = "reverse-row-order")]
    fn test_slot_addresses_reversed() {
        // Slot j renders panel row 15-j; while it is shifted the panel
        // displays the previously rendered row 15-(j-1) (row 0 from the
        // previous frame's final slot for slot 0).
        for slot in 0..16usize {
            let (prev_addr, addr) = slot_addresses::<16>(slot);
            assert_eq!(addr, 15 - slot as u8);
            assert_eq!(
                prev_addr,
                if slot == 0 { 0 } else { 16 - slot as u8 },
                "prev_addr for slot {slot}"
            );
        }
    }

    #[test]
    fn test_compute_frame_count_properties() {
        // Test that frame count grows exponentially
        assert!(compute_frame_count(2) > compute_frame_count(1));
        assert!(compute_frame_count(3) > compute_frame_count(2));
        assert!(compute_frame_count(4) > compute_frame_count(3));

        // Test doubling property: each additional bit approximately doubles frame count
        for bits in 1..=7 {
            let current_frames = compute_frame_count(bits);
            let next_frames = compute_frame_count(bits + 1);
            // next_frames should be approximately 2 * current_frames + 1
            assert_eq!(next_frames, 2 * current_frames + 1);
        }
    }

    #[test]
    fn test_word_size_enum() {
        // Test enum values
        let eight = WordSize::Eight;
        let sixteen = WordSize::Sixteen;

        assert_ne!(eight, sixteen);
        assert_eq!(eight, WordSize::Eight);
        assert_eq!(sixteen, WordSize::Sixteen);
    }

    #[test]
    fn test_word_size_debug() {
        let eight = WordSize::Eight;
        let sixteen = WordSize::Sixteen;

        let eight_debug = format!("{:?}", eight);
        let sixteen_debug = format!("{:?}", sixteen);

        assert_eq!(eight_debug, "Eight");
        assert_eq!(sixteen_debug, "Sixteen");
    }

    #[test]
    fn test_word_size_clone_copy() {
        let original = WordSize::Eight;
        let cloned = original.clone();
        let copied = original;

        assert_eq!(original, cloned);
        assert_eq!(original, copied);
        assert_eq!(cloned, copied);
    }

    #[test]
    fn test_color_type_alias() {
        // Test that Color is an alias for Rgb888
        let red_color: Color = Color::RED;
        let red_rgb888: Rgb888 = Rgb888::RED;

        assert_eq!(red_color, red_rgb888);
        assert_eq!(red_color.r(), 255);
        assert_eq!(red_color.g(), 0);
        assert_eq!(red_color.b(), 0);

        // Test various colors
        let colors = [
            (Color::RED, (255, 0, 0)),
            (Color::GREEN, (0, 255, 0)),
            (Color::BLUE, (0, 0, 255)),
            (Color::WHITE, (255, 255, 255)),
            (Color::BLACK, (0, 0, 0)),
            (Color::CYAN, (0, 255, 255)),
            (Color::MAGENTA, (255, 0, 255)),
            (Color::YELLOW, (255, 255, 0)),
        ];

        for (color, (r, g, b)) in colors {
            assert_eq!(color.r(), r);
            assert_eq!(color.g(), g);
            assert_eq!(color.b(), b);
        }
    }

    #[test]
    fn test_color_construction() {
        // Test Color construction from RGB values
        let custom_color = Color::new(128, 64, 192);
        assert_eq!(custom_color.r(), 128);
        assert_eq!(custom_color.g(), 64);
        assert_eq!(custom_color.b(), 192);

        // Test that it behaves like Rgb888
        let rgb888_color = Rgb888::new(128, 64, 192);
        assert_eq!(custom_color, rgb888_color);
    }

    #[test]
    fn test_helper_functions_const() {
        // Test that helper functions can be used in const contexts
        const ROWS: usize = 32;
        const COMPUTED_NROWS: usize = compute_rows(ROWS);
        const BITS: u8 = 4;
        const COMPUTED_FRAME_COUNT: usize = compute_frame_count(BITS);

        assert_eq!(COMPUTED_NROWS, 16);
        assert_eq!(COMPUTED_FRAME_COUNT, 15);
    }

    #[test]
    fn test_realistic_panel_configurations() {
        // Test common HUB75 panel configurations
        struct PanelConfig {
            rows: usize,
            cols: usize,
            bits: u8,
        }

        let configs = [
            PanelConfig {
                rows: 32,
                cols: 64,
                bits: 3,
            }, // 32x64 panel, 3-bit color
            PanelConfig {
                rows: 64,
                cols: 64,
                bits: 4,
            }, // 64x64 panel, 4-bit color
            PanelConfig {
                rows: 32,
                cols: 32,
                bits: 5,
            }, // 32x32 panel, 5-bit color
            PanelConfig {
                rows: 16,
                cols: 32,
                bits: 6,
            }, // 16x32 panel, 6-bit color
        ];

        for config in configs {
            let nrows = compute_rows(config.rows);
            let frame_count = compute_frame_count(config.bits);

            // Basic sanity checks for rows
            assert!(nrows > 0);
            assert!(nrows <= config.rows);
            assert_eq!(nrows * 2, config.rows);

            // Basic sanity checks for columns
            assert!(config.cols > 0);
            assert!(config.cols <= 256); // Reasonable upper limit for HUB75 panels

            // Frame count checks
            assert!(frame_count > 0);
            assert!(frame_count < 256); // Should be reasonable for typical bit depths

            // Frame count should grow with bit depth
            let prev_frame_count = compute_frame_count(config.bits - 1);
            assert!(frame_count > prev_frame_count);
        }
    }

    #[test]
    fn test_memory_calculations() {
        // Test that we can calculate memory requirements using helper functions
        const ROWS: usize = 64;
        const COLS: usize = 64;
        const BITS: u8 = 4;

        const NROWS: usize = compute_rows(ROWS);
        const FRAME_COUNT: usize = compute_frame_count(BITS);

        // These should be compile-time constants
        assert_eq!(NROWS, 32);
        assert_eq!(FRAME_COUNT, 15);

        // Verify the relationship between parameters
        assert_eq!(NROWS * 2, ROWS);
        assert_eq!(FRAME_COUNT, (1 << BITS) - 1);

        // Verify COLS is reasonable for memory calculations
        assert!(COLS > 0);
        assert!(COLS <= 256); // Reasonable limit for HUB75 panels
    }

    #[test]
    fn test_edge_cases() {
        // Test minimum values
        assert_eq!(compute_rows(2), 1);
        assert_eq!(compute_frame_count(1), 1);

        // Test maximum reasonable values
        assert_eq!(compute_rows(512), 256);
        assert_eq!(compute_frame_count(8), 255);

        // Test zero (though not practical)
        assert_eq!(compute_rows(0), 0);
    }

    // Note: We can't easily test the traits directly since they're abstract,
    // but they are thoroughly tested through their implementations in
    // the plain and latched modules.

    #[test]
    fn test_word_size_equality() {
        // Test all combinations of equality
        assert_eq!(WordSize::Eight, WordSize::Eight);
        assert_eq!(WordSize::Sixteen, WordSize::Sixteen);
        assert_ne!(WordSize::Eight, WordSize::Sixteen);
        assert_ne!(WordSize::Sixteen, WordSize::Eight);
    }

    #[test]
    fn test_bit_depth_limits() {
        // Test that our bit depth calculations work for the full range
        for bits in 1..=8 {
            let frame_count = compute_frame_count(bits);

            // Frame count should be positive
            assert!(frame_count > 0);

            // Frame count should be less than 2^bits
            assert!(frame_count < (1 << bits));

            // Frame count should be exactly (2^bits) - 1
            assert_eq!(frame_count, (1 << bits) - 1);
        }
    }

    #[test]
    fn test_documentation_examples() {
        // Test the example values from the documentation
        const ROWS: usize = 32;
        const COLS: usize = 64;
        const NROWS: usize = ROWS / 2;
        const BITS: u8 = 8;
        const FRAME_COUNT: usize = (1 << BITS) - 1;

        // Verify using our helper functions
        assert_eq!(compute_rows(ROWS), NROWS);
        assert_eq!(compute_frame_count(BITS), FRAME_COUNT);

        // Verify the values match documentation
        assert_eq!(ROWS, 32);
        assert_eq!(COLS, 64);
        assert_eq!(NROWS, 16);
        assert_eq!(FRAME_COUNT, 255);

        // Verify this matches typical panel dimensions
        assert!(COLS > 0);
        assert_eq!(NROWS * 2, ROWS);
    }

    // -----------------------------------------------------------------------
    // OE-window brightness helpers
    // -----------------------------------------------------------------------

    /// Many span widths: 255 must never exceed the usable span.
    #[test]
    fn test_brightness_to_window_endpoints() {
        assert_eq!(brightness_to_window(0, 64), 0);
        assert_eq!(brightness_to_window(255, 64), 64);
        assert_eq!(brightness_to_window(0, 32), 0);
        assert_eq!(brightness_to_window(255, 32), 32);
        assert_eq!(brightness_to_window(0, 1), 0);
        assert_eq!(brightness_to_window(255, 1), 1);

        for span in 1..=512 {
            assert_eq!(brightness_to_window(255, span), span, "span {span}");
        }
    }

    /// Normalizing against the *usable* span keeps the whole 0..=255 range.
    #[test]
    fn test_brightness_normalizes_to_usable_span() {
        // 64 columns with `lead-blank-4,trail-blank-16` leaves 43 lit clocks.
        let span = 43;
        assert_eq!(brightness_to_window(255, span), span);
        // Half scale is half the usable on-time, not half of COLS.
        assert_eq!(brightness_to_window(128, span), 22);
        // No premature saturation: 200 is still below full.
        assert_eq!(brightness_to_window(200, span), 34);
        assert!(brightness_to_window(200, span) < span);
        // Mapping onto COLS (the old behaviour) saturated at ~200.
        assert_eq!(brightness_to_window(200, 64).min(span), span);
    }

    /// `Clocks` clamps to the span; `Level` scales proportionally.
    #[test]
    fn test_oe_window_width_clocks_and_levels() {
        // Spans of a 64-column row-major panel with `lead-blank-4,trail-blank-16`.
        let (short, long) = (43usize, 63usize);

        // Equal spans (the common case): one request is one clock.
        for request in [0u32, 1, 10, 42, 63] {
            assert_eq!(
                oe_window_width(OeWindow::Clocks(request), long, long),
                request as usize
            );
        }

        // `full` lights the whole span, more is clamped, 0 stays dark.
        assert_eq!(oe_window_width(OeWindow::Clocks(63), short, long), short);
        assert_eq!(
            oe_window_width(OeWindow::Clocks(u32::MAX), short, long),
            short
        );
        assert_eq!(oe_window_width(OeWindow::Clocks(0), short, long), 0);
        assert_eq!(oe_window_width(OeWindow::Clocks(10), 0, long), 0);
        // A non-zero request never goes dark, even on a very short span.
        assert_eq!(oe_window_width(OeWindow::Clocks(1), 5, long), 1);
        // Proportional in between: 30/63 of 43 = 20.5 -> 20.
        assert_eq!(oe_window_width(OeWindow::Clocks(30), short, long), 20);

        assert_eq!(oe_window_width(OeWindow::Level(0), short, long), 0);
        assert_eq!(oe_window_width(OeWindow::Level(128), short, long), 22);
        assert_eq!(oe_window_width(OeWindow::Level(255), short, long), short);

        // Both variants dim a short and a long span by the same fraction.
        for setting in [
            OeWindow::Clocks(1),
            OeWindow::Clocks(16),
            OeWindow::Clocks(32),
            OeWindow::Level(1),
            OeWindow::Level(64),
            OeWindow::Level(128),
            OeWindow::Level(200),
            OeWindow::Level(255),
        ] {
            let a = oe_window_width(setting, short, long) as f32 / short as f32;
            let b = oe_window_width(setting, long, long) as f32 / long as f32;
            assert!(
                (a - b).abs() <= 1.5 / short as f32,
                "{setting:?} should scale both spans alike: {a} vs {b}"
            );
        }
    }

    /// Any non-zero level must light at least one pixel clock.
    #[test]
    fn test_brightness_to_window_never_rounds_to_dark() {
        for cols in [16, 32, 64, 128] {
            for level in 1..=255u8 {
                assert!(
                    brightness_to_window(level, cols) >= 1,
                    "level {level} on {cols} cols must light at least one clock"
                );
            }
        }
    }

    /// The level -> window -> level round trip is monotonic and hits 255.
    #[test]
    fn test_brightness_window_roundtrip() {
        for cols in [16, 32, 64, 128] {
            assert_eq!(window_to_brightness(cols, cols), 255, "full window {cols}");
            assert_eq!(window_to_brightness(0, cols), 0, "empty window {cols}");

            let mut prev = 0;
            for level in 0..=255u8 {
                let window = brightness_to_window(level, cols);
                let back = window_to_brightness(window, cols);
                assert!(
                    back >= prev || level == 0,
                    "round trip must be monotonic at level {level} on {cols} cols"
                );
                // One window clock spans 255/cols levels, so the round trip can
                // only lose that much (rounded up).
                let tolerance = 255 / cols + 1;
                assert!(
                    usize::from(back) + tolerance >= usize::from(level),
                    "round trip must stay near the requested level ({level} -> {back})"
                );
                prev = back;
            }
        }
    }

    /// Half of full scale is half the window.
    #[test]
    fn test_brightness_to_window_is_linear() {
        assert_eq!(brightness_to_window(128, 64), 32);
        assert_eq!(brightness_to_window(128, 32), 16);
        assert_eq!(window_to_brightness(32, 64), 128);
    }

    /// Out-of-range windows clamp instead of panicking.
    #[test]
    fn test_window_to_brightness_clamps() {
        assert_eq!(window_to_brightness(usize::MAX, 64), 255);
        assert_eq!(window_to_brightness(65, 64), 255);
        assert_eq!(window_to_brightness(5, 0), 0);
    }

    /// The span helper reproduces the compile-time blanking geometry.
    #[test]
    fn test_oe_span_matches_templates() {
        const COLS: usize = 128;
        let expected = (TRAIL_BLANK_DELAY, COLS - LEAD_BLANK_DELAY - 1);
        assert_eq!(oe_span(COLS, true, true, true), expected);

        // Without any blanking delay the full row minus the latch is active.
        assert_eq!(oe_span(COLS, false, false, true), (0, COLS - 1));
        // Layouts whose latch lives in the address bytes may light every column.
        assert_eq!(oe_span(COLS, false, false, false), (0, COLS));
        // A lead blank alone still reserves the latch column.
        assert_eq!(
            oe_span(COLS, false, true, true),
            (0, COLS - LEAD_BLANK_DELAY - 1)
        );
    }

    /// Degenerate spans (blanking wider than the row) collapse to empty.
    #[test]
    fn test_oe_span_degenerate_collapses() {
        assert_eq!(oe_span(0, false, false, true), (0, 0));
        assert_eq!(oe_span(1, false, false, true), (0, 0));
        // One column more than the reserved trailing run: the trail blank and
        // the lead/latch run meet, leaving nothing lit.
        let cols = LEAD_BLANK_DELAY + TRAIL_BLANK_DELAY + 1;
        assert_eq!(oe_span(cols, true, true, true), (0, 0));
    }

    /// The window is centred inside the span and never widens it.
    #[test]
    fn test_oe_window_range_centres_and_clamps() {
        assert_eq!(oe_window_range(0, 63, 63), (0, 63));
        assert_eq!(oe_window_range(0, 63, 64), (0, 63));
        assert_eq!(oe_window_range(0, 63, usize::MAX), (0, 63));
        assert_eq!(oe_window_range(10, 20, 10), (10, 20));
        assert_eq!(oe_window_range(10, 20, 5), (12, 17));
        assert_eq!(oe_window_range(10, 20, 1), (14, 15));
        assert_eq!(oe_window_range(10, 20, 0), (15, 15));
        assert_eq!(oe_window_range(7, 7, 4), (7, 7));

        // The narrowed range always sits inside the span.
        for on_clocks in 0..=32 {
            let (start, end) = oe_window_range(4, 36, on_clocks);
            assert!(start >= 4 && end <= 36 && start <= end);
            assert!(end - start <= on_clocks);
        }
    }

    /// A minimal implementor exercises the normalized + raw contract.
    #[test]
    fn test_brightness_control_contract() {
        /// Mirrors what the framebuffers do: level scales each span, raw clocks
        /// are clamped to the span.
        struct Fake {
            setting: OeWindow,
            span: usize,
        }

        impl BrightnessControl for Fake {
            const OE_WINDOW_FULL: usize = 43;

            fn oe_window(&self) -> usize {
                match self.setting {
                    OeWindow::Clocks(c) => c as usize,
                    OeWindow::Level(_) => {
                        oe_window_width(self.setting, self.span, Self::OE_WINDOW_FULL)
                    }
                }
            }

            fn set_oe_window(&mut self, on_clocks: usize) {
                self.setting = OeWindow::Clocks(on_clocks.min(Self::OE_WINDOW_FULL) as u32);
            }

            fn set_brightness(&mut self, level: u8) {
                self.setting = OeWindow::Level(level);
            }

            fn brightness(&self) -> u8 {
                match self.setting {
                    OeWindow::Level(level) => level,
                    OeWindow::Clocks(c) => window_to_brightness(c as usize, self.span),
                }
            }
        }

        // A 64-column panel with `lead-blank-4,trail-blank-16` lights 43 clocks.
        let mut fb = Fake {
            setting: OeWindow::Level(255),
            span: 43,
        };
        assert_eq!(fb.brightness(), 255);
        assert_eq!(fb.oe_window(), 43);

        fb.set_brightness(0);
        assert_eq!(fb.oe_window(), 0);
        assert_eq!(fb.brightness(), 0);

        // Normalized: half of the usable on-time, not half of COLS.
        fb.set_brightness(128);
        assert_eq!(fb.oe_window(), 22);
        assert_eq!(fb.brightness(), 128);

        // Raw: clamped to full brightness.
        fb.set_oe_window(usize::MAX);
        assert_eq!(fb.oe_window(), 43);
        assert_eq!(fb.brightness(), 255);

        fb.set_oe_window(22);
        assert_eq!(fb.oe_window(), 22);
        assert_eq!(fb.brightness(), 130);
    }
}
