// Run with:  cargo bench --bench brightness_plain

//! Cost of a runtime brightness change (one `O(planes × rows × cols)` pass over
//! the framebuffer, rewriting only the `OE` bit of every pixel entry).

use criterion::{criterion_group, criterion_main, Criterion, Throughput};
use hub75_framebuffer::bitplane::plain::row::DmaFrameBuffer;
use std::hint::black_box;
use std::time::Duration;

const COLS: usize = 64;

fn configure_criterion() -> Criterion {
    Criterion::default()
        .sample_size(50)
        .measurement_time(Duration::from_secs(5))
        .warm_up_time(Duration::from_secs(1))
        .confidence_level(0.95)
        .significance_level(0.05)
}

fn set_brightness(c: &mut Criterion) {
    let mut group = c.benchmark_group("set_brightness_bitplane_plain_row");

    // 64x32 panel, 4 bit-planes (16 levels per channel).
    group.throughput(Throughput::Elements((16 * COLS * 4) as u64));
    group.bench_function("64x32_planes4", |b| {
        let mut fb = DmaFrameBuffer::<16, COLS, 4>::new();
        let mut level = 0u8;
        b.iter(|| {
            level = level.wrapping_add(13);
            black_box(&mut fb).set_brightness(black_box(level));
        });
    });

    // 64x64 panel, 8 bit-planes (full 8-bit colour depth).
    group.throughput(Throughput::Elements((32 * COLS * 8) as u64));
    group.bench_function("64x64_planes8", |b| {
        let mut fb = DmaFrameBuffer::<32, COLS, 8>::new();
        let mut level = 0u8;
        b.iter(|| {
            level = level.wrapping_add(13);
            black_box(&mut fb).set_brightness(black_box(level));
        });
    });

    // Re-applying the same level is a no-op (the swap-dance second call).
    group.bench_function("64x64_planes8_noop", |b| {
        let mut fb = DmaFrameBuffer::<32, COLS, 8>::new();
        fb.set_brightness(64);
        b.iter(|| {
            black_box(&mut fb).set_brightness(black_box(64));
        });
    });

    group.finish();
}

criterion_group!(name = benches; config = configure_criterion(); targets = set_brightness);
criterion_main!(benches);
