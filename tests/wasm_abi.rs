//! Drives the browser ABI natively. Each test runs on its own thread, and so
//! has its own copy of the thread-local app.

use lostbot::wasm::*;

const BYTES: usize = 960 * 640 * 4;

fn frame() -> Vec<u8> {
    // SAFETY: the pointer covers width * height * 4 bytes that live until the
    // thread ends, and nothing writes to them during this copy.
    unsafe { std::slice::from_raw_parts(frame_ptr(), BYTES) }.to_vec()
}

#[test]
fn works_before_init() {
    assert_eq!((width(), height()), (960, 640));
    assert_eq!(stat(1), 5000.0);
    pointer(5, 5, 1);
    action(0);
    tick();
    assert!(frame().chunks(4).all(|p| p[3] == 255));
}

#[test]
fn survives_thousands_of_ticks_and_wild_input() {
    init(3);
    let ptr = frame_ptr();
    let wild = [i32::MIN, -1, 0, 14, 400, 639, 959, 960, i32::MAX];
    for i in 0..4000usize {
        tick();
        if i % 5 == 0 {
            let (x, y) = (wild[i / 5 % 9], wild[i / 45 % 9]);
            pointer(x, y, (i / 5 % 2) as u32);
        }
        if i % 400 == 0 {
            action((i / 400) as u32 % 4);
        }
        assert!(stat(0).is_finite() && stat(0) < 15.0);
        assert!(stat(2) == 0.0 || stat(2) == 1.0);
    }
    action(u32::MAX);
    assert_eq!(stat(u32::MAX), 0.0);
    init(4);
    assert_eq!(ptr, frame_ptr(), "the framebuffer must not move");
    assert!(frame().chunks(4).all(|p| p[3] == 255));
}

#[test]
fn same_seed_same_frames() {
    let run = |seed| {
        init(seed);
        for _ in 0..300 {
            tick();
        }
        frame()
    };
    let first = run(9);
    assert!(first == run(9));
    assert!(first != run(10));
}

#[test]
fn only_the_press_edge_kidnaps() {
    init(1);
    for _ in 0..900 {
        tick();
    }
    assert!(stat(0) < 0.3 && stat(2) == 1.0);
    // Two spots far apart, so at least one is far from the robot.
    let mut jumped = 0;
    for (x, y) in [(120, 300), (840, 400)] {
        pointer(x, y, 1);
        let error = stat(0);
        pointer(960 - x, y, 1);
        assert_eq!(stat(0), error, "holding must not kidnap again");
        pointer(x, y, 0);
        assert_eq!(stat(0), error, "releasing must not kidnap");
        jumped += u32::from(error > 2.0);
    }
    assert!(jumped >= 1);
}
