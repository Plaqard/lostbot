//! C ABI for the browser demo. The module needs no imports.
//!
//! All state lives in a thread-local, so nothing here is `unsafe`; the page
//! only ever reads the framebuffer through the pointer it is given. The names
//! are exported unmangled for wasm only: natively, a global symbol called
//! `stat` would shadow the C library's.

use crate::canvas::{HEIGHT, WIDTH};
use crate::render::{Renderer, SCALE};
use crate::sim::{Sim, SimConfig};
use std::cell::RefCell;

struct App {
    sim: Sim,
    renderer: Renderer,
    pressed: bool,
}

impl App {
    fn new(seed: u32) -> App {
        let sim = new_sim(seed);
        let mut renderer = Renderer::new(sim.map());
        renderer.reset(&sim);
        App {
            sim,
            renderer,
            pressed: false,
        }
    }
}

fn new_sim(seed: u32) -> Sim {
    Sim::new(SimConfig {
        seed: u64::from(seed),
        ..SimConfig::default()
    })
}

thread_local! {
    static APP: RefCell<Option<App>> = const { RefCell::new(None) };
}

/// Run `f` on the app, creating it with a default seed if `init` was skipped.
fn with_app<T>(f: impl FnOnce(&mut App) -> T) -> T {
    APP.with(|app| f(app.borrow_mut().get_or_insert_with(|| App::new(1))))
}

/// Start over with this seed.
#[cfg_attr(target_arch = "wasm32", no_mangle)]
pub extern "C" fn init(seed: u32) {
    APP.with(|slot| {
        let mut slot = slot.borrow_mut();
        if let Some(app) = slot.as_mut() {
            // Keep the renderer, so that an old frame pointer stays valid.
            app.sim = new_sim(seed);
            app.pressed = false;
            app.renderer.reset(&app.sim);
        } else {
            *slot = Some(App::new(seed));
        }
    });
}

/// Advance one 60 Hz frame and redraw.
#[cfg_attr(target_arch = "wasm32", no_mangle)]
pub extern "C" fn tick() {
    with_app(|app| {
        let scanned = app.sim.tick();
        app.renderer.draw(&app.sim, scanned);
    });
}

/// The framebuffer: `width() * height() * 4` bytes of RGBA. It never moves.
#[cfg_attr(target_arch = "wasm32", no_mangle)]
pub extern "C" fn frame_ptr() -> *const u8 {
    with_app(|app| app.renderer.pixels().as_ptr())
}

#[cfg_attr(target_arch = "wasm32", no_mangle)]
pub extern "C" fn width() -> u32 {
    WIDTH as u32
}

#[cfg_attr(target_arch = "wasm32", no_mangle)]
pub extern "C" fn height() -> u32 {
    HEIGHT as u32
}

/// Pressing on free floor kidnaps the robot to that spot.
#[cfg_attr(target_arch = "wasm32", no_mangle)]
pub extern "C" fn pointer(x: i32, y: i32, down: u32) {
    with_app(|app| {
        let press = down != 0 && !app.pressed;
        app.pressed = down != 0;
        let from = app.sim.robot();
        if press && app.sim.kidnap_to(x as f32 / SCALE, y as f32 / SCALE) {
            app.renderer.mark_kidnap(from, app.sim.robot());
        }
    });
}

/// 0: kidnap to a random spot. 1: forget everything. Others do nothing.
#[cfg_attr(target_arch = "wasm32", no_mangle)]
pub extern "C" fn action(id: u32) {
    with_app(|app| match id {
        0 => {
            let from = app.sim.robot();
            app.sim.kidnap();
            app.renderer.mark_kidnap(from, app.sim.robot());
        }
        1 => {
            app.sim.restart_lost();
            app.renderer.mark_restart();
        }
        _ => {}
    });
}

/// 0: position error (m). 1: particle count. 2: 1 if converged, else 0.
#[cfg_attr(target_arch = "wasm32", no_mangle)]
pub extern "C" fn stat(id: u32) -> f32 {
    with_app(|app| match id {
        0 => app.sim.position_error(),
        1 => app.sim.filter().particles().len() as f32,
        2 => f32::from(u8::from(app.sim.filter().estimate().converged())),
        _ => 0.0,
    })
}
