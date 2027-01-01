// A step with boats, buoys and waves allocates nothing either, nor does
// driving the boats or reading them out.
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering};

use bolid_sim_lite::ffi::{
    bolid_boat_sample, bolid_boat_set_inputs, bolid_world_water_height, BOAT_SAMPLE,
};
use bolid_sim_lite::shape::Shape;
use bolid_sim_lite::{BoatConfig, Body, Quat, Vec3, World};

struct Counting;
static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        System.alloc(layout)
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        System.dealloc(ptr, layout)
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

#[test]
fn a_warm_world_of_boats_steps_without_allocating() {
    let mut w = World::new();
    w.water.density = 1000.0;
    w.water.add_wave(0.1, 8.0, 0.5, 0.0, 9.81);
    for i in 0..4 {
        let y = 4.0 * i as f64;
        w.add_boat(
            BoatConfig::default(),
            Vec3::new(0.0, y, 0.2),
            Quat::IDENTITY,
        );
        let mut b = Body::solid(Shape::Sphere { radius: 0.4 }, 30.0);
        b.pos = Vec3::new(20.0, y, 0.0);
        let b = w.add_body(b);
        w.float(b, 1.0);
    }
    let mut out = [0.0; BOAT_SAMPLE];
    let mut drive = |w: &mut World| {
        for k in 0..960 {
            for i in 0..4 {
                let steering = (k as f64 * 0.01 + i as f64).sin();
                unsafe {
                    bolid_boat_set_inputs(w, i, steering, 1.0, 0.0);
                    bolid_boat_sample(w, i, out.as_mut_ptr());
                    bolid_world_water_height(w, out[0], out[1]);
                }
            }
            w.step(1.0 / 240.0);
        }
    };
    drive(&mut w);
    let before = ALLOCATIONS.load(Ordering::Relaxed);
    drive(&mut w);
    assert_eq!(ALLOCATIONS.load(Ordering::Relaxed), before);
}
