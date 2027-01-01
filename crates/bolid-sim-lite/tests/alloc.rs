// Once a world has warmed up, a step allocates nothing.
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering};

use bolid_sim_lite::ffi::{bolid_body_set_restitution, bolid_static_set_restitution};
use bolid_sim_lite::mesh::TriMesh;
use bolid_sim_lite::shape::Shape;
use bolid_sim_lite::{Body, CarConfig, Inputs, Quat, StaticCollider, Vec3, World};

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
fn a_warm_world_steps_without_allocating() {
    let mut w = World::new();
    w.add_static(StaticCollider::ground());
    // and a mesh: a ramp of two triangles ahead, and a wall beside the cars
    w.add_mesh(TriMesh::new(
        vec![
            Vec3::new(8.0, -5.0, 0.0),
            Vec3::new(14.0, -5.0, 0.5),
            Vec3::new(14.0, 9.0, 0.5),
            Vec3::new(8.0, 9.0, 0.0),
            Vec3::new(-20.0, 6.5, 0.0),
            Vec3::new(40.0, 6.5, 0.0),
            Vec3::new(40.0, 6.5, 1.2),
        ],
        &[[0, 1, 2], [0, 2, 3], [4, 5, 6]],
    ));
    let c = CarConfig::default();
    let h = c.wheels[0].radius - c.wheels[0].position.z;
    w.add_car(c.clone(), Vec3::new(0.0, 0.0, h), Quat::IDENTITY);
    w.add_car(c, Vec3::new(0.0, 4.0, h), Quat::IDENTITY);
    let mut b = Body::solid(
        Shape::Box {
            half: Vec3::new(0.5, 0.5, 0.5),
        },
        50.0,
    );
    b.pos = Vec3::new(6.0, 0.0, 0.5);
    w.add_body(b);
    let drive = |w: &mut World, steps: usize| {
        for k in 0..steps {
            let t = k as f64 / 240.0;
            for car in &mut w.cars {
                car.inputs = Inputs {
                    steering: (t * 2.0).sin() * 0.3,
                    throttle: 0.6,
                    braking: 0.0,
                };
            }
            w.step(1.0 / 240.0);
        }
    };
    drive(&mut w, 480);
    let before = ALLOCATIONS.load(Ordering::Relaxed);
    drive(&mut w, 480);
    assert_eq!(ALLOCATIONS.load(Ordering::Relaxed), before);
    // nor does setting what a body or a static gives back
    unsafe {
        bolid_body_set_restitution(&mut w, 2, 0.8);
        bolid_static_set_restitution(&mut w, 0, 0.8);
    }
    assert_eq!(ALLOCATIONS.load(Ordering::Relaxed), before);
    assert_eq!(
        (w.bodies[2].restitution, w.statics[0].restitution),
        (0.8, 0.8)
    );
}
