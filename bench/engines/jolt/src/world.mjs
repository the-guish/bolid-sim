// One Jolt physics world per process: a flat static ground at z = 0, ISO
// axes (z up), gravity 9.81 m/s². Cars are added to it and removed again.
import initJolt from 'jolt-physics/wasm-compat';

export const LAYER_STATIC = 0;
export const LAYER_MOVING = 1;

let worldPromise = null;

export function getWorld() {
  worldPromise ??= createWorld();
  return worldPromise;
}

async function createWorld() {
  const Jolt = await initJolt();
  const settings = new Jolt.JoltSettings();
  settings.mMaxWorkerThreads = 0; // single-threaded, for determinism and so workers can run side by side
  const objectFilter = new Jolt.ObjectLayerPairFilterTable(2);
  objectFilter.EnableCollision(LAYER_STATIC, LAYER_MOVING);
  objectFilter.EnableCollision(LAYER_MOVING, LAYER_MOVING);
  const bpStatic = new Jolt.BroadPhaseLayer(0);
  const bpMoving = new Jolt.BroadPhaseLayer(1);
  const bpInterface = new Jolt.BroadPhaseLayerInterfaceTable(2, 2);
  bpInterface.MapObjectToBroadPhaseLayer(LAYER_STATIC, bpStatic);
  bpInterface.MapObjectToBroadPhaseLayer(LAYER_MOVING, bpMoving);
  settings.mObjectLayerPairFilter = objectFilter;
  settings.mBroadPhaseLayerInterface = bpInterface;
  settings.mObjectVsBroadPhaseLayerFilter = new Jolt.ObjectVsBroadPhaseLayerFilterTable(
    settings.mBroadPhaseLayerInterface, 2, settings.mObjectLayerPairFilter, 2);
  const jolt = new Jolt.JoltInterface(settings);
  Jolt.destroy(settings);
  const physics = jolt.GetPhysicsSystem();
  const bodies = physics.GetBodyInterface();
  physics.SetGravity(new Jolt.Vec3(0, 0, -9.81));

  // Ground: a large box whose top face is z = 0. Friction 1, so the wheels'
  // friction curves alone set the grip (Jolt combines them as
  // sqrt(tyre * ground), which the car undoes when it writes the curves).
  const half = 5000;
  const shape = new Jolt.BoxShapeSettings(new Jolt.Vec3(half, half, 1), 0.05).Create().Get();
  const gs = new Jolt.BodyCreationSettings(shape, new Jolt.RVec3(0, 0, -1), new Jolt.Quat(0, 0, 0, 1),
    Jolt.EMotionType_Static, LAYER_STATIC);
  gs.mFriction = 1;
  gs.mRestitution = 0;
  const ground = bodies.CreateBody(gs);
  Jolt.destroy(gs);
  bodies.AddBody(ground.GetID(), Jolt.EActivation_DontActivate);

  return { Jolt, jolt, physics, bodies, ground };
}
