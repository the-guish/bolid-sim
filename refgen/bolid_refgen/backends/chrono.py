"""Project Chrono backend (PyChrono, Chrono::Vehicle).

Builds a wheeled vehicle from Chrono's JSON files on a flat rigid plane and
steps it at a fixed step. All channels are reported in ISO 8855 axes
(x forward, y left, z up) and SI units, at the vehicle's centre of mass
unless named otherwise.

PyChrono comes from the `projectchrono` conda channel only. The `pychrono`
package on PyPI is an unrelated library.
"""

import json
import math
import os

from ..drivers import State

WHEELS = ("fl", "fr", "rl", "rr")
WHEEL_CHANNELS = ("steer", "omega", "slip_ratio", "slip_angle", "camber",
                  "vx", "vy", "fx", "fy", "fz", "mz", "spindle_z")

COLUMNS = (
    ["t", "phase", "steering", "throttle", "braking", "gear",
     "x", "y", "z", "roll", "pitch", "yaw",
     "vx", "vy", "vz", "roll_rate", "pitch_rate", "yaw_rate",
     "ax", "ay", "az", "speed", "sideslip", "engine_rpm", "engine_torque"]
    + [f"{w}_{c}" for w in WHEELS for c in WHEEL_CHANNELS]
)


def _import():
    try:
        import pychrono as chrono
        import pychrono.vehicle as veh
    except ImportError as e:  # pragma: no cover - depends on the environment
        raise RuntimeError(
            "PyChrono is not installed. Install it from the projectchrono conda "
            "channel (see environment.yml); the 'pychrono' package on PyPI is "
            "unrelated.") from e
    if not hasattr(veh, "WheeledVehicle"):
        raise RuntimeError("the installed 'pychrono' is not Project Chrono")
    return chrono, veh


def available():
    try:
        _import()
        return True
    except RuntimeError:
        return False


def _euler(q):
    """Roll, pitch, yaw (ZYX, ISO 8855) from a Chrono quaternion."""
    w, x, y, z = q.e0, q.e1, q.e2, q.e3
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def _vec(v):
    return (v.x, v.y, v.z)


class ChronoBackend:
    name = "chrono"
    columns = COLUMNS

    def __init__(self, vehicle_def, run):
        self.chrono, self.veh = _import()
        chrono, veh = self.chrono, self.veh
        self.vehicle_def = vehicle_def
        self.dt = run["step"]
        f = veh.GetVehicleDataFile

        v = veh.WheeledVehicle(f(vehicle_def["vehicle"]), chrono.ChContactMethod_NSC)
        # Start close to the settled ride height so the settle phase is short.
        v.Initialize(chrono.ChCoordsysd(chrono.ChVector3d(0, 0, vehicle_def.get("start_height", 0.3)),
                                        chrono.QUNIT))
        for setter in ("SetChassisVisualizationType", "SetSuspensionVisualizationType",
                       "SetSteeringVisualizationType", "SetWheelVisualizationType"):
            getattr(v, setter)(chrono.VisualizationType_NONE)
        self.engine = veh.ReadEngineJSON(f(vehicle_def["engine"]))
        self.transmission = veh.ReadTransmissionJSON(f(vehicle_def["transmission"]))
        # Keep every object handed to Chrono referenced for the backend's
        # lifetime: a temporary can be freed while Chrono still uses it.
        self.powertrain = veh.ChPowertrainAssembly(self.engine, self.transmission)
        v.InitializePowertrain(self.powertrain)

        # Wheels in a fixed order: front left, front right, rear left, rear right.
        self.wheels = []
        for axle_index, axle in enumerate(v.GetAxles()):
            for wheel in axle.GetWheels():
                tire = veh.ReadTireJSON(f(vehicle_def["tire"]))
                v.InitializeTire(tire, wheel, chrono.VisualizationType_NONE)
                self.wheels.append((axle_index, wheel.GetSide(), wheel, tire))
        if len(self.wheels) != 4:
            raise RuntimeError("the Chrono backend supports two-axle, four-wheel vehicles only")
        self.wheels.sort(key=lambda w: (w[0], w[1]))

        system = v.GetSystem()
        system.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)
        if hasattr(system, "SetNumThreads"):
            system.SetNumThreads(1)
        terrain = veh.RigidTerrain(system)
        self.material = mat = chrono.ChContactMaterialNSC()
        mat.SetFriction(float(run["friction"]))
        mat.SetRestitution(0.01)
        terrain.AddPatch(mat, chrono.ChCoordsysd(chrono.ChVector3d(0, 0, 0), chrono.QUNIT),
                         20000.0, 20000.0)
        terrain.Initialize()

        self.vehicle, self.system, self.terrain = v, system, terrain
        self.inputs = veh.DriverInputs()
        self._frame = chrono.ChCoordsysd()
        # Copy values out of objects Chrono returns: a vector read from a
        # temporary refers into it, and reads garbage once Python frees it.
        com_frame = v.GetCOMFrame()
        self.com_local = chrono.ChVector3d(com_frame.GetPos())

    # -- driver-facing --------------------------------------------------------

    @property
    def time(self):
        return self.system.GetChTime()

    def wheelbase(self):
        return self.vehicle.GetWheelbase()

    def max_steer_angle(self):
        return self.vehicle.GetMaxSteeringAngle()

    def _body(self):
        v = self.vehicle
        rot = v.GetRot()
        pos = v.GetPointLocation(self.com_local)
        vel = rot.RotateBack(v.GetPointVelocity(self.com_local))
        return rot, pos, vel

    def state(self):
        v = self.vehicle
        rot, pos, vel = self._body()
        roll, _, yaw = _euler(rot)
        w = rot.RotateBack(v.GetChassisBody().GetAngVelParent())
        return State(t=self.time, x=pos.x, y=pos.y, yaw=yaw, roll=roll,
                     vx=vel.x, vy=vel.y, yaw_rate=w.z,
                     speed=math.hypot(vel.x, vel.y))

    def _point_acceleration(self, point):
        """Absolute acceleration of a point fixed to the chassis body.

        Computed from the chassis body's own state (a + alpha x r +
        omega x (omega x r)): ChVehicle.GetPointAcceleration in Chrono 10
        does not match the velocities it reports once the car turns.
        """
        ch = self.vehicle.GetChassisBody()
        r = point - ch.GetPos()
        w = ch.GetAngVelParent()
        alpha = ch.GetAngAccParent()
        return ch.GetPosDt2() + alpha.Cross(r) + w.Cross(w.Cross(r))

    def step(self, inp):
        self.inputs.m_steering = inp.steering
        self.inputs.m_throttle = inp.throttle
        self.inputs.m_braking = inp.braking
        t = self.time
        self.vehicle.Synchronize(t, self.inputs, self.terrain)
        self.terrain.Synchronize(t)
        self.vehicle.Advance(self.dt)
        self.terrain.Advance(self.dt)

    def tire_forces(self):
        """(fx, fy, fz) of each tyre in its own frame."""
        out = []
        for _, _, _, tire in self.wheels:
            # Keep the returned object alive while reading it: its `force`
            # refers into it.
            report = tire.ReportTireForceLocal(self.terrain, self._frame)
            f = report.force
            out.append((f.x, f.y, f.z))
        return out

    # -- logging ----------------------------------------------------------------

    def _spindle_z(self, rot, ref, axle, side):
        sp = self.vehicle.GetSpindlePos(axle, side)
        return rot.RotateBack(sp - ref).z

    def record(self, phase, inp):
        chrono, veh = self.chrono, self.veh
        v = self.vehicle
        rot, pos, vel = self._body()
        roll, pitch, yaw = _euler(rot)
        w = rot.RotateBack(v.GetChassisBody().GetAngVelParent())
        acc = rot.RotateBack(self._point_acceleration(pos))
        ref = v.GetPos()
        row = [self.time, phase, inp.steering, inp.throttle, inp.braking,
               self.transmission.GetCurrentGear(),
               pos.x, pos.y, pos.z, roll, pitch, yaw,
               vel.x, vel.y, vel.z, w.x, w.y, w.z,
               acc.x, acc.y, acc.z, math.hypot(vel.x, vel.y),
               math.atan2(vel.y, max(1e-6, abs(vel.x))),
               self.engine.GetMotorSpeed() * 30.0 / math.pi,
               self.engine.GetOutputMotorshaftTorque()]
        for axle, side, wheel, tire in self.wheels:
            frame = chrono.ChCoordsysd()
            force = tire.ReportTireForceLocal(self.terrain, frame)
            ws = wheel.GetState()
            wvel = frame.rot.RotateBack(chrono.ChVector3d(ws.lin_vel))
            row += [v.GetSteeringAngle(axle, side), ws.omega,
                    tire.GetLongitudinalSlip(), tire.GetSlipAngle(), tire.GetCamberAngle(),
                    wvel.x, wvel.y, force.force.x, force.force.y, force.force.z,
                    force.moment.z, self._spindle_z(rot, ref, axle, side)]
        return row

    # -- description --------------------------------------------------------------

    def info(self):
        import pychrono
        version = None
        try:
            from importlib import metadata
            version = metadata.version("pychrono")
        except Exception:
            pass
        if version is None:
            meta = os.path.join(os.path.dirname(pychrono.__file__), "..", "..", "..", "..",
                                "conda-meta")
            try:
                for name in os.listdir(meta):
                    if name.startswith("pychrono-") and name.endswith(".json"):
                        with open(os.path.join(meta, name)) as fh:
                            d = json.load(fh)
                        version = f"{d['version']} ({d['build']})"
            except OSError:
                pass
        return {"name": "Project Chrono (Chrono::Vehicle, PyChrono)",
                "version": version, "step": self.dt,
                "contact_method": "NSC", "terrain": "RigidTerrain flat patch"}

    def params(self):
        """Vehicle parameters measured from the model in its current (settled)
        state: geometry from the wheel centres, loads from the tyres."""
        v = self.vehicle
        rot, pos, _ = self._body()
        ref = v.GetPos()
        inertia = v.GetInertia()
        wheels = {}
        for name, (axle, side, wheel, tire) in zip(WHEELS, self.wheels):
            centre = rot.RotateBack(v.GetSpindlePos(axle, side) - pos)
            frame = self.chrono.ChCoordsysd()
            force = tire.ReportTireForceLocal(self.terrain, frame)
            wheels[name] = {
                "centre_from_com": _vec(centre),
                "static_fz": force.force.z,
                "static_spindle_z": self._spindle_z(rot, ref, axle, side),
                "static_steer": v.GetSteeringAngle(axle, side),
                "tire_radius": tire.GetRadius(),
                "tire_width": tire.GetWidth(),
                "wheel_mass": wheel.GetMass(),
                "tire_mass": tire.GetTireMass(),
            }
        roll, pitch, _ = _euler(rot)
        return {
            "mass": v.GetMass(),
            "inertia_about_com": [[inertia[i, j] for j in range(3)] for i in range(3)],
            "com_height": pos.z,
            "com_in_reference_frame": _vec(self.com_local),
            "wheelbase": v.GetWheelbase(),
            "track": [v.GetWheeltrack(0), v.GetWheeltrack(1)],
            "max_steer_angle": v.GetMaxSteeringAngle(),
            "static_roll": roll,
            "static_pitch": pitch,
            "wheels": wheels,
            "note": "inertia is that of the whole vehicle about its centre of "
                    "mass, in the vehicle reference frame (Chrono GetInertia)",
        }

    def source_files(self):
        """Absolute paths of the vehicle's data files, for the snapshot."""
        root = self.veh.GetVehicleDataFile(self.vehicle_def["data_dir"])
        out = []
        for dirpath, _, files in os.walk(root):
            for name in sorted(files):
                if name.endswith((".json", ".tir")):
                    full = os.path.join(dirpath, name)
                    out.append((full, os.path.relpath(full, self.veh.GetVehicleDataFile(""))))
        return sorted(out, key=lambda p: p[1])
