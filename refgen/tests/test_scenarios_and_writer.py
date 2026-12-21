import json

import pytest

from bolid_refgen import dataset, runner, scenarios, writer

from .toy import ToyBackend


def bundled():
    return scenarios.load(dataset.CATALOGUE_DIR / "scenarios.json")


def test_bundled_catalogue_expands_to_stable_unique_runs():
    runs = scenarios.runs(bundled())
    ids = [r["run_id"] for r in runs]
    assert len(ids) == len(set(ids)) == 45
    assert "step_steer__speed20__amplitude0.04" in ids
    assert "steady_circle__radius40__directionright" in ids
    assert "full_throttle" in ids
    for r in runs:
        assert r["settle"] > 0 and r["step"] > 0
        assert not any(isinstance(v, list) for v in r["sweep"].values())


def test_sweeps_set_the_values_they_name():
    run = next(r for r in scenarios.runs(bundled())
               if r["run_id"] == "steady_circle__radius100__directionleft")
    assert run["path"] == {"type": "circle", "radius": 100, "direction": "left"}
    assert run["sweep"] == {"radius": 100, "direction": "left"}


def test_only_filters_by_scenario_or_run():
    cat = bundled()
    assert {r["scenario"] for r in scenarios.runs(cat, only=["coast_down"])} == {"coast_down"}
    one = scenarios.runs(cat, only=["coast_down__speed15"])
    assert [r["run_id"] for r in one] == ["coast_down__speed15"]


def test_bad_catalogues_are_rejected():
    base = {"id": "x", "speed": 10, "manoeuvre": {"duration": 1, "steering": {"mode": "path"},
                                                  "longitudinal": {"mode": "hold"}}}
    with pytest.raises(scenarios.CatalogueError):
        scenarios.runs({"scenarios": [dict(base, manoeuvre={"duration": 1})]})
    bad_mode = json.loads(json.dumps(base))
    bad_mode["manoeuvre"]["steering"]["mode"] = "wiggle"
    with pytest.raises(scenarios.CatalogueError):
        scenarios.runs({"scenarios": [bad_mode]})
    dup = json.loads(json.dumps(base))
    dup["speed"] = [10, 20]
    dup["manoeuvre"]["speed"] = [1, 2]
    with pytest.raises(scenarios.CatalogueError):
        scenarios.runs({"scenarios": [dup]})
    with pytest.raises(scenarios.CatalogueError):
        scenarios.runs({"scenarios": [base, base]})


def test_csv_writer_hash_matches_file(tmp_path):
    p = tmp_path / "a.csv"
    w = writer.CsvWriter(p, ["t", "phase", "v"])
    w.row([0.0, "settle", 1.0 / 3.0])
    w.row([0.001, "runup", 2])
    w.close()
    assert w.sha256() == writer.sha256_file(p)
    lines = p.read_text().splitlines()
    assert lines == ["t,phase,v", "0,settle,0.333333333", "0.001,runup,2"]
    cols = writer.read_csv(p)
    assert cols["phase"] == ["settle", "runup"] and cols["v"][1] == 2.0
    with pytest.raises(ValueError):
        writer.CsvWriter(tmp_path / "b.csv", ["a"]).row([1, 2])


def test_runner_writes_run_files(tmp_path):
    run = next(r for r in scenarios.runs(bundled()) if r["run_id"] == "step_steer__speed20__amplitude0.04")
    run = dict(run, step=0.01, output_rate=20)
    meta = runner.run_one(ToyBackend, {"id": "toy"}, run, tmp_path)
    assert meta["termination"] == "duration"
    state = writer.read_csv(tmp_path / "state.csv.gz")
    inputs = writer.read_csv(tmp_path / "inputs.csv.gz")
    assert len(inputs["t"]) == meta["steps"]
    # State at 20 Hz, inputs at every 100 Hz step, plus the final state row.
    assert len(state["t"]) == (meta["steps"] + 4) // 5 + 1
    assert state["phase"][-1] == "done"
    assert meta["files"]["state.csv.gz"] == writer.sha256_file(tmp_path / "state.csv.gz")
    on_disk = json.loads((tmp_path / "run.json").read_text())
    assert on_disk["phases"]["runup_end"] > on_disk["phases"]["settle_end"]


def test_gzip_csv_is_deterministic_and_hashes_its_text(tmp_path):
    hashes = []
    for name in ("a.csv.gz", "b.csv.gz"):
        w = writer.CsvWriter(tmp_path / name, ["t", "v"])
        for i in range(1000):
            w.row([i * 0.001, float(i) ** 0.5])
        w.close()
        assert w.sha256() == writer.sha256_file(tmp_path / name)
        hashes.append((tmp_path / name).read_bytes())
    assert hashes[0] == hashes[1]
    assert writer.read_csv(tmp_path / "a.csv.gz")["v"][4] == 2.0


def test_chatter_meter_flags_alternating_tyre_forces():
    smooth, noisy, slow = (runner.ChatterMeter() for _ in range(3))
    for k in range(1000):
        smooth.add([(1000.0 + 0.1 * k, 50.0, 4000.0)] * 4, 10.0)
        flip = 3000.0 if k % 2 else -3000.0
        noisy.add([(flip, 0.0, 4000.0)] + [(0.0, 0.0, 4000.0)] * 3, 4.0)
        slow.add([(flip, flip, 4000.0)] * 4, 0.5)
    assert smooth.report()["clean"] and smooth.report()["force_chatter_max"] < 1e-9
    assert not noisy.report()["clean"] and noisy.report()["force_chatter_share"] > 0.9
    assert slow.report()["clean"] and slow.report()["steps_below_min_speed"] == 998


def test_generate_skips_unqualified_vehicles_and_unreachable_speeds(tmp_path, monkeypatch):
    vehicles = {"fast": {"id": "fast", "backend": "toy"}, "bad": {"id": "bad", "backend": "toy"}}
    monkeypatch.setattr(dataset, "load_vehicles", lambda path=None, enabled_only=False: vehicles)
    monkeypatch.setattr(dataset, "backend_factory", lambda name: ToyBackend)

    def fake_qualify(vdef):
        ok = vdef["id"] == "fast"
        return {"vehicle": vdef["id"], "ok": ok, "reasons": [] if ok else ["chatter"],
                "mass": 1000.0, "top_speed": 25.0, "load_ratio": 1.0}

    monkeypatch.setattr(dataset, "_qualify_one", fake_qualify)
    monkeypatch.setattr(runner, "ChatterMeter", runner.ChatterMeter)
    cat = {"defaults": {}, "scenarios": []}
    base = scenarios.load(dataset.CATALOGUE_DIR / "scenarios.json")
    cat["defaults"] = dict(base["defaults"], step=0.01, output_rate=20)
    cat["scenarios"] = [s for s in base["scenarios"] if s["id"] == "step_steer"]
    path = tmp_path / "cat.json"
    path.write_text(json.dumps(cat))
    manifest = dataset.generate(tmp_path / "out", path, progress=lambda m: None)
    ran = {r["id"] for r in manifest["runs"]}
    # 22.5 m/s is reachable (90 % of 25), 30 m/s is not; "bad" runs nothing.
    assert ran == {f"fast__step_steer__speed20__amplitude{a}" for a in ("0.02", "0.04", "0.08", "-0.04")}
    reasons = [s["reason"] for s in manifest["skipped"]]
    assert sum("above 90% of top speed" in r for r in reasons) == 4
    assert any(s.get("vehicle") == "bad" and "not qualified" in s["reason"] for s in manifest["skipped"])


def test_resume_keeps_finished_runs(tmp_path, monkeypatch):
    vehicles = {"toy": {"id": "toy", "backend": "toy"}}
    monkeypatch.setattr(dataset, "load_vehicles", lambda path=None, enabled_only=False: vehicles)
    monkeypatch.setattr(dataset, "backend_factory", lambda name: ToyBackend)
    monkeypatch.setattr(dataset, "_qualify_one", lambda v: {
        "vehicle": v["id"], "ok": True, "reasons": [], "mass": 1.0, "top_speed": 50.0, "load_ratio": 1.0})
    base = scenarios.load(dataset.CATALOGUE_DIR / "scenarios.json")
    cat = {"defaults": dict(base["defaults"], step=0.01, output_rate=20),
           "scenarios": [s for s in base["scenarios"] if s["id"] == "coast_down"]}
    path = tmp_path / "cat.json"
    path.write_text(json.dumps(cat))
    out = tmp_path / "out"
    first = dataset.generate(out, path, progress=lambda m: None)
    calls = []
    real = runner.run_one
    monkeypatch.setattr(runner, "run_one", lambda *a, **k: calls.append(a[2]) or real(*a, **k))
    # Damage one run: only that one is simulated again.
    (out / "runs" / "toy__coast_down__speed30" / "state.csv.gz").write_bytes(b"")
    second = dataset.generate(out, path, progress=lambda m: None, resume=True)
    assert [r["id"] for r in second["runs"]] == [r["id"] for r in first["runs"]]
    assert len(calls) == 1 and "speed30" in calls[0]["run_id"]
