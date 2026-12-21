"""Command line: `python -m bolid_refgen list|generate`."""

import argparse
import sys

from . import __version__, dataset, scenarios


def main(argv=None):
    p = argparse.ArgumentParser(prog="python -m bolid_refgen",
                                description="Generate reference datasets for fitting a car physics engine.")
    p.add_argument("--version", action="version", version=__version__)
    sub = p.add_subparsers(dest="cmd", required=True)

    ls = sub.add_parser("list", help="list the scenarios and runs of a catalogue")
    ls.add_argument("--catalogue", help="scenario catalogue (default: the bundled one)")
    ls.add_argument("--runs", action="store_true", help="list every run, not only scenarios")

    qu = sub.add_parser("qualify", help="check which vehicles are fit to make datasets with")
    qu.add_argument("--vehicle", action="append", help="vehicle id (repeatable; default: all)")
    qu.add_argument("--jobs", type=int, default=1, help="vehicles checked in parallel")
    qu.add_argument("--out", help="write the results to this JSON file")

    gen = sub.add_parser("generate", help="simulate the runs and write a dataset")
    gen.add_argument("--out", required=True, help="output directory")
    gen.add_argument("--catalogue", help="scenario catalogue (default: the bundled one)")
    gen.add_argument("--vehicle", action="append", help="vehicle id (repeatable; default: all)")
    gen.add_argument("--only", action="append",
                     help="scenario id or run id to include (repeatable; default: all)")
    gen.add_argument("--resume", action="store_true",
                     help="keep runs already written in full in --out")
    gen.add_argument("--jobs", type=int, default=1,
                     help="runs simulated in parallel, one process each (default: 1)")
    args = p.parse_args(argv)

    if args.cmd == "list":
        cat = scenarios.load(args.catalogue or dataset.CATALOGUE_DIR / "scenarios.json")
        runs = scenarios.runs(cat)
        by = {}
        for r in runs:
            by.setdefault(r["scenario"], []).append(r)
        for sc, rs in by.items():
            print(f"{sc:20s} {len(rs):3d} run(s)  {rs[0].get('description', '')}")
            if args.runs:
                for r in rs:
                    print(f"    {r['run_id']}")
        print(f"{len(runs)} runs in total")
        return 0

    if args.cmd == "qualify":
        vehicles = dataset.load_vehicles()
        ids = args.vehicle or list(vehicles)
        res = dataset.qualify_all([vehicles[v] for v in ids], args.jobs,
                                  progress=lambda m: print(m, flush=True))
        if args.out:
            from . import writer
            writer.write_json(args.out, res)
        return 0 if all(q["ok"] for q in res.values()) else 1

    dataset.generate(args.out, args.catalogue, args.vehicle, args.only,
                     progress=lambda m: print(m, flush=True), jobs=args.jobs,
                     resume=args.resume)
    return 0


if __name__ == "__main__":
    sys.exit(main())
