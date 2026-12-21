"""Dataset files: CSV tables and JSON metadata, with content hashes."""

import gzip
import hashlib
import io
import json


def _cell(v):
    if isinstance(v, bool):
        return "1" if v else "0"
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        return format(v, ".9g")
    return str(v)


def _open_text(path, mode):
    """Open a text file, gzip-compressed when the name ends in .gz. Written
    archives carry no name or time, so the same rows give the same bytes."""
    if str(path).endswith(".gz"):
        if "w" in mode:
            return _GzipText(path)
        return io.TextIOWrapper(gzip.open(path, "rb"), encoding="utf-8")
    return open(path, mode, encoding="utf-8", newline="\n" if "w" in mode else None)


class _GzipText(io.TextIOWrapper):
    def __init__(self, path):
        self._raw = open(path, "wb")
        super().__init__(gzip.GzipFile(filename="", mode="wb", fileobj=self._raw, mtime=0),
                         encoding="utf-8", newline="\n")

    def close(self):
        super().close()
        self._raw.close()


class CsvWriter:
    """Writes a CSV table and hashes its (uncompressed) text as it goes."""

    def __init__(self, path, columns):
        self.path = path
        self.columns = list(columns)
        self._hash = hashlib.sha256()
        self._f = _open_text(path, "w")
        self._write(",".join(self.columns))
        self.rows = 0

    def _write(self, line):
        line += "\n"
        self._f.write(line)
        self._hash.update(line.encode("utf-8"))

    def row(self, values):
        if len(values) != len(self.columns):
            raise ValueError(f"{self.path.name}: {len(values)} values for "
                             f"{len(self.columns)} columns")
        self._write(",".join(_cell(v) for v in values))
        self.rows += 1

    def close(self):
        self._f.close()

    def sha256(self):
        return self._hash.hexdigest()


def write_json(path, data):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, sort_keys=False)
        f.write("\n")


def sha256_file(path):
    """Hash of a file's text (of the uncompressed text for .gz files)."""
    h = hashlib.sha256()
    opener = gzip.open if str(path).endswith(".gz") else open
    with opener(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def read_csv(path):
    """Read a dataset CSV into a dict of columns (floats where possible)."""
    with _open_text(path, "r") as f:
        header = f.readline().strip().split(",")
        cols = {h: [] for h in header}
        for line in f:
            for h, cell in zip(header, line.rstrip("\n").split(",")):
                try:
                    cols[h].append(float(cell))
                except ValueError:
                    cols[h].append(cell)
    return cols
