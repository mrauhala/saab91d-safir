"""Minimal reader/writer for X-Plane 12 .acf files (text format, '1200 Version').

The file is:
    I / 1200 Version / ACF / <blank> / PROPERTIES_BEGIN
    P <key> <value>          (one per line, value is the rest of the line)
    PROPERTIES_END
    [optional PANEL_2D / PANEL_3D sections, kept verbatim]

Acf objects keep property order so a round-trip is byte-identical.
"""
from __future__ import annotations

import re
from collections import OrderedDict
from pathlib import Path

FT = 0.3048  # metres per foot


class Acf:
    def __init__(self, header: list[str], props: "OrderedDict[str, str]", trailer: list[str]):
        self.header = header
        self.props = props
        self.trailer = trailer

    # ---- io -------------------------------------------------------------
    @classmethod
    def load(cls, path: str | Path) -> "Acf":
        lines = Path(path).read_text(encoding="utf-8", errors="surrogateescape").split("\n")
        header, props, trailer = [], OrderedDict(), []
        i = 0
        while lines[i] != "PROPERTIES_BEGIN":
            header.append(lines[i])
            i += 1
        header.append(lines[i])
        i += 1
        while lines[i] != "PROPERTIES_END":
            line = lines[i]
            if not line.startswith("P "):
                raise ValueError(f"unexpected line {i + 1}: {line!r}")
            parts = line[2:].split(" ", 1)
            props[parts[0]] = parts[1] if len(parts) > 1 else ""
            i += 1
        trailer = lines[i:]
        return cls(header, props, trailer)

    def save(self, path: str | Path) -> None:
        out = list(self.header)
        out += [f"P {k} {v}" if v != "" else f"P {k}" for k, v in self.props.items()]
        out += self.trailer
        Path(path).write_text("\n".join(out), encoding="utf-8", errors="surrogateescape")

    # ---- access ---------------------------------------------------------
    def __contains__(self, key: str) -> bool:
        return key in self.props

    def __getitem__(self, key: str) -> str:
        return self.props[key]

    def get(self, key: str, default=None):
        return self.props.get(key, default)

    def f(self, key: str) -> float:
        return float(self.props[key])

    def set(self, key: str, value, must_exist: bool = True) -> None:
        if must_exist and key not in self.props:
            raise KeyError(f"no such property: {key}")
        if isinstance(value, bool):
            value = int(value)
        if isinstance(value, float):
            value = f"{value:.9f}"
        self.props[key] = str(value)

    def keys(self, pattern: str = "") -> list[str]:
        rx = re.compile(pattern)
        return [k for k in self.props if rx.search(k)]

    def delete_prefix(self, prefix: str) -> int:
        doomed = [k for k in self.props if k.startswith(prefix)]
        for k in doomed:
            del self.props[k]
        return len(doomed)

    def set_array(self, base: str, values) -> None:
        """Set base/0..n-1 (existing count is kept; extra entries are left alone)."""
        for i, v in enumerate(values):
            self.set(f"{base}/{i}", v)


def dump(acf: Acf, pattern: str = "", maxvals: int = 6) -> str:
    """Readable listing: arrays (key/N or key[N]) collapsed to one line."""
    rx = re.compile(pattern)
    groups: "OrderedDict[str, list]" = OrderedDict()
    for k, v in acf.props.items():
        m = re.match(r"^(.*?)(?:/(\d+)|\[(\d+)\])$", k)
        base = m.group(1) + ("/#" if m.group(2) is not None else "[#]") if m else k
        if k.endswith("/count"):
            continue
        groups.setdefault(base, []).append(v)
    out = []
    for base, vals in groups.items():
        if not rx.search(base):
            continue
        if len(vals) == 1 and "#" not in base:
            out.append(f"{base} = {vals[0]}")
        else:
            uniq = set(vals)
            shown = vals[0] + " (all)" if len(uniq) == 1 else " ".join(vals[:maxvals]) + (" ..." if len(vals) > maxvals else "")
            out.append(f"{base} x{len(vals)} = {shown}")
    return "\n".join(out)


if __name__ == "__main__":
    import sys
    print(dump(Acf.load(sys.argv[1]), sys.argv[2] if len(sys.argv) > 2 else ""))
