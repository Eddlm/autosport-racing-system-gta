# const_reference_census.py — count references per class-level const in src/ (0 = dead, 1 = single-use).
# Run: py docs/const_reference_census.py   (writes docs/working/const-census.json)
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "src"
OUT = ROOT / "docs" / "working" / "const-census.json"
CONTROL = {"if", "for", "foreach", "while", "switch", "catch", "using", "lock", "return", "sizeof", "typeof"}


def strip_code(text):
    """Blank comments and string/char literal contents, preserving length and newlines.

    Interpolation holes {$code} keep their code. Handles regular, verbatim and
    interpolated strings; C# 7.3 has no raw strings.
    """
    out = list(text)
    n = len(text)

    def blank(a, b):
        for k in range(a, b):
            if out[k] != "\n":
                out[k] = " "

    i = 0
    while i < n:
        c = text[i]
        two = text[i:i + 2]
        if two == "//":
            j = text.find("\n", i)
            j = n if j < 0 else j
            blank(i, j)
            i = j
            continue
        if two == "/*":
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            blank(i, j)
            i = j
            continue
        # string start: optional prefixes $, @, $@
        verbatim = False
        interp = False
        start = None
        if c == '"':
            start = i
        elif c == "@" and text[i + 1:i + 2] == '"':
            start, verbatim = i, True
        elif c == "$" and text[i + 1:i + 2] == '"':
            start, interp = i, True
        elif c == "$" and text[i + 1:i + 3] == '@"':
            start, verbatim, interp = i, True, True
        elif c == "@" and text[i + 1:i + 3] == '$"':
            start, verbatim, interp = i, True, True
        if start is not None:
            q = text.find('"', start)
            j = q + 1
            if verbatim:
                while j < n:
                    if text[j] == '"':
                        if text[j + 1:j + 2] == '"':
                            j += 2
                            continue
                        j += 1
                        break
                    j += 1
                if not interp:
                    blank(start, j)
                    i = j
                    continue
                # interpolated verbatim: blank literal parts, keep holes
                k = q + 1
                seg = q + 1
                while k < j:
                    if text[k] == "{":
                        if text[k + 1:k + 2] == "{":
                            k += 2
                            continue
                        blank(seg, k)
                        depth = 1
                        k += 1
                        while k < j and depth:
                            if text[k] == "{":
                                depth += 1
                            elif text[k] == "}":
                                depth -= 1
                                if depth == 0:
                                    break
                            k += 1
                        k += 1
                        seg = k
                        continue
                    k += 1
                blank(seg, j)
                i = j
                continue
            else:
                while j < n:
                    if text[j] == "\\":
                        j += 2
                        continue
                    if interp and text[j] == "{":
                        if text[j + 1:j + 2] == "{":
                            j += 2
                            continue
                        blank(start, j)
                        depth = 1
                        j += 1
                        hole_start = j
                        while j < n and depth:
                            if text[j] == '"':
                                # nested string inside hole: blank it by recursion-free skip
                                j += 1
                                while j < n and text[j] != '"':
                                    if text[j] == "\\":
                                        j += 1
                                    j += 1
                            elif text[j] == "{":
                                depth += 1
                            elif text[j] == "}":
                                depth -= 1
                                if depth == 0:
                                    break
                            j += 1
                        j += 1
                        start = j - 1  # resume blanking from after hole
                        # continue scanning string remainder with start marker moved
                        # fallthrough loop keeps consuming until closing quote
                        # (blank from start is done at close for the tail segment)
                        seg_start = j
                        while j < n and text[j] != '"':
                            if text[j] == "\\":
                                j += 2
                                continue
                            if text[j] == "{" and text[j + 1:j + 2] != "{":
                                break
                            j += 1
                        blank(seg_start, j)
                        if j < n and text[j] == '"':
                            j += 1
                            start = i  # prevent double handling below
                            i = j
                            break
                        # another hole follows; loop via outer while by resetting i
                        i = j
                        # re-enter string handling is complex; treat remainder as code
                        # (identifiers there are literal text — rare, flagged limitation)
                        break
                    if text[j] == '"':
                        j += 1
                        break
                    j += 1
                else:
                    pass
                blank(start, j)
                i = j
                continue
        if c == "'":
            j = i + 1
            while j < n and text[j] != "'":
                if text[j] == "\\":
                    j += 1
                j += 1
            j = min(j + 1, n)
            blank(i, j)
            i = j
            continue
        i += 1
    return "".join(out)


def brace_match(text, open_idx):
    depth = 0
    for k in range(open_idx, len(text)):
        if text[k] == "{":
            depth += 1
        elif text[k] == "}":
            depth -= 1
            if depth == 0:
                return k
    return len(text) - 1


def depth_array(text):
    depth = [0] * (len(text) + 1)
    d = 0
    for i, ch in enumerate(text):
        depth[i] = d
        if ch == "{":
            d += 1
        elif ch == "}":
            d -= 1
    depth[len(text)] = d
    return depth


def line_of(text, idx):
    return text.count("\n", 0, idx) + 1


def split_top_commas(segment):
    parts, depth, last = [], 0, 0
    for i, ch in enumerate(segment):
        if ch in "([":
            depth += 1
        elif ch in ")]":
            depth -= 1
        elif ch == "," and depth == 0:
            parts.append((last, i))
            last = i + 1
    parts.append((last, len(segment)))
    return parts


def method_scopes(clean, orig_lines):
    """Approximate method scopes: name( params ) { ... } -> (start, end, name)."""
    scopes = []
    for m in re.finditer(r"\b(\w+)\s*\(", clean):
        name = m.group(1)
        if name in CONTROL:
            continue
        # find closing paren
        depth = 0
        j = m.end() - 1
        ok = False
        while j < len(clean) and j < m.end() + 4000:
            if clean[j] == "(":
                depth += 1
            elif clean[j] == ")":
                depth -= 1
                if depth == 0:
                    ok = True
                    break
            j += 1
        if not ok:
            continue
        k = j + 1
        while k < len(clean) and clean[k] not in "{;=":
            k += 1
        if clean[k:k + 2] == "=>":
            semi = clean.find(";", k)
            if semi > 0:
                scopes.append((k, semi, name))
            continue
        if k >= len(clean) or clean[k] != "{":
            continue
        # must look like a declaration: keyword/type before name on the way back
        back = clean[max(0, m.start() - 120):m.start()]
        if not re.search(r"(public|private|protected|internal|static|void|float|bool|int|string|double|Vector3|IEnumerator|Task|override|virtual|async|sealed)\W*$", back.strip() + " "):
            # accept if an identifier (return type) directly precedes
            if not re.search(r"[\w<>\[\]?]+\s*$", back):
                continue
        end = brace_match(clean, k)
        scopes.append((k, end, name))
    return scopes


def short(path):
    return path.replace("\\", "/").removeprefix("src/")


def cell(text):
    return text.replace("|", "\\|").replace("\n", " ")[:70]


def write_inventory(decls):
    dead = [d for d in decls if d["refCount"] == 0]
    cand = []
    for d in decls:
        if d["refCount"] == 1:
            cand.append(d)
        elif d["refCount"] == 2 and len(d["refs"]) == 2 and d["refs"][0]["file"] == d["refs"][1]["file"] and d["refs"][0]["line"] == d["refs"][1]["line"]:
            cand.append(d)
    clusters = {}
    for d in cand:
        key = (d["refs"][0]["file"], d["refs"][0]["method"])
        clusters.setdefault(key, []).append(d)
    nonmethod = {k: v for k, v in clusters.items() if k[1] in ("class-body", "non-method")}
    for k in nonmethod:
        del clusters[k]
    families = {k: v for k, v in clusters.items() if len(v) >= 3}
    pairs = {k: v for k, v in clusters.items() if len(v) == 2}
    singles = [d for k, v in clusters.items() if len(v) == 1 for d in v]

    def row(d, with_method=False):
        r = d["refs"][0] if d["refs"] else None
        occ = d["refCount"]
        use = f"{short(r['file'])}:{r['line']}" if r else "-"
        if occ == 2:
            use += " †"
        meth = f" | {r['method']}" if (with_method and r) else ""
        return (f"| `{d['name']}` | {short(d['file'])}:{d['line']} | `{cell(d['init'])}` "
                f"| {use}{meth} | {d['visibility'][:3]} |")

    out = ROOT / "docs" / "working" / "CONSTANTS-SINGLE-REFERENCE-INVENTORY.md"
    preserved_order = None
    if out.exists():
        existing = out.read_text(encoding="utf-8").splitlines()
        try:
            start = existing.index("## Proposed case order") + 1
            end = next(i for i in range(start, len(existing)) if existing[i].startswith("## "))
            body = existing[start:end]
            if any(line.strip() for line in body) and not any("TODO-AGENT" in line for line in body):
                preserved_order = body
        except (ValueError, StopIteration):
            pass

    lines = []
    lines.append("# Inventory — single-reference constants (move-to-method candidates)")
    lines.append("")
    lines.append("Snapshot: __HEAD__ — fill in the commit and dirty state at generation time before relying on line numbers.")
    lines.append("")
    lines.append("Generated by `docs/const_reference_census.py` (data: `docs/working/const-census.json`). "
                 "A reference is a textual occurrence outside comments/strings in `src/`, counted per declaring class "
                 "(qualified `Class.Name` uses from other classes included). 'Single-reference' here means one use site: "
                 "either one occurrence, or two occurrences on the same line (†, typically a comparison plus its log line). "
                 "Multi-site constants are excluded from this inventory. Static `readonly` fields are out of scope (not compile-time constants).")
    lines.append("")
    lines.append("## Proposed case order")
    lines.append("")
    if preserved_order:
        lines.extend(preserved_order)
    else:
        lines.append("TODO-AGENT")
    lines.append("")
    lines.append(f"## Dead constants — zero references ({len(dead)})")
    lines.append("")
    lines.append("| Constant | Declared | Init | Vis |")
    lines.append("|---|---|---|---|")
    for d in sorted(dead, key=lambda x: (x["file"], x["line"])):
        lines.append(f"| `{d['name']}` | {short(d['file'])}:{d['line']} | `{cell(d['init'])}` | {d['visibility'][:3]} |")
    lines.append("")
    if nonmethod:
        total_nm = sum(len(v) for v in nonmethod.values())
        lines.append(f"## Not in a method — class-body uses ({total_nm} constants, cannot move as-is)")
        lines.append("")
        lines.append("| Constant | Declared | Init | Sole use | Context | Vis |")
        lines.append("|---|---|---|---|---|---|")
        for (f, m), members in sorted(nonmethod.items()):
            for d in members:
                lines.append(row(d, with_method=True))
        lines.append("")
    lines.append(f"## Families — three or more candidates used by one method ({len(families)} methods, {sum(len(v) for v in families.values())} constants)")
    lines.append("")
    for (f, m), members in sorted(families.items(), key=lambda kv: (-len(kv[1]), kv[0][0], kv[0][1])):
        lines.append(f"### {short(f)} — `{m}` ({len(members)})")
        lines.append("")
        lines.append("| Constant | Declared | Init | Sole use | Vis |")
        lines.append("|---|---|---|---|---|")
        for d in sorted(members, key=lambda x: x["refs"][0]["line"]):
            lines.append(row(d))
        lines.append("")
    lines.append(f"## Pairs — two candidates used by one method ({len(pairs)} methods, {sum(len(v) for v in pairs.values())} constants)")
    lines.append("")
    lines.append("| Constant | Declared | Init | Sole use | Method | Vis |")
    lines.append("|---|---|---|---|---|---|")
    for (f, m), members in sorted(pairs.items(), key=lambda kv: (kv[0][0], kv[0][1])):
        for d in members:
            lines.append(row(d, with_method=True))
    lines.append("")
    lines.append(f"## Singletons — one candidate per method ({len(singles)} constants)")
    lines.append("")
    lines.append("| Constant | Declared | Init | Sole use | Method | Vis |")
    lines.append("|---|---|---|---|---|---|")
    for d in sorted(singles, key=lambda x: (x["class"], x["file"], x["line"])):
        lines.append(row(d, with_method=True))
    lines.append("")
    out = ROOT / "docs" / "working" / "CONSTANTS-SINGLE-REFERENCE-INVENTORY.md"
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"inventory: {len(cand)} candidates ({len(dead)} dead) -> {out.relative_to(ROOT)}")


def main():
    files = sorted(SRC.rglob("*.cs"))
    data = {}  # path -> dict(orig, clean, lines_orig, classes, methods, depth)
    class_files = {}  # class name -> set of paths
    for p in files:
        orig = p.read_text(encoding="utf-8-sig", errors="replace")
        clean = strip_code(orig)
        classes = []
        for m in re.finditer(r"\b(?:class|struct)\s+(\w+)", clean):
            brace = clean.find("{", m.end())
            if brace < 0:
                continue
            # ensure this brace belongs to the type (no ; before it)
            if ";" in clean[m.end():brace]:
                continue
            end = brace_match(clean, brace)
            classes.append({"name": m.group(1), "open": brace, "close": end})
            class_files.setdefault(m.group(1), set()).add(p)
        data[p] = {
            "orig": orig,
            "clean": clean,
            "lines": orig.splitlines(),
            "classes": classes,
            "methods": method_scopes(clean, orig.splitlines()),
            "depth": depth_array(clean),
            "rel": str(p.relative_to(ROOT)),
        }

    def enclosing_class(p, idx):
        best = None
        for c in data[p]["classes"]:
            if c["open"] <= idx <= c["close"]:
                if best is None or (c["close"] - c["open"]) < (best["close"] - best["open"]):
                    best = c
        return best

    def enclosing_method(p, idx):
        best = None
        for (s, e, name) in data[p]["methods"]:
            if s <= idx <= e:
                if best is None or (e - s) < (best[1] - best[0]):
                    best = (s, e, name)
        if best:
            return best[2]
        cls = enclosing_class(p, idx)
        if cls is not None and data[p]["depth"][idx] == data[p]["depth"][cls["open"]] + 1:
            return "class-body"
        return "non-method"

    decls = []
    for p in files:
        d = data[p]
        clean = d["clean"]
        for m in re.finditer(r"\bconst\b([^;{}]*);", clean, re.S):
            seg_start = m.start(1)
            segment = m.group(1)
            cls = enclosing_class(p, m.start())
            if cls is None:
                continue
            class_depth = d["depth"][cls["open"]] + 1
            if d["depth"][m.start()] != class_depth:
                continue  # local const inside a method body
            # visibility from modifiers before the const keyword
            back_start = max(clean.rfind(";", 0, m.start()), clean.rfind("{", 0, m.start()), clean.rfind("}", 0, m.start())) + 1
            back = clean[back_start:m.start()]
            vis = "public" if re.search(r"\bpublic\b", back) else (
                "internal" if re.search(r"\binternal\b", back) else "private")
            for (a, b) in split_top_commas(segment):
                part = segment[a:b]
                eq = part.find("=")
                left = part if eq < 0 else part[:eq]
                names = re.findall(r"\b(\w+)\b", left)
                if not names:
                    continue
                name = names[-1]
                name_idx = seg_start + a + left.rfind(name)
                init = d["orig"][seg_start + a + (eq + 1 if eq >= 0 else len(part)):seg_start + b].strip() if eq >= 0 else ""
                decls.append({
                    "name": name,
                    "class": cls["name"],
                    "file": d["rel"],
                    "line": line_of(d["orig"], m.start()),
                    "name_index": name_idx,
                    "path": p,
                    "visibility": vis,
                    "init": re.sub(r"\s+", " ", init)[:90],
                })

    # reference counting
    for decl in decls:
        name, cls, p = decl["name"], decl["class"], decl["path"]
        refs = []
        own_files = class_files.get(cls, {p})
        pat = re.compile(r"\b" + re.escape(name) + r"\b")
        for q in files:
            dq = data[q]
            if q in own_files:
                for mm in pat.finditer(dq["clean"]):
                    if q == p and mm.start() == decl["name_index"]:
                        continue
                    ln = line_of(dq["orig"], mm.start())
                    refs.append({
                        "file": dq["rel"], "line": ln,
                        "method": enclosing_method(q, mm.start()),
                        "text": dq["lines"][ln - 1].strip()[:160] if ln - 1 < len(dq["lines"]) else "",
                    })
            else:
                qpat = re.compile(r"\b" + re.escape(cls) + r"\s*\.\s*" + re.escape(name) + r"\b")
                for mm in qpat.finditer(dq["clean"]):
                    ln = line_of(dq["orig"], mm.start())
                    refs.append({
                        "file": dq["rel"], "line": ln,
                        "method": enclosing_method(q, mm.start()),
                        "text": dq["lines"][ln - 1].strip()[:160] if ln - 1 < len(dq["lines"]) else "",
                    })
        decl.pop("name_index")
        decl.pop("path")
        decl["refCount"] = len(refs)
        decl["refs"] = refs

    name_counts = {}
    for d in decls:
        name_counts[d["name"]] = name_counts.get(d["name"], 0) + 1
    for d in decls:
        d["nameCollisions"] = name_counts[d["name"]]

    decls.sort(key=lambda d: (d["refCount"], d["file"], d["line"]))
    OUT.write_text(json.dumps(decls, indent=1), encoding="utf-8")
    write_inventory(decls)
    total = len(decls)
    zero = [d for d in decls if d["refCount"] == 0]
    one = [d for d in decls if d["refCount"] == 1]
    print(f"class-level consts: {total}")
    print(f"zero refs (dead): {len(zero)}")
    print(f"one ref: {len(one)}")
    print(f"two or more: {total - len(zero) - len(one)}")
    coll = sorted({d['name'] for d in decls if d['nameCollisions'] > 1})
    print(f"name collisions (declared >1x): {len(coll)}: {', '.join(coll[:30])}")
    print(f"wrote {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    sys.exit(main())
