#!/usr/bin/env python3
"""The Monday housekeeping report (CLAUDE.md Sessions): what the repo carries that nothing uses, in a few lines.

    python3 tools/sweep.py            -> the report
    python3 tools/sweep.py --apply    -> also git-mv every archive candidate to archive/parts/ (commit is the caller's)
    python3 tools/sweep.py --archive-system a,b [--keep x,y] [--apply]
                                      -> a design retired as a whole (Spark, 2 Dec): the dry run lists what moves to archive/ (same paths
                                         under it), --apply git-mvs it (commit is the caller's); SWEEP_WHY=1 adds what named each move.

Archive candidate: a part folder holding only part.stl that nothing draws, names or regenerates. A folder is kept when
  * a live systems/*.assembly.json draws it: a line whose `mesh` is inside it, or a line with no mesh whose `part` (else `id`) is
    it. An id alone is not a use: the box page's seated drones are `box_overseer_<id>` lines drawn from the drone's own folder,
    and a mirrored node is drawn from the folder its `part` names;
  * live code or data names it: any .py/.yml/.md/.html, or a JSON file in a part folder (a generator's result.json or kit.json
    lists what it writes: parts/latch7/make.py writes latch7_* and latch7_ov_* by prefix and names each in its result.json).
    Text in archive/, site/, systems/runtimes.json and in a folder only an archived system draws (its generator's leftovers)
    does not count;
  * a glob in code matches it (a workflow's `git add parts/x_*`);
  * it is `<X>_drawn` or `<X>_room` and parts/<X> is an engine part: tools/import_box.py draws an engine part's drawn faces and
    its room into those two folders until its run's mesh is in.
A folder with a part.py or make.py is never a candidate (a jig or a coupon is printed without an assembly). No engine, no
network: seconds.
"""
import fnmatch, glob, json, os, re, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.chdir(ROOT)
VIEWS = ("_drawn", "_room")                      # tools/import_box.py view(): an engine part's drawn faces and room until its run lands
SHAPES = ("box", "cylinder", "sphere")           # tools/build_site.py placeholder()


def systems():
    out = {}
    for f in sorted(glob.glob("systems/*.assembly.json")):
        try:
            out[f] = json.load(open(f))
        except ValueError:
            print(f"sweep: {f} is not JSON")
    return out


def drawn(a):
    """the part folders an assembly draws"""
    ds = set()
    for p in a.get("parts", []):
        m = p.get("mesh")
        if m:
            g = re.match(r"parts/([^/]+)/", m)
            if g:
                ds.add(g.group(1))
        else:
            ds.add(p.get("part") or p.get("id") or p.get("name"))
    return ds


def code_text(dead_owners):
    fs = [f for f in glob.glob("**/*", recursive=True) if os.path.isfile(f) and not f.startswith(("archive/", "site/"))
          and (f.endswith((".py", ".yml", ".md", ".html")) or (f.startswith("parts/") and f.endswith(".json")))]
    fs += glob.glob(".github/workflows/*.yml")
    fs += [f for f in glob.glob("systems/*.json") if not f.endswith((".assembly.json", "runtimes.json"))]
    fs = [f for f in fs if not (f.startswith("parts/") and f.split("/")[1] in dead_owners)]
    return {f: open(f, errors="ignore").read() for f in fs}


# ---- archive whole systems (2 Dec) -----------------------------------------------------------------------------------------------
def _clean_json(o):
    if isinstance(o, dict):
        return {k: _clean_json(v) for k, v in o.items() if k not in ("note", "why", "archived_note", "retired", "title", "readme", "description")}
    return [_clean_json(x) for x in o] if isinstance(o, list) else o


def _refs(f, t):
    """what a file names, as text to match item names in: a .py file by its imports and its short string constants (not its docstrings,
    comments or prose strings), JSON without its notes, a workflow without its comments, other text as is"""
    import ast
    if f.endswith(".py"):
        try:
            tree = ast.parse(t)
        except SyntaxError:
            return t
        doc = {id(n.body[0].value) for n in ast.walk(tree) if isinstance(n, (ast.Module, ast.FunctionDef, ast.ClassDef)) and n.body
               and isinstance(n.body[0], ast.Expr) and isinstance(getattr(n.body[0], "value", None), ast.Constant)}
        out = []
        for n in ast.walk(tree):
            if isinstance(n, ast.Import):
                out += ["import " + a.name for a in n.names]
            elif isinstance(n, ast.ImportFrom):
                out += [f"from {n.module or ''} import x"] + (["parts/%s.py" % a.name for a in n.names] if n.module in ("parts", "tools") else [])
            elif isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in doc and not (len(n.value) > 80 and n.value.count(" ") >= 4):
                out.append(n.value)
        return "\n".join(out)
    if f.endswith(".json"):
        try:
            return json.dumps(_clean_json(json.loads(t)))
        except ValueError:
            return t
    if f.endswith(".yml"):
        return re.sub(r"(?m)(^|\s)#.*$", "", t)
    return t


def archive_system(names, apply, keep=()):
    """Move retired systems to archive/, each path kept under it, with every part, tool and page only they use.
    Names are systems, or the stem (a * glob too) of a tool, part, page or systems/ folder that only the retired designs used and no
    retired file names in code (a probe sim's folder, a stand's engine parts): a starting point like a system. Never a glob that matches a staying
    system's own parts: what is named here is not a live root. Items: a part folder or lib (parts/<x>), a tool (tools/<x>.*), a systems/ file group (systems/<x>.*) or folder, an artifacts/ page.
    Candidates: what the retired systems name, repeatedly. Live: everything else (the systems that stay, topo/, the workflows, CLAUDE.md, the
    tests, every part and tool outside the candidates) and whatever that names, repeatedly. An already-`archived` system that stays is kept
    as it is (its files, the folders it draws, the tool its `timeline` names) but what its text names keeps nothing; so is an item named
    with --keep (a lib a part outside the retired designs imports: it stays, and what it names stays only if something else names it). README.md, dimensions.md, lights.md, parts-list.md, runtimes.json, fit_table.json, notes, comments and
    docstrings name things without using them: they keep nothing. Moved: the candidates nothing live names, strictly: an import or a short string, not a comment or docstring. Not applied while a live file still names a moved item."""
    S = systems()
    gone = {n for n in names if f"systems/{n}.assembly.json" in S}      # the others are tools, parts, pages or folders named as extra starting points
    extra = set(names) - gone
    files = [f for f in subprocess.check_output(["git", "ls-files"], text=True).splitlines() if f and not f.startswith(("archive/", "site/", "runs/", "print/"))]

    def owner(f):
        p = f.split("/")
        if p[0] == "parts":
            return ("part", re.sub(r"\.py$", "", p[1])) if len(p) > 1 else None
        if p[0] == "tools":
            return ("tool", p[1] if len(p) > 2 else re.sub(r"\.[a-z]+$", "", p[1]))
        if p[0] == "systems":
            return ("sys", p[1] if len(p) > 2 else p[1].split(".")[0])
        if p[0] == "artifacts":
            return ("art", re.sub(r"\.[a-z]+$", "", p[1]))
        return ("core", f)
    own = {}
    for f in files:
        o = owner(f)
        if o:
            own.setdefault(o, []).append(f)
    items = [k for k in own if k[0] != "core"]
    NOTEXT = {"README.md", "topo/README.md", "systems/dimensions.md", "systems/lights.md", "systems/parts-list.md", "systems/runtimes.json", "systems/fit_table.json"}
    cache = {}

    def text(k):
        if k not in cache:
            cache[k] = "\n".join(_refs(f, open(f, errors="ignore").read()) for f in own[k]
                                 if f not in NOTEXT and f.endswith((".py", ".yml", ".md", ".html", ".json"))
                                 and not f.endswith((".appendix.html", ".assembly_check.json", ".check.json", "feedback.md")) and os.path.getsize(f) < 3_000_000)
        return cache[k]

    def pat(k):
        t, n = k; e = re.escape(n)
        if t == "part":
            return re.compile(r"(?<![A-Za-z0-9_])%s(?![A-Za-z0-9_])" % e)
        if t == "tool":
            return re.compile(r"((?m:^%s$)|tools/%s\b|(?<![\w/.])%s\.py|import\s+(?:[\w, ]*,\s*)?%s\b|from\s+%s\s+import|tools\.%s\b|(?<![\w/])%s\.(?:html|json)|[\"']%s[\"'])" % ((e,) * 8))
        if t == "art":
            return re.compile(r"artifacts/%s\b|(?<![\w/])%s\.html" % (e, e))
        return re.compile(r"(systems/%s[./]|(?<![A-Za-z0-9_])%s\.(?:assembly|cage|rod|head|stress|appendix))" % (e, e))
    PAT = {k: pat(k) for k in items}

    def reach(seeds, mute=()):
        seen, why, todo = set(seeds), {}, list(seeds)
        while todo:
            k = todo.pop()
            big = "" if k in mute else text(k)
            fam = set(re.findall(r"parts/([A-Za-z0-9_]{4,}\*[A-Za-z0-9_*]*)", big))
            for k2 in items:
                if k2 not in seen and (PAT[k2].search(big) or (k2[0] == "part" and any(fnmatch.fnmatch(k2[1], g) for g in fam))):
                    seen.add(k2); why[k2] = k; todo.append(k2)
        return seen, why
    cand, why = reach({("sys", n) for n in gone} | {k for k in items if any(fnmatch.fnmatch(k[1], x) for x in extra)})
    flagged = {os.path.basename(f).split(".")[0] for f, a in S.items() if a.get("archived")} - gone       # `archived` systems that stay: kept as they are
    mute = {("sys", n) for n in flagged} | {k for k in items if k[1] in keep}
    for n in flagged:                                                # their files, the folders they draw and their timeline tool are kept, and name nothing else
        a = S[f"systems/{n}.assembly.json"]
        m = re.match(r"tools/(\w+)\.py", a.get("timeline") or "")
        mute |= {("part", d) for d in drawn(a)} | ({("tool", m.group(1))} if m else set())
    live, lwhy = reach(({k for k in own} - cand) | mute, mute)         # everything that is not a candidate, and what it names
    if os.environ.get("SWEEP_LIVE"):
        for k in os.environ["SWEEP_LIVE"].split(","):
            c = [("part", k)]
            while c[-1] in lwhy:
                c.append(lwhy[c[-1]])
            print(" <- ".join(f"{a}:{b}" for a, b in c))
    move = sorted(k for k in cand if k not in live)
    kept = sorted(k for k in cand if k in live and not (k[0] == "sys" and k[1] in gone))
    left = {k: sorted(o[1] for o in live if o not in mute and o != k and PAT[k].search(text(o))) for k in move}
    for t, label in (("sys", "systems"), ("part", "part folders"), ("tool", "tools"), ("art", "artifacts")):
        ks = [k for k in move if k[0] == t]
        print(f"archive {label} ({len(ks)}): {' '.join(k[1] for k in ks) or '-'}")
    unknown = sorted(n for n in extra if not any(fnmatch.fnmatch(k[1], n) for k in items))
    if unknown:
        sys.exit(f"sweep: neither a system nor an item: {' '.join(unknown)}")
    print(f"named by the retired systems and kept, live ({len(kept)}): " + (" ".join(k[1] for k in kept) or "-"))
    if os.environ.get("SWEEP_WHY"):
        for k in move:
            print(f"  {k[0]}:{k[1]} <- {why[k][0]}:{why[k][1]}")
    left = {k: v for k, v in left.items() if v}
    if left:
        print("STOP: a live file still names a moved item: " + "; ".join(f"{k[1]} in {', '.join(v[:3])}" for k, v in left.items()))
    if apply and not left:
        for k in move:
            for f in own[k]:
                os.makedirs(os.path.dirname("archive/" + f), exist_ok=True)
                subprocess.run(["git", "mv", f, "archive/" + f], check=True)
        print(f"moved {sum(len(own[k]) for k in move)} files to archive/ (not committed); add a line to archive/README.md; print_queue.py cancel the open jobs of moved parts; "
              "the retired systems' artifact URLs: " + " ".join(f"{n}={S[f'systems/{n}.assembly.json'].get('artifact')}" for n in sorted(gone)))


def main(apply):
    S = systems()
    live = {f: a for f, a in S.items() if not a.get("archived")}
    use = set().union(*(drawn(a) for a in live.values()))
    dead_owners = set().union(*(drawn(a) for a in S.values() if a.get("archived"))) - use   # folders only an archived system draws
    txt = code_text(dead_owners)
    fam = set()                                   # folder families code writes or reads by name pattern
    for f, t in txt.items():
        if f.endswith(".yml"):                    # a workflow's globs (box.yml git add parts/box_latch7_*), not its push triggers
            fam |= set(re.findall(r"parts/([A-Za-z0-9_]{4,}\*[A-Za-z0-9_*]*)", re.sub(r"(?m)^\s*paths:.*$", "", t)))
        elif f.endswith(".py"):                   # a built name: "scout_motor_" + str(k), f"box_latch7_{pack}_{kind}", parts/latch7_*
            fam |= set(re.findall(r"parts/([A-Za-z0-9_]{4,}\*[A-Za-z0-9_*]*)", t))
            fam |= {a + b + "*" for a, b in re.findall(r'"([a-z][a-z0-9_]{5,}_)"\s*\+|f"([a-z][a-z0-9_]{5,}_)\{', t)}
    redirected = {p["id"] for a in live.values() for p in a.get("parts", []) if p.get("id") and p["id"] not in drawn(dict(parts=[p]))}
    dirs = sorted(d for d in os.listdir("parts") if os.path.isdir(f"parts/{d}"))
    engine = {d for d in dirs if os.path.exists(f"parts/{d}/part.py")}
    cand = []
    for d in dirs:
        if d in use or set(os.listdir(f"parts/{d}")) != {"part.stl"}:
            continue
        if any(d.endswith(v) and d[: -len(v)] in engine for v in VIEWS):
            continue
        if d not in redirected and any(fnmatch.fnmatch(d, g) for g in fam):   # a line drawing id d from another folder: only its name keeps it
            continue
        pat = re.compile(r"\b%s\b" % re.escape(d))
        if not any(pat.search(t) for f, t in txt.items() if not f.startswith(f"parts/{d}/")):
            cand.append(d)
    print(f"archive candidates ({len(cand)}): {' '.join(cand) or '-'}")
    if apply and cand:
        os.makedirs("archive/parts", exist_ok=True)
        for d in cand:
            subprocess.run(["git", "mv", f"parts/{d}", f"archive/parts/{d}"], check=True)
        print(f"  moved {len(cand)} to archive/parts/ (not committed); add a line to archive/README.md saying why")

    scripts = [d for d in sorted(engine) if d not in use and not any(d + v in use for v in VIEWS)]
    print(f"part.py in no assembly ({len(scripts)}): {' '.join(scripts) or '-'}")

    dangling, ph = [], 0
    for f, a in live.items():
        for p in a.get("parts", []):
            src = p.get("part") or p.get("id") or p.get("name")
            if p.get("mesh"):
                ok = os.path.exists(p["mesh"])
            elif any(k in p for k in SHAPES):
                ok = True; ph += 1
            else:
                ok = any(os.path.exists(f"parts/{src}/{x}") for x in ("part.stl", "part.py"))
            if not ok:
                dangling.append(f"{os.path.basename(f).split('.')[0]}:{p.get('id')}" + (f" ({p['mesh']})" if p.get("mesh") else ""))
    print(f"live assembly lines that draw nothing ({len(dangling)}; {ph} placeholder shapes are fine): {' '.join(dangling) or '-'}")
    gone = [p["mesh"] for a in S.values() if a.get("archived") for p in a.get("parts", []) if p.get("mesh") and not os.path.exists(p["mesh"])]
    lost = [m for m in gone if not os.path.exists("archive/" + m)]
    print(f"archived systems (off the page): {' '.join(os.path.basename(f).split('.')[0] for f, a in S.items() if a.get('archived')) or '-'};"
          f" {len(gone) - len(lost)} of their meshes are in archive/, {len(lost)} nowhere{': ' + ' '.join(lost) if lost else ''}")

    refs = re.findall(r"`((?:nox|docs|runs|tools|parts|systems)/[^`\s]+)`", open("systems/dimensions.md").read())
    dead = sorted({p for p in refs if not os.path.exists(p.rstrip("/").split(":")[0])})
    moved = [p for p in dead if os.path.exists("archive/" + p.rstrip("/").split(":")[0])]
    print(f"dimensions.md paths that do not exist: {len(dead)} (nox/, docs/, runs/ and the rest are the old repo, the README says so); "
          f"moved to archive/ ({len(moved)}, point them there): {' '.join(moved) or '-'}")

    n = sum(1 for _ in open("CLAUDE.md"))
    print(f"CLAUDE.md {n} lines" + ("  OVER the 60-line limit: move something into code" if n >= 60 else ""))
    fb = glob.glob("parts/*/feedback.md")
    print(f"feedback.md files: {len(fb)}")

    stl = sorted(((os.path.getsize(f), f) for f in glob.glob("parts/*/part.stl")), reverse=True)
    tot = sum(s for s, _ in stl) / 1e6
    print(f"committed meshes: {len(stl)} part.stl, {tot:.0f} MB; largest: " + ", ".join(f"{f.split('/')[1]} {s / 1e6:.0f} MB" for s, f in stl[:5]))
    rt = json.load(open("systems/runtimes.json")) if os.path.exists("systems/runtimes.json") else {"runs": []}
    print(f"runtimes.json: {len(rt['runs'])} runs, engine {rt.get('engine')}")


if __name__ == "__main__":
    a = sys.argv[1:]
    if "--archive-system" in a:
        archive_system(a[a.index("--archive-system") + 1].split(","), "--apply" in a, a[a.index("--keep") + 1].split(",") if "--keep" in a else ())
    else:
        main("--apply" in a)
