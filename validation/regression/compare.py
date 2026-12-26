"""Does the program still do what it did? Runs an old and the present state of it through the same work and
compares pictures, numbers and saved files.

    python validation/regression/compare.py                 the last commit against the files on disk
    python validation/regression/compare.py v0.4.0          a tag or another commit against them
    python validation/regression/compare.py old.exe --new new.exe
    ... --quick                                             two minutes instead of ten
    ... --only window,film                                  parts by name: shot, scene, window, pages, film
    ... --only rocket                                       or everything with this word in its name

Whatever differs is done again by the old program, up to six times. If that differs from itself in the same place, the line says
"unsteady" and does not count. If it differs from itself in the same picture but elsewhere, DirectX 12 decides: through Vulkan the last
digits of the flow wander now and then on NVIDIA cards, through DirectX 12 they never did. Pictures of every difference (old, new, where) go to target/regression/differences.

Needs Pillow, a graphics card and, for the films, ffmpeg. It opens windows; leave them alone. One run at a time.
"""

import argparse, io, json, os, shutil, subprocess, sys, tarfile, time
from pathlib import Path
from PIL import Image, ImageChops

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
TARGET = Path(os.environ.get("CARGO_TARGET_DIR") or ROOT / "target")
WORK = TARGET / "regression"
RUN = WORK / "run"  # both programs write here, so that paths in their messages are equal
DATA = (ROOT / "crates/geom/tests/data").as_posix()
SCENES = HERE / "scenes"
EXE = ".exe" if os.name == "nt" else ""

PRESETS = "wing delta winglet airliner sailplane car sphere cylinder propeller propeller_wing windmill helicopter rocket neko flap_demo".split()
QUICK = {"shot wing", "shot helicopter", "shot rocket", "shot car", "scene v0.4.0-sailplane", "window wing", "window rocket", "pages rotor"}
# These say how long something took.
TIMINGS = {"fps", "build_ms", "analysis_ms", "ms", "solver_step_ms", "draws"}
# The same on the Tunnel tab: steps per frame and milliseconds per step, right-aligned above the status bar.
TIMED_JOBS, TIMED_PICTURE, TIMED_AREA = "window", "3.png", (200, 780, 275, 865)
# Something that happens in every second run stays unseen in six with a chance of 1 to 64.
REPEATS = 6
# Slower to start, and it stores the flow in 32 bits, so it only settles what Vulkan cannot repeat.
STEADY = ["--backend", "dx12"]
NEAR = 12  # pixels around a place where the old program differs from itself


# ---- the two programs ----

def build(source, name, target=TARGET):
    print(f"building {name} ...", flush=True)
    env = {**os.environ, "CARGO_TARGET_DIR": str(target)}
    subprocess.run(["cargo", "build", "--release", "--locked", "-q", "-p", "kutta3d"], cwd=source, env=env, check=True)
    exe = WORK / (name + EXE)
    shutil.copyfile(target / "release" / ("kutta3d" + EXE), exe)
    exe.chmod(0o755)
    return exe


def old_program(what):
    if Path(what).is_file():
        return Path(what).resolve()
    git = lambda *a: subprocess.run(["git", *a], cwd=ROOT, capture_output=True, check=True).stdout
    commit = git("rev-parse", "--short=10", what + "^{commit}").decode().strip()
    exe = WORK / (commit + EXE)
    if not exe.exists():
        source = WORK / ("source-" + commit)
        shutil.rmtree(source, ignore_errors=True)
        with tarfile.open(fileobj=io.BytesIO(git("archive", commit))) as t:
            t.extractall(source, filter="data")
        # Cargo goes by the age of the files. Those of a commit are older than what was built last, and in the folder of the
        # present state it would link the present crates into the old program.
        for file in source.rglob("*"):
            os.utime(file)
        build(source, commit, WORK / "target")
        shutil.rmtree(source)
    return exe


# ---- the work ----

def window(preset, turkish):
    t = lambda tr, en: tr if turkish else en
    steps = "; ".join(["key N"] * 40)
    return [
        "key Space", "ready", steps, "wait 0.6", "ready", "state", "shot {}/1.png",
        f"click @{t('Görünüm', 'View')}", "wait 0.3", "shot {}/2.png", f"click @{t('Görünüm', 'View')}", f"click @{t('Tünel', 'Tunnel')}", "wait 0.3", "shot {}/3.png",
        f"click @{t('Tünel', 'Tunnel')}", f"click @{t('Ayrıntılar', 'Details')}", "alpha 7", "ready", steps, "key A", "wait 0.6", "ready", "state", "shot {}/4.png", "key A",
        "click @model", "key W", "key V", "key L", "wait 0.5", "click @more menu", "wait 0.3", f"click @{t('Zaman çizelgesi', 'Timeline')}", "wait 0.3", "key Escape", "wait 0.3", "shot {}/5.png",
        "key ctrl+D", "wait 0.5", "ready", "state", "key ctrl+Z", "wait 0.5", "ready", "key ctrl+Z", "wait 0.5", "ready", "state",
        "save {}/scene.k3d", "wait 0.5", "shot {}/6.png", "speed 23", "wait 0.5", "ready", "key N", "wait 0.3", "state", "shot {}/7.png",
    ]


def pages():
    """Parts of the interface that only some models have."""
    n = lambda k: "; ".join(["key N"] * k)
    start = ["key Space", "ready", n(40), "wait 0.6", "ready"]
    layers = 'view {"lattice": {"forces": true, "span": true, "downwash": true, "transition": true, "points": true, "friction": true}, "arrows": {"show": true}}'
    settle = ["wait 0.6", "ready"]
    return {
        "analysis": ("wing", "tr", start + [
            layers, *settle, "shot {}/1.png", "key A", "wait 0.6", "click @Denge ve stabilite", *settle, "click @Kesit", *settle, "shot {}/2.png",
            "click @Açıklık dağılımı", *settle, "shot {}/3.png", "click @Stabilite", *settle, "shot {}/4.png", "click @Kanat", *settle,
            "click @Bu eğriyi sakla", "alpha 3", *settle, "click @Dışa aktar", "wait 0.5", "shot {}/5.png", "key Escape", "key A", "state", "save {}/scene.k3d"]),
        "stations": ("sailplane", "en", start + [
            "key A", *settle, "shot {}/1.png", "click @Section", *settle, "shot {}/2.png", "click @Span loads", *settle, "shot {}/3.png",
            "click @Stability", *settle, "shot {}/4.png", "key A", "click @station 1 row", *settle, "shot {}/5.png", "state", "save {}/scene.k3d"]),
        "section": ("wing", "tr", start + [
            "click @Düzenle", *settle, "shot {}/1.png", "click @Kesiti değiştir", "wait 0.7", "drag 30 0 @Flap açısı", *settle, "shot {}/2.png",
            "click @node 3", "wait 0.3", "click @Köşe yap", *settle, "shot {}/3.png", "click @Yumuşat", *settle, "key Delete", *settle, "state", "shot {}/4.png",
            "key ctrl+Z", *settle, "click @naca field", "key ctrl+A", "text 9999", "key Enter", "wait 0.5", "shot {}/5.png", "state", "save {}/scene.k3d"]),
        "beside": ("winglet", "tr", start + [
            "key C", *settle, "click @naca field", "wait 0.2", "key ctrl+A", "text 4412", "key Enter", *settle, n(40), *settle, "shot {}/1.png", "state",
            "swap", *settle, n(10), *settle, "shot {}/2.png", "state", "key C", *settle, "shot {}/3.png", "state", "save {}/scene.k3d"]),
        "rotor": ("helicopter", "en", start + [
            "key A", *settle, "shot {}/1.png", "speed 30", *settle, "shot {}/2.png", "click @Keep this curve", "wait 0.5", "key A", n(20), *settle,
            "shot {}/3.png", "state", "click @Details", "wait 0.5", "shot {}/4.png", "key V", "key V", "key V", n(4), "wait 0.5", "shot {}/5.png", "save {}/scene.k3d"]),
        "propeller": ("propeller", "tr", start + [
            "key A", *settle, "shot {}/1.png", "speed 0", *settle, "shot {}/2.png", "key A", n(20), *settle, "shot {}/3.png", "state",
            "click @Helikopter rotoru", *settle, "shot {}/4.png", "key ctrl+Z", *settle, "shot {}/5.png", "state", "save {}/scene.k3d"]),
        "rocket": ("rocket", "tr", start + [
            "click @Ayrıntılar", "wait 0.5", "click @Marj–α", "wait 0.5", "shot {}/1.png", "click @CL–α", "wait 0.5", "shot {}/2.png", "speed 260", *settle, "shot {}/3.png",
            "speed 290", *settle, "shot {}/4.png", "click @Koni", *settle, "state", "shot {}/5.png", "save {}/scene.k3d"]),
        "start": ("wing", "tr", start + [
            "click @logo", "wait 0.5", "shot {}/1.png", "click @start 2", *settle, "shot {}/2.png", "click @subject menu", "wait 0.3", "shot {}/3.png", "key Escape",
            "click @layers menu", "wait 0.3", "shot {}/4.png", "key Escape", "click @Konum ve yön", "click @Sahne", "wait 0.3", "shot {}/5.png", "state"]),
        "imports": ("wing", "tr", start + [
            f"import {DATA}/car.svg", *settle, "shot {}/1.png", "state", f"import {DATA}/missing.stl", "wait 0.6", "shot {}/2.png", "key ctrl+D", *settle,
            f"import {DATA}/flap.afoil", *settle, "shot {}/3.png", "state", "key Escape", "load wing", *settle,
            f"import {(SCENES / 'half-wing-by-hand.k3d').as_posix()}", *settle, "shot {}/4.png", "state", "save {}/scene.k3d"]),
    }


def jobs():
    """Name of every job and the command lines that it takes."""
    out = RUN.as_posix()
    script = lambda commands: "; ".join([*commands, "quit"]).replace("{}", out)
    size = ["--cells", "3", "--size", "1500x900"]
    for p in PRESETS:
        yield f"shot {p}", [["--preset", p, "--cells", "3", "--size", "1000x600", "--seconds", "1", "--shot", f"{out}/1.png"]]
    for f in sorted(SCENES.glob("*.k3d")):
        yield f"scene {f.stem}", [["--scene", f.as_posix(), "--lang", "en", "--cells", "1", "--size", "1200x800", "--script",
                                  script(["key Space", "ready", "state", "shot {}/1.png", "save {}/scene.k3d"])]]
    for i, p in enumerate("wing airliner sailplane propeller_wing helicopter rocket car sphere".split()):
        yield f"window {p}", [["--preset", p, "--lang", "en" if i % 2 else "tr", *size, "--script", script(window(p, i % 2 == 0))]]
    for name, (preset, lang, commands) in pages().items():
        yield f"pages {name}", [["--preset", preset, "--lang", lang, *size, "--script", script(commands)]]
    plan = ["--film", (HERE / "films.json").as_posix(), "--out", out]
    yield "film", [plan, [*plan, "--still", "0.3", "--only", "a,b,c,d"]]


# ---- what a run leaves behind ----

def clean(x):
    if isinstance(x, dict):
        return {k: clean(v) for k, v in x.items() if k not in TIMINGS}
    return [clean(v) for v in x] if isinstance(x, list) else x


def line(text):
    if text.startswith("{"):
        return clean(json.loads(text))
    return text.rsplit(" in ", 1)[0] if text.endswith(" s") else text


def run(exe, name, commands):
    """Everything that can be compared: {what: value}."""
    shutil.rmtree(RUN, ignore_errors=True)
    RUN.mkdir(parents=True)
    found = {}
    for i, c in enumerate(commands):
        r = subprocess.run([str(exe), *c], capture_output=True, text=True, encoding="utf8", timeout=300)
        found[f"exit code {i}"] = r.returncode
        found[f"messages {i}"] = r.stderr.strip()
        for k, l in enumerate(r.stdout.splitlines()):
            found[f"output {i}.{k}"] = line(l)
    for f in sorted(RUN.iterdir()):
        found[f.name] = Image.open(io.BytesIO(f.read_bytes())).convert("RGB") if f.suffix == ".png" else f.read_bytes()
    if name.startswith(TIMED_JOBS) and TIMED_PICTURE in found:
        found[TIMED_PICTURE].paste(0, TIMED_AREA)
    return found


def differences(a, b, path=""):
    """[(place, what)]; for a picture the place is (name, rectangle, largest difference)."""
    if isinstance(a, Image.Image) and isinstance(b, Image.Image):
        if a.size != b.size:
            return [(path, f"{a.size} / {b.size}")]
        d = ImageChops.difference(a, b)
        box = d.getbbox()
        return [] if box is None else [((path, box), f"at {box}, up to {max(m for _, m in d.getextrema())} of 255")]
    if isinstance(a, dict) and isinstance(b, dict):
        return [d for k in sorted(a.keys() | b.keys()) for d in differences(a.get(k), b.get(k), f"{path}.{k}" if path else k)]
    if isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        return [d for i in range(len(a)) for d in differences(a[i], b[i], f"{path}[{i}]")]
    if a == b:
        return []
    short = lambda v: "missing" if v is None else f"{len(v)} bytes" if isinstance(v, bytes) else str(v)[:70]
    return [(path, f"{short(a)} / {short(b)}")]


def is_known(place, unsteady):
    """The old program differs from itself there."""
    if isinstance(place, str):
        return place in unsteady
    name, box = place
    for other in unsteady:
        if not isinstance(other, str) and other[0] == name:
            b = other[1]
            if box[0] >= b[0] - NEAR and box[1] >= b[1] - NEAR and box[2] <= b[2] + NEAR and box[3] <= b[3] + NEAR:
                return True
    return False


def name_of(place):
    return place if isinstance(place, str) else place[0]


def same_on_dx12(old, new, name, commands):
    if os.name != "nt":
        return False
    a, b = (run(exe, name, [[*STEADY, *c] for c in commands]) for exe in (old, new))
    return a["exit code 0"] == 0 and not differences(a, b)


def keep_pictures(name, found, a, b):
    for place, _ in found:
        if isinstance(place, str):
            continue
        p, q = a[place[0]], b[place[0]]
        where = ImageChops.difference(p, q).point(lambda v: min(255, v * 8))
        all_ = Image.new("RGB", (p.width * 3, p.height))
        for i, x in enumerate((p, q, where)):
            all_.paste(x, (i * p.width, 0))
        folder = WORK / "differences"
        folder.mkdir(exist_ok=True)
        all_.save(folder / f"{name.replace(' ', '-')}-{place[0]}")


def main():
    sys.stdout.reconfigure(encoding="utf8")
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("old", nargs="?", default="HEAD", help="commit, tag or program file")
    p.add_argument("--new", help="program file; without it the files on disk are built")
    p.add_argument("--quick", action="store_true")
    p.add_argument("--only", default="", help="words, separated by commas")
    o = p.parse_args()
    WORK.mkdir(parents=True, exist_ok=True)
    shutil.rmtree(WORK / "differences", ignore_errors=True)
    old = old_program(o.old)
    new = Path(o.new).resolve() if o.new else build(ROOT, "present")
    words = [w for w in o.only.split(",") if w]
    chosen = [(n, c) for n, c in jobs() if (not o.quick or n in QUICK) and (not words or any(w in n for w in words))]
    if not chosen:
        sys.exit("nothing has such a name")
    start, bad, unsteady = time.time(), [], []
    for name, commands in chosen:
        a, b = run(old, name, commands), run(new, name, commands)
        found = differences(a, b)
        empty = not any(k.startswith("output") for k in a) or a["exit code 0"] != 0
        verdict = "same"
        if found:
            own, real = [], found
            for _ in range(REPEATS):
                own += [place for place, _ in differences(a, run(old, name, commands))]
                real = [f for f in found if not is_known(f[0], own)]
                if not real:
                    break
            verdict = "unsteady"
            if real:
                wanders = {name_of(f[0]) for f in real} <= {name_of(place) for place in own}
                if wanders and same_on_dx12(old, new, name, commands):
                    verdict, real = "unsteady, but the same through DirectX 12", []
                else:
                    verdict = "DIFFERENT"
            (bad if real else unsteady).append(name)
            found = real or found
            keep_pictures(name, found, a, b)
        elif empty:
            # Two programs that both fail are equal too.
            verdict = "FAILED in both: " + a["messages 0"][:200]
            bad.append(name)
        print(f"{name:32} {verdict}", flush=True)
        for place, what in found[:8]:
            print(f"    {name_of(place)}: {what}", flush=True)
    print(f"\n{len(chosen)} jobs in {(time.time() - start) / 60:.0f} minutes, {len(bad)} different, {len(unsteady)} unsteady")
    if bad or unsteady:
        print(f"pictures: {WORK / 'differences'}")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
