#!/usr/bin/env python3
"""
Step through detector overlay images and label each one yes/no:
"did the detector pick the correct object?"

Layout expected (as in vision_eval_overlays.zip):
    <root>/<MODEL>/<scenario>/shot_XX/primary_left.jpg
                                      primary_right.jpg  (triangulation only)
where MODEL is a folder like  triangulation__yolo_world  or
stereo-net__grounding_dino__rt_igevpp.

Triangulation shots have a left/right image pair. Both images are shown side by side in
one window and the pair gets ONE label, which makes it comparable to a stereo-net shot
(one image, one label); in the CSV such a row has image = "pair". If you would rather
judge the left and right image separately (two prompts per shot), use --per-image: the
pair is still shown, with a green frame around the image the current prompt is about,
and rows are stored as image = "left" / "right". Labels made in one mode are ignored
(but kept in the file) while running in the other.

You answer with a single keypress, either in the IMAGE WINDOW (click it first so it
has focus) or right in the TERMINAL where the script is running - whichever is
more convenient. No Enter needed, and Enter never counts as an answer:
    y = correct object picked      n = wrong object
    s = skip this image            q = quit (closing the window also quits)
    b = go back and revisit the previous image (press b again to keep going back;
        after fixing, you return to where you were). Also works from a checkpoint.
    t = skip the rest of this target (within the current model) and move on
    m = skip the rest of this model and move on to the next one
Any other key, including Enter, is ignored.

One CSV per model
-----------------
Labels are written inside the eval folder, in labels/ beside vision_eval_overlays/.
The default follows the overlay source, so an eval folder such as
data/vision/vision_eval_<timestamp>_seed_<seed>/ gets
data/vision/vision_eval_<timestamp>_seed_<seed>/labels/ with one file per model,
e.g. labels/triangulation__yolo_world.csv, plus labels/summary.csv and
labels/summary_by_target.csv. Pass -o DIR to put them elsewhere. Images are shown
model by model, and within a model target by target (the target object is the
start of the scenario name, e.g. white_bottle_d0p5_op0 -> white_bottle). When every
image of a target has been labelled you get a CHECKPOINT screen with that target's
totals; when every image of a model has been labelled you get one with the model's
totals and a per-target breakdown. Press c to go on or q to stop there.

Skipping targets / models: press t to skip the rest of the current target in this
model, or m to skip the rest of the current model (those images stay unlabelled; you
are offered them again next run, and no checkpoint is shown for what you skipped).
To leave things out for good, pass --skip-target NAME and/or --skip-model TEXT (both
repeatable), e.g. --skip-target none --skip-model grounding_dino; they are then
ignored everywhere (not shown, not counted in totals or summaries).

Usage:
    python scripts/review_vision_overlays.py vision_eval_overlays.zip
    python scripts/review_vision_overlays.py vision_eval_overlays/ -o my_labels
    python scripts/review_vision_overlays.py vision_eval_overlays.zip --model yolo_world   # only matching models
    python scripts/review_vision_overlays.py vision_eval_overlays.zip --skip-target none   # ignore a target
    python scripts/review_vision_overlays.py vision_eval_overlays.zip --skip-model grounding_dino   # ignore models
    python scripts/review_vision_overlays.py vision_eval_overlays.zip --migrate labels.csv # import an old single CSV

Partly finished? If you quit midway and re-run, you are asked whether to continue
where you left off (only the unlabelled images) or start again from the beginning
(every image in order, with already-labelled ones showing their current label so
you can change or keep them). Skip the question with --resume or --restart.

Reviewing / changing labels (also per model): once every image is labelled,
re-running the script on the same data drops you into review mode automatically
(or force it any time with --review). You first pick which model to review from a
menu (or "all models, one after another"; --model skips the menu). Each image is
shown with its current label; press y or n to change it, s to keep it. When a
target's (and then a model's) review is finished you get a checkpoint with its
updated totals and how many labels you changed; press c to go on or q to stop.
Use --only yes / --only no to revisit just one kind of label.

Requires: pip install pillow matplotlib
"""
import argparse
import csv
import os
import re
import signal
import sys
import tempfile
import zipfile
from pathlib import Path

import matplotlib
from PIL import Image

def default_labels_dir(src: Path) -> Path:
    """Labels live beside the overlay tree, inside the eval folder."""
    if src.suffix.lower() == ".zip":
        return src.parent / "labels"
    if src.name == "vision_eval_overlays":
        return src.parent / "labels"
    if src.is_dir() and (
            src.name.startswith(("vision_eval_", "pilot_vision_eval_"))
            or (src / "vision_eval_overlays").is_dir()):
        return src / "labels"
    return src.parent / "labels"

plt = None  # imported in open_window() after the backend has been chosen
INTERRUPTED = False  # set by the Ctrl-C handler; polled while waiting for a keypress

FIELDS = ["method_detector", "scenario", "shot", "image", "correct", "path"]
KEYS = {"y": "yes", "n": "no", "s": "skip", "b": "back", "t": "skip_target", "m": "skip_model", "q": "quit"}
CHECKPOINT_KEYS = {"c": "continue", "b": "back", "q": "quit"}


# --------------------------------------------------------------------------- terminal keys
class TerminalKeys:
    """Read single keypresses from the terminal without blocking (no Enter needed).
    Does nothing if stdin is not an interactive terminal."""

    def __init__(self):
        self.active = False
        self._old = None
        self._win = sys.platform == "win32"

    def __enter__(self):
        try:
            if sys.stdin.isatty():
                if self._win:
                    import msvcrt  # noqa: F401
                else:
                    import termios
                    import tty
                    self._fd = sys.stdin.fileno()
                    self._old = termios.tcgetattr(self._fd)
                    tty.setcbreak(self._fd)  # keeps Ctrl-C working
                self.active = True
        except Exception:
            self.active = False
        return self

    def __exit__(self, *exc):
        if self.active and self._old is not None:
            import termios
            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)
        self.active = False

    def poll(self):
        """Return one pending key as lowercase text ('enter' for Enter), or None."""
        if not self.active:
            return None
        if self._win:
            import msvcrt
            if not msvcrt.kbhit():
                return None
            ch = msvcrt.getwch()
        else:
            import select
            if not select.select([self._fd], [], [], 0)[0]:
                return None
            data = os.read(self._fd, 1)
            if not data:
                return None
            ch = data.decode(errors="ignore")
        if ch in ("\r", "\n"):
            return "enter"
        return ch.lower()

    def flush(self):
        """Throw away keys typed before the next screen was shown (e.g. double-taps)."""
        while self.poll() is not None:
            pass


# --------------------------------------------------------------------------- backend / window
def backend_candidates(requested):
    """Ordered list of GUI backends to try (None = matplotlib's own default).
    Tk/Qt are preferred over GTK, whose toolbar prints harmless-but-noisy
    'GtkGizmo (slider) reported min width -2' warnings."""
    if requested:
        return [requested]
    if os.environ.get("MPLBACKEND"):
        return [None]  # respect the user's own setting
    cands = []
    try:
        import tkinter  # noqa: F401
        from PIL import ImageTk  # noqa: F401  (matplotlib's Tk backend needs this)
        cands.append("TkAgg")
    except Exception:
        pass
    for mod in ("PyQt6", "PySide6", "PyQt5", "PySide2"):
        try:
            __import__(mod)
            cands.append("QtAgg")
            break
        except Exception:
            continue
    cands.append(None)
    return cands


def make_window():
    """Figure with fixed regions: header text on top, image in the middle, prompt text at the bottom."""
    fig = plt.figure(figsize=(12, 7))
    ax = fig.add_axes([0.02, 0.20, 0.96, 0.67])
    ax.axis("off")
    header = fig.text(0.5, 0.97, "", ha="center", va="top", fontsize=10, wrap=True)
    # progress line: is every image of this target (for this model) labelled yet?
    fig.status_text = fig.text(0.5, 0.895, "", ha="center", va="top", fontsize=11, fontweight="bold")
    prompt = fig.text(0.5, 0.02, "", ha="center", va="bottom", fontsize=13,
                      fontweight="bold", color="black",
                      bbox=dict(boxstyle="round,pad=0.4", fc="#fff6c2", ec="#999999"))
    return fig, ax, header, prompt


def open_window(requested):
    """Try each candidate backend until one can actually create the window."""
    global plt
    import matplotlib.pyplot as _plt
    plt = _plt
    last_err = None
    for backend in backend_candidates(requested):
        try:
            if backend:
                _plt.switch_backend(backend)
            _plt.rcParams["toolbar"] = "None"
            # Stop matplotlib's built-in shortcuts (s = save, q = close, etc.) from interfering.
            for k in [k for k in _plt.rcParams if k.startswith("keymap.")]:
                _plt.rcParams[k] = []
            win = make_window()
            print(f"Using matplotlib backend: {matplotlib.get_backend()}")
            return win
        except Exception as e:  # backend missing a dependency, no display, ...
            last_err = e
            print(f"Backend {backend or 'default'} unavailable ({type(e).__name__}: {e}); trying the next one...")
            _plt.close("all")
    sys.exit(f"Could not open a plot window: {last_err}")


PROMPT = ("Did the detector pick the correct object?\n[y] yes   [n] no   [s] skip   [b] back   [q] quit\n"
          "[t] skip rest of target   [m] skip rest of model")
CHECKPOINT_PROMPT = "Checkpoint reached\n[c] continue to next model   [b] go back   [q] quit"
TARGET_CHECKPOINT_PROMPT = "Checkpoint reached\n[c] continue to next target   [b] go back   [q] quit"
FINAL_CHECKPOINT_PROMPT = "Last checkpoint\n[c] finish   [b] go back   [q] quit"


def prompt_text(current, revisit=False):
    """Prompt box text. Three lines (the wait loop swaps line 1 for an 'invalid key' message)."""
    if revisit:
        head = ("Revisiting an earlier image - currently NOT labelled" if current is None
                else f"Revisiting an earlier image - current label: {current.upper()}")
        return (f"{head}\n[y] yes   [n] no   [s] keep as is   [b] back again   [q] quit\n"
                f"(after this one you return to where you were)")
    if current is None:
        return PROMPT
    return (f"Current label: {current.upper()}     (press y or n to change it)\n"
            f"[y] yes   [n] no   [s] keep as is   [b] back   [q] quit\n"
            f"[t] skip rest of target   [m] skip rest of model")


def wait_for_key(fig, prompt, base_text, valid, term):
    """Block until a key in `valid` is pressed in the window or terminal. Returns valid[key]."""
    state = {"key": None}

    def on_key(event):
        state["key"] = (event.key or "").lower()

    cid = fig.canvas.mpl_connect("key_press_event", on_key)
    try:
        while True:
            if INTERRUPTED:
                print("\nCtrl-C received - saving and exiting.")
                return "quit"
            if not plt.fignum_exists(fig.number):
                return "quit"  # window closed
            plt.pause(0.05)
            key = state["key"]
            state["key"] = None
            if key is None and term is not None:
                key = term.poll()
            if key is None:
                continue
            if key in valid:
                return valid[key]
            # anything else (Enter, space, ...) is ignored
            prompt.set_text(f"'{key}' is not a valid answer\n" + base_text.split("\n", 1)[1])
            prompt.set_color("red")
            fig.canvas.draw()
            fig.canvas.flush_events()
    finally:
        fig.canvas.mpl_disconnect(cid)


def ask_label(fig, ax, header, prompt, path, title, current, term, revisit=False, can_back=True,
              status=None, side="left"):
    """Show an image and wait for a key. Returns yes/no/skip/back/skip_target/skip_model/quit."""
    ax.clear()
    ax.imshow(load_display(path, side))
    ax.axis("off")
    header.set_text(title.replace("  |  ", "\n", 1))
    if status is not None:
        fig.status_text.set_text(status[0])
        fig.status_text.set_color("#1a7f37" if status[1] else "#444444")
    text = prompt_text(current, revisit)
    prompt.set_text(text)
    prompt.set_color("black")
    fig.canvas.draw()
    fig.canvas.flush_events()

    valid = dict(KEYS)
    if revisit:
        valid.pop("t"), valid.pop("m")  # skipping ahead makes no sense while revisiting
    if not can_back:
        valid.pop("b")

    where = "in this terminal or in the image window"
    print(title)
    if status is not None:
        print(f"  {status[0]}")
    back = " / b (go back)" if can_back else ""
    if revisit:
        lbl = "not labelled yet" if current is None else f"label: {current.upper()}"
        print(f"  Revisiting an earlier image ({lbl}).  Press y / n to set it, s to keep it{back} / q {where}")
    elif current is None:
        print(f"  Did the detector pick the correct object?  Press y / n / s / t (skip rest of target) / "
              f"m (skip rest of model){back} / q {where}")
    else:
        print(f"  Current label: {current.upper()}.  Press y / n to change it, s to keep it, "
              f"t to skip the rest of this target, m to skip the rest of this model{back}, q to quit ({where})")
    if term is not None:
        term.flush()
    return wait_for_key(fig, prompt, text, valid, term)


def show_checkpoint(fig, ax, header, prompt, name, stats, term, final=False, review=False, changed=0,
                    kind="model", breakdown=None):
    """Checkpoint screen.
    kind="target": every image of one target (within one model) is labelled / reviewed.
    kind="model":  every image of the model is labelled / reviewed; `breakdown` lists its targets."""
    line = (f"{stats['labelled']}/{stats['total']} images labelled\n"
            f"yes: {stats['yes']} ({stats['pct']:.1f}%)     no: {stats['no']}")
    if review:
        line += f"\n{changed} label(s) changed in this review"
    big = ("REVIEW DONE" if review else "CHECKPOINT")
    what = ("review finished" if review else "fully labelled")
    unit = "TARGET" if kind == "target" else "MODEL"
    bar = "=" * 70
    print(f"\n{bar}\n{big} ({unit}) - {name}: {what}")
    print("  " + line.replace("\n", "\n  "))
    if breakdown:
        print("  per target:")
        for b_line in breakdown:
            print("    " + b_line)
    print(bar)
    fig.status_text.set_text("")
    ax.clear()
    ax.axis("off")
    ax.text(0.5, 0.92, big, ha="center", va="center", fontsize=26, fontweight="bold")
    ax.text(0.5, 0.78, f"{unit}: {name}\n{what}", ha="center", va="center", fontsize=13)
    ax.text(0.5, 0.60, line, ha="center", va="center", fontsize=13)
    if breakdown:
        ax.text(0.5, 0.30, "per target\n" + "\n".join(breakdown), ha="center", va="center",
                fontsize=10, family="monospace")
    header.set_text("")
    base = (FINAL_CHECKPOINT_PROMPT if final
            else TARGET_CHECKPOINT_PROMPT if kind == "target" else CHECKPOINT_PROMPT)
    prompt.set_text(base)
    prompt.set_color("black")
    fig.canvas.draw()
    fig.canvas.flush_events()
    nxt = "target" if kind == "target" else "model"
    action = "finish" if final else f"continue to the next {nxt}"
    print(f"  Press c to {action}, b to go back and revisit the previous image, or q to stop here "
          "(in this terminal or in the image window)")
    if term is not None:
        term.flush()
    return wait_for_key(fig, prompt, base, CHECKPOINT_KEYS, term)


# --------------------------------------------------------------------------- data / labels
def target_of(scenario: str) -> str:
    """Target object of a scenario folder: the text before the first _d<distance>,
    e.g. green_and_blue_ball_d1p5_op0p4 -> green_and_blue_ball, none_d2_op0 -> none."""
    m = re.match(r"^(.*?)_d\d", scenario)
    return m.group(1) if m else scenario


def find_items(root: Path, per_image=False):
    """Return a list of (model, scenario, shot, side, path), grouped model -> target -> scenario.

    side is "left" for single-image (stereo-net) shots. Triangulation shots have a left/right
    pair: by default that is ONE item with side "pair" (path = the left file, both images are
    shown together and get one label, like a stereo-net shot). With per_image=True each of the
    two images is its own item ("left" and "right")."""
    items = []
    for left in sorted(root.rglob("primary_left.jpg")):
        shot_dir = left.parent
        scenario_dir = shot_dir.parent
        model_dir = scenario_dir.parent
        right = shot_dir / "primary_right.jpg"
        if not right.exists():
            items.append((model_dir.name, scenario_dir.name, shot_dir.name, "left", left))
        elif per_image:
            items.append((model_dir.name, scenario_dir.name, shot_dir.name, "left", left))
            items.append((model_dir.name, scenario_dir.name, shot_dir.name, "right", right))
        else:
            items.append((model_dir.name, scenario_dir.name, shot_dir.name, "pair", left))
    items.sort(key=lambda it: (it[0], target_of(it[1]), it[1], it[2], it[3]))
    return items


def load_display(path: Path, side: str):
    """PIL image to show for an item. If the shot has a left/right pair, both images are shown
    side by side; in per-image mode the one being labelled gets a green frame."""
    shot_dir = path.parent
    left_p, right_p = shot_dir / "primary_left.jpg", shot_dir / "primary_right.jpg"
    if not right_p.exists():
        return Image.open(path).convert("RGB")
    left, right = Image.open(left_p).convert("RGB"), Image.open(right_p).convert("RGB")
    gap = 12
    h = max(left.height, right.height)
    canvas = Image.new("RGB", (left.width + gap + right.width, h), (255, 255, 255))
    canvas.paste(left, (0, 0))
    canvas.paste(right, (left.width + gap, 0))
    if side in ("left", "right"):  # per-image mode: mark the image this label is about
        from PIL import ImageDraw
        x0 = 0 if side == "left" else left.width + gap
        w = left.width if side == "left" else right.width
        d = ImageDraw.Draw(canvas)
        for k in range(6):
            d.rectangle([x0 + k, k, x0 + w - 1 - k, h - 1 - k], outline=(0, 200, 0))
    return canvas


def item_key(row):
    return (row["method_detector"], row["scenario"], row["shot"], row["image"])


def model_csv(outdir: Path, model: str) -> Path:
    return outdir / f"{model}.csv"


def read_rows(csv_path: Path):
    with csv_path.open(newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames and "image" not in reader.fieldnames:
            sys.exit(
                f"{csv_path} was made by an older version of this script (no 'image' column).\n"
                f"Rename or move it, or use a different output folder with -o."
            )
        return list(reader)


def load_labels(outdir: Path, models):
    """Return an ordered dict {key: row} from the per-model CSVs of `models`."""
    labels = {}
    for model in models:
        p = model_csv(outdir, model)
        if p.exists():
            for r in read_rows(p):
                labels[item_key(r)] = r
    return labels


def save_model(outdir: Path, model: str, labels):
    """Rewrite one model's CSV atomically so a crash can't leave it half-written."""
    outdir.mkdir(parents=True, exist_ok=True)
    path = model_csv(outdir, model)
    tmp_path = path.with_name(path.name + ".tmp")
    with tmp_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        for r in labels.values():
            if r["method_detector"] == model:
                writer.writerow({k: r[k] for k in FIELDS})
    os.replace(tmp_path, path)


def migrate(old_csv: Path, outdir: Path):
    """Split an old single-file labels CSV into per-model files (existing labels win)."""
    rows = read_rows(old_csv)
    by_model = {}
    for r in rows:
        by_model.setdefault(r["method_detector"], []).append(r)
    for model, mrows in by_model.items():
        existing = {}
        p = model_csv(outdir, model)
        if p.exists():
            for r in read_rows(p):
                existing[item_key(r)] = r
        added = 0
        for r in mrows:
            if item_key(r) not in existing:
                existing[item_key(r)] = r
                added += 1
        save_model(outdir, model, existing)
        print(f"  migrated {added} labels into {p}")
    print(f"Imported {len(rows)} labels from {old_csv} into {outdir}/\n")


def stats_for(labels, item_list):
    rows = [labels[it[:4]] for it in item_list if it[:4] in labels]
    yes = sum(r["correct"] == "yes" for r in rows)
    no = len(rows) - yes
    return {"total": len(item_list), "labelled": len(rows), "yes": yes, "no": no,
            "pct": (100.0 * yes / len(rows)) if rows else 0.0}


def model_stats(labels, items_by_model, model):
    return stats_for(labels, items_by_model[model])


def status_line(labels, items_by_target, items_by_model, model, target):
    """Text for the figure: progress of this target (within this model) and of the whole model.
    Returns (text, target_complete)."""
    t = stats_for(labels, items_by_target[(model, target)])
    m = stats_for(labels, items_by_model[model])
    done = t["labelled"] == t["total"]
    text = (f"Target '{target}' in this model: {t['labelled']}/{t['total']} labelled"
            + ("  \u2713 ALL LABELLED" if done else "")
            + f"      |      whole model: {m['labelled']}/{m['total']}")
    return text, done


def target_breakdown(labels, items_by_target, model):
    """Fixed-width text lines, one per target of `model`."""
    targets = [t for (m, t) in items_by_target if m == model]
    width = max((len(t) for t in targets), default=0)
    lines = []
    for t in targets:
        s = stats_for(labels, items_by_target[(model, t)])
        lines.append(f"{t.ljust(width)}  {s['labelled']:>3}/{s['total']:<3}  yes {s['pct']:>5.1f}%")
    return lines


def write_summary(outdir, labels, items_by_model):
    outdir.mkdir(parents=True, exist_ok=True)
    with (outdir / "summary.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["model", "total_images", "labelled", "yes", "no", "percent_yes"])
        for model in items_by_model:
            s = model_stats(labels, items_by_model, model)
            w.writerow([model, s["total"], s["labelled"], s["yes"], s["no"], f"{s['pct']:.1f}"])


def write_target_summary(outdir, labels, items_by_target):
    outdir.mkdir(parents=True, exist_ok=True)
    with (outdir / "summary_by_target.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["model", "target", "total_images", "labelled", "yes", "no", "percent_yes"])
        for (model, target), its in items_by_target.items():
            s = stats_for(labels, its)
            w.writerow([model, target, s["total"], s["labelled"], s["yes"], s["no"], f"{s['pct']:.1f}"])


def print_summary(labels, items_by_model):
    print("\nPer-model summary:")
    width = max(len(m) for m in items_by_model)
    print(f"  {'model'.ljust(width)}  labelled    yes   no   %yes")
    for model in items_by_model:
        s = model_stats(labels, items_by_model, model)
        done = "" if s["labelled"] == s["total"] else "  (incomplete)"
        print(f"  {model.ljust(width)}  {s['labelled']:>4}/{s['total']:<4}  {s['yes']:>4} {s['no']:>4}  "
              f"{s['pct']:>5.1f}%{done}")


def choose_review_models(labels, items_by_model, models):
    """Terminal menu: review one model, or all of them one after another. Returns a list of models."""
    print("\nWhich model do you want to review?")
    width = max(len(m) for m in models)
    for n, model in enumerate(models, 1):
        s = model_stats(labels, items_by_model, model)
        print(f"  [{n:>2}] {model.ljust(width)}  {s['labelled']:>4}/{s['total']:<4} labelled   "
              f"yes {s['pct']:>5.1f}%")
    print("  [ a] all models, one after another (checkpoint between models)")
    print("  [ q] quit")
    while True:
        try:
            ans = input("Choice: ").strip().lower()
        except EOFError:
            return models
        if ans in ("a", "all"):
            return models
        if ans in ("q", "quit"):
            return []
        if ans.isdigit() and 1 <= int(ans) <= len(models):
            return [models[int(ans) - 1]]
        print(f"  '{ans}' is not a valid choice - type a number from the list, a, or q.")


def ask_continue_or_restart(n_labelled, n_left):
    """Terminal question shown when a previous session was only partly finished."""
    print(f"\nYou have already labelled {n_labelled} images; {n_left} are still unlabelled.")
    print("  [c] continue where you left off (only the unlabelled images)")
    print("  [b] start from the beginning (all images; labelled ones show their current label)")
    while True:
        try:
            ans = input("Continue or start from the beginning? [c/b]: ").strip().lower()
        except EOFError:
            return "continue"
        if ans in ("c", "continue"):
            return "continue"
        if ans in ("b", "beginning", "start", "restart"):
            return "restart"
        print(f"  '{ans}' is not a valid answer - type c or b.")


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("source", help="Overlay folder or .zip file")
    ap.add_argument("-o", "--output", default=None,
                    help="folder for the per-model CSVs (default: labels/ beside "
                         "vision_eval_overlays/, inside the eval folder)")
    ap.add_argument("--model", help="only work on models whose folder name contains this text")
    ap.add_argument("--skip-model", action="append", default=[], metavar="TEXT",
                    help="leave out models whose folder name contains TEXT (repeatable), "
                         "e.g. --skip-model grounding_dino")
    ap.add_argument("--skip-target", action="append", default=[], metavar="TARGET",
                    help="leave this target out entirely (repeatable), e.g. --skip-target none")
    ap.add_argument("--migrate", metavar="OLD_CSV",
                    help="import labels from an old single combined CSV into the per-model files")
    ap.add_argument("--review", action="store_true",
                    help="go back through existing labels (and change them) instead of labelling new images")
    ap.add_argument("--resume", action="store_true",
                    help="partly-labelled data: continue with unlabelled images without asking")
    ap.add_argument("--restart", action="store_true",
                    help="partly-labelled data: start from the beginning (all images) without asking")
    ap.add_argument("--only", choices=["yes", "no"],
                    help="with review mode: only revisit images currently labelled yes / no")
    ap.add_argument("--per-image", action="store_true",
                    help="triangulation shots: label the left and right image separately (two prompts, "
                         "pair still shown with the active image framed) instead of one label per pair")
    ap.add_argument("--backend", help="Matplotlib backend to force, e.g. TkAgg or QtAgg")
    args = ap.parse_args()

    src = Path(args.source)
    outdir = Path(args.output) if args.output else default_labels_dir(src)
    if outdir.suffix.lower() == ".csv":
        sys.exit(f"-o now takes a FOLDER (one CSV per model is written inside it), not a file: {outdir}\n"
                 f"To bring an old combined CSV along, use:  --migrate {outdir}")
    if outdir.exists() and not outdir.is_dir():
        sys.exit(f"{outdir} exists and is not a folder.")

    tmp = None
    if src.suffix.lower() == ".zip":
        tmp = tempfile.TemporaryDirectory()
        with zipfile.ZipFile(src) as z:
            z.extractall(tmp.name)
        root = Path(tmp.name)
    elif src.is_dir():
        root = src
    else:
        sys.exit(f"Not a folder or zip: {src}")

    items = find_items(root, args.per_image)
    if args.model:
        items = [it for it in items if args.model in it[0]]
    for text in args.skip_model:
        hit = sorted({it[0] for it in items if text in it[0]})
        if not hit:
            print(f"Warning: --skip-model {text!r} matches no model")
        else:
            print(f"Leaving out {len(hit)} model(s) matching {text!r}: {', '.join(hit)}")
        items = [it for it in items if text not in it[0]]
    if args.skip_target:
        known = {target_of(it[1]) for it in items}
        for t in args.skip_target:
            if t not in known:
                print(f"Warning: --skip-target {t!r} matches no target (targets: {', '.join(sorted(known))})")
        items = [it for it in items if target_of(it[1]) not in args.skip_target]
        print(f"Leaving out target(s): {', '.join(args.skip_target)}")
    if not items:
        sys.exit("No matching primary_left.jpg files found.")

    items_by_model = {}
    items_by_target = {}
    for it in items:
        items_by_model.setdefault(it[0], []).append(it)
        items_by_target.setdefault((it[0], target_of(it[1])), []).append(it)

    if args.migrate:
        old = Path(args.migrate)
        if not old.exists():
            sys.exit(f"Not found: {old}")
        migrate(old, outdir)
    elif not outdir.exists() and Path("labels.csv").exists():
        print("Note: found an old labels.csv in this folder. Bring those labels along with:\n"
              "      --migrate labels.csv\n")

    labels = load_labels(outdir, items_by_model)
    unlabelled = [it for it in items if it[:4] not in labels]
    n_labelled = len(items) - len(unlabelled)  # (CSV rows from another pairing mode are ignored)
    n_targets = len({t for (_, t) in items_by_target})
    print(f"{len(items_by_model)} models, {n_targets} targets, {len(items)} images in total.")

    review = args.review or args.only is not None
    full_pass = False  # every image in order, labelled ones shown with their current label
    if not review and not unlabelled:
        print("Every image is already labelled - entering review mode.")
        review = True
    elif not review and n_labelled:
        if args.restart:
            choice = "restart"
        elif args.resume:
            choice = "continue"
        else:
            choice = ask_continue_or_restart(n_labelled, len(unlabelled))
        full_pass = choice == "restart"

    if review:
        todo = [it for it in items if it[:4] in labels
                and (args.only is None or labels[it[:4]]["correct"] == args.only)]
        print(f"Review mode: {len(todo)} labelled images to go through "
              f"({len(items) - len(unlabelled)} labelled, {len(unlabelled)} not yet labelled).")
        if not todo:
            print("Nothing to review.")
            return
        review_models = list(dict.fromkeys(it[0] for it in todo))
        if len(review_models) > 1:
            chosen = choose_review_models(labels, items_by_model, review_models)
            if not chosen:
                return
            todo = [it for it in todo if it[0] in chosen]
            print(f"\nReviewing {len(chosen)} model(s), {len(todo)} images.")
    elif full_pass:
        todo = items
        print(f"Starting from the beginning: {len(todo)} images "
              f"({n_labelled} already labelled, {len(unlabelled)} not yet).")
    else:
        todo = unlabelled
        print(f"{n_labelled} already labelled, {len(todo)} to go.")
    print("Press (in the image window or in this terminal): y = yes, n = no, s = "
          + ("skip / keep as is" if (review or full_pass) else "skip")
          + ", b = go back, t = skip rest of target, m = skip rest of model, q = quit")
    print(f"Labels are saved per model in {outdir}/\n")

    # Handle Ctrl-C ourselves: raising KeyboardInterrupt inside a GUI redraw callback
    # prints an ugly traceback, so just set a flag that the wait loop checks.
    def on_sigint(signum, frame):
        global INTERRUPTED
        INTERRUPTED = True

    signal.signal(signal.SIGINT, on_sigint)

    fig, ax, header, prompt = open_window(args.backend)
    plt.ion()

    changed = 0
    changed_by_model = {}
    changed_by_target = {}
    term = TerminalKeys()
    term.__enter__()

    def apply_label(cur, ans):
        """Store a yes/no answer for todo[cur]; skip/keep answers change nothing."""
        nonlocal changed
        model, scenario, shot, side, path = todo[cur]
        key = (model, scenario, shot, side)
        current = labels[key]["correct"] if key in labels else None
        if ans not in ("yes", "no") or ans == current:
            return
        if current is not None:
            changed += 1
            changed_by_model[model] = changed_by_model.get(model, 0) + 1
            tkey = (model, target_of(scenario))
            changed_by_target[tkey] = changed_by_target.get(tkey, 0) + 1
        labels[key] = {"method_detector": model, "scenario": scenario, "shot": shot,
                       "image": side, "correct": ans, "path": str(path.relative_to(root))}
        save_model(outdir, model, labels)

    def maybe_checkpoint(cur, nxt_idx, skipped_target, skipped_model):
        """Checkpoints. When labelling they fire once a group is completely labelled; when
        reviewing, once its review pass is done. First per target (within a model), then per
        model; at the end of a model only the model checkpoint is shown (it lists the
        per-target totals). Returns "quit", "back" or None."""
        model, scenario = todo[cur][0], todo[cur][1]
        target = target_of(scenario)
        nxt = todo[nxt_idx] if nxt_idx < len(todo) else None
        last_of_model = nxt is None or nxt[0] != model
        last_of_target = last_of_model or target_of(nxt[1]) != target
        if skipped_model:
            return None  # no checkpoint for a model you skipped
        res = None
        if last_of_model:
            stats = model_stats(labels, items_by_model, model)
            if review or stats["labelled"] == stats["total"]:
                res = show_checkpoint(fig, ax, header, prompt, model, stats, term, final=nxt is None,
                                      review=review, changed=changed_by_model.get(model, 0), kind="model",
                                      breakdown=target_breakdown(labels, items_by_target, model))
        elif last_of_target and not skipped_target:  # no checkpoint for a target you skipped
            stats = stats_for(labels, items_by_target[(model, target)])
            if review or stats["labelled"] == stats["total"]:
                res = show_checkpoint(fig, ax, header, prompt, f"{model} / {target}", stats, term,
                                      review=review, changed=changed_by_target.get((model, target), 0),
                                      kind="target")
        return res if res in ("quit", "back") else None

    frontier = 0   # next image not yet shown
    hist = []      # indices of images already shown, in order (what "back" walks through)
    hpos = None    # None = at the frontier; otherwise position in hist of the image being revisited
    reshow = None  # checkpoint to show again once a revisit that started from it is finished
    try:
        while True:
            if hpos is not None:
                cur = hist[hpos]
            elif frontier < len(todo):
                cur = frontier
            else:
                break
            revisiting = hpos is not None
            model, scenario, shot, side, path = todo[cur]
            target = target_of(scenario)
            key = (model, scenario, shot, side)
            current = labels[key]["correct"] if key in labels else None
            title = f"[{cur + 1}/{len(todo)}]  {model}  |  {scenario}  |  {shot}  |  {side.upper()}"
            if revisiting:
                title += "   (REVISITING)"
            can_back = (hpos > 0) if revisiting else bool(hist)
            status = status_line(labels, items_by_target, items_by_model, model, target)
            ans = ask_label(fig, ax, header, prompt, path, title, current, term, revisit=revisiting,
                            can_back=can_back, status=status, side=side)

            if ans == "quit":
                print("  -> quit")
                break
            if ans == "back":
                print("  -> going back")
                hpos = len(hist) - 1 if hpos is None else hpos - 1
                continue

            if revisiting:
                print(f"  -> {ans}")
                apply_label(cur, ans)
                hpos += 1
                if hpos >= len(hist):  # caught up with where we were
                    hpos = None
                    if reshow is not None:
                        ctx, reshow = reshow, None
                        res = maybe_checkpoint(*ctx)
                        if res == "quit":
                            break
                        if res == "back":
                            reshow, hpos = ctx, len(hist) - 1
                continue

            # ---- normal (frontier) answer
            idx = cur + 1
            skipped_target = ans == "skip_target"
            skipped_model = ans == "skip_model"
            if skipped_target:
                n_skipped = 0  # jump past the remaining images of this target (within this model)
                while idx < len(todo) and todo[idx][0] == model and target_of(todo[idx][1]) == target:
                    idx += 1
                    n_skipped += 1
                print(f"  -> skipping the rest of target '{target}' in {model} "
                      f"({n_skipped} more image(s) left unlabelled)")
            elif skipped_model:
                n_skipped = 0  # jump past every remaining image of this model
                while idx < len(todo) and todo[idx][0] == model:
                    idx += 1
                    n_skipped += 1
                print(f"  -> skipping the rest of model {model} "
                      f"({n_skipped} more image(s) left unlabelled)")
            else:
                print(f"  -> {ans}")
            apply_label(cur, ans)
            hist.append(cur)
            frontier = idx

            res = maybe_checkpoint(cur, idx, skipped_target, skipped_model)
            if res == "quit":
                break
            if res == "back":  # go back from a checkpoint: revisit the image just answered
                reshow, hpos = (cur, idx, skipped_target, skipped_model), len(hist) - 1
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        term.__exit__()

    plt.close(fig)

    write_summary(outdir, labels, items_by_model)
    write_target_summary(outdir, labels, items_by_target)
    print_summary(labels, items_by_model)
    if review or full_pass:
        print(f"\n{changed} existing labels changed this session.")
    print(f"\nPer-model CSVs, summary.csv and summary_by_target.csv are in {outdir}/")
    if tmp:
        tmp.cleanup()


if __name__ == "__main__":
    main()