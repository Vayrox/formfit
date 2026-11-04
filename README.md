# FormFit

**A pickleball paddle holder shaped from a 3D scan of the player's own hand.**

FormFit is for players whose grip is too weak to hold a paddle. The hand rests in a padded cradle made from a scan of
that very hand, and the paddle is clamped underneath on a joint that locks in 15° steps. Nothing is taped on, and the
whole paddle face stays free for the ball.

This repository holds the generator. One command turns a hand scan into a Bambu Studio project that is ready to
print. It is parametric CAD written in Python: it measures the scan and builds every part from those measurements, so
there are no sizes to type in.

It was made for the *PaddleUp* brief of MakerWorld's **Make for Good: Accessibility** contest.
<!-- TODO: link to the MakerWorld listing -->

## The parts

| Part | Material | What it does |
|---|---|---|
| Cradle shell | PETG or PLA | Carries the hand and the forearm. 2.2 mm wall, honeycomb vents, wings with strap slots. |
| Liner | TPU 95A | 3 mm of soft padding. It sits 0.3 mm from the skin and fits the shell without play. |
| Mount, clamp cap, 2 thumbscrews | PETG or PLA | Two V-jaws centre any handle from about 3.7 to 4.8 inch grip size. |
| 2 rosette rings, knob | PETG or PLA | The joint. 24 teeth give the paddle angle in 15° steps, and the M16 knob locks it. |

If the thumb stands off the palm, the shell also gets a padded thumb rest.

## What you need

- **A 3D scan of the hand** with about 15 cm of forearm, as STL, OBJ, PLY or GLB. The [scan guide](docs/scan-guide.md)
  covers 3D scanners, phone apps and orthotics workshops.
- **A computer** with Windows 10 or 11, or macOS 12 or newer (Apple Silicon or Intel). Linux should work too, but it
  is not tested.
- **[Bambu Studio](https://bambulab.com/en/download/studio)**, installed and opened once. The generator reads its
  filament presets, and you print the result from it.
- **A printer with a bed of at least 256 × 256 mm**, for example a Bambu Lab X1, P1 or A1 (the A1 mini is too small).
- **Filament:** PETG or PLA for the hard parts, TPU 95A for the liner.
- **Two hook-and-loop straps**, up to 38 mm wide.
- **A caliper**, to check the scan's scale. For a scan that ends at the wrist you also need a tape measure.

## Install (once)

**Download this repository.** Click **Code → Download ZIP** at the top of this page and unpack it, or use
`git clone`.

That is all the app needs. On its first start it installs [uv](https://docs.astral.sh/uv/), which fetches Python and
the libraries the generator uses.

## Make a cradle with the app

Double-click **`FormFit.bat`** (Windows) or **`FormFit.command`** (macOS) in the unpacked folder. A window opens, and
then the FormFit page opens in your browser. The page runs on your computer only. Keep the window open while you use
the page, and close it to stop FormFit. The first start downloads about 70 MB and takes a minute or two.

On macOS, the first double-click may say the file can't be opened because it comes from the internet. Right-click it,
choose **Open**, then confirm with **Open**.

![The FormFit page: the scan's facts and the settings on the left, the built cradle in 3D on the right](docs/app.png)

1. **Drop the scan on the page.** STL, OBJ, PLY or GLB, or the ZIP your scanner app exported. The page reads it in a
   few seconds and shows its units, the wrist, and how much forearm it has.
2. **Check the hand.** The page suggests left or right from the way the relaxed fingers curl. If the scan has little
   or no forearm, add a tape measurement under **Measurements**.
3. **Name the cradle and build it.** A build takes about 2 minutes.
4. **Look at it.** Turn the cradle in 3D, hide the hand, and try the joint angles. The checks below the build show the
   room for the hand strap and how the fingers clear the paddle.
5. **Check the scale.** Measure across the wrist at its narrowest point with a caliper, from the thumb side to the
   little-finger side. It should match the width in the checks within 1 mm. If it does not, enter your measurement
   under **Measurements** and build again.
6. **Print.** **Open PLA project** or **Open PETG project** opens the file in Bambu Studio, or in whichever app opens
   3MF files on your computer. See [Print](#print) for the plates.

Scans you drop are copied to `scans/`, and each cradle is saved in `hands/NAME`, the same as from the terminal.
Earlier cradles open again from the list at the top of the page.

## Make a cradle from the terminal

1. **Install uv**, unless the app already did. Open a terminal and paste one line.
   - Windows (PowerShell):
     ```powershell
     powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"
     ```
   - macOS (Terminal):
     ```bash
     curl -LsSf https://astral.sh/uv/install.sh | sh
     ```

   Then close the terminal and open a new one.
2. **Open a terminal in the unpacked folder.** Type `cd` and a space, drag the folder onto the terminal window, then
   press Enter.
3. **Run the generator.**

```bash
uv run cad/formfit.py path/to/hand.stl --side right --name alex
```

- `--side` is `left` or `right`, the hand in the scan. It is required.
- `--name` names the output folder and files. Without it, the scan's file name is used.

To get the scan's path into the command, type it up to `formfit.py `, then drag the scan file onto the terminal
window.

The first run downloads about 70 MB of libraries, plus Python 3.13 if the computer does not have it yet. Later runs
start right away. A build takes about 2 minutes on a desktop PC, and at the end it prints:

```text
done in 1.8 min:
  .../hands/alex/paddleup_alex.3mf  (PETG + TPU 95A)
  .../hands/alex/paddleup_alex_pla.3mf  (PLA + TPU 95A)
hand strap: 9.9 mm between the shell and the mount plate
fingers: they clear the paddle at 0 deg by 19 mm
scale check: the scan's wrist is 57.0 mm wide at its narrowest point. A caliper across yours should read the same within 1 mm; if not, run again with --wrist <your caliper width>
```

**Check the scale before you print.** Measure across the wrist at its narrowest point with a caliper, from the thumb
side to the little-finger side. It should match the printed width within 1 mm. If it does not, run again with
`--wrist` and your measurement, and the scan is scaled to it.

### Options

| Option | When to use it |
|---|---|
| `--forearm MM` | The scan ends at the wrist, or has less than 10 cm of forearm. Measure round the forearm with a tape, 6 cm above the wrist's narrowest point. Without it, the generator uses a forearm model with room to spare. The measurement only ever widens that model. |
| `--wrist MM` | The scale check is off. Give your caliper width of the wrist at its narrowest point. |
| `--scale F` | The scan's units are guessed wrong. Give the factor from its units to mm, for example 1000 for metres. |
| `--dir DIR` | The files should go somewhere other than `hands/NAME`. |
| `--analyse` | Only print what the generator reads from the scan, without building anything. Takes a few seconds. |

### Try it without a scan

```bash
uv run examples/demo_hand.py
uv run cad/formfit.py examples/demo_hand.stl --side left --name demo
```

`demo_hand.py` makes up a relaxed left hand. Add `--side right` for a right one, or `--cut` for a scan that ends in a
flat cut at the wrist.

## What the generator does

1. **It reads the scan.** It keeps the largest piece and closes small holes, then works out the unit from the size.
   It also finds where the scan stops on the forearm, the wrist (the narrowest section before the thumb leaves the
   palm), the back of the hand and the thumb.
2. **It shapes the parts around the palm side.** The liner's inner face follows the skin at 0.3 mm, with 3 mm of TPU
   below it and the 2.2 mm shell around that. Fingers that hang lower than the shell can reach are cut short, and a
   thumb that stands off the palm gets a padded rest. The joint sits as high as it can while the shell still stands on
   its flat pad face for printing, the knob still gets its full thread, and the hand strap keeps 9 mm of room between
   the shell and the mount plate.
3. **It checks and writes.** Every part is checked for collisions at each joint angle from −45° to +45°. Then the parts
   are laid out on plates in a Bambu Studio project, with supports and settings for each part. It also reports how
   close the relaxed fingers come to the paddle. Fingers that hang below the paddle's top rest on its face at 0°;
   the report then says from which joint angle they clear it.

Everything it decided is saved in `hands/NAME/profile.json`, and what it checked in `hands/NAME/report.json`. The
scan itself, moved into the cradle's frame, is in `hands/NAME/work/asm/hand.stl`, next to the parts, for renders.
`hands/NAME/work/preview` holds light copies of it all for the app's 3D view, with a quarter to a third of the
triangles, so the view turns smoothly even where the browser draws without the graphics card.

## Print

Open `paddleup_NAME.3mf` (PETG) or `paddleup_NAME_pla.3mf` (PLA) in Bambu Studio. The project has three plates:

1. **Cradle shell**, printed standing on its flat pad face, with tree supports.
2. **Mount, rings, cap, knob and screws**, without supports.
3. **Liner** in TPU 95A, printed leaning on its rim, with tree supports. Feed the TPU from the external spool, not
   through the AMS.

Filament slot 1 is PETG (or PLA) and slot 2 is TPU 95A. The project is set up for a P1S with a 0.4 mm nozzle and the
textured PEI plate. For another printer, select it in Bambu Studio before you slice.

These are Bambu Studio's estimates for the two real hands the generator was tested on (PLA file):

| Hand | Shell | Mount set | Liner (TPU) |
|---|---|---|---|
| 1, the brief's evaluator: scan ends at the wrist | 82 g, 4 h 52 min | 86 g, 3 h 18 min | 57 g, 5 h 17 min |
| 2: with forearm and thumb rest | 101 g, 6 h 08 min | 86 g, 3 h 18 min | 77 g, 7 h 19 min |

## Assemble

1. Press one rosette ring into the seat under the shell's pad and the other into the seat on the mount, teeth out.
   Small ribs on their rims make them a firm press fit.
2. Lay the liner into the shell.
3. Set the mount on the pad so the teeth mesh at the angle you want. Push the knob through the mount and screw it into
   the shell, hand-tight.
4. Lay the paddle handle into the mount's V, with the butt end just in front of the knob. Put the cap on from below
   and tighten both thumbscrews evenly.
5. Thread one strap through the slots at the hand and the other through the slots at the forearm.

To change the angle, loosen the knob, turn the paddle to the next step and tighten the knob again.

## Safety

FormFit is a hobby project, not a medical device.

- Wear it for 10 minutes the first time, then take it off and look at the skin. A red mark that has not faded after
  20 minutes is a pressure point: do not play with it until the fit is fixed.
- Close the straps firmly but not tight. Numb, tingling or cold fingers mean they are too tight.
- If a therapist looks after the hand, show them the cradle before playing with it.
- Check the parts before each game. Replace a cracked shell, mount or ring before you play again.

## Troubleshooting

| Message | What to do |
|---|---|
| `can't tell the forearm's end` | The scan is closed all round with a rounded end, as a "watertight" export makes it. Export it again without filling holes. |
| `no thumb found` | The thumb touches the palm or the index finger all along. Scan again with a small gap between them. |
| `--forearm ... is outside what the model reaches` | Measure again, 6 cm above the wrist's narrowest point. |
| `the forearm measure is far above what this wrist suggests` | Measure again, 6 cm above the wrist's narrowest point. |
| `Bambu Studio's system presets not found` | Install Bambu Studio and open it once. Or set `BAMBU_PROFILES` to a `profiles/BBL` folder. |
| The scale check is off by more than 1 mm | Run again with `--wrist`. |

Anything else: open an issue and include the output of `--analyse`.

## Change a decision and rebuild

`hands/NAME/profile.json` holds every value the generator chose. You can edit it and rebuild from it:

```powershell
# Windows (PowerShell)
$env:PADDLEUP_HAND = "hands/alex/profile.json"
uv run cad/assemble.py 0
uv run cad/make_3mf.py pla
Remove-Item Env:PADDLEUP_HAND
```

```bash
# macOS
PADDLEUP_HAND=hands/alex/profile.json uv run cad/assemble.py 0
PADDLEUP_HAND=hands/alex/profile.json uv run cad/make_3mf.py pla
```

`make_3mf.py` without `pla` writes the PETG file.

## Tests

Every push builds three cradles from made-up hands on Windows and macOS (`.github/workflows/test.yml`): a left hand
with an open forearm, a right hand cut flat at the wrist (in metres), and a left hand closed by a flat cut on the
forearm (in cm). Then `uv run cad/app.py --check demo_left.stl` starts the app without a browser: it loads the page,
checks that the server refuses requests without the page's key, drops a scan on it, and opens the three cradles'
3D previews.

## License

MIT, see [LICENSE](LICENSE).
