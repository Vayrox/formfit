# Scanning a hand for FormFit

The generator builds the cradle around the scan, so the cradle can only be as good as the scan. Plan about ten
minutes for it, and have a helper if you can.

## What the scan needs

- **The whole hand and about 15 cm of forearm.** If the scan has at least 10 cm of forearm behind the wrist's
  narrowest point, the generator shapes the cradle on the real forearm. With less, it models the forearm (see
  [Measure](#measure)).
- **The hand as it rests.** Let the fingers lie relaxed in their natural position. Do not straighten or spread them,
  and do not make a fist. A hand that rests curled is scanned curled, because the cradle is made for exactly the pose
  in the scan.
- **A straight wrist**, bent neither up nor down. The cradle holds the wrist at the angle of the scan. If a therapist
  recommends a wrist position for sport, scan the hand in that position.
- **All round:** the palm, the back, both edges and the web between the thumb and the index finger. Holes up to about
  2.5 cm across are closed automatically. A bigger hole on the palm side spoils the fit, so scan again.
- **An end on the forearm** where the scan simply stops, or a flat cut. Turn off "watertight", "fill holes" or "make
  solid" when you export: those close the end with a rounded cap, and then the generator cannot tell the forearm's
  end.
- **Nothing else in the scan.** Take off rings, watches and bracelets, and push the sleeve above the elbow. The
  generator keeps the largest piece and drops loose bits, but anything that touches the hand becomes part of it.

## The pose

1. Sit at a table with the elbow on it and the forearm pointing straight up, the hand at the top.
2. Turn the forearm so that the thumb points at the person scanning, as for a handshake.
3. Let the fingers relax. If the thumb rests against the index finger, leave a gap of a few millimetres if the hand
   allows it. That helps the generator find the thumb.
4. Hold still for the whole scan, which takes 30 to 90 seconds. If holding the arm up is tiring, a helper can steady
   it at the elbow, below the part being scanned.

## Ways to scan

**A 3D scanner**, such as Bambu Lab's S1 or a handheld scanner at a makerspace, gives the most accurate result.
Export the finished mesh as STL, OBJ or PLY.

With the **Bambu Lab S1**:

- Scan with infrared light (Infrared Speckle). Bambu Lab rates infrared and the parallel blue lines as safe for
  scanning people, with no need to close the eyes. Keep the S1's other blue laser modes off people.
- Leave colour off. The generator only reads the shape, and the scan runs faster without colour.
- For more detail where the cradle sits, pause and go over the palm with Local Refine Scan, set to the parallel
  lines.
- Make the mesh with the Face/Limbs preset, not with 3D Printing: that one makes the mesh watertight and closes the
  forearm's end. Then export STL or PLY.

**An orthotics or prosthetics workshop, or a hand therapist.** Many of them scan limbs for custom splints. Ask for the
relaxed hand with 15 cm of forearm as an STL file.

**A phone or tablet app.** Any app works if it exports a mesh as STL, OBJ, PLY or GLB, with or without colour. The
generator works out the unit itself (mm, cm or m). Examples:

- [Heges](https://apps.apple.com/us/app/id1382310112) for iPhone and iPad (one-time purchase) scans with the
  front-facing TrueDepth camera or with LiDAR, and exports STL, OBJ and PLY. With the front camera you can scan your
  own hand: hold the phone in the other hand with the screen facing you and move it slowly round.
- [Scaniverse](https://scaniverse.com) for iPhone and Android. Export the mesh as GLB or OBJ; the generator cannot
  read USDZ.
- [KIRI Engine](https://www.kiriengine.app) for iPhone and Android has a LiDAR scan mode on iPhones and iPads that
  have the sensor, and a photo scan mode that builds the mesh from photos. For a photo scan the hand has to stay
  perfectly still the whole time, and the scale is not exact, so always pass your caliper width with `--wrist`. Check
  in the app which exports your plan includes.

Whatever you use, check the scale (below) before you print.

## Measure

Two measurements, two minutes:

- **Wrist width, with a caliper.** Measure across the wrist from the thumb side to the little-finger side, at its
  narrowest point. The generator prints the scan's value at the end, and the two should agree within 1 mm. If they do
  not, pass your measurement with `--wrist`.
- **Forearm girth, with a tape measure.** You only need this for a scan with less than 10 cm of forearm. Measure round
  the forearm 6 cm above the wrist's narrowest point and pass it with `--forearm`.

## Check the scan

1. **Look at it.** Drag the file onto Bambu Studio's window (it only imports it, you don't print it). Is the palm
   side complete? Does the scan end on the forearm? Is anything else in the file?
2. **Let the generator read it,** without building anything:

   ```bash
   uv run cad/formfit.py hand.stl --side right --analyse
   ```

   Among other values it prints:

   | Value | Meaning |
   |---|---|
   | `forearm_end` | `open`: the scan stops on the forearm. `cap`: it ends in a flat cut. |
   | `forearm_on_scan` | Millimetres of forearm behind the wrist's narrowest point. From 100, the real forearm is used. |
   | `wrist_width`, `wrist_depth` | Size of the narrowest section in mm. Compare the width with your caliper. |
   | `wrist_tape` | The girth there, as a tape measure would read it. |
   | `unit_scale` | The factor the generator found from the scan's units to mm. |
   | `hand_length` | From the wrist to the fingertips, in mm. |

## Privacy

The generator runs on your computer and sends nothing anywhere. Some scanning apps process scans on their own
servers, so check the app if that matters to you. Share a scan only if you want to.
