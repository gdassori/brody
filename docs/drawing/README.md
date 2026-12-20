[brody](../../README.md) › Drawing

# The drawing page

`index.html` is a self-contained page that draws the robot from its parameters: three views with dimensions, the 24 joints, one leg in detail, the power and data, the components, the bill of materials and the software bill of materials. Open it in a browser; pointing at a part of a drawing or a row of a table highlights everything with the same name.
Everything is a starting value: nothing is measured and nothing is bought.

- Rebuild: `python3 docs/drawing/build.py` (Python 3.11 or later, standard library only). It also writes `docs/img/brody-drawing.svg` (the general arrangement alone) and `docs/img/emulator-views.svg` (the sketch of the replay views).
- Check that the committed outputs are up to date: `python3 docs/drawing/build.py --check` (exit 1 if one differs).
- Inputs: `params/robot.toml` (geometry, limits, legs, components), the tables of `docs/hardware.md` (prices and masses), `docs/drawing/software.toml` (planned software). The date shown is `[meta].date` of the parameter file.
- Code: `geometry.py` (parameters, joints of a leg for a foot target, projections), `sources.py` (reads the inputs), `drawing.py` (the SVG drawings), `views_sketch.py` (the sketch), `build.py` (the page).
