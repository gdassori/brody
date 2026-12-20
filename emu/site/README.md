# emu/site

The report site and the replay of a run in four flat views (task 2.13 of [the plan](../../docs/campaign/tasks.md)). Python standard library only, a little plain JavaScript for the replay, no request to the outside. Started from bro's `emu/site/` (same owner, MIT): the way it builds pages, keeps a history, checks the site and drives a headless Chrome is kept; the drawing of the replay is new. The format it reads is the [run contract](../../docs/campaign/run-json.md); the design is in [the emulation page](../../docs/emulation.md#the-views).

## Adding a run and looking at it

```
python emu/site/make-fixture.py /tmp/r1 --variant walk        # a synthetic run (also walk-failed, empty, walk-senses)
python emu/site/add-run.py --site /tmp/site --run /tmp/r1     # validates, copies to /tmp/site/runs/<id>/, rebuilds
python emu/site/check-site.py /tmp/site
python emu/site/test-replay.py /tmp/site [--shots DIR]        # needs Chrome or Chromium
```

Open `/tmp/site/index.html` with a double click: the data of a run are inside its page and nothing is fetched. `make -C emu site` builds `build/site/` from the four fixture variants; `make -C emu check` also checks it, builds it twice and compares the bytes, and runs the replay test (or prints `replay test: SKIPPED (no Chrome found)`).

## The files

| File | What it does |
|---|---|
| `build.py SITE` | Rewrites pages, assets and `runs/index.json` from `SITE/runs/*/`. No clock or random number: two builds give the same bytes. |
| `add-run.py --site DIR --run RUN` | Validates the run with `emu/check-run-json.py`, refuses an invalid one or an id that exists with other content, copies the three files, builds. |
| `check-site.py SITE [--same OTHER]` | Exit 1 with the list if a link or anchor does not resolve, an address of the outside is in a page, script or stylesheet (only an `a href` to github.com passes; consoles and embedded data are not read), a run has no page or no data in it, a page is not well formed; `--same` compares two sites byte by byte. |
| `runmodel.py` | Reads a run folder; the decoding of the trace is `check-run-json.py`'s own. |
| `proj.py` | The projection onto planes and the drawing of the four views (the Python half). |
| `replay.py` | The replay section of a page, the readings, the data embedded in the page. |
| `charts.py` | Charts as SVG (lines also differ by dash). |
| `assets/replay.js` | The other half: the same projection and `scene()`, the clock, the controls. |
| `assets/style.css` | Light and dark theme (the palette of the drawing page), phone layout. |
| `test-replay.py` | The browser test (below). `--real-runs` for a site with the runs of the emulator only (no fixture person), `--browser-sample N` to replay only the newest N runs of each scenario and the oldest. |
| `publish.py` | Adds run folders to the history on a branch (`--site-repo`, `--runs`), keeps the newest 100 of each scenario, checks, and with `--push` commits and pushes; a dry run without it. Tested by `../tests/test_publish.py`. |
| `make-fixture.py` | Synthetic runs for the tests; all 24 servos have load, current and temperature series. |

## Pages

`index.html` (the latest run), `run/<id>.html` (one for each run: summary, checks, replay, events, charts, console), `history.html` (table of the runs, newest first, and charts over the runs), `body.html` (the fake body: what is emulated and what is not, with the drawing of the robot in `img/`). Add `?t=SECONDS`, `?mode=room` or `?theme=dark|light` to a run page to open it at a time, with the view from above staying with the room, or in a forced theme (the replay never starts by itself).

## The replay

One clock for the four views, the readings (state, command, load and temperature of each servo, the buses, voltage, power, event of the moment), the list of events and the cursor of the charts. Controls: play and pause, 1x to 16x, slider, previous and next event, a click on an event; keyboard: space, left and right (5 s), shift with them (events), 1 to 5 (speed), f (the view from above follows the body or stays with the room), Home, End. **The senses.** A run that records them ([the contract](../../docs/campaign/run-json.md#the-senses)) is drawn with more. In every view a foot that touches as the body senses it is filled with a red that goes from pale to full with its sensed pressure, on one scale from 0 to the end of the sensor (40 kPa); a foot with no touch sensed is a ring; a foot whose sensor is not trusted is dashed purple, not red; a foot where the sensed touch and the floor's disagree has an orange outline; a reading at the end of the scale has a heavy dark outline. A legend with the scale sits next to the views and the table of the legs has a column with the pressure of each foot in kPa and a bar, so that no value is carried by colour alone. In the view from above a diamond is the centre of pressure as sensed, next to the centre of mass; two charts hold the eight pressures (left and right side) with the end of the scale marked, two the centre of pressure as sensed and of the floor, one roll and pitch; the two kinds of event are in the list. A run with no senses (every run made before them) is drawn exactly as before. The names of the legs are kept inside the frame of their view and apart from each other (a name that would meet another moves up or down by steps of 17 pixels, in `proj.py` and in the script alike), the caption of the view from above says that the room is fixed with its x axis up, and the command in force is written as a sentence with units (`command_words()` in `replay.py`; a kind it does not know stays as the raw text). The script and `proj.py` draw the same elements (`test-replay.py` compares them). Without JavaScript the generator draws the first instant (and the instant of the first failed check, which the contract gives only indirectly: the first event of the same part that is not a command or a state) and all the tables.

The site has no kinematics: it projects the points of the trace. `proj.py` and `assets/replay.js` each hold the projection and `scene()`, which says what every element of every view is at an instant; the page is first written by Python and then the script sets the same attributes at every step.

## The test

`test-replay.py SITE` (Chrome found in `PATH`, `$CHROME` or `--chrome`; it uses `--no-sandbox`) prints one line for each check and exits 1 if one fails. For the walk run, in each view and at three instants: every foot is drawn within one pixel of where Python projects it from `trace.json`; touching feet are discs, others rings; the whole drawing, and the readings, equal those of Python; names, far legs, floor line, scale bar. Also: Python and JavaScript projections on arbitrary points; speeds against the measured 1x; keyboard, slider, buttons, event list; no console error and no request off the local folder; the page from `file://`; JavaScript off; the system theme; the width of a phone. `--shots DIR` writes screenshots.
