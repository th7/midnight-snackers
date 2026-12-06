# Browser tests

The simulator's pages are the part of it nothing tests. `tools/renderer/check.mjs`
loads `field.glb` with the three.js the page uses, which says the model is
sound and the library accepts it, but it runs in node: there is no canvas, no
WebGL, and nothing has ever seen the field drawn. A page that throws on its
first frame, or draws the field behind the camera, or draws nothing at all
because a shader failed to compile, passes every gate we have.

A browser is what closes that. This says what the image needs for one.

## The browser

`.my-agent/Dockerfile` installs Debian's `chromium` and `fonts-liberation`, and
runs the browser once in the layer that installed it so an image that cannot
start one is a failed build rather than a failed test weeks later. Debian's
package rather than a build fetched from a URL: it is packaged for whichever
architecture the image is built for, and apt brings the shared libraries with
it, which is a long list and a quiet failure to get wrong.

`CHROME_BIN` and `PUPPETEER_EXECUTABLE_PATH` point at it, and the two download
switches are off, so a harness uses that browser rather than fetching a second
copy — which on linux-arm64 is either missing or a duplicate.

## Why the flags

**`--no-sandbox` is not optional here.** Chromium sandboxes itself with a setuid
helper, the image strips every setuid bit on purpose, and containers run with
`--security-opt no-new-privileges`. The sandbox cannot start, so a test that
omits the flag hangs or dies with a message about the sandbox rather than about
the page. The browser is only ever pointed at our own bench, so the trade is
one we can make deliberately — but it is a trade, and it is why this is written
down rather than discovered.

**`--disable-dev-shm-usage`** belongs in the test harness, not the image: a
container's `/dev/shm` is 64 MB by default and Chromium will run out of it part
way through a page and crash in a way that reads as a flaky test.

**WebGL needs SwiftShader.** There is no GPU, so Chromium falls back to its
software rasteriser. Newer Chromium refuses that fallback unless asked:

```
--enable-unsafe-swiftshader --use-gl=angle --use-angle=swiftshader
```

Software rendering is slow, and it is also the only way these tests come out the
same on two machines. A GPU would make them faster and make the pixels depend on
a driver — which for a test that looks at pixels is the difference between a
verdict and a coin toss.

## The test

`tools/browser/check.mjs`, driven by Playwright, run by `python3 tools/run_tests.py client` with
everything else. It serves the simulator's resource directory over a throwaway HTTP
server -- the live view at `/runs/1/`, its assets under `/assets`, exactly as the
bench lays them out -- opens the page, and asks what nothing else can ask:

- the page threw nothing and no request it made failed;
- the model reached the page, with its parts and its triangles;
- and a frame actually rasterised some of them.

That last one is the point. `renderer.info.render.triangles` after a frame is how a field
that loaded and was not drawn is told from one that was: a camera pointed away, or a
frustum that culls everything, leaves a page that has fetched every byte it asked for and
shows the background colour. The page exposes `window.replayPage` for this and nothing
else.

A failing run writes `tools/browser/field-as-drawn.png`, which CI keeps with the test
results, because the first question about a page that did not draw is what it did draw.

## What the checks cost

Building the field scene in software is the dear thing here: a four megabyte model, three
hundred parts, eleven materials merged, and a frame that takes a tenth of a second to
rasterise. Everything else these checks do is free beside it, so the number that matters
is how many times a page builds one, and `python3 tools/run_tests.py client` prints what each
check took so that number is not guessed at:

```
what the tool tests cost
  python          0.0s
  renderer        0.2s
  browser        11.9s
  dashboard       2.5s
  replay         12.7s
  cost            9.5s
  all of it      36.9s
```

A time is the machine's, so it is printed and never judged; what is pinned about the
scene is its draws and its triangles, in the **budget**.

Two builds went that way. `check.mjs` opened a second page at the same URL to play the
run in, which meant loading the model and building its scene twice over: the checks
before it leave the page as they found it, and only the playing moves it off its first
tick, so it plays in the page already open. And the probe in `cost.mjs` that holds the
measurement to what it says it measures -- a renderer and a triangle of its own -- asked
for the page that draws the field, which it then never looked at; it asks for
`?view=flat` instead, the same page and the same modules with no scene built.

## The other page a browser is the only witness to

`tools/browser/dashboard.mjs` opens the **simulator's page** -- the one the **local
simulator** serves, with the Robot, Simulate, Launch Sim and Spindexer Sim tabs -- the same way,
over a throwaway server that answers `/` and `/sim/*` as the local simulator does, with
the real `dashboard.html`.

When the page also carried an editor, it had been checked only by asserting that its
source *contains* the editor's constructor, which says the page was written, never that
it runs. It did not run on an iPad: the page asked its dark-mode media query for
`addEventListener`, which an iPadOS 13 WebKit has not got, and the `TypeError` stopped
the page's one script before it wired a tab. What that looked like was tabs that did not
move -- which is also what a server with nothing to show looks like.

So the check opens the page twice:

- **on this engine**, where the Simulate tab opens and lists its op modes, a run is a
  game only when the box says so, and the Launch Sim and Spindexer Sim tabs set out their
  settings and do what they offer;
- **on an engine shaped like an older iPad's**, where `MediaQueryList` carries
  `addListener` and nothing else, and `ResizeObserver`, `requestIdleCallback`,
  `structuredClone`, `Intl.Segmenter` and `replaceChildren` are missing, so a page that
  needs one is a page of ours that forgot to feature-test it. All of the above must
  still hold.

A page that cannot start a piece of itself must not be indistinguishable from a page with
nothing to say. The page keeps `window.simulatorPage` -- `started`, and `broke` as a list
of part and message -- for the check to read, and shows the same thing to whoever is
looking at it.

`tools/browser/simulator.mjs` opens the same `dashboard.html` as the local simulator
serves it, over a throwaway server that answers `/` and `/sim/*` and nothing else. There
the page is titled Simulator, offers Robot, Rig, Simulate, Launch Sim and Spindexer Sim alone, opens on
Simulate even when it is asked for the `#edit` an old link may carry, shows a checkout
that does not compile by its file and line, runs an op mode and lists it with the robot
description it was made on, and sets out both sims'
settings, on this engine and on one shaped like an older iPad's. Every request it makes
is recorded, and any outside `/sim` fails the check.

`tools/browser/robot.mjs` opens the same `dashboard.html` on its **Robot tab**, over a
throwaway server that answers `/sim/robot` with what the bench itself answered, kept at
`tools/browser/robot-answers.json`: the listing, a moved dead wheel saved, a flattest
battery above the freshest refused, every edit reset, a motor rewired, and a file an
older build kept recalled. The server takes only the edits those answers were made
from, so a tab that sends anything else fails the check. There the tab comes first,
lists every device and every value with its range and sentence, saves a moved wheel,
marks it and shows it again when opened anew, shows the refusal beside the battery with
nothing saved, rewires a motor, puts everything back with Reset all, offers each
mechanism's direction by what positive power does, the four drive motors' among them, shows what it
could not keep from the older file, and does not scroll sideways on a phone.
`SimRobotTabTest` fails when the bench's answers are no longer shaped as the ones kept,
saying to regenerate them with `-DsimTrace.regenerate=true`.

`tools/browser/rig.mjs` opens the same `dashboard.html` on its **Rig tab**, over a
throwaway server that answers `/sim/rigs` with what the bench itself answered, kept at
`tools/browser/rig-answers.json`: no rig, a rig named as no file can be refused,
`arm-test` created, an arm added, its gear ratio saved at 40:1, a gear ratio of 0
refused, the arm removed, the rig renamed and deleted, and a rig in a newer format
listed. The server takes only the requests those answers were made from, so a tab that
sends anything else fails the check. There the tab comes after Robot, shows the refused
name's rule beside it, sets out the added arm's values with their labels, units and
ranges, saves the whole rig on each change, shows the refused gear ratio's rule beside
it with nothing saved and puts it back, deletes a rig only once asked, says why a rig
in a newer format cannot be read, and does not scroll sideways on a phone.
`SimRigTabTest` fails when the bench's answers are no longer the ones kept, saying to
regenerate them with `-DsimTrace.regenerate=true`.

`tools/browser/rig-run.mjs` runs an op mode on a rig from the Rig tab, over a
throwaway server answering with what the bench and a real run answered, kept at
`tools/browser/rig-run-answers.json`: the catalog, the live page of `Arm half up` on
`arm-test` before its first tick, and the written pages of `Arm half up` (power 0.5
from the lower stop), `Arm let go` (power 0 from 45°) and `Arm to 300` (`RUN_TO_POSITION`
to 300 ticks at power 0.6 from the lower stop), each a 3 s run in the simulator. The tab offers the catalog's op modes and sends `POST /sim/run` naming the
rig. The live page tells the bench it is ready, offers Stop while the run goes on,
follows the ticks to the arm at its upper stop drawing 4.25 A, lists `leftFront` as
idle and draws every plot. The replay begins at the lower stop and climbs to the upper
stop with the current climbing to stall, scrubs and plays, the arm let go falls to
its lower stop, and the arm run to 300 ticks reads busy as it sets off and not once it
has settled there, its busy plot drawing both. The run page does not scroll sideways on a phone.
`SimRigRunPageTest` fails when those answers are no longer the ones a run gives,
saying to regenerate them with `-DsimTrace.regenerate=true`.

`tools/browser/launch.mjs` opens the **Launch Sim's page** the same way, over a
throwaway server that answers `/launches/<id>/shot` with shots built by hand -- a lob
into a cell, a spinning bounce, a shot over a wall -- and with the shot the bench itself
served for the default launch, kept at `tools/browser/launch-shot.json`. The hand-built
ones are kinematics a test can reason about to the millimetre; the bench's own is the
one that says the page and the server still agree, and `SimLaunchPageTest` fails when
the shot the server serves is no longer shaped as the one kept, saying to regenerate it
with `-DsimTrace.regenerate=true`.

`tools/browser/login.mjs` opens the **robot gateway's login page** the same way. A
teammate says which robot to work on when they ask to join, so the check holds the page
to it in a browser: the form does not go while no robot is picked -- none is picked for
anybody -- and once one is, the login asks for that one. Once the admin approves, the
page shows the `adb connect` line from `/relay`, with Copy the one thing left to press.

`tools/browser/admin.mjs` opens the **admin page**, where a name is one user however many
times they log in: each row lists their logins and the robot each is for, a pending one
can be approved, a user can be deleted, and the relay panel says whose adb connection is
relayed, whether the hub could be reached and what teammates open. The field models are
built at the resolution picked, and the page asks for nothing the gateway no longer
serves -- no files, no constants, no robots to let users onto.

Chromium with an API deleted is not WebKit, and this cannot prove the page runs on a real
iPad; no engine we can run here can. It proves the page needs nothing that engine has not
got, which is the part that was wrong.

## Two browsers, and why

In the image, Chromium comes from apt and `CHROME_BIN` points at it; Playwright's own
download is switched off, because there is no linux-arm64 build it would rather use.

In CI, on `ubuntu-latest`, `npx playwright install --with-deps chromium` fetches
Playwright's build and the shared libraries it needs, and `CHROME_BIN` is unset so
Playwright uses its own — asked for as `channel: 'chromium'`, the full browser.
Playwright's default is `chrome-headless-shell`, which is the faster build and the one
without the graphics stack WebGL needs. A page that draws does not draw in it, and the
way that failure arrives is a timeout waiting for a page that threw while making its
renderer, which says nothing about WebGL at all.

So the command is the same in both places and the browser is not quite. Both are
Chromium, both render through SwiftShader, and the checks are about whether a page draws
rather than about exact pixels -- but it is a difference, and if a page test ever
disagrees between the two, this is the first place to look.

## What a frame costs

`tools/browser/cost.mjs` is the same browser put to a different question: not
whether the page draws, but what drawing it costs.

    node tools/browser/cost.mjs                 # measure, and check the budget
    node tools/browser/cost.mjs --regenerate    # record a new budget

The probe is `framecost.js`, served with the page's other assets, and the page
itself runs it: tick **measure rendering cost** under the field, or ask for it
outright at **<http://localhost:21986/sim/runs/1/?cost>**, and it measures and
prints the reading into the HUD. That is how a frame is measured on a tablet,
where no harness runs -- open the bench's address on the device and read it.

Three things make the number mean something.

**It renders as fast as it can, not once a frame.** A page held to the
display's refresh reports 60 fps whether a frame takes 2 ms or 16, so the probe
renders in a tight loop instead, outside `requestAnimationFrame`.

**It waits for the GPU.** `render()` returns when the commands are queued, not
when they are drawn, so a block of renders is followed by a one-pixel
`readPixels`, which cannot answer until the queue has drained. The reading
carries both: the time to *submit* a frame, which is the CPU's share, and the
time for one to *finish*. A frame that is cheap to submit and dear to finish is
GPU-bound; the other way round is draw calls.

**It renders enough of them to out-measure the clock.** `performance.now()` is
deliberately coarse, so the probe doubles the number of renders in a block
until the block takes 50 ms, and divides. On a machine where even the cap is
too quick, it reports that it could not judge rather than a number that is the
clock's resolution. A measurement nobody could take must not read like one that
was.

**Draw calls are counted, not asked for.** `renderer.info.render.calls` counts
the colour pass only: five shadow-casting meshes report five calls whether the
shadow pass runs or not, though the GPU drew them ten times. So the probe wraps
the context's `drawElements` and `drawArrays` for one frame and counts what
actually happens. The shadow pass turned out to be nearly half of them, which
no number three.js reports would have said.

## Batching, and what it did and did not buy

The field model has 305 parts and 11 materials, and it was drawn as 305
meshes: a draw call for each, and another for each shadow caster. `fieldscene.js`
now merges the geometry of every part that shares a material into one mesh,
which took a frame from **620 draws to 164 with shadows, and 338 to 89
without**, and the geometries on the GPU from 370 to 89. Not everything can
merge: the goal tags are read back by name to work out where a tag hangs, and
anything that has to move or be hidden by itself -- each hive's parts, the
tape, the game pieces -- is merged only within the group that moves it. What a
merged mesh was made of is kept in its `userData.from`, so the scene can still
be asked whether the perimeter is in it.

The triangles are unchanged, and a merge that lost any fails the load rather
than drawing a field that is quietly missing parts.

**It bought nothing measurable here, and that is the expected result.** Frame
time on SwiftShader did not move: 161 ms before and 165 ms after with shadows,
which is inside the noise. Software rasterising 266,539 triangles is what this
machine spends a frame on, and issuing the draw calls was never the cost. What
did move is the half of the reading that measures the CPU: submitting a frame
went from 1.5 ms to 0.7 ms with shadows, and 0.9 ms to 0.5 ms without.

That is the whole case for the change, and it is a case about a machine we
cannot test on. A tablet's GPU rasterises this scene without noticing; what
costs it is per-draw driver work, which is the number that fell. So the change
is justified by the draw count and the submit time, not by a frame time -- and
the frame time on a real device is still an open question that only a device
can close.

One trade-off comes with it: a merged mesh is culled as a whole, so a camera
that used to cull individual parts may now draw them. At the field's size, with
the whole field usually in view, nothing measurable changed.

## Getting a reading off a GPU

Everything above draws in software, and every number of time it produces is
SwiftShader's rather than a GPU's. Nothing here can change that: this container
has no `/dev/dri` and GitHub's standard runners have no GPU either, so neither
the image nor CI can ever answer what a frame costs on hardware.

Two places can.

**A machine with a GPU.** The harness runs anywhere node and Chromium do, and
`--gpu` drops the three flags that force SwiftShader:

    node tools/browser/cost.mjs --gpu
    node tools/browser/cost.mjs --gpu --headed

The second is worth trying when the first still reports software: headless
Chromium does not always reach the GPU. Only the cost check takes `--gpu`. The
correctness checks stay on SwiftShader deliberately, because coming out the
same on two machines is the whole point of them.

**The device itself**, which is the reading that actually settles a question
about a tablet: open a run on it and tick **measure rendering cost**, at
whichever resolution the tablet would be used at.

Either way the reading says what drew it, and **a software reading can never be
passed off as a hardware one**. The page marks itself when it is drawn in
software, `--gpu` fails rather than reporting SwiftShader's times as a GPU's,
and a run *without* `--gpu` that finds itself on hardware fails too, because
the correctness checks were promised determinism. One rule decides all three,
`inSoftware` in `framecost.js`, and a table of real renderer strings -- Apple,
NVIDIA, Adreno, Mali, Intel against SwiftShader, llvmpipe, a software
rasteriser -- holds it to telling them apart.

The counts do not care: draws, calls and triangles are three.js and our own
bookkeeping, identical on either. So the budget is checked on whatever ran, and
only the times need a GPU to mean anything.

## The budget

`tools/browser/scene-budget.json` records the counts that do not vary with the
machine -- draws, colour-pass calls and triangles -- and the check fails when
they move. Timings are printed and never asserted: they are a property of
whatever ran them, and SwiftShader's are a hundred times a real GPU's.

It is a change detector, not a judgement, and the same deal as a golden trace:
a missing budget fails rather than passing for want of anything to compare, and
a regenerating run fails too, because a run that wrote the answer down has not
checked it. An intended change is read and then regenerated.

## What a test can then say that nothing else can

- The page loads with no uncaught error and no failed request.
- `THREE.WebGLRenderer` starts, which is where a missing extension or a shader
  that will not compile shows up.
- The scene has the parts, and the camera is looking at them: a render that
  produces only the background colour is a field off screen, and no other gate
  we have can tell that from a field drawn correctly.
- The controls orbit, and the page survives a resize.
- The dashboard starts: on this engine, on one missing what an older tablet's is missing,
  and, when a piece of it cannot start, loudly.
- The Launch Sim's page plays a shot: the pollen drawn with its holes and turned the way
  it spins, every frame where it should be and between frames where its flight puts it,
  launches swapped and ghosted by the fragment without reloading, the colliders drawn from
  the shot's own list, a narrow frame that still shows the field and the play button, and
  the shot the bench itself serves, whose shape `SimLaunchPageTest` holds to the bench's.
- The Launch Sim tab: its settings to the right of a view at least 480 px wide with Launch
  in sight, on this engine and an older tablet's; groups that open as listed; the bounce
  grid; a preview and the aim; a launch that posts the form and shows itself by changing
  only the view's fragment; comparing; using a launch's settings again; and a refused
  setting marked where it is.

