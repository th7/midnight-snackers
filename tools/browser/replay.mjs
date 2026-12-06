import fs from 'node:fs';
import http from 'node:http';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { chrome, GAMEPAD } from './bench.mjs';
import { asTheBenchServesIt } from './model.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));
const sim = path.join(here, '..', '..', 'TeamCode', 'src', 'test', 'resources',
                      'org', 'firstinspires', 'ftc', 'teamcode', 'sim');

const TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.glb': 'model/gltf-binary',
  '.png': 'image/png'
};

const FIELD_IN = 141.17;
const ROBOT_IN = 18;
const WALL_IN = 12.2;
const NAME = 'ReplayCheckAuto';
const ASSETS = '../../assets/';
// The one line a server gets to say about what a page draws when nobody asks for a resolution by
// name: the admin page's setting, served as an asset like the models it names.
const DEFAULT_ASSET = 'field-default.js';
const SAID = { low: "The low field committed with the project: this computer has kept none of the host's." };

const wrong = [];
function check(ok, saying) {
  if (!ok) {
    wrong.push(saying);
  }
}

function aRunToPlay(model) {
  const moved = model.moved;
  const blue = model.hives.find((h) => h.alliance === 'Blue');
  const places = (n) => moved.map((piece, i) => i === 0 ? [n * 6, n * 3, piece.radius] : piece.centre);
  const overlay = [{ ops: [
    { type: 'STROKE', color: '#4CAF50' },
    { type: 'POLYLINE', xPoints: [0, 24, 36], yPoints: [0, 24, -12] }
  ] }];
  return {
    name: NAME,
    kind: 'auto',
    live: false,
    outcome: 'done',
    madeOn: 'Parallel dead wheel, left of centre -1.5 in (built -0.25)',
    ticks: [0, 1, 2].map((n) => ({
      t: n * 0.25,
      x: -30 + n * 12,
      y: -20 + n * 5,
      heading: n * 0.4,
      step: `${n}. drive`,
      powers: [1, 0.5, -0.5, -1],
      packets: n === 0 ? [] : overlay,
      pieces: places(n),
      tilt: n === 1 && blue ? { Blue: blue.tilt - 25 } : undefined,
      mechanisms: [
        { held: 0, intake: 'still', spinner: { way: 'still', speed: 0 }, ramp: { degrees: 0, up: false },
          fed: 0, handing: 'spinner_not_clockwise',
          flywheels: { front: { way: 'still', rpm: 0 }, back: { way: 'still', rpm: 0 }, mismatch: 0 },
          launcher: { launched: 0 } },
        { held: 1, intake: 'in', spinner: { way: 'clockwise', speed: 0.9, turns: 0.2 }, ramp: { degrees: 36.45, up: true },
          fed: 1, handing: 'handing',
          flywheels: { front: { way: 'launching', rpm: 2571.4 }, back: { way: 'launching', rpm: 2400 },
                       mismatch: 33.9 },
          launcher: { launched: 1 } },
        { held: 2, intake: 'out', spinner: { way: 'counterclockwise', speed: 0.5, turns: 0.15 }, ramp: { degrees: 10, up: false },
          fed: 1, handing: 'ramp_down',
          flywheels: { front: { way: 'wrong_way', rpm: -1000 }, back: { way: 'launching', rpm: 2571.4 },
                       mismatch: -706.2 },
          launcher: { launched: 1, stays: 'front_wheel_wrong_way' } }
      ][n]
    }))
  };
}

function importMapFor(assets) {
  return '<script type="importmap">\n{"imports": {"three": "' + assets + 'vendor/three.module.min.js", '
      + '"three/addons/": "' + assets + 'vendor/jsm/"}}\n</script>';
}

function filled(template, model, run, assets) {
  return template
      .replace('__GAMEPAD__', () => GAMEPAD)
      .replace('__IMPORTMAP__', assets === null ? '' : importMapFor(assets))
      .replace('__ASSETS__', JSON.stringify(assets))
      .replace('__TITLE__', NAME)
      .replace('__FIELD_IN__', String(FIELD_IN))
      .replace('__ROBOT_IN__', String(ROBOT_IN))
      .replace('__WALL_IN__', String(WALL_IN))
      .replace('__FIELD__', JSON.stringify(model))
      .replace('__DATA__', JSON.stringify(run));
}

function served(page, live, ticks, game, liveGame, waiting) {
  const server = http.createServer((request, response) => {
    const asked = decodeURIComponent(request.url.split('?')[0]);
    if (asked === '/waiting/runs/1/ticks') {
      const from = Number(new URL(request.url, 'http://x').searchParams.get('from') || 0);
      const begun = waiting.ready || waiting.late;
      const sent = begun ? ticks.slice(from) : [];
      response.writeHead(200, { 'Content-Type': 'application/json' });
      const over = waiting.ready && !waiting.late && from >= ticks.length;
      response.end(JSON.stringify({ outcome: over ? 'done' : null, ticks: sent }));
      return;
    }
    if (asked === '/waiting/runs/1/') {
      response.writeHead(200, { 'Content-Type': TYPES['.html'] });
      response.end(waiting.page);
      return;
    }
    // A game still waiting for its first tick: the bench answers with none until the check lets the
    // robot out, so what the page does before there is a robot to watch is a state it can be seen in.
    if (asked === '/livegame/runs/1/ticks') {
      const from = Number(new URL(request.url, 'http://x').searchParams.get('from') || 0);
      const sent = liveGame.started ? ticks.slice(from) : [];
      response.writeHead(200, { 'Content-Type': 'application/json' });
      response.end(JSON.stringify({ outcome: liveGame.started && from >= ticks.length ? 'done' : null, ticks: sent }));
      return;
    }
    if (asked === '/livegame/runs/1/') {
      response.writeHead(200, { 'Content-Type': TYPES['.html'] });
      response.end(liveGame.page);
      return;
    }
    if (asked === '/game/runs/1/') {
      response.writeHead(200, { 'Content-Type': TYPES['.html'] });
      response.end(game);
      return;
    }
    if (asked === '/live/runs/1/ticks') {
      const from = Number(new URL(request.url, 'http://x').searchParams.get('from') || 0);
      response.writeHead(200, { 'Content-Type': 'application/json' });
      response.end(JSON.stringify({ outcome: from >= ticks.length ? 'done' : null, ticks: ticks.slice(from) }));
      return;
    }
    if (asked === '/live/runs/1/') {
      response.writeHead(200, { 'Content-Type': TYPES['.html'] });
      response.end(live);
      return;
    }
    if (asked === '/favicon.ico') {
      response.writeHead(204).end();
      return;
    }
    const withoutModel = asked.startsWith('/nomodel/');
    // A server whose default is low serves that one line; everything else it serves is the
    // same. Which is all the page has to go on, and all this has to stand in for.
    const toldToDrawLow = asked.startsWith('/default-low/');
    const relative = withoutModel ? asked.slice('/nomodel'.length)
        : toldToDrawLow ? asked.slice('/default-low'.length)
        : asked.startsWith('/live/') ? asked.slice('/live'.length)
        : asked.startsWith('/game/') ? asked.slice('/game'.length)
        : asked.startsWith('/livegame/') ? asked.slice('/livegame'.length)
        : asked.startsWith('/waiting/') ? asked.slice('/waiting'.length) : asked;
    if (relative === '/runs/1/') {
      response.writeHead(200, { 'Content-Type': TYPES['.html'] });
      response.end(page);
      return;
    }
    const asset = relative.startsWith('/assets/') ? relative.slice('/assets/'.length) : null;
    if (toldToDrawLow && asset === DEFAULT_ASSET) {
      response.writeHead(200, { 'Content-Type': TYPES['.js'] });
      response.end("export const DEFAULT_RESOLUTION = 'low';\n" + `export const FIELD_SAID = ${JSON.stringify(SAID)};\n`);
      return;
    }
    const file = asset && path.resolve(sim, asset);
    if (!file || !file.startsWith(path.resolve(sim)) || !fs.existsSync(file)
        || (withoutModel && asset === 'field.glb')) {
      response.writeHead(404).end('no');
      return;
    }
    response.writeHead(200, { 'Content-Type': TYPES[path.extname(file)] || 'application/octet-stream' });
    response.end(fs.readFileSync(file));
  });
  return new Promise((resolve) => server.listen(0, '127.0.0.1', () => resolve(server)));
}

// A page asks for the resolution it draws at -- high, unless told otherwise -- and nothing here has
// built one, so the 404 that sends it back down to the committed model is the working case rather
// than a fault. What must not be quiet is the page's own account of it, which is checked separately.
const UNBUILT = /field-(high|medium)\.glb/;
// The console says only "Failed to load resource", without naming it; the response that goes with it
// does name it. So a bare 404 in the console is forgiven only when a model 404 was actually seen.
const BARE_404 = /Failed to load resource.*404/;

function faults(threw) {
  const unbuilt = threw.some((said) => UNBUILT.test(said) && said.includes('404'));
  return threw.filter((said) => {
    if (UNBUILT.test(said) && said.includes('404')) {
      return false;
    }
    return !(unbuilt && BARE_404.test(said));
  });
}

async function opened(browser, url) {
  const open = await browser.newPage({ viewport: { width: 1100, height: 900 } });
  const threw = [];
  open.on('pageerror', (e) => threw.push(String(e && e.message ? e.message : e)));
  open.on('response', (r) => { if (r.status() >= 400) threw.push(`${r.url()} answered ${r.status()}`); });
  open.on('console', (m) => {
    if (m.type() === 'error') {
      threw.push(`the page logged an error: ${m.text()}`);
    }
  });
  await open.goto(url, { waitUntil: 'load', timeout: 60_000 });
  await open.waitForFunction(() => window.replayPage && window.replayPage.settled, null, { timeout: 90_000 });
  return { open, threw };
}

const readPanels = (open) => open.evaluate(() => ({
  title: document.getElementById('title').textContent,
  outcome: document.getElementById('outcome').textContent,
  madeOn: document.getElementById('made-on').hidden ? null : document.getElementById('made-on').textContent,
  step: document.getElementById('step').textContent,
  pose: document.getElementById('pose').textContent,
  held: document.getElementById('held').textContent,
  intake: document.getElementById('intake').textContent,
  spinner: document.getElementById('spinner').textContent,
  ramp: document.getElementById('ramp').textContent,
  fed: document.getElementById('fed').textContent,
  handing: document.getElementById('handing').textContent,
  front: document.getElementById('flywheel-front').textContent,
  back: document.getElementById('flywheel-back').textContent,
  mismatch: document.getElementById('mismatch').textContent,
  launcher: document.getElementById('launcher').textContent,
  wrong: ['intake', 'spinner', 'ramp', 'flywheel-front', 'flywheel-back', 'mismatch', 'launcher'].filter((id) => document.getElementById(id).classList.contains('wrong')),
  ticks: Number(document.getElementById('scrub').max),
  drawing: window.replayPage.drawing,
  problem: window.replayPage.problem
}));

const twoFrames = (open) => open.evaluate(
    () => new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(r))));

const scrubTo = (open, to) => open.evaluate((i) => {
  const scrub = document.getElementById('scrub');
  scrub.value = String(i);
  scrub.dispatchEvent(new Event('input', { bubbles: true }));
}, to);

async function litPixels(browser, png) {
  const page = await browser.newPage();
  try {
    return await page.evaluate(async (bytes) => {
      const blob = new Blob([new Uint8Array(bytes)], { type: 'image/png' });
      const bitmap = await createImageBitmap(blob);
      const canvas = document.createElement('canvas');
      canvas.width = bitmap.width;
      canvas.height = bitmap.height;
      const context = canvas.getContext('2d');
      context.drawImage(bitmap, 0, 0);
      const data = context.getImageData(0, 0, bitmap.width, bitmap.height).data;
      let lit = 0;
      for (let i = 0; i < data.length; i += 4) {
        if (data[i] > 24 || data[i + 1] > 24 || data[i + 2] > 24) {
          lit++;
        }
      }
      return lit;
    }, Array.from(png));
  } finally {
    await page.close();
  }
}

async function theLiveViewDrawsTheFieldModel(browser, base, run) {
  const { open, threw } = await opened(browser, `${base}/runs/1/`);
  try {
    const panels = await readPanels(open);
    check(faults(threw).length === 0, `the live view threw: ${faults(threw).join('; ')}`);
    check(panels.drawing === 'solid',
          `the live view drew the ${panels.drawing} field, not the model: ${panels.problem}`);
    check(panels.title.includes(NAME), `the page is titled "${panels.title}", not the run's name`);
    check(/done/i.test(panels.outcome), `the page says the run ended "${panels.outcome}", not done`);
    check(panels.madeOn === `Robot description: ${run.madeOn}`,
          `the page names the robot it was made on as "${panels.madeOn}", not the run's "${run.madeOn}"`);
    check(panels.ticks === run.ticks.length - 1,
          `the scrub covers ${panels.ticks + 1} ticks of ${run.ticks.length}`);
    check(panels.step === '0. drive', `the first tick's step reads "${panels.step}"`);
    check(panels.held === '0', `the first tick shows "${panels.held}" held, not 0`);
    check(panels.intake === 'still', `the first tick shows the intake "${panels.intake}", not still`);
    check(panels.spinner === 'still', `the first tick shows the spinner "${panels.spinner}", not still`);
    check(panels.ramp === '0.0° down', `the first tick shows the ramp "${panels.ramp}", not 0.0° down`);
    check(panels.fed === '0', `the first tick shows "${panels.fed}" fed, not 0`);
    check(panels.handing === 'spinner not turning clockwise',
          `the first tick says it hands nothing over because "${panels.handing}"`);
    check(panels.front === 'still', `the first tick shows the front flywheel "${panels.front}", not still`);
    check(panels.back === 'still', `the first tick shows the back flywheel "${panels.back}", not still`);
    check(panels.mismatch === 'even', `the first tick shows the flywheels' mismatch "${panels.mismatch}", not even`);
    check(panels.launcher === '0 launched', `the first tick shows the launcher "${panels.launcher}", not 0 launched`);
    check(panels.wrong.length === 0, `a robot doing nothing shows ${panels.wrong.join(', ')} the wrong way`);

    await twoFrames(open);
    const first = await open.evaluate(() => ({
      drawn: window.replayPage.drawnTriangles,
      parts: window.replayPage.loaded && window.replayPage.loaded.parts,
      robot: window.replayPage.robot,
      balls: window.replayPage.balls,
      hives: window.replayPage.hives
    }));
    check(first.parts > 100, `only ${first.parts} parts of the field model reached the live view`);
    check(first.drawn > 1000,
          `only ${first.drawn} triangles were drawn in a frame; the model loaded but is not on screen`);
    check(first.balls > 20, `only ${first.balls} game pieces are drawn`);
    check(first.hives === 2, `${first.hives} hives were found to lean`);
    check(first.robot && Math.abs(first.robot.x + 30) < 0.01,
          `the robot starts at x=${first.robot && first.robot.x}, not the tick's -30`);

    await scrubTo(open, run.ticks.length - 1);
    await twoFrames(open);
    const last = await readPanels(open);
    const at = run.ticks[run.ticks.length - 1];
    check(last.step === '2. drive', `after scrubbing to the end the step reads "${last.step}"`);
    check(last.held === '2', `the last tick shows "${last.held}" held, not 2`);
    check(last.intake === 'pushing out', `the last tick shows the intake "${last.intake}", not pushing out`);
    check(last.spinner === 'counterclockwise 50%',
          `the last tick shows the spinner "${last.spinner}", not counterclockwise 50%`);
    check(last.handing === 'ramp down', `the last tick says it hands nothing over because "${last.handing}"`);
    check(last.ramp === '10.0° down', `the last tick shows the ramp "${last.ramp}", not 10.0° down`);
    check(last.front === 'wrong way 1000 rpm',
          `the last tick shows the front flywheel "${last.front}", not wrong way 1000 rpm`);
    check(last.back === 'launching 2571 rpm', `the last tick shows the back flywheel "${last.back}"`);
    check(last.mismatch === '706 in/s back faster',
          `the last tick shows the flywheels' mismatch "${last.mismatch}", not 706 in/s back faster`);
    check(last.launcher === '1 launched, holds one: front wheel turning the wrong way',
          `the last tick shows the launcher "${last.launcher}"`);
    check(last.wrong.join(',') === 'intake,spinner,ramp,flywheel-front,launcher',
          `pushing out, turning counterclockwise, a ramp down while the spinner turns, a flywheel turning `
          + `the wrong way and a pollen kept in the launcher show only `
          + `${last.wrong.join(', ') || 'nothing'} the wrong way`);
    const reads = `x ${at.x.toFixed(1)} in, y ${at.y.toFixed(1)} in, `
        + `${(at.heading * 180 / Math.PI).toFixed(1)}°`;
    check(last.pose === reads, `the page shows the pose "${last.pose}", not the last tick's "${reads}"`);

    const ended = await open.evaluate(() => ({
      robot: window.replayPage.robot,
      trail: window.replayPage.trailPoints,
      overlay: window.replayPage.overlayLines,
      leaning: window.replayPage.leaning
    }));
    check(ended.robot && Math.abs(ended.robot.x - at.x) < 0.01,
          `the robot in the scene is at x=${ended.robot && ended.robot.x}, not the tick's ${at.x}`);
    check(Math.abs(ended.robot.heading - at.heading) < 0.01,
          `the robot in the scene faces ${ended.robot.heading}, not the tick's ${at.heading}`);
    check(ended.trail === run.ticks.length,
          `the robot's trail is ${ended.trail} points of ${run.ticks.length}; the live view drew no path`);
    check(ended.overlay > 0, "the dashboard's field overlay is not drawn, so the target and the plan are lost");

    await scrubTo(open, 1);
    await twoFrames(open);
    const tipped = await open.evaluate(() => window.replayPage.leaning);
    const feeding = await readPanels(open);
    check(feeding.spinner === 'clockwise 90%', `a tick turning clockwise shows the spinner "${feeding.spinner}"`);
    check(feeding.ramp === '36.5° up', `a tick with the ramp up shows it "${feeding.ramp}", not 36.5° up`);
    check(feeding.fed === '1', `a tick that has fed one shows "${feeding.fed}" fed`);
    check(feeding.handing === 'handing over', `a tick handing pollen over says "${feeding.handing}"`);
    check(feeding.front === 'launching 2571 rpm', `a tick launching shows the front flywheel "${feeding.front}"`);
    check(feeding.launcher === '1 launched', `a tick that has launched one shows the launcher "${feeding.launcher}"`);
    check(feeding.mismatch === '34 in/s front faster',
          `a tick whose front flywheel runs faster shows the mismatch "${feeding.mismatch}"`);
    check(feeding.wrong.length === 0, `a robot taking in and feeding shows ${feeding.wrong.join(', ')} the wrong way`);
    const fed = await open.evaluate(() => window.replayPage.reginald);
    check(fed.intake.showing === 'working', `an intake taking in is drawn ${fed.intake.showing}, not working`);
    check(fed.intake.turns > 0, `an intake taking in for a quarter second has turned its roller ${fed.intake.turns}`);
    check(fed.spinner.showing === 'working', `a spinner turning clockwise is drawn ${fed.spinner.showing}`);
    check(Math.abs(fed.spinner.turns - 0.2) < 1e-6,
          `the spinner is drawn ${fed.spinner.turns} turns round, not the tick's 0.2`);
    check(fed.ramp.showing === 'working' && Math.abs(fed.ramp.degrees - 36.45) < 0.01,
          `a ramp up at 36.45° is drawn ${fed.ramp.showing} at ${fed.ramp.degrees}°`);
    check(fed.front.showing === 'working' && fed.back.showing === 'working',
          `two flywheels launching are drawn ${fed.front.showing} and ${fed.back.showing}`);
    check(fed.front.speed > fed.back.speed && fed.back.speed > 0.3 && fed.front.speed < 0.5,
          `flywheels at 2571 and 2400 rpm of the HD Hex's 6000 fill their rings ${fed.front.speed} and ${fed.back.speed}`);
    check(fed.front.turns > 0 && fed.back.turns < 0,
          `two wheels throwing a pollen between them turn opposite ways, not ${fed.front.turns} and ${fed.back.turns}`);
    check(fed.held === 1, `a robot holding one pollen draws ${fed.held} in its spindexer`);
    check(!fed.inLauncher, 'a launcher that has thrown its pollen still draws one in it');
    check(fed.colours.working !== fed.colours.idle && fed.colours.working !== fed.colours.wrong
          && fed.colours.idle !== fed.colours.wrong,
          `working, idle and wrong are drawn ${JSON.stringify(fed.colours)}, which cannot be told apart`);

    await scrubTo(open, 2);
    await twoFrames(open);
    const wrongWay = await open.evaluate(() => window.replayPage.reginald);
    const showingWrong = ['intake', 'spinner', 'ramp', 'front', 'back'].filter((p) => wrongWay[p].showing === 'wrong');
    check(showingWrong.join(',') === 'intake,spinner,ramp,front',
          `pushing out, turning counterclockwise, a ramp down while the spinner turns and a flywheel turning `
          + `backward are drawn wrong on ${showingWrong.join(', ') || 'nothing'}`);
    check(wrongWay.intake.turns < fed.intake.turns,
          `an intake pushing out turned its roller from ${fed.intake.turns} on to ${wrongWay.intake.turns}`);
    check(wrongWay.front.turns < fed.front.turns,
          `a front flywheel turning backward turned from ${fed.front.turns} on to ${wrongWay.front.turns}`);
    check(wrongWay.held === 2, `a robot holding two pollen draws ${wrongWay.held} in its spindexer`);
    check(wrongWay.inLauncher, 'a launcher holding a pollen it cannot throw draws none in it');

    await scrubTo(open, 0);
    await twoFrames(open);
    const rest = await open.evaluate(() => window.replayPage.reginald);
    const notIdle = ['intake', 'spinner', 'ramp', 'front', 'back'].filter((p) => rest[p].showing !== 'idle');
    check(notIdle.length === 0, `a robot doing nothing draws ${notIdle.join(', ')} as busy`);
    check(rest.spinner.turns === 0, `a tick that says nothing of the spinner's turns draws it ${rest.spinner.turns} round`);
    check(rest.held === 0 && !rest.inLauncher, `a robot holding nothing draws ${rest.held} pollen`);
    await scrubTo(open, 1);
    await twoFrames(open);
    const again = await open.evaluate(() => window.replayPage.reginald);
    check(again.intake.turns === fed.intake.turns && again.front.turns === fed.front.turns,
          `scrubbing back to a tick draws its roller and wheels at ${again.intake.turns} and ${again.front.turns}, `
          + `not the ${fed.intake.turns} and ${fed.front.turns} they were drawn at before`);
    const legend = await open.evaluate(() => {
      const shown = document.getElementById('mechanism-legend');
      return shown && !shown.hidden ? shown.textContent : '';
    });
    check(/working/.test(legend) && /wrong way/.test(legend) && /idle/.test(legend),
          `the solid view's legend says "${legend}", which does not say what its colours mean`);
    check(Math.abs(tipped.Blue - ended.leaning.Blue) > 0.01,
          `the blue hive leans ${tipped.Blue} on the tick that tips it and ${ended.leaning.Blue} at rest, `
          + 'so the live view is not leaning it');
    check(Math.abs(ended.leaning.Blue) < 0.01,
          `the blue hive is still leaning at ${ended.leaning.Blue} a tick after it tipped back`);
    return true;
  } finally {
    await open.close();
  }
}

async function aRunStillAddingTicksIsFollowedInTheModel(browser, base, ticks) {
  const { open, threw } = await opened(browser, `${base}/live/runs/1/`);
  try {
    await open.waitForFunction(
        (many) => Number(document.getElementById('scrub').max) === many - 1, ticks.length, { timeout: 30_000 });
    await twoFrames(open);
    const panels = await readPanels(open);
    const followed = await open.evaluate(() => window.replayPage.robot);
    const last = ticks[ticks.length - 1];
    check(faults(threw).length === 0, `the live run threw: ${faults(threw).join('; ')}`);
    check(panels.drawing === 'solid', `a run still running drew the ${panels.drawing} field: ${panels.problem}`);
    check(followed && Math.abs(followed.x - last.x) < 0.01,
          `the live view followed to x=${followed && followed.x}, not the newest tick's ${last.x}; `
          + 'ticks that arrive after the model loaded do not reach the scene');
    check(/running|done/.test(panels.outcome), `a run being followed says "${panels.outcome}"`);
  } finally {
    await open.close();
  }
}

// Which field you are looking at is a thing to change while looking at it, not a sentence about what
// somebody chose in a query string. Low is the committed model, so choosing it is also the one path
// here that draws a field nobody had to build.
async function steppingThroughARunBuildsNoShaderAfterItsFirstDrawing(browser, base, ticks) {
  const { open, threw } = await opened(browser, `${base}/runs/1/`);
  try {
    const visiting = ticks.map((tick, i) => i);
    for (const i of visiting) {
      await scrubTo(open, i);
      await twoFrames(open);
    }
    await open.evaluate(() => {
      window.shadersBuilt = { linked: 0, deleted: 0 };
      for (const context of [WebGLRenderingContext, WebGL2RenderingContext]) {
        const link = context.prototype.linkProgram;
        const remove = context.prototype.deleteProgram;
        context.prototype.linkProgram = function (program) {
          window.shadersBuilt.linked++;
          return link.call(this, program);
        };
        context.prototype.deleteProgram = function (program) {
          window.shadersBuilt.deleted++;
          return remove.call(this, program);
        };
      }
    });
    for (const i of visiting.concat(visiting)) {
      await scrubTo(open, i);
      await twoFrames(open);
    }
    const built = await open.evaluate(() => window.shadersBuilt);
    check(faults(threw).length === 0, `stepping through the run threw: ${faults(threw).join('; ')}`);
    check(built.linked === 0 && built.deleted === 0,
          `stepping through ticks the view had already drawn linked ${built.linked} shader programs and deleted `
          + `${built.deleted}; each link stalls the page until the GPU has caught up`);
  } finally {
    await open.close();
  }
}

const framesDrawnOver = (open, frames) => open.evaluate(async (many) => {
  const before = window.replayPage.framesDrawn;
  for (let i = 0; i < many; i++) {
    await new Promise((r) => requestAnimationFrame(r));
  }
  return window.replayPage.framesDrawn - before;
}, frames);

async function framesDrawnFor(open, change) {
  const before = await open.evaluate(() => window.replayPage.framesDrawn);
  await change();
  await twoFrames(open);
  return (await open.evaluate(() => window.replayPage.framesDrawn)) - before;
}

async function theFieldIsDrawnWhenSomethingChangesAndOnlyThen(browser, base) {
  const free = await opened(browser, `${base}/runs/1/`);
  try {
    await framesDrawnOver(free.open, 60);
    const idle = await framesDrawnOver(free.open, 30);
    check(idle === 0, `a view nobody touches drew ${idle} frames of 30 while nothing in it changed`);

    const stepped = await framesDrawnFor(free.open, () => scrubTo(free.open, 1));
    check(stepped > 0, 'stepping to another tick drew no frame, so the view still shows the last one');

    const orbited = await framesDrawnFor(free.open, () => dragAcross(free.open, '#solid', -120, 40));
    check(orbited > 0, 'orbiting the field drew no frame, so the view did not turn');

    const themed = await framesDrawnFor(free.open, () => free.open.evaluate(() => {
      document.documentElement.setAttribute('data-theme', 'dark');
    }));
    check(themed > 0, 'changing the theme drew no frame, so the field kept the old background');
    check(faults(free.threw).length === 0, `a view drawn only when it changed threw: ${faults(free.threw).join('; ')}`);
  } finally {
    await free.open.close();
  }

  const game = await opened(browser, `${base}/game/runs/1/`);
  try {
    await framesDrawnOver(game.open, 60);
    const turned = await framesDrawnFor(game.open, () => dragAcross(game.open, '#solid', -120, 40));
    check(turned > 0, 'a driver turning their head drew no frame, so the view did not turn');
    const box = await game.open.locator('#solid').boundingBox();
    const back = await framesDrawnFor(
        game.open, () => game.open.mouse.dblclick(box.x + box.width / 2, box.y + box.height / 2));
    check(back > 0, 'a driver double-clicking to look back at the robot drew no frame');
    const idle = await framesDrawnOver(game.open, 30);
    check(idle === 0, `a game nobody touches drew ${idle} frames of 30 while nothing in it changed`);
  } finally {
    await game.open.close();
  }
}

async function goalTagsThatArriveOnceTheViewIsStillAreDrawn(browser, base) {
  const open = await browser.newPage({ viewport: { width: 1100, height: 900 } });
  const held = [];
  let release = null;
  const released = new Promise((go) => {
    release = go;
  });
  await open.route('**/textures/*', async (route) => {
    held.push(route.request().url());
    await released;
    await route.continue();
  });
  try {
    await open.goto(`${base}/runs/1/`, { waitUntil: 'load', timeout: 60_000 });
    await open.waitForFunction(() => window.replayPage && window.replayPage.settled, null, { timeout: 90_000 });
    await open.waitForFunction(() => window.replayPage.tags.length === 4, null, { timeout: 30_000 });
    await framesDrawnOver(open, 60);
    const idle = await framesDrawnOver(open, 30);
    const arriving = held.length;
    const before = await open.evaluate(() => window.replayPage.framesDrawn);
    release();
    await open.waitForFunction((many) => window.performance.getEntriesByType('resource')
        .filter((r) => /textures\//.test(r.name)).length >= many, arriving, { timeout: 30_000 });
    await framesDrawnOver(open, 10);
    const drawn = (await open.evaluate(() => window.replayPage.framesDrawn)) - before;
    check(arriving > 0 && idle === 0,
          `the tag artwork was held back from a view drawing ${idle} frames of 30, ${arriving} requests in`);
    check(drawn > 0, 'the goal tags\' artwork arrived after the view had gone still and no frame drew it');
  } finally {
    release();
    await open.close();
  }
}

async function theResolutionIsChosenOnThePage(browser, base) {
  const { open } = await opened(browser, `${base}/runs/1/`);
  try {
    const selector = open.locator('#resolution');
    check(await selector.count() === 1, 'the page offers no resolution selector');
    if (await selector.count() !== 1) {
      return;
    }
    check(await selector.inputValue() === 'high',
          `the selector shows ${await selector.inputValue()} where the page asked for high`);
    const offered = await selector.locator('option').allTextContents();
    check(offered.join(',') === 'colliders,low,medium,high',
          `the selector offers ${offered.join(', ')}, cheapest first it is not`);
    check(await open.locator('#measure-cost').isChecked() === false,
          'the cost is being measured without anybody asking');

    await Promise.all([open.waitForURL(/resolution=low/, { timeout: 30_000 }), selector.selectOption('low')]);
    await open.waitForFunction(() => window.replayPage && window.replayPage.settled, null, { timeout: 90_000 });

    const panels = await readPanels(open);
    check(panels.drawing === 'solid', `choosing low drew the ${panels.drawing} field`);
    check(!/has not been built/.test(panels.problem || ''),
          `low is the committed model, so nothing should have fallen back: "${panels.problem}"`);
    check(await open.locator('#resolution').inputValue() === 'low', 'the selector forgot what it was set to');
  } finally {
    await open.close();
  }
}

// The colliders are the first thing the same control offers, because "what am I looking at" is one
// question. They draw on a 2D canvas with no renderer behind them, so there is no frame to measure
// and the box that measures one says so by being unavailable rather than by failing when pressed.
async function theCollidersAreTheFirstThingTheSameControlOffers(browser, base) {
  const { open } = await opened(browser, `${base}/runs/1/`);
  try {
    await Promise.all([open.waitForURL(/view=flat/, { timeout: 30_000 }),
                       open.locator('#resolution').selectOption('colliders')]);
    await open.waitForFunction(() => window.replayPage && window.replayPage.settled, null, { timeout: 90_000 });

    const panels = await readPanels(open);
    check(panels.drawing === 'flat', `choosing the colliders drew the ${panels.drawing} field`);
    check(await open.locator('#resolution').inputValue() === 'colliders',
          'the control does not say the colliders are what is drawn');
    check(await open.locator('#measure-cost').isDisabled(),
          'the colliders offer a frame to measure, and they have no renderer to measure one with');

    await Promise.all([open.waitForURL(/resolution=medium/, { timeout: 30_000 }),
                       open.locator('#resolution').selectOption('medium')]);
    check(!/view=flat/.test(open.url()), `going back to a model kept the colliders: ${open.url()}`);
  } finally {
    await open.close();
  }
}

// Whether a frame is measured is a box on the page rather than a query string somebody knows about,
// and it measures whichever model is drawn -- so it carries the resolution with it.
async function theCostIsMeasuredWhenTheBoxIsTicked(browser, base) {
  const { open } = await opened(browser, `${base}/runs/1/?resolution=low`);
  try {
    await Promise.all([open.waitForURL(/cost/, { timeout: 30_000 }), open.locator('#measure-cost').check()]);
    await open.waitForFunction(() => window.replayPage && window.replayPage.cost, null, { timeout: 90_000 });

    check(/resolution=low/.test(open.url()), `ticking the box lost the resolution: ${open.url()}`);
    const cost = await open.evaluate(() => window.replayPage.cost);
    check(cost.model === 'field.glb', `it measured ${cost.model} rather than the model that is drawn`);
    check(await open.locator('#measure-cost').isChecked(), 'the box forgot it was ticked');
    check(await open.locator('#resolution').count() === 1, 'the reading wrote over the controls');
    const said = await open.evaluate(() => window.replayPage.said);
    check(/With shadows:/.test(said), `the page shows "${said}" rather than what a frame cost`);

    await Promise.all([open.waitForURL((url) => !/cost/.test(url.href), { timeout: 30_000 }),
                       open.locator('#measure-cost').uncheck()]);
  } finally {
    await open.close();
  }
}

// What a page draws when its query string names no resolution is the admin page's setting, and it
// reaches the page as one served line rather than as something the page decided for itself. So a
// page served by a server whose admin set low draws low: no query string, nothing to fall back from
// -- low being the committed model -- and the selector saying the same thing the server did.
async function thePageDrawsTheResolutionTheServerSetsAsDefault(browser, base) {
  const { open, threw } = await opened(browser, `${base}/default-low/runs/1/`);
  try {
    const panels = await readPanels(open);
    const drawn = await open.locator('#resolution').inputValue();
    check(faults(threw).length === 0, `a page told to draw low threw: ${faults(threw).join('; ')}`);
    check(panels.drawing === 'solid', `the page drew the ${panels.drawing} field: ${panels.problem}`);
    check(!/has not been built/.test(panels.problem || ''),
          `low is the committed model, so a page told to draw it fell back from nothing: "${panels.problem}"`);
    check(drawn === 'low', `the server said low and the page drew ${drawn}`);
    const said = await open.evaluate(() => window.replayPage.said);
    check(said.includes(SAID.low), `the page drew the committed low field and said "${said}", not which field it drew`);
  } finally {
    await open.close();
  }
}

// High is what a page asks for when it asks for nothing, and CI has fetched nothing -- so this is
// also the check that the default is high, and that a server which has not built it still draws.
async function theResolutionNobodyBuiltFallsBackAndSaysSo(browser, base, asked, file) {
  const { open, threw } = await opened(browser, `${base}/runs/1/${asked}`);
  try {
    const panels = await readPanels(open);
    const whole = new RegExp(`${file}|404`);
    const unexpected = threw.filter((said) => !whole.test(said));
    check(unexpected.length === 0, `${asked || 'the default'} threw: ${unexpected.join('; ')}`);
    check(threw.some((said) => said.includes(file)),
          `the page never asked for ${file}, so falling back proves nothing`);
    check(panels.drawing === 'solid',
          `a page asked for a resolution nobody built drew the ${panels.drawing} field instead of falling back`);
    check(/has not been built, so this is the low one/.test(panels.problem),
          `the page fell back and said "${panels.problem}", which does not say it fell back`);
  } finally {
    await open.close();
  }
}

async function theFlatDrawingIsStillThereToAskFor(browser, base) {
  const { open, threw } = await opened(browser, `${base}/runs/1/?view=flat`);
  try {
    const panels = await readPanels(open);
    check(threw.length === 0, `the flat view threw: ${threw.join('; ')}`);
    check(panels.drawing === 'flat', `?view=flat drew the ${panels.drawing} field`);
    await twoFrames(open);
    const drawn = await litPixels(browser, await open.locator('#field').screenshot());
    check(drawn > 2000, `only ${drawn} pixels of the flat field are drawn`);
  } finally {
    await open.close();
  }
}

async function aModelItCannotFetchFallsBackAndSaysSo(browser, base) {
  const { open } = await opened(browser, `${base}/nomodel/runs/1/`);
  try {
    const panels = await readPanels(open);
    check(panels.drawing === 'flat',
          `with no field model to fetch the page still claims to draw the ${panels.drawing} field`);
    check(/model|field/i.test(panels.problem),
          `the page fell back to the flat drawing and said "${panels.problem}", which does not say why`);
    await twoFrames(open);
    const drawn = await litPixels(browser, await open.locator('#field').screenshot());
    check(drawn > 2000, `the page fell back and then drew only ${drawn} pixels`);
  } finally {
    await open.close();
  }
}

// Where a game's drivers stand, as the bench tells the page: the middle of the blue alliance's area
// behind the -y wall, five feet up. The bench works it out from the field and SimBenchTest holds it
// to that; what is held here is what the page does with it.
const A_GAME = { period: 30, alliance: 'Blue', eye: [0, -98.8, 60], lookingAt: [0, 0, 0] };

const apart = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
const unitOf = (v) => { const n = Math.hypot(v[0], v[1], v[2]); return [v[0] / n, v[1] / n, v[2] / n]; };
const degreesBetween = (a, b) => {
  const u = unitOf(a), v = unitOf(b);
  return Math.acos(Math.max(-1, Math.min(1, u[0] * v[0] + u[1] * v[1] + u[2] * v[2]))) * 180 / Math.PI;
};
const directionFrom = (eye, at) => unitOf([at[0] - eye[0], at[1] - eye[1], at[2] - eye[2]]);
const towardTheMiddle = directionFrom(A_GAME.eye, A_GAME.lookingAt);
// A driver watches the middle of their robot, which is a cube ROBOT_IN on a side standing on the floor.
const towardTheRobot = (tick) => directionFrom(A_GAME.eye, [tick.x, tick.y, ROBOT_IN / 2]);

async function dragAcross(open, canvas, dx, dy) {
  const box = await open.locator(canvas).boundingBox();
  const x = box.x + box.width / 2, y = box.y + box.height / 2;
  await open.mouse.move(x, y);
  await open.mouse.down();
  await open.mouse.move(x + dx, y + dy, { steps: 8 });
  await open.mouse.up();
  await twoFrames(open);
}

// A game is watched from where its drivers stand, and a driver watches their robot: the view turns to
// follow it wherever it goes. A driver can turn their head to look somewhere else, and it stays there
// until they double-click, which looks back at the robot. They can do nothing else: they cannot walk
// round the field, fly over it or lean in.
async function aGameIsWatchedFromTheDriversOwnArea(browser, base, query, canvas, drawn, ticks) {
  const { open, threw } = await opened(browser, `${base}/game/runs/1/${query}`);
  const where = query || 'the field model';
  const lookingAt = async () => (await open.evaluate(() => window.replayPage.viewpoint)).facing;
  const goTo = async (i) => { await scrubTo(open, i); await twoFrames(open); };
  const last = ticks.length - 1;
  try {
    const panels = await readPanels(open);
    check(faults(threw).length === 0, `a game in ${where} threw: ${faults(threw).join('; ')}`);
    check(panels.drawing === drawn, `a game asked for ${where} drew the ${panels.drawing} field: ${panels.problem}`);
    await twoFrames(open);
    const first = await open.evaluate(() => window.replayPage.viewpoint);
    check(first && !first.orbiting, `a game in ${where} still orbits`);
    check(first && apart(first.eye, A_GAME.eye) < 0.01,
          `a game in ${where} is watched from ${first && first.eye}, not the driver's area at ${A_GAME.eye}`);
    check(first && degreesBetween(first.facing, towardTheRobot(ticks[0])) < 0.5,
          `a game in ${where} starts looking along ${first && first.facing}, not at the robot, which is `
          + `${first && degreesBetween(first.facing, towardTheRobot(ticks[0])).toFixed(1)} degrees away`);
    if (drawn === 'solid') {
      const triangles = await open.evaluate(() => window.replayPage.drawnTriangles);
      check(triangles > 1000, `from the driver's area only ${triangles} triangles are drawn; the field is not in view`);
    } else {
      const lit = await litPixels(browser, await open.locator(canvas).screenshot());
      check(lit > 2000, `from the driver's area only ${lit} pixels of the colliders are drawn`);
    }
    const clock = await open.locator('#time').textContent();
    check(/0:30 left/.test(clock), `a game's clock reads "${clock}", not the time left of its 30 s period`);

    await goTo(last);
    const followed = await open.evaluate(() => window.replayPage.viewpoint);
    check(apart(followed.eye, A_GAME.eye) < 0.01, `following the robot in ${where} moved the driver to ${followed.eye}`);
    check(degreesBetween(followed.facing, towardTheRobot(ticks[last])) < 0.5,
          `when the robot has moved, a game in ${where} looks along ${followed.facing}, which is `
          + `${degreesBetween(followed.facing, towardTheRobot(ticks[last])).toFixed(1)} degrees off the robot`);

    await dragAcross(open, canvas, -160, 60);
    const turned = await open.evaluate(() => window.replayPage.viewpoint);
    check(apart(turned.eye, A_GAME.eye) < 0.01, `turning to look in ${where} moved the driver to ${turned.eye}`);
    check(degreesBetween(turned.facing, followed.facing) > 10,
          `dragging across a game in ${where} turned the view ${degreesBetween(turned.facing, followed.facing)} degrees`);
    await goTo(0);
    const kept = await lookingAt();
    check(degreesBetween(kept, turned.facing) < 0.5,
          `a driver in ${where} who looked away was turned back ${degreesBetween(kept, turned.facing).toFixed(1)} `
          + 'degrees when the robot moved; they look where they turned until they double-click');

    const box = await open.locator(canvas).boundingBox();
    await open.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
    await open.mouse.wheel(0, -800);
    await twoFrames(open);
    const wheeled = await open.evaluate(() => window.replayPage.viewpoint);
    check(apart(wheeled.eye, A_GAME.eye) < 0.01, `scrolling over a game in ${where} moved the driver to ${wheeled.eye}`);

    await open.mouse.dblclick(box.x + box.width / 2, box.y + box.height / 2);
    await twoFrames(open);
    const back = await lookingAt();
    check(degreesBetween(back, towardTheRobot(ticks[0])) < 0.5,
          `double-clicking a game in ${where} looks along ${back}, not back at the robot`);
    await goTo(last);
    const again = await lookingAt();
    check(degreesBetween(again, towardTheRobot(ticks[last])) < 0.5,
          `after double-clicking a game in ${where}, the view no longer follows the robot: it looks along ${again}`);
  } finally {
    await open.close();
  }
}

// A game being played looks at the middle of the field until there is a robot to watch, and at the
// robot from the first tick that says where it is, and after that at wherever the newest tick has it.
async function aGameBeingPlayedFollowsItsRobotAsTheTicksArrive(browser, base, liveGame, ticks) {
  const { open, threw } = await opened(browser, `${base}/livegame/runs/1/`);
  try {
    await twoFrames(open);
    const waiting = await open.evaluate(() => window.replayPage.viewpoint);
    check(faults(threw).length === 0, `a game being played threw: ${faults(threw).join('; ')}`);
    check(waiting && apart(waiting.eye, A_GAME.eye) < 0.01,
          `a game with no ticks yet is watched from ${waiting && waiting.eye}, not the driver's area`);
    check(waiting && degreesBetween(waiting.facing, towardTheMiddle) < 0.5,
          `a game with no robot yet to watch looks along ${waiting && waiting.facing}, not at the middle of the field`);

    liveGame.started = true;
    await open.waitForFunction(
        (many) => Number(document.getElementById('scrub').max) === many - 1, ticks.length, { timeout: 30_000 });
    await twoFrames(open);
    const playing = await open.evaluate(() => window.replayPage.viewpoint);
    const newest = ticks[ticks.length - 1];
    check(degreesBetween(playing.facing, towardTheRobot(newest)) < 0.5,
          `a game being played looks along ${playing.facing} once its ticks arrive, which is `
          + `${degreesBetween(playing.facing, towardTheRobot(newest)).toFixed(1)} degrees off the robot in the newest one`);
  } finally {
    await open.close();
  }
}

async function aRunWaitingForItsViewBeginsOnceTheViewHasDrawnTheField(browser, base, waiting, ticks, asked, drawn) {
  waiting.ready = false;
  waiting.late = false;
  const open = await browser.newPage({ viewport: { width: 1100, height: 900 } });
  const threw = [];
  open.on('pageerror', (e) => threw.push(String(e && e.message ? e.message : e)));
  open.on('response', (r) => { if (r.status() >= 400) threw.push(`${r.url()} answered ${r.status()}`); });
  let saidReady = 0;
  let whenReady = null;
  await open.route('**/waiting/runs/1/ready', async (route) => {
    saidReady++;
    if (route.request().method() === 'POST' && whenReady === null) {
      whenReady = await open.evaluate(() => ({
        settled: window.replayPage.settled,
        drawing: window.replayPage.drawing,
        frames: window.replayPage.framesWhenReady,
        outcome: document.getElementById('outcome').textContent
      }));
    }
    waiting.ready = true;
    await route.fulfill({ status: 200, contentType: 'application/json', body: '{}' });
  });
  try {
    await open.goto(`${base}/waiting/runs/1/${asked}`, { waitUntil: 'load', timeout: 60_000 });
    await open.waitForFunction(() => window.replayPage && window.replayPage.settled, null, { timeout: 90_000 });
    const began = await open.waitForFunction(
        (many) => Number(document.getElementById('scrub').max) === many - 1, ticks.length, { timeout: 30_000 })
        .then(() => true, () => false);
    check(faults(threw).length === 0, `a view its run waits for threw: ${faults(threw).join('; ')}`);
    check(saidReady === 1, `a view its run waits for said it was ready ${saidReady} times, not once`);
    check(began, 'a run waiting for its view never began, so the view never saw a tick of it');
    check(whenReady === null || (whenReady.settled && whenReady.drawing === drawn),
          `a view said it was ready while ${whenReady && ('drawing the ' + whenReady.drawing + ' field'
            + (whenReady.settled ? '' : ', still loading'))}, so its run began before the ${drawn} field `
          + 'was there to watch it on');
    check(drawn !== 'solid' || whenReady === null || whenReady.frames > 0,
          'a view said it was ready before it had drawn a frame of the field, so the frame that compiles '
          + 'what it draws with lands on the run');
    check(whenReady === null || /begins once/.test(whenReady.outcome),
          `a view its run waits for says "${whenReady && whenReady.outcome}", not that the run begins once it is drawn`);
  } finally {
    await open.close();
  }
}

async function aViewItsRunWentOnWithoutSaysTheRunIsRunning(browser, base, waiting, ticks) {
  waiting.ready = false;
  waiting.late = true;
  const open = await browser.newPage({ viewport: { width: 1100, height: 900 } });
  let whenReady = null;
  let heard = null;
  const saidReady = new Promise((resolve) => { heard = resolve; });
  await open.route('**/waiting/runs/1/ready', async (route) => {
    if (whenReady === null) {
      whenReady = await open.evaluate(() => ({
        loops: Number(document.getElementById('scrub').max) + 1,
        outcome: document.getElementById('outcome').textContent
      }));
    }
    await route.fulfill({ status: 200, contentType: 'application/json', body: '{}' });
    heard();
  });
  try {
    await open.goto(`${base}/waiting/runs/1/`, { waitUntil: 'load', timeout: 60_000 });
    await Promise.race([saidReady, new Promise((resolve) => setTimeout(resolve, 90_000).unref())]);
    check(whenReady !== null && whenReady.loops === ticks.length,
          `the run went on without its view, and ${whenReady ? whenReady.loops : 'none'} of its `
          + `${ticks.length} ticks had reached the view by the time it was drawn`);
    check(whenReady === null || !/begins once/.test(whenReady.outcome),
          `a view whose run went on without it says "${whenReady && whenReady.outcome}" while showing it running`);
  } finally {
    waiting.late = false;
    await open.close();
  }
}

// Free play is watched from wherever the viewer likes, as every run was before there were games.
async function freePlayOrbitsWithNoClock(browser, base) {
  const { open } = await opened(browser, `${base}/runs/1/`);
  try {
    const seen = await open.evaluate(() => window.replayPage.viewpoint);
    check(seen && seen.orbiting, 'free play no longer orbits');
    const clock = await open.locator('#time').textContent();
    check(!/left/.test(clock), `free play has no period, and its clock reads "${clock}"`);
  } finally {
    await open.close();
  }
}

async function theWrittenPageIsSelfContained(browser, page) {
  const where = path.join(fs.mkdtempSync(path.join(os.tmpdir(), 'replay-')), 'replay.html');
  fs.writeFileSync(where, page);
  const open = await browser.newPage({ viewport: { width: 1100, height: 900 } });
  const asked = [];
  const threw = [];
  open.on('pageerror', (e) => threw.push(String(e && e.message ? e.message : e)));
  open.on('request', (r) => asked.push(r.url()));
  try {
    await open.goto('file://' + where);
    await open.waitForFunction(() => window.replayPage && window.replayPage.settled, null, { timeout: 30_000 });
    const panels = await readPanels(open);
    check(threw.length === 0, `the written page threw: ${threw.join('; ')}`);
    check(panels.drawing === 'flat', `the written page drew the ${panels.drawing} field, which it cannot fetch`);
    check(panels.title.includes(NAME), `the written page is titled "${panels.title}"`);
    check(asked.filter((u) => !u.startsWith('file://')).length === 0,
          `the written page fetched ${asked.filter((u) => !u.startsWith('file://')).join(', ')}`);
    await twoFrames(open);
    const drawn = await litPixels(browser, await open.locator('#field').screenshot());
    check(drawn > 2000, `only ${drawn} pixels of the written page's field are drawn`);
  } finally {
    await open.close();
  }
}

async function eachDriveMotorIsNamedAsReginaldNamesIt(browser, page, motors, powers) {
  const where = path.join(fs.mkdtempSync(path.join(os.tmpdir(), 'replay-')), 'replay.html');
  fs.writeFileSync(where, page);
  const open = await browser.newPage({ viewport: { width: 1100, height: 900 } });
  const threw = [];
  open.on('pageerror', (e) => threw.push(String(e && e.message ? e.message : e)));
  try {
    await open.goto('file://' + where);
    await open.waitForFunction(() => window.replayPage && window.replayPage.settled, null, { timeout: 30_000 });
    const shown = await open.evaluate(() => [...document.querySelectorAll('#powers .power')].map((row) => ({
      name: row.firstElementChild.textContent,
      power: row.lastElementChild.textContent
    })));
    check(threw.length === 0, `a page of ${motors.join(', ')} threw: ${threw.join('; ')}`);
    check(shown.map((row) => row.name).join(',') === motors.join(','),
          `the page names the motors ${shown.map((row) => row.name).join(', ')}, not ${motors.join(', ')}`);
    check(shown.map((row) => row.power).join(',') === powers.map((p) => p.toFixed(2)).join(','),
          `the page shows the powers ${shown.map((row) => row.power).join(', ')}, not ${powers.join(', ')}`);
  } finally {
    await open.close();
  }
}

async function main() {
  const template = fs.readFileSync(path.join(sim, 'replay.html'), 'utf8');
  const model = asTheBenchServesIt(JSON.parse(fs.readFileSync(path.join(sim, 'field.json'), 'utf8')), ROBOT_IN);
  const run = aRunToPlay(model);
  const page = filled(template, model, run, ASSETS);

  for (const which of [page, filled(template, model, run, null)]) {
    const left = which.match(/__[A-Z_]+__/g);
    check(left === null, `the page still holds ${left && [...new Set(left)].join(', ')}, so it was never filled in`);
  }

  const following = {
    name: NAME, kind: 'auto', live: true, outcome: null, ticks: []
  };
  const game = filled(template, model, Object.assign({}, run, { match: A_GAME }), ASSETS);
  const liveGame = { started: false, page: filled(template, model, Object.assign({}, following, { match: A_GAME }), ASSETS) };
  const waiting = { ready: false, late: false, page: filled(template, model, Object.assign({}, following, { awaited: true }), ASSETS) };
  const server = await served(page, filled(template, model, following, ASSETS), run.ticks, game, liveGame, waiting);
  const base = `http://127.0.0.1:${server.address().port}`;
  const browser = await chrome();

  let solid = false;
  try {
    solid = await theLiveViewDrawsTheFieldModel(browser, base, run);
    await aRunStillAddingTicksIsFollowedInTheModel(browser, base, run.ticks);
    await steppingThroughARunBuildsNoShaderAfterItsFirstDrawing(browser, base, run.ticks);
    await theFieldIsDrawnWhenSomethingChangesAndOnlyThen(browser, base);
    await goalTagsThatArriveOnceTheViewIsStillAreDrawn(browser, base);
    await theResolutionIsChosenOnThePage(browser, base);
    await theCollidersAreTheFirstThingTheSameControlOffers(browser, base);
    await theCostIsMeasuredWhenTheBoxIsTicked(browser, base);
    await thePageDrawsTheResolutionTheServerSetsAsDefault(browser, base);
    await theResolutionNobodyBuiltFallsBackAndSaysSo(browser, base, '', 'field-high.glb');
    await theResolutionNobodyBuiltFallsBackAndSaysSo(browser, base, '?resolution=medium', 'field-medium.glb');
    await theFlatDrawingIsStillThereToAskFor(browser, base);
    await aModelItCannotFetchFallsBackAndSaysSo(browser, base);
    await aGameIsWatchedFromTheDriversOwnArea(browser, base, '', '#solid', 'solid', run.ticks);
    await aGameIsWatchedFromTheDriversOwnArea(browser, base, '?view=flat', '#field', 'flat', run.ticks);
    await aGameBeingPlayedFollowsItsRobotAsTheTicksArrive(browser, base, liveGame, run.ticks);
    await aRunWaitingForItsViewBeginsOnceTheViewHasDrawnTheField(browser, base, waiting, run.ticks, '', 'solid');
    await aRunWaitingForItsViewBeginsOnceTheViewHasDrawnTheField(browser, base, waiting, run.ticks, '?view=flat', 'flat');
    await aViewItsRunWentOnWithoutSaysTheRunIsRunning(browser, base, waiting, run.ticks);
    await freePlayOrbitsWithNoClock(browser, base);
    await theWrittenPageIsSelfContained(browser, filled(template, model, run, null));
    await eachDriveMotorIsNamedAsReginaldNamesIt(
        browser, filled(template, model, run, null), ['LF', 'RF', 'LB', 'RB'], run.ticks[0].powers);
  } catch (stuck) {
    wrong.push(String(stuck && stuck.message));
  } finally {
    await browser.close();
    server.close();
  }

  if (wrong.length) {
    console.error('the replay page did not play as it should:');
    for (const saying of wrong) {
      console.error('  ' + saying);
    }
    process.exit(1);
  }
  console.log(`the live view plays ${run.ticks.length} ticks of the field model and follows a run still `
      + 'adding them, and keeps the flat drawing for ?view=flat, for a model it cannot fetch, and for the '
      + 'page it writes to a file; a game is watched from its drivers\' area in either, following its robot '
      + 'and turning and nothing more, with the time it has left; Reginald\'s four drive motors are named as it '
      + 'names them; and a run that waits for its view begins only once '
      + 'the view has drawn the field.');
  if (!solid) {
    console.error('the live view never reported itself drawn');
    process.exit(1);
  }
}

await main();
