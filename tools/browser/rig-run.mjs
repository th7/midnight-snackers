import fs from 'node:fs';
import http from 'node:http';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { chrome, GAMEPAD, sim, TYPES, WHILE_A_VIEW_DRAWS } from './bench.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));

const ANSWERED = JSON.parse(fs.readFileSync(path.join(here, 'rig-run-answers.json'), 'utf8'));
const THE_RIGS = JSON.parse(fs.readFileSync(path.join(here, 'rig-answers.json'), 'utf8')).added;
const OP_MODE = 'Arm half up';
const RIG = 'arm-test';
const RUN = `/sim/run?opmode=${OP_MODE}&rig=${RIG}&begin=ready`;
const SEED = `/sim/seed?opmode=${OP_MODE}&rig=${RIG}`;
const SEEDED = '{"seed":7}';
const TICKS_A_POLL = 10;
const WIDE = { width: 1280, height: 900 };
const PHONE = { width: 390, height: 844 };

const OTHER_ANSWERS = {
  '/sim/status': { running: false, runs: [] },
  '/sim/launches': { launches: [] },
  '/sim/feeds': { feeds: [] }
};

const wrong = [];
function check(ok, saying) {
  if (!ok) {
    wrong.push(saying);
  }
}

const sent = [];
const driven = [];
const asked = [];
let served = 0;
let toldReady = false;

function json(response, answer, status = 200) {
  response.writeHead(status, { 'Content-Type': 'application/json; charset=utf-8' });
  response.end(JSON.stringify(answer));
}

function pageOf(recording) {
  const template = fs.readFileSync(path.join(sim, 'rig-run.html'), 'utf8');
  return template.replace('__GAMEPAD__', () => GAMEPAD).replace('__TITLE__', recording.name)
    .replace('__DATA__', JSON.stringify(recording).replace(/</g, '\\u003c'));
}

function served200(response, recording) {
  response.writeHead(200, { 'Content-Type': TYPES['.html'] });
  response.end(pageOf(recording));
}

function serve() {
  const server = http.createServer((request, response) => {
    const [rawPath, rawQuery] = request.url.split('?');
    const path_ = decodeURIComponent(rawPath);
    const query = rawQuery ? decodeURIComponent(rawQuery) : '';
    const asking = `${request.method} ${path_}${query ? '?' + query : ''}`;
    asked.push(path_);
    if (request.method === 'POST') {
      sent.push(asking);
    }
    if (asking === `GET ${SEED}`) {
      json(response, ANSWERED.seed);
      return;
    }
    if (asking === `PUT ${SEED}`) {
      let body = '';
      request.on('data', (chunk) => { body += chunk; });
      request.on('end', () => {
        sent.push(`${asking} ${body}`);
        if (body === SEEDED) {
          json(response, ANSWERED.seeded);
        } else {
          response.writeHead(500).end('this check has no answer for ' + asking + ' ' + body);
        }
      });
      return;
    }
    if (asking === 'GET /sim/rigs') {
      json(response, THE_RIGS);
      return;
    }
    if (asking === 'GET /sim/catalog') {
      json(response, ANSWERED.catalog);
      return;
    }
    if (asking === `POST ${RUN}`) {
      json(response, { id: 1 });
      return;
    }
    if (asking === 'GET /sim/runs/1/') {
      served = 0;
      served200(response, ANSWERED.live);
      return;
    }
    if (asking === 'POST /sim/runs/1/ready') {
      toldReady = true;
      json(response, {});
      return;
    }
    if (request.method === 'GET' && path_ === '/sim/runs/1/ticks') {
      const from = Number(new URLSearchParams(query).get('from'));
      const all = ANSWERED.raised.ticks;
      const until = toldReady ? Math.min(all.length, from + TICKS_A_POLL) : from;
      served = until;
      json(response, {
        outcome: until >= all.length ? ANSWERED.raised.outcome : null,
        ticks: all.slice(from, until)
      });
      return;
    }
    if (asking === 'GET /replays/raised') {
      served200(response, ANSWERED.raised);
      return;
    }
    if (asking === 'GET /replays/fell') {
      served200(response, ANSWERED.fell);
      return;
    }
    if (asking === 'GET /replays/lowered') {
      served200(response, ANSWERED.lowered);
      return;
    }
    if (asking === 'GET /replays/spun') {
      served200(response, ANSWERED.spun);
      return;
    }
    if (asking === 'GET /replays/fitted') {
      served200(response, ANSWERED.fitted);
      return;
    }
    if (asking === 'GET /replays/drawn') {
      served200(response, ANSWERED.drawn);
      return;
    }
    if (asking === 'GET /replays/driven') {
      served200(response, ANSWERED.driven);
      return;
    }
    if (asking === 'GET /replays/drive-fitted') {
      served200(response, ANSWERED.driveFitted);
      return;
    }
    if (asking === 'GET /replays/steered') {
      served200(response, ANSWERED.steered);
      return;
    }
    if (asking === 'GET /sim/runs/2/') {
      served200(response, { ...ANSWERED.live, awaited: false });
      return;
    }
    if (request.method === 'GET' && path_ === '/sim/runs/2/ticks') {
      json(response, { outcome: null, ticks: [] });
      return;
    }
    if (asking === 'POST /sim/runs/2/gamepad' || asking === 'POST /sim/runs/2/stop') {
      let body = '';
      request.on('data', (chunk) => { body += chunk; });
      request.on('end', () => {
        driven.push(body ? `${asking} ${body}` : asking);
        json(response, {});
      });
      return;
    }
    if (asking === 'GET /replays/to-position') {
      served200(response, ANSWERED.toPosition);
      return;
    }
    if (request.method === 'GET' && Object.prototype.hasOwnProperty.call(OTHER_ANSWERS, path_)) {
      json(response, OTHER_ANSWERS[path_]);
      return;
    }
    if (asking !== 'GET /') {
      response.writeHead(404).end('no route: ' + asking);
      return;
    }
    response.writeHead(200, { 'Content-Type': TYPES['.html'] });
    response.end(fs.readFileSync(path.join(sim, 'dashboard.html')));
  });
  return new Promise((resolve) => server.listen(0, '127.0.0.1', () => resolve(server)));
}

async function untilTrue(page, fn, arg, timeout = 15_000) {
  try {
    await page.waitForFunction(fn, arg, { timeout });
    return true;
  } catch (e) {
    return false;
  }
}

const readout = (frame, key) => frame.locator(`#read-${key}`).textContent();
const tileSays = (frame) => frame.locator('#rig-tile figure').evaluate((tile) => ({
  deg: Number(tile.dataset.deg), stop: tile.dataset.stop
}));

async function theRigTabRunsTheOpModeOnTheRigAndShowsItLive(browser, base) {
  const page = await browser.newPage({ viewport: WIDE });
  const threw = [];
  page.on('pageerror', (e) => threw.push(String((e && e.message) || e)));
  await page.goto(base + '/#rig', { waitUntil: 'load', timeout: 60_000 });
  check(await untilTrue(page, () => document.getElementById('rig-title').textContent === 'arm-test'),
        'the Rig tab never chose arm-test');
  check(await untilTrue(page, () => !document.getElementById('rig-run').hidden
                                  && document.querySelectorAll('#rig-opmode option').length > 0),
        'the Rig tab offers no op mode to run on arm-test');
  const offered = await page.locator('#rig-opmode option').evaluateAll((all) => all.map((one) => one.value));
  check(offered.join('|') === ANSWERED.catalog.map((entry) => entry.name).join('|'),
        `the op modes offered are ${offered.join(', ')}`);
  await page.locator('#rig-opmode').selectOption(OP_MODE);
  check(await untilTrue(page, (seed) => !document.getElementById('rig-seed').disabled
                                     && document.getElementById('rig-seed').value === seed, String(ANSWERED.seed.seed)),
        `the seed beside Run shows "${await page.locator('#rig-seed').inputValue()}", not ${ANSWERED.seed.seed}`);
  await page.locator('#rig-seed').fill('7');
  await page.locator('#rig-seed').press('Tab');
  check(await untilTrue(page, () => document.getElementById('rig-run-message').textContent.includes('seed 7')),
        `setting the seed to 7 says "${await page.locator('#rig-run-message').textContent()}"`);
  check(sent.includes(`PUT ${SEED} ${SEEDED}`), `setting the seed to 7 sent ${sent.join(' ')}`);
  await page.locator('#rig-run-go').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => document.getElementById('rig-stage').getAttribute('src') === '/sim/runs/1/'),
        'pressing Run shows no run');
  check(sent.includes(`POST ${RUN}`), `pressing Run sent ${sent.join(' ')}`);
  const frame = page.frameLocator('#rig-stage');
  const inner = page.frames().find((f) => f.url().endsWith('/sim/runs/1/')) || null;
  const live = inner || (await (async () => {
    await page.waitForTimeout(500);
    return page.frames().find((f) => f.url().endsWith('/sim/runs/1/'));
  })());
  check(Boolean(live), 'the run page never loaded in the Rig tab');
  if (!live) {
    await page.close();
    return threw;
  }
  check(await untilTrue(live, () => window.rigRun && window.rigRun.started), 'the run page never started');
  check(await untilTrue(live, () => window.rigRun.ticks > 0 && window.rigRun.ticks < 151 && !document.getElementById('stop').hidden),
        'while the run goes on the run page offers no Stop');
  check(toldReady, 'the run page never told the bench it was ready, so the run would be held');
  check(await untilTrue(live, () => window.rigRun.outcome === 'done', undefined, 30_000), 'the live run never ended');
  check(await untilTrue(live, () => window.rigRun.index === 150), 'the live run page does not follow the newest tick');
  const tile = await tileSays(frame);
  check(tile.stop === 'upper' && tile.deg === 90, `live, the arm ends at ${tile.deg}° against ${tile.stop}, not 90° at its upper stop`);
  const amps = await readout(frame, 'amps');
  check(amps === '4.25 A', `live, the arm ends drawing ${amps}, not its stall at half power, 4.25 A`);
  check(await frame.locator('#stop').isHidden(), 'a run that is over still offers Stop');
  const outcome = await frame.locator('#outcome').textContent();
  check(outcome.includes('done'), `the run page says "${outcome}" of a run that is done`);
  const idled = await frame.locator('#idle-list li').allTextContents();
  check(idled.join('|') === 'DcMotorEx leftFront', `the devices listed idle are ${JSON.stringify(idled)}`);
  for (const plot of ['deg', 'degPerS', 'power', 'amps', 'stop', 'busy', 'volts', 'loopMs']) {
    const points = await frame.locator(`[data-plot="${plot}"] polyline`).evaluate(
      (line) => line.getAttribute('points').trim().split(/\s+/).length).catch(() => 0);
    check(points >= 151, `live, the ${plot} plot draws ${points} points of 151 ticks`);
  }
  check(served === ANSWERED.raised.ticks.length, `the run page asked for ${served} ticks of ${ANSWERED.raised.ticks.length}`);
  await page.close();
  return threw;
}

async function opened(browser, base, at, viewport = WIDE) {
  const page = await browser.newPage({ viewport });
  const threw = [];
  page.on('pageerror', (e) => threw.push(String((e && e.message) || e)));
  await page.goto(base + at, { waitUntil: 'load', timeout: 60_000 });
  check(await untilTrue(page, () => window.rigRun && window.rigRun.started), `${at} never started`);
  return { page, threw };
}

async function theReplayShowsTheArmClimbToItsUpperStopAndItsCurrentClimbToStall(browser, base) {
  const { page, threw } = await opened(browser, base, '/replays/raised');
  await page.evaluate(() => window.rigRun.show(0));
  const start = await tileSays(page);
  check(start.stop === 'lower' && start.deg === -30, `the replay begins at ${start.deg}° against ${start.stop}`);
  await page.evaluate(() => window.rigRun.show(10));
  const early = await tileSays(page);
  const earlyAmps = parseFloat(await readout(page, 'amps'));
  check(early.stop === 'none' && early.deg > -30 && early.deg < 90, `0.2 s in the arm is at ${early.deg}° against ${early.stop}`);
  check(earlyAmps < 4.25, `0.2 s in the arm draws ${earlyAmps} A, not less than its stall`);
  await page.evaluate(() => window.rigRun.show(150));
  const end = await tileSays(page);
  check(end.stop === 'upper' && end.deg === 90, `the replay ends at ${end.deg}° against ${end.stop}`);
  const amps = await readout(page, 'amps');
  check(amps === '4.25 A', `the replay ends drawing ${amps}, not 4.25 A`);
  const stopSays = await readout(page, 'stop');
  check(stopSays === 'Its upper stop', `at the end the page says the arm is at "${stopSays}"`);
  await page.locator('#scrub').fill('0');
  check(await page.evaluate(() => window.rigRun.index) === 0, 'dragging the time back to the start does not show it');
  await page.locator('#play').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => window.rigRun.index > 5), 'Play does not play the replay');
  check(await page.locator('#stop').isHidden(), 'a replay offers Stop');
  await page.close();
  return threw;
}

async function theReplayShowsTheArmFallToItsLowerStopWithNoPower(browser, base) {
  const { page, threw } = await opened(browser, base, '/replays/fell');
  await page.evaluate(() => window.rigRun.show(0));
  const start = await tileSays(page);
  check(start.deg === 45 && start.stop === 'none', `let go, the arm begins at ${start.deg}° against ${start.stop}`);
  await page.evaluate(() => window.rigRun.show(150));
  const end = await tileSays(page);
  check(end.stop === 'lower' && end.deg === -30, `let go, the arm ends at ${end.deg}° against ${end.stop}`);
  const power = await readout(page, 'power');
  check(power === '0.00', `let go, the arm's power reads ${power}`);
  await page.close();
  return threw;
}

const liftSays = (frame) => frame.locator('#rig-tile figure[data-lift="lift"]').evaluate((tile) => ({
  m: Number(tile.dataset.m), stop: tile.dataset.stop
})).catch(() => ({ m: NaN, stop: 'no lift tile' }));
const switchSays = (frame) => frame.locator('#rig-tile [data-switch="liftDown"]').evaluate(
  (mark) => mark.dataset.pressed).catch(() => 'no mark');

async function theReplayShowsTheLiftLoweredUntilItsSwitchIsPressed(browser, base) {
  const { page, threw } = await opened(browser, base, '/replays/lowered');
  const ticks = ANSWERED.lowered.ticks;
  const last = ticks.length - 1;
  const arrived = ticks.findIndex((tick) => tick.rig.switches[0].pressed);
  check(arrived > 0, `the lift's switch reads pressed first at tick ${arrived}`);
  await page.evaluate(() => window.rigRun.show(0));
  const start = await liftSays(page);
  check(start.m === 0.3 && start.stop === 'none', `the lift begins at ${start.m} m against ${start.stop}, not 0.3 m`);
  const startPressed = await switchSays(page);
  check(startPressed === 'false', `at 0.3 m the tile marks liftDown pressed: ${startPressed}`);
  await page.evaluate((i) => window.rigRun.show(i), arrived - 1);
  const before = await liftSays(page);
  check(before.m > 0 && before.stop === 'none', `the tick before liftDown is pressed the lift is at ${before.m} m against ${before.stop}`);
  await page.evaluate((i) => window.rigRun.show(i), arrived);
  const there = await liftSays(page);
  check(there.m === 0 && there.stop === 'lower', `as liftDown is pressed the lift is at ${there.m} m against ${there.stop}`);
  const pressed = await switchSays(page);
  check(pressed === 'true', `at its lower stop the tile marks liftDown pressed: ${pressed}`);
  await page.evaluate((i) => window.rigRun.show(i), last);
  const end = await liftSays(page);
  check(end.m === 0 && end.stop === 'lower', `the lift ends at ${end.m} m against ${end.stop}`);
  const height = await readout(page, 'm');
  check(height === '0.000 m', `at the end the lift's height reads ${height}`);
  const switchRead = await readout(page, 'switch-liftDown');
  check(switchRead === 'Pressed', `at the end liftDown reads "${switchRead}"`);
  for (const plot of ['m', 'mPerS', 'power', 'amps', 'stop', 'busy', 'switch-liftDown']) {
    const points = await page.locator(`[data-plot="${plot}"] polyline`).evaluate(
      (line) => line.getAttribute('points').trim().split(/\s+/).length).catch(() => 0);
    check(points >= ticks.length, `the lift's ${plot} plot draws ${points} points of ${ticks.length} ticks`);
  }
  const rises = await page.locator('[data-plot="switch-liftDown"] polyline').evaluate((line) => {
    const ys = line.getAttribute('points').trim().split(/\s+/).map((point) => Number(point.split(',')[1]));
    return ys[0] > ys[ys.length - 1];
  }).catch(() => false);
  check(rises, 'the liftDown plot does not climb from open to pressed');
  await page.close();
  return threw;
}

async function theReplayShowsAnArmRunToAPositionBusyUntilItSettlesThere(browser, base) {
  const { page, threw } = await opened(browser, base, '/replays/to-position');
  await page.evaluate(() => window.rigRun.show(1));
  const busyEarly = await readout(page, 'busy');
  check(busyEarly === 'Yes', `run to 300 ticks, the arm reads busy "${busyEarly}" as it sets off`);
  const last = ANSWERED.toPosition.ticks.length - 1;
  await page.evaluate((i) => window.rigRun.show(i), last);
  const end = await tileSays(page);
  const settledAt = -30 + 300 * 360 / (28 * 60);
  check(Math.abs(end.deg - settledAt) < 1 && end.stop === 'none',
        `run to 300 ticks, the arm ends at ${end.deg}° against ${end.stop}, not near ${settledAt.toFixed(1)}° between its stops`);
  const busyLate = await readout(page, 'busy');
  check(busyLate === 'No', `run to 300 ticks, the settled arm reads busy "${busyLate}"`);
  const levels = await page.locator('[data-plot="busy"] polyline').evaluate((line) => [...new Set(
    line.getAttribute('points').trim().split(/\s+/).map((point) => point.split(',')[1]))].length).catch(() => 0);
  check(levels === 2, `run to 300 ticks, the busy plot draws ${levels} levels, not busy then settled`);
  await page.close();
  return threw;
}

const turnTile = (frame, kind, name) => frame.locator(`#rig-tile figure[data-${kind}="${name}"]`).evaluate((tile) => {
  const pointer = tile.querySelector('[data-points]');
  return {
    deg: Number(tile.dataset.deg),
    commanded: Number(tile.dataset.commanded),
    x: pointer ? Number(pointer.getAttribute('x2')) : NaN,
    y: pointer ? Number(pointer.getAttribute('y2')) : NaN,
    caption: tile.querySelector('figcaption').textContent
  };
}).catch(() => ({ deg: NaN, commanded: NaN, x: NaN, y: NaN, caption: `no ${kind} tile ${name}` }));

async function plotted(page, plots, count, whose) {
  for (const plot of plots) {
    const points = await page.locator(`[data-plot="${plot}"] polyline`).evaluate(
      (line) => line.getAttribute('points').trim().split(/\s+/).length).catch(() => 0);
    check(points >= count, `the ${whose}'s ${plot} plot draws ${points} points of ${count} ticks`);
  }
}

async function theReplayShowsTheRollerSpinUpTheWristSlewLevelAndTheSpinnerTurn(browser, base) {
  const { page, threw } = await opened(browser, base, '/replays/spun');
  const ticks = ANSWERED.spun.ticks;
  const last = ticks.length - 1;
  await page.evaluate(() => window.rigRun.show(0));
  const wristAtStart = await turnTile(page, 'servo', 'wrist');
  check(wristAtStart.deg === -90 && wristAtStart.x > 0 && Math.abs(wristAtStart.y) < 1,
        `the wrist begins at ${wristAtStart.deg}° with its horn toward (${wristAtStart.x}, ${wristAtStart.y}), not -90° pointing right`);
  await page.evaluate(() => window.rigRun.show(10));
  const wrist = await turnTile(page, 'servo', 'wrist');
  check(wrist.deg === -30 && wrist.commanded === 0, `0.2 s in the wrist is at ${wrist.deg}° toward ${wrist.commanded}°, not -30° toward 0°`);
  const roller = await turnTile(page, 'roller', 'roller');
  check(roller.deg === ticks[10].rig.rollers[0].deg && roller.caption.includes('884.8 rpm'),
        `0.2 s in the roller tile is at ${roller.deg}° saying "${roller.caption}"`);
  const spinner = await turnTile(page, 'crservo', 'spinner');
  check(spinner.deg === 108 && spinner.x < 0 && spinner.y > 0,
        `0.2 s in the spinner is at ${spinner.deg}° with its marker toward (${spinner.x}, ${spinner.y}), not 108° down and to the left`);
  await page.evaluate((i) => window.rigRun.show(i), last);
  const level = await turnTile(page, 'servo', 'wrist');
  check(level.deg === 0 && Math.abs(level.x) < 1 && level.y < 0,
        `the wrist ends at ${level.deg}° with its horn toward (${level.x}, ${level.y}), not level at 0° pointing up`);
  const picks = await page.locator('#mechanism-pick option').allTextContents();
  check(picks.join('|') === 'roller|wrist|spinner', `the mechanisms offered are ${JSON.stringify(picks)}`);
  const speed = await readout(page, 'rpm');
  check(speed === '1200.0 rpm', `the roller ends turning ${speed}, not 1200.0 rpm`);
  const amps = await readout(page, 'amps');
  check(amps === '0.00 A', `the roller at speed draws ${amps}, not 0.00 A`);
  await plotted(page, ['rpm', 'power', 'amps', 'busy'], ticks.length, 'roller');
  check(await page.locator('[data-plot="stop"]').count() === 0, 'a roller, which has no stops, has a stop plot');
  const falls = await page.locator('[data-plot="amps"] polyline').evaluate((line) => {
    const ys = line.getAttribute('points').trim().split(/\s+/).map((point) => Number(point.split(',')[1]));
    return Math.min(...ys) < ys[ys.length - 1];
  }).catch(() => false);
  check(falls, "the roller's current plot does not fall from its peak");
  await page.locator('#mechanism-pick').selectOption({ label: 'wrist' });
  const angle = await readout(page, 'deg');
  const commanded = await readout(page, 'commandedDeg');
  check(angle === '0.0 °' && commanded === '0.0 °', `the wrist ends reading ${angle} commanded ${commanded}`);
  await plotted(page, ['commandedDeg', 'deg'], ticks.length, 'wrist');
  await page.locator('#mechanism-pick').selectOption({ label: 'spinner' });
  const pulse = await readout(page, 'us');
  const turning = await readout(page, 'rpm');
  check(pulse === '2400 µs' && turning === '90.0 rpm', `the spinner ends reading ${pulse} at ${turning}, not 2400 µs at 90.0 rpm`);
  await plotted(page, ['us', 'rpm'], ticks.length, 'spinner');
  await page.close();
  return threw;
}

async function theTileSaysWhichModelEachMotorizedMechanismRunsOnAndThePlotsAreTheSameEitherWay(browser, base) {
  const physical = await opened(browser, base, '/replays/spun');
  await physical.page.evaluate(() => window.rigRun.show(10));
  const onPhysical = await turnTile(physical.page, 'roller', 'roller');
  const wrist = await turnTile(physical.page, 'servo', 'wrist');
  check(onPhysical.caption.endsWith(' · on physical values'), `a roller on its physical values says "${onPhysical.caption}"`);
  check(!wrist.caption.includes(' values'), `a servo, which has no motor, says "${wrist.caption}"`);
  const plotsOnPhysical = await physical.page.locator('[data-plot]').evaluateAll((all) => all.map((one) => one.dataset.plot));
  await physical.page.close();
  const { page, threw } = await opened(browser, base, '/replays/fitted');
  const ticks = ANSWERED.fitted.ticks;
  await page.evaluate(() => window.rigRun.show(10));
  const onFitted = await turnTile(page, 'roller', 'roller');
  check(onFitted.caption.endsWith(' · on fitted values') && onFitted.caption.includes(' rpm'),
        `a roller on fitted values says "${onFitted.caption}"`);
  const runsOn = await page.locator('#rig-tile figure[data-roller="roller"]').getAttribute('data-runs-on');
  check(runsOn === 'fitted', `a roller on fitted values is marked as running on ${runsOn}`);
  const plotsOnFitted = await page.locator('[data-plot]').evaluateAll((all) => all.map((one) => one.dataset.plot));
  check(plotsOnFitted.join('|') === plotsOnPhysical.join('|'),
        `a roller on fitted values plots ${plotsOnFitted.join(', ')}, not ${plotsOnPhysical.join(', ')} as on physical`);
  await page.evaluate((i) => window.rigRun.show(i), ticks.length - 1);
  const speed = await readout(page, 'rpm');
  const ended = ticks[ticks.length - 1].rig.rollers[0].rpm.toFixed(1) + ' rpm';
  check(speed === ended, `the roller on fitted values ends reading ${speed}, not ${ended}`);
  await plotted(page, ['rpm', 'power', 'amps', 'busy'], ticks.length, 'roller on fitted values');
  await page.close();
  return threw;
}

const drivetrainSays = (frame) => frame.locator('#rig-tile figure[data-drivetrain="drivetrain"]').evaluate((tile) => {
  const trail = tile.querySelector('.trail');
  return {
    x: Number(tile.dataset.x),
    y: Number(tile.dataset.y),
    heading: Number(tile.dataset.heading),
    trail: trail ? Number(trail.dataset.points) : 0,
    caption: tile.querySelector('figcaption').textContent
  };
}).catch(() => ({ x: NaN, y: NaN, heading: NaN, trail: 0, caption: 'no drivetrain tile' }));

async function theReplayShowsAMecanumDriveForwardStrafeLeftAndTurnLeftLeavingATrail(browser, base) {
  const { page, threw } = await opened(browser, base, '/replays/driven');
  const ticks = ANSWERED.driven.ticks;
  const last = ticks.length - 1;
  await page.evaluate(() => window.rigRun.show(0));
  const start = await drivetrainSays(page);
  check(start.x === 0 && start.y === 0 && start.heading === 0 && start.trail === 1,
        `the mecanum begins at (${start.x}, ${start.y}) heading ${start.heading}° with ${start.trail} trail points`);
  await page.evaluate(() => window.rigRun.show(50));
  const ahead = await drivetrainSays(page);
  check(ahead.x > 0.5 && Math.abs(ahead.y) < 0.02 && ahead.trail === 51,
        `driven forward a second the mecanum is at (${ahead.x}, ${ahead.y}) with ${ahead.trail} trail points, not over 0.5 m ahead with 51`);
  check(ahead.caption.includes('0.54 m forward'), `driven forward its tile says "${ahead.caption}"`);
  await page.evaluate(() => window.rigRun.show(100));
  const strafed = await drivetrainSays(page);
  check(strafed.y > 0.5 && strafed.heading === 0, `strafed left a second it is ${strafed.y} m left heading ${strafed.heading}°`);
  await page.evaluate((i) => window.rigRun.show(i), last);
  const turned = await drivetrainSays(page);
  check(turned.heading > 90 && turned.trail === ticks.length,
        `turned left a second it heads ${turned.heading}° with ${turned.trail} trail points, not over 90° with ${ticks.length}`);
  const heading = await readout(page, 'headingDeg');
  const rate = await readout(page, 'degPerS');
  check(heading === '93.4 °' && rate === '103.7 °/s', `turning it reads ${heading} at ${rate}, not 93.4 ° at 103.7 °/s`);
  const powers = [];
  for (const motor of ['leftFront', 'rightFront', 'leftBack', 'rightBack']) {
    powers.push(await readout(page, `motor-${motor}-power`).catch(() => 'none'));
  }
  check(powers.join('|') === '0.50|-0.50|-0.50|0.50', `turning left its motors read ${powers.join(', ')}, not 0.50, -0.50, -0.50, 0.50`);
  await plotted(page, ['x', 'y', 'headingDeg', 'forward', 'left', 'degPerS',
    'motor-leftFront-power', 'motor-leftFront-amps', 'motor-rightBack-power', 'motor-rightBack-amps'], ticks.length, 'mecanum');
  const idled = await page.locator('#idle-list li').allTextContents();
  check(idled.join('|') === 'DcMotorEx lift', `the devices listed idle are ${JSON.stringify(idled)}`);
  await page.close();
  return threw;
}

async function theDrivetrainsTileSaysWhetherItRunsOnPhysicalOrFittedValuesAndThePlotsAreTheSameEitherWay(browser, base) {
  const physical = await opened(browser, base, '/replays/driven');
  await physical.page.evaluate(() => window.rigRun.show(50));
  const onPhysical = await drivetrainSays(physical.page);
  check(onPhysical.caption.endsWith(' · on physical values'), `a mecanum on its physical values says "${onPhysical.caption}"`);
  const plotsOnPhysical = await physical.page.locator('[data-plot]').evaluateAll((all) => all.map((one) => one.dataset.plot));
  await physical.page.close();
  const { page, threw } = await opened(browser, base, '/replays/drive-fitted');
  const ticks = ANSWERED.driveFitted.ticks;
  await page.evaluate(() => window.rigRun.show(50));
  const onFitted = await drivetrainSays(page);
  check(onFitted.caption.endsWith(' · on fitted values') && onFitted.caption.includes(' m forward'),
        `a mecanum on fitted values says "${onFitted.caption}"`);
  const runsOn = await page.locator('#rig-tile figure[data-drivetrain="drivetrain"]').getAttribute('data-runs-on');
  check(runsOn === 'fitted', `a mecanum on fitted values is marked as running on ${runsOn}`);
  const speed = await readout(page, 'forward');
  const fitGives = ticks[50].rig.drivetrains[0].forward.toFixed(3) + ' m/s';
  check(speed === fitGives, `driven forward a second on fitted values the mecanum reads ${speed}, not ${fitGives}`);
  check(onFitted.x < onPhysical.x, `on its fit the mecanum is ${onFitted.x} m ahead, not behind the ${onPhysical.x} m it reaches on physical values`);
  const plotsOnFitted = await page.locator('[data-plot]').evaluateAll((all) => all.map((one) => one.dataset.plot));
  check(plotsOnFitted.join('|') === plotsOnPhysical.join('|'),
        `a mecanum on fitted values plots ${plotsOnFitted.join(', ')}, not ${plotsOnPhysical.join(', ')} as on physical`);
  await plotted(page, ['x', 'forward', 'motor-leftFront-power', 'motor-leftFront-amps'], ticks.length, 'mecanum on fitted values');
  await page.close();
  return threw;
}

const controllerSays = (frame) => frame.locator('#controller').evaluate((pad) => ({
  readonly: pad.classList.contains('readonly'),
  left: pad.querySelector('.stick[data-stick="left"] .knob').getAttribute('transform'),
  cross: pad.querySelector('.btn[data-button="cross"]').classList.contains('on')
})).catch(() => ({ readonly: null, left: 'no controller', cross: null }));

async function theReplayOfReginaldsTeleOpOnAMecanumShowsTheStickHeldLeftAsItStrafesLeft(browser, base) {
  const { page, threw } = await opened(browser, base, '/replays/steered');
  const last = ANSWERED.steered.ticks.length - 1;
  await page.evaluate((i) => window.rigRun.show(i), last);
  check(await page.locator('#controller-panel').isVisible(), "a TeleOp's replay on a rig shows no controller");
  const pad = await controllerSays(page);
  check(pad.readonly === true && pad.left === 'translate(-14.0 0.0)',
        `the replay's controller is ${pad.readonly ? 'read only' : 'live'} with its left stick at ${pad.left}, not read only and held left`);
  const strafed = await drivetrainSays(page);
  check(strafed.y > 3 && Math.abs(strafed.x) < 0.02, `held left three seconds the mecanum is at (${strafed.x}, ${strafed.y}), not over 3 m left`);
  const idled = await page.locator('#idle-list li').allTextContents();
  check(idled.includes('DcMotorEx intake'), `the devices Reginald's TeleOp asks for and the rig lacks are listed as ${JSON.stringify(idled)}`);
  await page.close();
  return threw;
}

async function aLiveTeleOpOnARigIsDrivenFromItsControllerAndStoppedWithEscape(browser, base) {
  const { page, threw } = await opened(browser, base, '/sim/runs/2/');
  check(await page.locator('#controller-panel').isVisible(), 'a live TeleOp on a rig shows no controller');
  const idle = await controllerSays(page);
  check(idle.readonly === false, 'a live TeleOp on a rig shows its controller read only');
  const heard = async (count) => {
    for (let waited = 0; waited < 50 && driven.length < count; waited++) {
      await page.waitForTimeout(100);
    }
  };
  await page.locator('h1').click();
  await page.keyboard.down('KeyK');
  check(await untilTrue(page, () => document.querySelector('.btn[data-button="cross"]').classList.contains('on')),
        'holding K does not light cross');
  await heard(1);
  await page.keyboard.up('KeyK');
  await heard(2);
  await page.locator('#controller').scrollIntoViewIfNeeded();
  const box = await page.locator('.btn[data-button="triangle"]').boundingBox();
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
  await page.mouse.down();
  await heard(3);
  await page.mouse.up();
  await heard(4);
  await page.keyboard.press('Escape');
  await heard(5);
  const said = [
    'POST /sim/runs/2/gamepad {"gamepad":1,"state":{"cross":true}}',
    'POST /sim/runs/2/gamepad {"gamepad":1,"state":{}}',
    'POST /sim/runs/2/gamepad {"gamepad":1,"state":{"triangle":true}}',
    'POST /sim/runs/2/gamepad {"gamepad":1,"state":{}}',
    'POST /sim/runs/2/stop'
  ];
  check(driven.join('\n') === said.join('\n'), `driving the live run sent\n  ${driven.join('\n  ')}\nnot\n  ${said.join('\n  ')}`);
  await page.close();
  return threw;
}

async function theReplayShowsTheBatteryAndTheLoopOfTheExactRigSteady(browser, base) {
  const { page, threw } = await opened(browser, base, '/replays/raised');
  const where = await page.locator('#where').textContent();
  check(where.includes('the exact rig'), `an exact run's page says "${where}"`);
  await page.evaluate(() => window.rigRun.show(150));
  const volts = await readout(page, 'volts');
  const loop = await readout(page, 'loopMs');
  check(volts === '12.00 V', `the stiff arm's battery ends reading ${volts}, not 12.00 V`);
  check(loop === '20 ms', `the exact rig's loop ends reading ${loop}, not 20 ms`);
  await plotted(page, ['volts', 'loopMs'], ANSWERED.raised.ticks.length, 'rig');
  await page.close();
  return threw;
}

async function theReplayOnSeedSevenShowsTheBatteryDipAndRecoverAsTheRollerComesUpToSpeedOnAVaryingLoop(browser, base) {
  const { page, threw } = await opened(browser, base, '/replays/drawn');
  const ticks = ANSWERED.drawn.ticks;
  const volts = ticks.map((tick) => tick.rig.volts);
  const least = volts.indexOf(Math.min(...volts));
  const hiccup = ticks.findIndex((tick) => tick.rig.loopS >= 0.08);
  const where = await page.locator('#where').textContent();
  check(where.includes('seed 7'), `a run on seed 7 says "${where}"`);
  await page.evaluate(() => window.rigRun.show(0));
  const start = await readout(page, 'volts');
  await page.evaluate((i) => window.rigRun.show(i), least);
  const dipped = await readout(page, 'volts');
  await page.evaluate((i) => window.rigRun.show(i), ticks.length - 1);
  const recovered = await readout(page, 'volts');
  check(start === volts[0].toFixed(2) + ' V', `the battery starts reading ${start}, not ${volts[0].toFixed(2)} V`);
  check(dipped === volts[least].toFixed(2) + ' V' && volts[least] < volts[0] - 0.3,
        `as the roller spins up the battery reads ${dipped}, not a dip to ${volts[least].toFixed(2)} V`);
  check(parseFloat(recovered) > volts[least] + 0.3, `once the roller is up to speed the battery reads ${recovered}`);
  check(hiccup > 0, 'the run on seed 7 has no hiccup');
  await page.evaluate((i) => window.rigRun.show(i), hiccup);
  const loop = await readout(page, 'loopMs');
  check(loop === Math.round(ticks[hiccup].rig.loopS * 1000) + ' ms', `at a hiccup the loop reads ${loop}`);
  await plotted(page, ['volts', 'loopMs'], ticks.length, 'rig');
  const dips = await page.locator('[data-plot="volts"] polyline').evaluate((line) => {
    const ys = line.getAttribute('points').trim().split(/\s+/).map((point) => Number(point.split(',')[1]));
    return Math.max(...ys) > ys[0] && Math.max(...ys) > ys[ys.length - 1];
  }).catch(() => false);
  check(dips, 'the battery plot does not dip and recover');
  await page.close();
  return threw;
}

async function theRunPageFitsAPhone(browser, base) {
  for (const at of ['/replays/raised', '/replays/lowered', '/replays/spun', '/replays/fitted', '/replays/drawn', '/replays/driven', '/replays/drive-fitted', '/replays/steered', '/sim/runs/2/']) {
    const { page, threw } = await opened(browser, base, at, PHONE);
    const wide = await page.evaluate(() => document.documentElement.scrollWidth - window.innerWidth);
    check(wide <= 0, `on a phone ${at} scrolls ${wide}px sideways`);
    await page.close();
    if (threw.length) {
      return threw;
    }
  }
  return [];
}

async function main() {
  const server = await serve();
  const base = `http://127.0.0.1:${server.address().port}`;
  let browser = null;
  const threw = [];
  try {
    browser = await chrome();
    threw.push(...await theRigTabRunsTheOpModeOnTheRigAndShowsItLive(browser, base));
    threw.push(...await theReplayShowsTheArmClimbToItsUpperStopAndItsCurrentClimbToStall(browser, base));
    threw.push(...await theReplayShowsTheArmFallToItsLowerStopWithNoPower(browser, base));
    threw.push(...await theReplayShowsTheLiftLoweredUntilItsSwitchIsPressed(browser, base));
    threw.push(...await theReplayShowsAnArmRunToAPositionBusyUntilItSettlesThere(browser, base));
    threw.push(...await theReplayShowsTheRollerSpinUpTheWristSlewLevelAndTheSpinnerTurn(browser, base));
    threw.push(...await theTileSaysWhichModelEachMotorizedMechanismRunsOnAndThePlotsAreTheSameEitherWay(browser, base));
    threw.push(...await theReplayShowsAMecanumDriveForwardStrafeLeftAndTurnLeftLeavingATrail(browser, base));
    threw.push(...await theDrivetrainsTileSaysWhetherItRunsOnPhysicalOrFittedValuesAndThePlotsAreTheSameEitherWay(browser, base));
    threw.push(...await theReplayOfReginaldsTeleOpOnAMecanumShowsTheStickHeldLeftAsItStrafesLeft(browser, base));
    threw.push(...await aLiveTeleOpOnARigIsDrivenFromItsControllerAndStoppedWithEscape(browser, base));
    threw.push(...await theReplayShowsTheBatteryAndTheLoopOfTheExactRigSteady(browser, base));
    threw.push(...await theReplayOnSeedSevenShowsTheBatteryDipAndRecoverAsTheRollerComesUpToSpeedOnAVaryingLoop(browser, base));
    threw.push(...await theRunPageFitsAPhone(browser, base));
  } catch (stuck) {
    wrong.push(String((stuck && stuck.message) || stuck));
  } finally {
    if (browser) {
      await browser.close();
    }
    server.close();
  }
  check(threw.length === 0, `a page threw: ${threw.join('; ')}`);
  const elsewhere = [...new Set(asked.filter((one) => one !== '/' && one !== '/favicon.ico'
      && !one.startsWith('/sim/') && !one.startsWith('/replays/')))];
  check(elsewhere.length === 0, `a page asked for ${elsewhere.join(', ')}, which the simulator does not serve`);

  if (wrong.length) {
    console.error('a run on a rig was not shown as it should be:');
    for (const saying of wrong) {
      console.error('  ' + saying);
    }
    process.exit(1);
  }
  console.log('the Rig tab offers the op modes, shows Arm half up\'s seed on arm-test and sets it to 7, runs Arm half up on arm-test and shows it live: Stop while it runs,'
      + ' the arm raised to its upper stop drawing its stall of 4.25 A, leftFront listed idle and every plot drawn;'
      + ' the replay shows the arm climb from its lower stop to its upper stop and its current climb to stall, plays,'
      + ' and shows an arm let go fall from 45° to its lower stop; it draws a lift lowered from 0.3 m until its switch'
      + ' liftDown, marked on the tile and plotted, reads pressed on its arrival at the lower stop; it shows an arm run to'
      + ' 300 ticks busy until it settles there; it draws a roller spinning up to 1200 rpm as its current falls, says on each motorized tile whether it runs on physical or fitted values and plots a roller on fitted values as one on physical, a wrist'
      + ' slewing its horn from -90° to level at 0° and a spinner turning at 90 rpm on a 2400 µs pulse, each plotted;'
      + ' it plots the battery and the loop steady at 12.00 V and 20 ms on the exact rig, and on seed 7 the battery'
      + ' dipping as the roller spins up and recovering as it comes up to speed on a loop that varies with a hiccup;'
      + ' it draws a mecanum from above driving forward, strafing left and turning left, leaving a trail, with its pose, velocity and each motor\'s power and current plotted and lift listed idle, and says whether it runs on physical or fitted values, plotting it the same either way;'
      + ' it shows Reginald\'s TeleOp strafing a mecanum left with the left stick held left on its read-only controller, and drives a live TeleOp on a rig from its controller, by key and by click, and stops it with Esc;'
      + ' and the run page fits a phone.');
}

await main();
