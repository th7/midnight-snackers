import fs from 'node:fs';
import http from 'node:http';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { chrome, sim, TYPES, WHILE_A_VIEW_DRAWS } from './bench.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));

const ANSWERED = JSON.parse(fs.readFileSync(path.join(here, 'rig-answers.json'), 'utf8'));
const MISNAMED = '-arm';
const NAMED = 'arm-test';
const RENAMED = 'wrist';
const GEARED_40 = '{"mechanisms":[{"kind":"arm","name":"arm","motor":"REV HD Hex (bare)","motor_name":"arm","direction":"raises","gear_ratio":40,"mass_kg":0.5,"pivot_to_mass_m":0.2,"lower_stop_deg":-30,"upper_stop_deg":90,"start_deg":-30}]}';
const GEARED_0 = '{"mechanisms":[{"kind":"arm","name":"arm","motor":"REV HD Hex (bare)","motor_name":"arm","direction":"raises","gear_ratio":0,"mass_kg":0.5,"pivot_to_mass_m":0.2,"lower_stop_deg":-30,"upper_stop_deg":90,"start_deg":-30}]}';
const UNPAIRED = '{"mechanisms":[{"kind":"arm","name":"arm","motor":"REV HD Hex (bare)","motor_name":"arm","direction":"raises","gear_ratio":40,"mass_kg":0.5,"pivot_to_mass_m":0.2,"lower_stop_deg":-30,"upper_stop_deg":90,"start_deg":-30}],"conditions":{"freshest_v":11.5}}';
const SENSED = '{"mechanisms":[{"kind":"arm","name":"arm","motor":"REV HD Hex (bare)","motor_name":"arm","direction":"raises","gear_ratio":40,"mass_kg":0.5,"pivot_to_mass_m":0.2,"lower_stop_deg":-30,"upper_stop_deg":90,"start_deg":-30}],"conditions":{"voltage_sensor":"battery"}}';
const SAGGING = '{"mechanisms":[{"kind":"arm","name":"arm","motor":"REV HD Hex (bare)","motor_name":"arm","direction":"raises","gear_ratio":40,"mass_kg":0.5,"pivot_to_mass_m":0.2,"lower_stop_deg":-30,"upper_stop_deg":90,"start_deg":-30}],"conditions":{"voltage_sensor":"battery","resistance_ohm":0.25}}';
const FITTED = '{"mechanisms":[{"kind":"arm","name":"arm","motor":"REV HD Hex (bare)","motor_name":"arm","direction":"raises","gear_ratio":40,"mass_kg":0.5,"pivot_to_mass_m":0.2,"lower_stop_deg":-30,"upper_stop_deg":90,"start_deg":-30,"runs_on":"fitted","ks_volts":2.69,"kv_volt_seconds_per_tick":0.004084,"ka_volt_seconds_squared_per_tick":0.00386}]}';
const TOO_FAST = '{"mechanisms":[{"kind":"arm","name":"arm","motor":"REV HD Hex (bare)","motor_name":"arm","direction":"raises","gear_ratio":40,"mass_kg":0.5,"pivot_to_mass_m":0.2,"lower_stop_deg":-30,"upper_stop_deg":90,"start_deg":-30,"runs_on":"fitted","ks_volts":2.69,"kv_volt_seconds_per_tick":1,"ka_volt_seconds_squared_per_tick":0.00386}]}';
const EMPTIED = '{"mechanisms":[]}';
const LIFT_SWITCHED = '{"mechanisms":[{"kind":"lift","name":"lift","motor":"REV HD Hex (bare)","motor_name":"lift","direction":"raises","lower_switch":"liftDown","gear_ratio":20,"spool_diameter_m":0.04,"mass_kg":1,"lower_stop_m":0,"upper_stop_m":0.6,"start_m":0}]}';
const SERVO_WRIST = '{"mechanisms":[{"kind":"servo","name":"servo","servo_name":"wrist","direction":"counterclockwise","slew_s_per_60deg":0.168,"start_deg":0}]}';
const MECANUM_REVERSED = '{"mechanisms":[{"kind":"mecanum","name":"drivetrain","motor":"REV HD Hex (bare)","left_front":"leftFront","left_front_direction":"drives_backward","right_front":"rightFront","right_front_direction":"drives_backward","left_back":"leftBack","left_back_direction":"drives_forward","right_back":"rightBack","right_back_direction":"drives_backward","gear_ratio":20,"wheel_diameter_m":0.075,"mass_kg":15,"track_width_m":0.35,"wheelbase_m":0.3,"traction_m_s2":8}]}';
const MECANUM_SENSED = '{"mechanisms":[{"kind":"mecanum","name":"drivetrain","motor":"REV HD Hex (bare)","left_front":"leftFront","left_front_direction":"drives_backward","right_front":"rightFront","right_front_direction":"drives_backward","left_back":"leftBack","left_back_direction":"drives_forward","right_back":"rightBack","right_back_direction":"drives_backward","gear_ratio":20,"wheel_diameter_m":0.075,"mass_kg":15,"track_width_m":0.35,"wheelbase_m":0.3,"traction_m_s2":8,"imu":"imu","imu_logo":"RIGHT","imu_usb":"UP"}]}';
const MECANUM_ODOMETERED = '{"mechanisms":[{"kind":"mecanum","name":"drivetrain","motor":"REV HD Hex (bare)","left_front":"leftFront","left_front_direction":"drives_backward","right_front":"rightFront","right_front_direction":"drives_backward","left_back":"leftBack","left_back_direction":"drives_forward","right_back":"rightBack","right_back_direction":"drives_backward","gear_ratio":20,"wheel_diameter_m":0.075,"mass_kg":15,"track_width_m":0.35,"wheelbase_m":0.3,"traction_m_s2":8,"imu":"imu","imu_logo":"RIGHT","imu_usb":"UP","parallel_port":"rightBack","parallel_direction":"counts_down","parallel_in_per_tick":0.0005433029,"parallel_offset_m":-0.00635}]}';
const MECANUM_FITTED = '{"mechanisms":[{"kind":"mecanum","name":"drivetrain","motor":"REV HD Hex (bare)","left_front":"leftFront","left_front_direction":"drives_backward","right_front":"rightFront","right_front_direction":"drives_backward","left_back":"leftBack","left_back_direction":"drives_forward","right_back":"rightBack","right_back_direction":"drives_backward","gear_ratio":20,"wheel_diameter_m":0.075,"mass_kg":15,"track_width_m":0.35,"wheelbase_m":0.3,"traction_m_s2":8,"imu":"imu","imu_logo":"RIGHT","imu_usb":"UP","parallel_port":"rightBack","parallel_direction":"counts_down","parallel_in_per_tick":0.0005433029,"parallel_offset_m":-0.00635,"runs_on":"fitted","ks_volts":2.69,"kv_volt_seconds_per_tick":0.004084,"ka_volt_seconds_squared_per_tick":0.00386}]}';
const WIDE = { width: 1280, height: 900 };
const PHONE = { width: 320, height: 568 };

const OTHER_ANSWERS = {
  '/sim/catalog': [],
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
const asked = [];
let current = ANSWERED.listing;

function json(response, answer, status = 200) {
  response.writeHead(status, { 'Content-Type': 'application/json; charset=utf-8' });
  response.end(JSON.stringify(answer));
}

function canonical(text) {
  const sorted = (value) => value === null || typeof value !== 'object' || Array.isArray(value)
    ? (Array.isArray(value) ? value.map(sorted) : value)
    : Object.keys(value).sort().reduce((into, key) => ({ ...into, [key]: sorted(value[key]) }), {});
  try {
    return JSON.stringify(sorted(JSON.parse(text)));
  } catch (e) {
    return text;
  }
}

const ROUTES = {
  [`POST /sim/rigs?name=${MISNAMED}`]: ['misnamed', 400],
  [`POST /sim/rigs?name=${NAMED}`]: ['created', 200],
  [`POST /sim/rigs/${NAMED}/mechanisms?kind=arm`]: ['added', 200],
  [`PUT /sim/rigs/${NAMED} ${canonical(GEARED_40)}`]: ['geared', 200],
  [`PUT /sim/rigs/${NAMED} ${canonical(GEARED_0)}`]: ['refused', 400],
  [`PUT /sim/rigs/${NAMED} ${canonical(FITTED)}`]: ['fitted', 200],
  [`PUT /sim/rigs/${NAMED} ${canonical(TOO_FAST)}`]: ['tooFast', 400],
  [`PUT /sim/rigs/${NAMED} ${canonical(UNPAIRED)}`]: ['unpaired', 400],
  [`PUT /sim/rigs/${NAMED} ${canonical(SENSED)}`]: ['sensed', 200],
  [`PUT /sim/rigs/${NAMED} ${canonical(SAGGING)}`]: ['sagging', 200],
  [`PUT /sim/rigs/${NAMED} ${canonical(EMPTIED)}`]: ['emptied', 200],
  [`POST /sim/rigs/${NAMED}/mechanisms?kind=lift`]: ['lifted', 200],
  [`PUT /sim/rigs/${NAMED} ${canonical(LIFT_SWITCHED)}`]: ['switched', 200],
  [`POST /sim/rigs/${NAMED}/mechanisms?kind=servo`]: ['servoed', 200],
  [`PUT /sim/rigs/${NAMED} ${canonical(SERVO_WRIST)}`]: ['wristed', 200],
  [`POST /sim/rigs/${NAMED}/mechanisms?kind=mecanum`]: ['mecanumed', 200],
  [`PUT /sim/rigs/${NAMED} ${canonical(MECANUM_REVERSED)}`]: ['reversed', 200],
  [`PUT /sim/rigs/${NAMED} ${canonical(MECANUM_SENSED)}`]: ['imued', 200],
  [`PUT /sim/rigs/${NAMED} ${canonical(MECANUM_ODOMETERED)}`]: ['odometered', 200],
  [`PUT /sim/rigs/${NAMED} ${canonical(MECANUM_FITTED)}`]: ['driveFitted', 200],
  [`POST /sim/rigs/${NAMED}/mechanisms?kind=tank`]: ['secondDrivetrain', 400],
  [`POST /sim/rigs/${NAMED}/rename?to=${RENAMED}`]: ['renamed', 200],
  [`DELETE /sim/rigs/${RENAMED}`]: ['deleted', 200]
};

function servedTheRigTab(request, response, path_, query) {
  if (request.method === 'GET' && path_ === '/sim/rigs') {
    json(response, current);
    return true;
  }
  if (!path_.startsWith('/sim/rigs')) {
    return false;
  }
  let body = '';
  request.on('data', (chunk) => { body += chunk; });
  request.on('end', () => {
    const asking = `${request.method} ${path_}${query ? '?' + query : ''}${body ? ' ' + canonical(body) : ''}`;
    sent.push(asking);
    const route = ROUTES[asking];
    if (!route) {
      response.writeHead(500).end('this check has no answer for ' + asking);
      return;
    }
    const [answer, status] = route;
    if (status === 200) {
      current = ANSWERED[answer];
    }
    json(response, ANSWERED[answer], status);
  });
  return true;
}

function serve() {
  const server = http.createServer((request, response) => {
    const [rawPath, rawQuery] = request.url.split('?');
    const path_ = decodeURIComponent(rawPath);
    const query = rawQuery ? decodeURIComponent(rawQuery) : '';
    asked.push(path_);
    if (servedTheRigTab(request, response, path_, query)) {
      return;
    }
    if (request.method === 'GET' && Object.prototype.hasOwnProperty.call(OTHER_ANSWERS, path_)) {
      json(response, OTHER_ANSWERS[path_]);
      return;
    }
    if (path_ !== '/') {
      response.writeHead(404).end('no route: ' + path_);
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

async function opened(browser, base, viewport = WIDE) {
  const page = await browser.newPage({ viewport });
  const threw = [];
  page.on('pageerror', (e) => threw.push(String((e && e.message) || e)));
  await page.goto(base + '/#rig', { waitUntil: 'load', timeout: 60_000 });
  check(await untilTrue(page, () => window.simulatorPage && window.simulatorPage.started),
        'the page never said it had started');
  check(await untilTrue(page, () => document.querySelector('#rig-none').hidden === false
                                  || document.querySelectorAll('#rig-list li').length > 0),
        'the Rig tab never listed its rigs');
  return { page, threw };
}

const lastSent = () => sent[sent.length - 1];
const message = (page) => page.locator('#rig-message').textContent();
const valueField = (page, key) => page.locator(`#rig-value-0-${key}`);
const ruleOf = (page, key) => page.locator(`#rig-value-0-${key}-rule`);

async function theTabComesAfterRobotAndSaysThereIsNoRigYet(page) {
  const tabs = await page.locator('nav [data-tab]').evaluateAll((all) => all.map((tab) => tab.dataset.tab));
  check(tabs.slice(0, 3).join(',') === 'robot,rig,simulate', `the tabs begin ${tabs.slice(0, 3).join(', ')}`);
  check(await page.locator('#rig').isVisible(), 'opening #rig does not show the Rig tab');
  check(await page.locator('#rig-none').isVisible(), 'with no rig the tab does not say there is none');
  check(await page.locator('#rig-bar').isHidden(), 'with no rig the tab offers to rename or delete one');
}

async function aNameAFileCannotHaveIsRefusedBesideIt(page) {
  await page.locator('#rig-create-name').fill(MISNAMED);
  await page.locator('#rig-create button[type="submit"]').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => !document.getElementById('rig-create-rule').hidden),
        'a rig named -arm shows no rule');
  const rule = await page.locator('#rig-create-rule').textContent();
  check(rule === ANSWERED.misnamed.rule, `beside the new rig's name it says "${rule}"`);
  check(lastSent() === `POST /sim/rigs?name=${MISNAMED}`, `creating -arm sent ${lastSent()}`);
  check(await page.locator('#rig-list li').count() === 0, 'a refused rig is listed');
}

async function aCreatedRigIsListedAndChosen(page) {
  await page.locator('#rig-create-name').fill(NAMED);
  await page.locator('#rig-create-name').press('Enter');
  check(await untilTrue(page, (name) => document.getElementById('rig-title').textContent === name, NAMED),
        `creating ${NAMED} does not choose it`);
  check(lastSent() === `POST /sim/rigs?name=${NAMED}`, `creating ${NAMED} sent ${lastSent()}`);
  check(await page.locator('#rig-create-rule').isHidden(), 'the rule for -arm stays once arm-test is created');
  const listed = await page.locator('#rig-list [data-rig]').evaluateAll((all) => all.map((one) => one.dataset.rig));
  check(listed.join(',') === NAMED, `the rigs listed are ${listed.join(', ')}`);
  check(await page.locator('#rig-add [data-kind="arm"]').isVisible(), 'a new rig offers no arm to add');
  check((await message(page)).includes(NAMED + '.json'), `creating says "${await message(page)}"`);
}

async function anAddedArmSetsOutEveryValueWithItsLabelUnitAndRange(page) {
  await page.locator('#rig-add [data-kind="arm"]').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => document.querySelectorAll('#rig-mechanisms details').length === 1),
        'adding an arm sets out no arm');
  check(lastSent() === `POST /sim/rigs/${NAMED}/mechanisms?kind=arm`, `adding an arm sent ${lastSent()}`);
  const arm = ANSWERED.listing.kinds.find((kind) => kind.kind === 'arm');
  for (const value of arm.values) {
    const row = page.locator(`#rig [data-mechanism="0"][data-value="${value.name}"]`);
    const label = await row.locator('.setting-label').textContent();
    const unit = await row.locator('.unit').textContent();
    const says = await row.locator('.says').textContent();
    check(label === value.label, `${value.name} is labeled "${label}", not "${value.label}"`);
    check(unit === value.unit, `${value.name}'s unit is "${unit}", not "${value.unit}"`);
    check(says.startsWith(value.says) && says.includes(`From ${value.least} to ${value.most} ${value.unit}.`),
          `${value.name} says "${says}", not its sentence and its range`);
  }
  const gear = await valueField(page, 'gear_ratio').inputValue();
  check(Number(gear) === 60, `the arm's gear ratio shows ${gear}, not 60`);
  const motor = await valueField(page, 'motor').inputValue();
  check(motor === 'REV HD Hex (bare)', `the arm's motor is ${motor}, not the HD Hex`);
  const motors = await valueField(page, 'motor').locator('option').allTextContents();
  check(motors.join('|') === arm.motors.join('|'), `the motors offered are ${motors.join(', ')}`);
  const configured = await valueField(page, 'motor_name').inputValue();
  check(configured === 'arm', `the arm's motor is configured as ${configured}, not arm`);
  const ways = await valueField(page, 'direction').locator('option').allTextContents();
  check(ways.join('|') === arm.directions.map((way) => way.says).join('|'),
        `the directions offered are ${JSON.stringify(ways)}`);
}

async function aChangedValueSavesTheWholeRig(page) {
  await valueField(page, 'gear_ratio').fill('40');
  await valueField(page, 'gear_ratio').press('Tab');
  check(await untilTrue(page, () => document.getElementById('rig-message').textContent.indexOf('Saved') === 0),
        `gearing the arm at 40:1 says "${await message(page)}"`);
  check(lastSent() === `PUT /sim/rigs/${NAMED} ${canonical(GEARED_40)}`, `gearing the arm at 40:1 sent ${lastSent()}`);
  check(await page.locator('#rig [data-value="gear_ratio"] button.reset:not(.unneeded)').count() === 0,
        'a saved gear ratio still offers to put it back');
}

async function anOutOfRangeValueIsRefusedBesideItAndNothingSaved(page) {
  await valueField(page, 'gear_ratio').fill('0');
  await valueField(page, 'gear_ratio').press('Tab');
  check(await untilTrue(page, () => !document.getElementById('rig-value-0-gear_ratio-rule').hidden),
        'a gear ratio of 0 shows no rule');
  check(lastSent() === `PUT /sim/rigs/${NAMED} ${canonical(GEARED_0)}`, `gearing the arm at 0:1 sent ${lastSent()}`);
  const rule = await ruleOf(page, 'gear_ratio').textContent();
  check(rule === ANSWERED.refused.rule, `beside the gear ratio it says "${rule}"`);
  const said = await message(page);
  check(said.includes('Nothing was saved') && said.includes(ANSWERED.refused.rule),
        `the tab says "${said}", not that nothing was saved and why`);
  check(current === ANSWERED.geared, 'a refused rig was taken as saved');
  await page.locator('#rig [data-value="gear_ratio"] button.reset').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => document.getElementById('rig-value-0-gear_ratio-rule').hidden),
        'the rule stays once the gear ratio is put back');
  const gear = await valueField(page, 'gear_ratio').inputValue();
  check(Number(gear) === 40, `putting the gear ratio back shows ${gear}, not the 40 saved`);
  check(lastSent() === `PUT /sim/rigs/${NAMED} ${canonical(GEARED_40)}`, `putting it back sent ${lastSent()}`);
}

const conditionField = (page, key) => page.locator(`#rig-value-conditions-${key}`);

async function anArmPutOnFittedValuesSetsOutItsKsKvAndKaAndPutBackOnPhysicalDropsThem(page) {
  const arm = ANSWERED.listing.kinds.find((kind) => kind.kind === 'arm');
  const runsOn = valueField(page, 'runs_on');
  check(await runsOn.inputValue() === 'physical', `a new arm runs on ${await runsOn.inputValue()}, not its physical values`);
  const offered = await runsOn.locator('option').allTextContents();
  check(offered.join('|') === 'Its physical values|Fitted kS, kV and kA', `the models offered are ${offered.join(', ')}`);
  check(await page.locator('#rig [data-value="kv_volt_seconds_per_tick"]').count() === 0,
        'an arm on its physical values sets out a kV');
  await runsOn.selectOption('fitted');
  check(await untilSent(FITTED), `putting the arm on fitted values sent ${lastSent()}`);
  check(await untilTrue(page, () => !!document.getElementById('rig-value-0-kv_volt_seconds_per_tick')),
        'an arm on fitted values sets out no kV');
  for (const value of arm.fitted) {
    const row = page.locator(`#rig [data-mechanism="0"][data-value="${value.name}"]`);
    const label = await row.locator('.setting-label').textContent();
    const unit = await row.locator('.unit').textContent();
    const shown = await valueField(page, value.name).inputValue();
    check(label === value.label && unit === value.unit,
          `the arm's ${value.name} is labeled "${label}" in "${unit}", not "${value.label}" in "${value.unit}"`);
    check(Number(shown) === value.byDefault, `the arm's ${value.name} shows ${shown}, not ${value.byDefault}`);
  }
  check(await valueField(page, 'runs_on').inputValue() === 'fitted', 'the arm put on fitted values shows its physical ones');
  await valueField(page, 'kv_volt_seconds_per_tick').fill('1');
  await valueField(page, 'kv_volt_seconds_per_tick').press('Tab');
  check(await untilSent(TOO_FAST), `a kV of 1 sent ${lastSent()}`);
  check(await untilTrue(page, () => !document.getElementById('rig-value-0-kv_volt_seconds_per_tick-rule').hidden),
        'a kV of 1 is refused with no rule beside it');
  const rule = await page.locator('#rig-value-0-kv_volt_seconds_per_tick-rule').textContent();
  check(rule === ANSWERED.tooFast.rule && rule.includes('kV is from'), `beside the kV it says "${rule}"`);
  check(current === ANSWERED.fitted, 'a refused kV was taken as saved');
  await page.locator('#rig [data-value="kv_volt_seconds_per_tick"] button.reset').click(WHILE_A_VIEW_DRAWS);
  check(await untilSent(FITTED), `putting the kV back sent ${lastSent()}`);
  await valueField(page, 'runs_on').selectOption('physical');
  check(await untilSent(GEARED_40), `putting the arm back on physical values sent ${lastSent()}`);
  check(await untilTrue(page, () => !document.getElementById('rig-value-0-kv_volt_seconds_per_tick')),
        'an arm put back on physical values still sets out a kV');
  check(await untilTrue(page, () => document.getElementById('rig-message').textContent.indexOf('Saved') === 0),
        `putting the arm back on physical values says "${await message(page)}"`);
}

async function untilSent(body) {
  const asking = `PUT /sim/rigs/${NAMED} ${canonical(body)}`;
  for (let waited = 0; waited < 15_000 && lastSent() !== asking; waited += 50) {
    await new Promise((resolve) => setTimeout(resolve, 50));
  }
  return lastSent() === asking;
}

async function savedAfter(page, key, value, body, saying) {
  await conditionField(page, key).fill(value);
  await conditionField(page, key).press('Tab');
  check(await untilSent(body), `${saying} sent ${lastSent()}`);
  check(await untilTrue(page, (asked) => document.getElementById('rig-message').textContent.indexOf('Saved') === 0
          && document.querySelector(`#rig [data-mechanism="conditions"][data-value="${asked}"] button.reset.unneeded`) !== null, key),
        `${saying} says "${await message(page)}"`);
}

async function theRigsConditionsAreSetOutAndAPairTheWrongWayRoundIsRefusedBesideIt(page) {
  check(await page.locator('#rig-conditions').isVisible(), 'the rig sets out no conditions');
  const asSaved = ANSWERED.geared.rigs[0].conditions;
  for (const value of ANSWERED.listing.conditions) {
    const row = page.locator(`#rig [data-mechanism="conditions"][data-value="${value.name}"]`);
    const label = await row.locator('.setting-label').textContent();
    const unit = await row.locator('.unit').textContent();
    const says = await row.locator('.says').textContent();
    const shown = await conditionField(page, value.name).inputValue();
    check(label === value.label, `the condition ${value.name} is labeled "${label}", not "${value.label}"`);
    check(unit === value.unit, `the condition ${value.name}'s unit is "${unit}", not "${value.unit}"`);
    check(says.startsWith(value.says) && says.includes(`From ${value.least} to ${value.most} ${value.unit}.`),
          `the condition ${value.name} says "${says}", not its sentence and its range`);
    check(Number(shown) === asSaved[value.name], `the condition ${value.name} shows ${shown}, not ${asSaved[value.name]}`);
  }
  const sensor = await conditionField(page, 'voltage_sensor').inputValue();
  check(sensor === 'Control Hub', `the voltage sensor is configured as "${sensor}", not Control Hub`);

  await conditionField(page, 'freshest_v').fill('11.5');
  await conditionField(page, 'freshest_v').press('Tab');
  check(await untilTrue(page, () => !document.getElementById('rig-value-conditions-freshest_v-rule').hidden),
        'a freshest battery below the flattest shows no rule');
  check(lastSent() === `PUT /sim/rigs/${NAMED} ${canonical(UNPAIRED)}`, `a freshest battery of 11.5 V sent ${lastSent()}`);
  const rule = await page.locator('#rig-value-conditions-freshest_v-rule').textContent();
  check(rule === ANSWERED.unpaired.rule, `beside the freshest battery it says "${rule}"`);
  check(rule.includes('Flattest battery may not be more than freshest battery'), `the rule refused is "${rule}"`);
  check(current === ANSWERED.geared, 'a refused rig was taken as saved');
  await page.locator('#rig [data-mechanism="conditions"][data-value="freshest_v"] button.reset').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => document.getElementById('rig-value-conditions-freshest_v-rule').hidden),
        'the rule stays once the freshest battery is put back');
  check(lastSent() === `PUT /sim/rigs/${NAMED} ${canonical(GEARED_40)}`, `putting the freshest back sent ${lastSent()}`);

  await savedAfter(page, 'voltage_sensor', 'battery', SENSED, 'configuring the voltage sensor as battery');
  await savedAfter(page, 'resistance_ohm', '0.25', SAGGING, 'a battery of 0.25 ohm');
  const sagging = await conditionField(page, 'resistance_ohm').inputValue();
  check(Number(sagging) === 0.25, `a saved resistance shows ${sagging}`);
  check(await page.locator('#rig [data-mechanism="conditions"] button.reset:not(.unneeded)').count() === 0,
        'a saved condition still offers to put it back');
  await savedAfter(page, 'resistance_ohm', '0.1', SENSED, 'putting the resistance back as built');
  await savedAfter(page, 'voltage_sensor', 'Control Hub', GEARED_40, 'putting the voltage sensor back as built');
}

async function aRemovedArmIsGoneFromTheFile(page) {
  await page.locator('#rig-mechanisms summary .remove').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => document.querySelectorAll('#rig-mechanisms details').length === 0),
        'removing the arm leaves it set out');
  check(lastSent() === `PUT /sim/rigs/${NAMED} ${canonical(EMPTIED)}`, `removing the arm sent ${lastSent()}`);
}

async function anAddedLiftTakesALimitSwitchAtItsLowerStopByName(page) {
  await page.locator('#rig-add [data-kind="lift"]').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => document.querySelectorAll('#rig-mechanisms details[data-kind="lift"]').length === 1),
        'adding a lift sets out no lift');
  check(lastSent() === `POST /sim/rigs/${NAMED}/mechanisms?kind=lift`, `adding a lift sent ${lastSent()}`);
  check((await message(page)).startsWith('Added a lift'), `adding a lift says "${await message(page)}"`);
  const lift = ANSWERED.listing.kinds.find((kind) => kind.kind === 'lift');
  for (const value of lift.values) {
    const row = page.locator(`#rig [data-mechanism="0"][data-value="${value.name}"]`);
    const label = await row.locator('.setting-label').textContent();
    const unit = await row.locator('.unit').textContent();
    check(label === value.label, `the lift's ${value.name} is labeled "${label}", not "${value.label}"`);
    check(unit === value.unit, `the lift's ${value.name} is in "${unit}", not "${value.unit}"`);
  }
  for (const key of lift.switches) {
    const shown = await valueField(page, key).inputValue();
    check(shown === '', `a new lift's ${key} shows "${shown}", not none`);
  }
  await valueField(page, 'lower_switch').fill('liftDown');
  await valueField(page, 'lower_switch').press('Tab');
  check(await untilTrue(page, () => document.getElementById('rig-message').textContent.indexOf('Saved') === 0),
        `naming the lower switch liftDown says "${await message(page)}"`);
  check(lastSent() === `PUT /sim/rigs/${NAMED} ${canonical(LIFT_SWITCHED)}`,
        `naming the lower switch liftDown sent ${lastSent()}`);
  const upper = await valueField(page, 'upper_switch').inputValue();
  check(upper === '', `the upper switch shows "${upper}" once the lower is named`);
  await page.locator('#rig-mechanisms summary .remove').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => document.querySelectorAll('#rig-mechanisms details').length === 0),
        'removing the lift leaves it set out');
  check(lastSent() === `PUT /sim/rigs/${NAMED} ${canonical(EMPTIED)}`, `removing the lift sent ${lastSent()}`);
}

async function anAddedServoIsConfiguredByItsServoNameAndHasNoMotorOrSwitch(page) {
  for (const kind of ['roller', 'servo', 'continuous_servo']) {
    check(await page.locator(`#rig-add [data-kind="${kind}"]`).isVisible(), `the rig offers no ${kind} to add`);
  }
  await page.locator('#rig-add [data-kind="servo"]').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => document.querySelectorAll('#rig-mechanisms details[data-kind="servo"]').length === 1),
        'adding a servo sets out no servo');
  check(lastSent() === `POST /sim/rigs/${NAMED}/mechanisms?kind=servo`, `adding a servo sent ${lastSent()}`);
  check((await message(page)).startsWith('Added a servo'), `adding a servo says "${await message(page)}"`);
  const servo = ANSWERED.listing.kinds.find((kind) => kind.kind === 'servo');
  for (const value of servo.values) {
    const row = page.locator(`#rig [data-mechanism="0"][data-value="${value.name}"]`);
    const label = await row.locator('.setting-label').textContent();
    const unit = await row.locator('.unit').textContent();
    check(label === value.label, `the servo's ${value.name} is labeled "${label}", not "${value.label}"`);
    check(unit === value.unit, `the servo's ${value.name} is in "${unit}", not "${value.unit}"`);
  }
  for (const key of ['motor', 'motor_name', 'lower_switch', 'upper_switch']) {
    check(await valueField(page, key).count() === 0, `a servo sets out a ${key}`);
  }
  const ways = await valueField(page, 'direction').locator('option').allTextContents();
  check(ways.join('|') === servo.directions.map((way) => way.says).join('|'),
        `the servo's directions offered are ${JSON.stringify(ways)}`);
  await valueField(page, 'servo_name').fill('wrist');
  await valueField(page, 'servo_name').press('Tab');
  check(await untilTrue(page, () => document.getElementById('rig-message').textContent.indexOf('Saved') === 0),
        `configuring the servo as wrist says "${await message(page)}"`);
  check(lastSent() === `PUT /sim/rigs/${NAMED} ${canonical(SERVO_WRIST)}`,
        `configuring the servo as wrist sent ${lastSent()}`);
  await page.locator('#rig-mechanisms summary .remove').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => document.querySelectorAll('#rig-mechanisms details').length === 0),
        'removing the servo leaves it set out');
  check(lastSent() === `PUT /sim/rigs/${NAMED} ${canonical(EMPTIED)}`, `removing the servo sent ${lastSent()}`);
}

async function savedOnceShown(page, key) {
  return untilTrue(page, (asked) => document.getElementById('rig-message').textContent.indexOf('Saved') === 0
      && document.querySelector(`#rig [data-mechanism="0"][data-value="${asked}"] button.reset.unneeded`) !== null, key);
}

async function aMecanumPutOnFittedValuesSetsOutOneKsKvAndKaForEveryWheelAndPutBackOnPhysicalDropsThem(page) {
  const mecanum = ANSWERED.listing.kinds.find((kind) => kind.kind === 'mecanum');
  const runsOn = valueField(page, 'runs_on');
  check(await runsOn.count() === 1, 'a mecanum offers no choice of what it runs on');
  check(await runsOn.inputValue() === 'physical', `a mecanum runs on ${await runsOn.inputValue()}, not its physical values`);
  const offered = await runsOn.locator('option').allTextContents();
  check(offered.join('|') === 'Its physical values|Fitted kS, kV and kA', `the models offered a mecanum are ${offered.join(', ')}`);
  const says = await page.locator('#rig-value-0-runs_on-says').textContent();
  check(says.includes('every wheel motor') && says.includes('traction'),
        `what a mecanum runs on says "${says}", not that one fit drives every wheel motor and the traction stays`);
  check(await page.locator('#rig [data-mechanism="0"][data-value="kv_volt_seconds_per_tick"]').count() === 0,
        'a mecanum on its physical values sets out a kV');
  await runsOn.selectOption('fitted');
  check(await untilSent(MECANUM_FITTED), `putting the mecanum on fitted values sent ${lastSent()}`);
  check(await untilTrue(page, () => !!document.getElementById('rig-value-0-kv_volt_seconds_per_tick')),
        'a mecanum on fitted values sets out no kV');
  check(mecanum.fitted.length === 3, `the listing offers a mecanum ${mecanum.fitted.length} fitted values, not kS, kV and kA`);
  for (const value of mecanum.fitted) {
    const row = page.locator(`#rig [data-mechanism="0"][data-value="${value.name}"]`);
    const label = await row.locator('.setting-label').textContent();
    const unit = await row.locator('.unit').textContent();
    const shown = await valueField(page, value.name).inputValue();
    check(label === value.label && unit === value.unit,
          `the mecanum's ${value.name} is labeled "${label}" in "${unit}", not "${value.label}" in "${value.unit}"`);
    check(Number(shown) === value.byDefault, `the mecanum's ${value.name} shows ${shown}, not ${value.byDefault}`);
  }
  check(await valueField(page, 'parallel_port').inputValue() === 'rightBack',
        'putting the mecanum on fitted values lost its parallel dead wheel');
  await valueField(page, 'runs_on').selectOption('physical');
  check(await untilSent(MECANUM_ODOMETERED), `putting the mecanum back on physical values sent ${lastSent()}`);
  check(await untilTrue(page, () => !document.getElementById('rig-value-0-kv_volt_seconds_per_tick')),
        'a mecanum put back on physical values still sets out a kV');
  check(await untilTrue(page, () => document.getElementById('rig-message').textContent.indexOf('Saved') === 0),
        `putting the mecanum back on physical values says "${await message(page)}"`);
}

async function anAddedMecanumNamesEachWheelTakesAnImuAndADeadWheelAndRefusesASecondDrivetrain(page) {
  await page.locator('#rig-add [data-kind="mecanum"]').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => document.querySelectorAll('#rig-mechanisms details[data-kind="mecanum"]').length === 1),
        'adding a mecanum does not set it out');
  check(lastSent() === `POST /sim/rigs/${NAMED}/mechanisms?kind=mecanum`, `adding a mecanum sent ${lastSent()}`);
  const mecanum = ANSWERED.listing.kinds.find((kind) => kind.kind === 'mecanum');
  for (const text of mecanum.texts) {
    const label = await page.locator(`#rig [data-mechanism="0"][data-value="${text.key}"] .setting-label`).textContent();
    check(label === text.label, `the mecanum's ${text.key} is labeled "${label}", not "${text.label}"`);
  }
  const leftFront = await valueField(page, 'left_front').inputValue();
  check(leftFront === 'leftFront', `the left front motor is configured as ${leftFront}, not leftFront`);
  for (const group of mecanum.groups) {
    const part = await valueField(page, `${group.key}_part`).inputValue();
    check(part === 'without', `a new mecanum's ${group.label} is ${part}, not none`);
    check(await valueField(page, group.texts[0].key).count() === 0,
          `a mecanum without its ${group.label} sets out its ${group.texts[0].key}`);
  }

  await valueField(page, 'right_back_direction').selectOption('drives_backward');
  check(await untilSent(MECANUM_REVERSED), `reversing the right back wheel sent ${lastSent()}`);
  check(await savedOnceShown(page, 'right_back_direction'), `reversing the right back wheel says "${await message(page)}"`);

  await valueField(page, 'imu_part').selectOption('with');
  check(await untilSent(MECANUM_SENSED), `giving the mecanum an IMU sent ${lastSent()}`);
  check(await untilTrue(page, () => document.getElementById('rig-value-0-imu_logo') !== null),
        'a mecanum given an IMU does not set out which way its hub faces');
  const logo = await valueField(page, 'imu_logo').inputValue();
  check(logo === 'RIGHT', `the hub's logo faces ${logo}, not RIGHT`);

  await valueField(page, 'parallel_part').selectOption('with');
  check(await untilSent(MECANUM_ODOMETERED), `giving the mecanum a parallel dead wheel sent ${lastSent()}`);
  check(await untilTrue(page, () => document.getElementById('rig-value-0-parallel_port') !== null),
        'a mecanum given a parallel dead wheel does not set out its port');
  const ports = await valueField(page, 'parallel_port').locator('option').evaluateAll((all) => all.map((one) => one.value));
  check(ports.join(',') === 'leftFront,rightFront,leftBack,rightBack',
        `the parallel dead wheel may be read on ${ports.join(', ')}, not the mecanum's four motors`);
  const port = await valueField(page, 'parallel_port').inputValue();
  check(port === 'rightBack', `the parallel dead wheel is read on ${port}, not rightBack`);
  const offset = await valueField(page, 'parallel_offset_m').inputValue();
  check(Number(offset) === -0.00635, `the parallel dead wheel sits ${offset} m off the center, not -0.00635`);

  await aMecanumPutOnFittedValuesSetsOutOneKsKvAndKaForEveryWheelAndPutBackOnPhysicalDropsThem(page);

  await page.locator('#rig-add [data-kind="tank"]').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, (rule) => document.getElementById('rig-message').textContent.includes(rule),
                        ANSWERED.secondDrivetrain.rule),
        `adding a tank to a rig with a mecanum says "${await message(page)}"`);
  check(lastSent() === `POST /sim/rigs/${NAMED}/mechanisms?kind=tank`, `adding a tank sent ${lastSent()}`);
  check(await page.locator('#rig-mechanisms details').count() === 1, 'a refused tank is set out');

  await page.locator('#rig-mechanisms summary .remove').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => document.querySelectorAll('#rig-mechanisms details').length === 0),
        'removing the mecanum leaves it set out');
  check(lastSent() === `PUT /sim/rigs/${NAMED} ${canonical(EMPTIED)}`, `removing the mecanum sent ${lastSent()}`);
}

async function aRigIsRenamedAndDeletedOnlyOnceAsked(page) {
  await page.locator('#rig-rename-name').fill(RENAMED);
  await page.locator('#rig-rename').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, (name) => document.getElementById('rig-title').textContent === name, RENAMED),
        `renaming to ${RENAMED} does not show it`);
  check(lastSent() === `POST /sim/rigs/${NAMED}/rename?to=${RENAMED}`, `renaming sent ${lastSent()}`);
  const from = sent.length;
  await page.locator('#rig-delete').click(WHILE_A_VIEW_DRAWS);
  check(await page.locator('#rig-delete-ask').isVisible(), 'Delete does not ask first');
  await page.locator('#rig-delete-no').click(WHILE_A_VIEW_DRAWS);
  check(sent.length === from, `keeping the rig sent ${sent.slice(from).join(' ')}`);
  await page.locator('#rig-delete').click(WHILE_A_VIEW_DRAWS);
  await page.locator('#rig-delete-yes').click(WHILE_A_VIEW_DRAWS);
  check(await untilTrue(page, () => !document.getElementById('rig-none').hidden),
        'deleting the only rig does not say there is none');
  check(lastSent() === `DELETE /sim/rigs/${RENAMED}`, `deleting sent ${lastSent()}`);
}

async function aRigTheBenchCannotReadIsListedSayingWhy(browser, base) {
  current = ANSWERED.unreadable;
  const { page, threw } = await opened(browser, base);
  const refused = ANSWERED.unreadable.rigs[0];
  check(await untilTrue(page, () => !document.getElementById('rig-refused').hidden),
        'a rig in a newer format shows no refusal');
  const said = await page.locator('#rig-refused').textContent();
  check(said.includes(refused.refused), `a rig in a newer format says "${said}", not "${refused.refused}"`);
  check(await page.locator('#rig-add').isHidden(), 'a rig that cannot be read offers to add to it');
  check(await page.locator('#rig-delete').isVisible(), 'a rig that cannot be read cannot be deleted');
  check(threw.length === 0, `the page threw on an unreadable rig: ${threw.join('; ')}`);
  await page.close();
}

async function itFitsAPhone(browser, base) {
  current = ANSWERED.geared;
  const { page } = await opened(browser, base, PHONE);
  check(await untilTrue(page, () => document.querySelectorAll('#rig-mechanisms details').length === 1),
        'on a phone the arm is not set out');
  const wide = await page.evaluate(() => document.documentElement.scrollWidth - window.innerWidth);
  check(wide <= 0, `on a phone the page scrolls ${wide}px sideways`);
  await page.close();
}

async function main() {
  const server = await serve();
  const base = `http://127.0.0.1:${server.address().port}`;
  let browser = null;
  const threw = [];
  try {
    browser = await chrome();
    const { page, threw: thrown } = await opened(browser, base);
    await theTabComesAfterRobotAndSaysThereIsNoRigYet(page);
    await aNameAFileCannotHaveIsRefusedBesideIt(page);
    await aCreatedRigIsListedAndChosen(page);
    await anAddedArmSetsOutEveryValueWithItsLabelUnitAndRange(page);
    await aChangedValueSavesTheWholeRig(page);
    await anOutOfRangeValueIsRefusedBesideItAndNothingSaved(page);
    await anArmPutOnFittedValuesSetsOutItsKsKvAndKaAndPutBackOnPhysicalDropsThem(page);
    await theRigsConditionsAreSetOutAndAPairTheWrongWayRoundIsRefusedBesideIt(page);
    await aRemovedArmIsGoneFromTheFile(page);
    await anAddedLiftTakesALimitSwitchAtItsLowerStopByName(page);
    await anAddedServoIsConfiguredByItsServoNameAndHasNoMotorOrSwitch(page);
    await anAddedMecanumNamesEachWheelTakesAnImuAndADeadWheelAndRefusesASecondDrivetrain(page);
    await aRigIsRenamedAndDeletedOnlyOnceAsked(page);
    const broke = await page.evaluate(() => window.simulatorPage.broke);
    check(broke.length === 0, `the dashboard broke: ${JSON.stringify(broke)}`);
    threw.push(...thrown);
    await page.close();
    await aRigTheBenchCannotReadIsListedSayingWhy(browser, base);
    await itFitsAPhone(browser, base);
  } catch (stuck) {
    wrong.push(String((stuck && stuck.message) || stuck));
  } finally {
    if (browser) {
      await browser.close();
    }
    server.close();
  }
  check(threw.length === 0, `the page threw: ${threw.join('; ')}`);
  const elsewhere = [...new Set(asked.filter((one) => one !== '/' && one !== '/favicon.ico'
      && !one.startsWith('/sim/')))];
  check(elsewhere.length === 0, `the page asked for ${elsewhere.join(', ')}, which the simulator does not serve`);

  if (wrong.length) {
    console.error('the Rig tab did not keep the rigs as it should:');
    for (const saying of wrong) {
      console.error('  ' + saying);
    }
    process.exit(1);
  }
  console.log('the Rig tab comes after Robot, refuses a rig named as no file can be saying why, creates arm-test,'
      + ' adds an arm setting out its values with their labels, units and ranges, saves the whole rig on a change,'
      + ' refuses a gear ratio of 0 beside it saving nothing, puts the arm on fitted kS, kV and kA and refuses a kV of 1 beside it, puts it back on its physical values, sets out the rig\'s conditions with their labels, units and ranges, refuses a freshest battery below the flattest beside it naming the rule, saves a battery of 0.25 ohm under the voltage sensor battery, removes the arm, adds a lift and names a limit switch at its lower stop, offers a roller, a servo and a continuous servo and configures a servo by its name with no motor or switch, adds a mecanum naming each wheel, reverses its right back wheel, gives it an IMU and a parallel dead wheel read on its right back motor, puts it on one fitted kS, kV and kA for every wheel motor and back on its physical values, refuses a tank beside it naming the rule, renames the rig, deletes it only once'
      + ' asked, lists a rig in a newer format saying why it cannot be read, and fits a phone.');
}

await main();
