import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

// Where Reginald's mechanisms sit, in the robot frame: inches, +x forward, +y left, z up from the
// floor. The roller and the spindexer are the CAD's (doc/plans/reginald.md); the wheels sit either
// side of the launch exit the robot description builds with, 14 in up and 3.26 in behind the centre,
// throwing at 70°. They are stand-ins to show what each mechanism is doing, not its shape.
const ROLLER = { x: 7.03, z: 4.5, radius: 1.77, width: 8.63 };
const SPINDEXER = { x: 1.3, z: 2.6, radius: 3.29, tilt: 17, pocket: 1.75 };
const RAMP = { x: -0.6, z: 1.1, length: 2.8, width: 1.6 };
const EXIT = { x: -3.26, z: 14, pitch: 70 };
const WHEEL = { radius: 1.97, width: 1.97 };

export const HD_HEX_FREE_RPM = 6000;

// A flywheel at speed turns sixty times a second or more, past what a frame can show without the
// wheel strobing backwards, so a wheel is drawn turning slowly, at a rate that rises with its speed,
// and its ring says how fast it really is. The roller likewise turns at a rate meant to be seen.
const SHOWN_WHEEL_TURNS_A_SECOND = 1.5;
const SHOWN_ROLLER_TURNS_A_SECOND = 1;
const RING_SEGMENTS = 48;

export const SHOWING = { working: '#2fa84f', idle: '#8b9099', wrong: '#e5484d' };

const ROLLER_WAYS = { in: 1, out: -1 };

export const UNWOUND = Object.freeze({ intake: 0, front: 0, back: 0 });

// How far the drawing has turned the roller and the wheels by a tick, from how far it had by the
// tick before and what this tick says they are doing: the same ticks always wind them the same way,
// so a tick scrubbed back to is drawn as it was the first time.
export function windOn(wound, mechanisms, seconds) {
  const shown = shownRates(mechanisms);
  return {
    intake: wound.intake + shown.intake * seconds,
    front: wound.front + shown.front * seconds,
    back: wound.back + shown.back * seconds
  };
}

function shownRates(mechanisms) {
  const flywheels = mechanisms && mechanisms.flywheels;
  return {
    intake: (mechanisms && ROLLER_WAYS[mechanisms.intake] || 0) * SHOWN_ROLLER_TURNS_A_SECOND,
    front: wheelRate(flywheels && flywheels.front),
    back: -wheelRate(flywheels && flywheels.back)
  };
}

function wheelRate(flywheel) {
  return flywheel ? Math.max(-1, Math.min(1, flywheel.rpm / HD_HEX_FREE_RPM)) * SHOWN_WHEEL_TURNS_A_SECOND : 0;
}

export class Reginald {
  constructor(pollen) {
    this.group = new THREE.Group();
    this.paints = Object.fromEntries(Object.entries(SHOWING).map(([state, colour]) => [state,
        new THREE.MeshStandardMaterial({ color: new THREE.Color(colour), emissive: new THREE.Color(colour),
                                         emissiveIntensity: 0.35, roughness: 0.5, side: THREE.DoubleSide })]));
    this.pollenPaint = new THREE.MeshStandardMaterial({ color: new THREE.Color(pollen.colour), roughness: 0.55 });
    this.pollenShape = new THREE.SphereGeometry(pollen.radius, 16, 12);

    this.roller = this.#roller();
    this.spindexer = this.#spindexer();
    this.ramp = this.#ramp();
    this.launcher = this.#launcher(pollen.radius);
    this.state = {};
    this.show(null, UNWOUND);
  }

  show(mechanisms, wound) {
    const m = mechanisms || {};
    const spinner = m.spinner || { way: 'still', speed: 0 };
    const ramp = m.ramp || { degrees: 0, up: false };
    const flywheels = m.flywheels || {};
    const spinning = spinner.way !== 'still';

    this.#paint('intake', this.roller.parts,
                m.intake === 'in' ? 'working' : m.intake === 'out' ? 'wrong' : 'idle');
    this.roller.turning.rotation.y = wound.intake * 2 * Math.PI;

    this.#paint('spinner', this.spindexer.parts,
                !spinning ? 'idle' : spinner.way === 'clockwise' ? 'working' : 'wrong');
    this.spindexer.turning.rotation.z = -(spinner.turns || 0) * 2 * Math.PI;
    this.spindexer.pollen.forEach((one, i) => { one.visible = i < (m.held || 0); });

    this.#paint('ramp', [this.ramp.arm], ramp.up ? 'working' : spinning ? 'wrong' : 'idle');
    this.ramp.pivot.rotation.y = THREE.MathUtils.degToRad(ramp.degrees);

    for (const side of ['front', 'back']) {
      const flywheel = flywheels[side];
      const wheel = this.launcher[side];
      this.#paint(side, wheel.parts, !flywheel || flywheel.way === 'still' ? 'idle'
                  : flywheel.way === 'wrong_way' ? 'wrong' : 'working');
      wheel.turning.rotation.y = wound[side] * 2 * Math.PI;
      const speed = flywheel ? Math.min(1, Math.abs(flywheel.rpm) / HD_HEX_FREE_RPM) : 0;
      wheel.ring.geometry.setDrawRange(0, 6 * Math.round(speed * RING_SEGMENTS));
      this.state[side].speed = speed;
    }
    this.launcher.pollen.visible = !!(m.launcher && m.launcher.stays);

    this.state.intake.turns = wound.intake;
    this.state.spinner.turns = spinner.turns || 0;
    this.state.ramp.degrees = ramp.degrees;
    this.state.front.turns = wound.front;
    this.state.back.turns = wound.back;
  }

  get shown() {
    return {
      intake: Object.assign({}, this.state.intake),
      spinner: Object.assign({}, this.state.spinner),
      ramp: Object.assign({}, this.state.ramp),
      front: Object.assign({}, this.state.front),
      back: Object.assign({}, this.state.back),
      held: this.spindexer.pollen.filter((one) => one.visible).length,
      inLauncher: this.launcher.pollen.visible,
      colours: Object.fromEntries(Object.entries(this.paints).map(([state, paint]) =>
          [state, '#' + paint.color.getHexString()]))
    };
  }

  #paint(name, parts, showing) {
    this.state[name] = Object.assign(this.state[name] || {}, { showing: showing });
    for (const part of parts) {
      part.material = this.paints[showing];
    }
  }

  #roller() {
    const turning = new THREE.Group();
    turning.position.set(ROLLER.x, 0, ROLLER.z);
    const pieces = [new THREE.CylinderGeometry(ROLLER.radius * 0.55, ROLLER.radius * 0.55, ROLLER.width, 16)];
    for (let i = 0; i < 4; i++) {
      pieces.push(new THREE.BoxGeometry(ROLLER.radius * 2, ROLLER.width * 0.96, 0.18).rotateY(i * Math.PI / 4));
    }
    const roller = new THREE.Mesh(mergeGeometries(pieces, false));
    pieces.forEach((piece) => piece.dispose());
    turning.add(roller);
    this.#shadowed([roller]);
    this.group.add(turning);
    return { turning, parts: [roller] };
  }

  #spindexer() {
    const tilted = new THREE.Group();
    tilted.position.set(SPINDEXER.x, 0, SPINDEXER.z);
    tilted.rotation.y = THREE.MathUtils.degToRad(SPINDEXER.tilt);
    const turning = new THREE.Group();
    tilted.add(turning);

    const disc = new THREE.Mesh(new THREE.CylinderGeometry(SPINDEXER.radius, SPINDEXER.radius, 0.25, 32));
    disc.rotation.x = Math.PI / 2;
    disc.position.z = -1.5;
    const arms = new THREE.Mesh(new THREE.BoxGeometry(SPINDEXER.radius * 2, 0.35, 2.8));
    turning.add(disc);
    turning.add(arms);

    const pollen = [Math.PI / 2, -Math.PI / 2].map((at) => {
      const one = new THREE.Mesh(this.pollenShape, this.pollenPaint);
      one.position.set(SPINDEXER.pocket * Math.cos(at), SPINDEXER.pocket * Math.sin(at), 0);
      one.castShadow = true;
      turning.add(one);
      return one;
    });

    const parts = [disc, arms];
    this.#shadowed(parts);
    this.group.add(tilted);
    return { turning, parts, pollen };
  }

  #ramp() {
    const pivot = new THREE.Group();
    pivot.position.set(RAMP.x, 0, RAMP.z);
    const arm = new THREE.Mesh(new THREE.BoxGeometry(RAMP.length, RAMP.width, 0.2));
    arm.position.x = -RAMP.length / 2;
    pivot.add(arm);
    this.#shadowed([arm]);
    this.group.add(pivot);
    return { pivot, arm };
  }

  #launcher(pollenRadius) {
    const pitch = THREE.MathUtils.degToRad(EXIT.pitch);
    const along = new THREE.Vector3(Math.cos(pitch), 0, Math.sin(pitch));
    const above = new THREE.Vector3(-Math.sin(pitch), 0, Math.cos(pitch));
    const exit = new THREE.Vector3(EXIT.x, 0, EXIT.z);
    const apart = WHEEL.radius + pollenRadius * 0.85;
    const centre = exit.clone().addScaledVector(along, -WHEEL.radius);

    const pollen = new THREE.Mesh(this.pollenShape, this.pollenPaint);
    pollen.position.copy(centre);
    pollen.castShadow = true;
    this.group.add(pollen);

    return {
      back: this.#wheel(centre.clone().addScaledVector(above, apart)),
      front: this.#wheel(centre.clone().addScaledVector(above, -apart)),
      pollen
    };
  }

  #wheel(at) {
    const turning = new THREE.Group();
    turning.position.copy(at);
    const pieces = [new THREE.CylinderGeometry(WHEEL.radius, WHEEL.radius, WHEEL.width, 24),
                    new THREE.BoxGeometry(WHEEL.radius * 2.04, WHEEL.width * 1.04, 0.4)];
    const rim = new THREE.Mesh(mergeGeometries(pieces, false));
    pieces.forEach((piece) => piece.dispose());
    turning.add(rim);
    this.#shadowed([rim]);
    this.group.add(turning);

    const ring = new THREE.Mesh(new THREE.RingGeometry(WHEEL.radius * 1.12, WHEEL.radius * 1.32, RING_SEGMENTS, 1));
    ring.rotation.x = Math.PI / 2;
    ring.position.copy(at);
    ring.position.y = -(WHEEL.width / 2 + 0.05);
    this.group.add(ring);
    return { turning, parts: [rim, ring], ring };
  }

  #shadowed(parts) {
    for (const part of parts) {
      part.castShadow = true;
    }
  }
}
