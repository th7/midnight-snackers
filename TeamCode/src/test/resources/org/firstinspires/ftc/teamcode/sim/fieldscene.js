import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { DEFAULT_RESOLUTION, FIELD_SAID } from './field-default.js';
import { Reginald } from './reginald.js';

export const FIELD_IN = 141.17;
export const FLOOR_Z = 0;

// The drawn floor is scenery, and it sits this far below the field's own plane. Full detail brings
// the CAD's soft tiles, whose top surface *is* z = 0, and two opaque surfaces in one plane fight for
// the same pixels: the floor came out in radial slivers, worse the further out the camera. How far
// down is not taste. A 24-bit depth buffer resolves about z^2 / (near * 2^24) at distance z, which
// at the far end of the orbit -- 900 in out plus half a field, near = 1 -- is about 0.06 in; this is
// three times that, and 0.14% of the field, which no eye reads as a gap. Rendering the full model at
// 110, 620 and 900 in agrees: 0.01 in still speckled at 620.
export const FLOOR_DROP_IN = 0.2;

export const TAPE_Z = 0.01;
export const OVERLAY_Z = 0.05;
// The three the pipeline builds. Each is one step more of the CAD than the one before: low snaps
// and drops the hardware and paints a colour a part, medium is those parts as the CAD drew them,
// high is every part as the CAD drew it.
export const MODELS = { low: 'field.glb', medium: 'field-medium.glb', high: 'field-high.glb' };
// Which of them a page draws when it asks for none of them by name is the server's to say -- an
// admin sets it on the admin page -- so it is fetched with everything else rather than written here.
export { DEFAULT_RESOLUTION, FIELD_SAID };
export const LOWEST_RESOLUTION = 'low';
const SAME_PLACE_IN = 0.01;

const SEE_THROUGH = /skin|side[\s_]glass/i;
const GAME_PIECE = /pollen|nectar/i;
const TAPE = /tape/i;
const GOAL_TAG = /april[\s_-]*tag/i;
const HIVE = /(blue|red)[\s_-]*hive/i;

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

export class FieldScene {
  constructor({ canvas, assets, background }) {
    this.assets = assets;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, canvas: canvas });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(background);

    this.camera = new THREE.PerspectiveCamera(38, 1, 1, 4000);
    this.camera.position.set(-170, -190, 130);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0, 0, 18);
    this.controls.enableDamping = true;
    this.controls.maxPolarAngle = Math.PI / 2 - 0.02;
    this.controls.minDistance = 30;
    this.controls.maxDistance = 900;

    const key = new THREE.DirectionalLight(0xffffff, 2.1);
    key.position.set(-120, -160, 260);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.camera.near = 40;
    key.shadow.camera.far = 700;
    const reach = FIELD_IN * 1.1;
    Object.assign(key.shadow.camera, { left: -reach, right: reach, top: reach, bottom: -reach });
    key.shadow.bias = -0.0015;
    this.scene.add(key);
    this.scene.add(new THREE.HemisphereLight(0xbfd4e8, 0x2a2f36, 1.0));

    this.floor = new THREE.Mesh(
        new THREE.PlaneGeometry(FIELD_IN, FIELD_IN),
        new THREE.MeshStandardMaterial({ color: 0x20262e, roughness: 0.95, metalness: 0 }));
    this.floor.position.z = FLOOR_Z - FLOOR_DROP_IN;
    this.fieldPlaneZ = FLOOR_Z;
    this.floor.receiveShadow = true;
    this.scene.add(this.floor);

    this.tiles = new THREE.GridHelper(FIELD_IN, 6, 0x4a5a68, 0x33414d);
    this.tiles.rotation.x = Math.PI / 2;
    this.tiles.position.z = FLOOR_Z + 0.02;
    this.scene.add(this.tiles);

    this.field = null;
    this.pieceModels = null;
    this.guessedNormals = false;
    this.loaded = null;
    this.model = null;
    this.movingBalls = [];
    this.staticBalls = [];
    this.hives = [];
    this.robot = null;
    this.reginald = null;
    this.trail = null;
    this.trailPaint = new THREE.LineBasicMaterial({ color: 0xd84a05, transparent: true, opacity: 0.7 });
    this.overlay = new THREE.Group();
    this.overlayPaints = new Map();
    this.scene.add(this.overlay);
    this.unchanged = false;
  }

  changed() {
    this.unchanged = false;
  }

  drawIfChanged(camera) {
    const turned = this.controls.enabled && this.controls.update();
    if (this.unchanged && !turned) {
      return;
    }
    this.unchanged = true;
    this.drawnFrom(camera);
  }

  load(model) {
    const file = model || MODELS[DEFAULT_RESOLUTION];
    this.guessedNormals = false;
    return new Promise((resolve, reject) => {
      new GLTFLoader().load(this.assets + file, (gltf) => {
        let meshes = 0;
        let triangles = 0;
        const seeThroughTwins = new Map();
        gltf.scene.traverse((object) => {
          if (!object.isMesh) {
            return;
          }
          meshes++;
          triangles += trianglesIn(object.geometry);
          object.castShadow = true;
          object.receiveShadow = true;

          // The cheap model carries neither normals nor the CAD's materials, so the page supplies
          // both -- a computed normal averages across every face a vertex touches, which rounds off
          // the sharp edges, and these two numbers are what it has always painted the field with.
          // The full one carries what the CAD drew, and nothing here paints over it.
          if (!object.geometry.attributes.normal) {
            object.geometry.computeVertexNormals();
            object.material.roughness = 0.62;
            object.material.metalness = 0.05;
            this.guessedNormals = true;
          }

          if (TAPE.test(object.name)) {
            object.position.z += TAPE_Z;
          }

          if (SEE_THROUGH.test(object.name)) {
            object.material = seeThrough(object.material, seeThroughTwins);
            object.castShadow = false;
          }
        });

        gltf.scene.updateMatrixWorld(true);
        // The simulator says where every piece is each tick, so pieces have to be objects the page
        // can move -- which the batched field is not. Out of the full model, keep one of each kind
        // as it came from the CAD and clone that rather than drawing a sphere where a pollen ball
        // should be; out of the cheap one, whose pollen is snapped and flat-shaded, a sphere draws
        // it better and cheaper.
        this.pieceModels = this.guessedNormals ? new Map() : pieceModelsIn(gltf.scene);
        const reached = new THREE.Box3().setFromObject(gltf.scene);

        const batched = this.#batchByMaterial(gltf.scene);
        if (batched.triangles !== triangles) {
          reject(new Error('batching the field by material left ' + batched.triangles
              + ' triangles of ' + triangles + '; it may only draw them in fewer meshes, never lose any'));
          return;
        }
        const moved = movedBy(reached, new THREE.Box3().setFromObject(gltf.scene));
        if (moved > SAME_PLACE_IN) {
          reject(new Error('batching the field by material moved it: the model reached '
              + said(reached) + ' and now reaches ' + said(new THREE.Box3().setFromObject(gltf.scene))
              + ', ' + moved.toFixed(3) + ' in out. Every part is merged in the frame of whatever it '
              + 'is merged under, so a part put in the wrong one lands somewhere else on the field '
              + 'while the triangles still add up'));
          return;
        }

        this.scene.add(gltf.scene);
        this.field = gltf.scene;
        this.changed();
        this.loaded = {
          model: file,
          parts: meshes,
          triangles: triangles,
          meshes: batched.meshes,
          batchedTriangles: batched.triangles
        };
        resolve(this.loaded);
      }, undefined, (wrong) => reject(
          wrong instanceof Error ? wrong : new Error(String(wrong && wrong.message ? wrong.message : wrong))));
    });
  }

  place(model) {
    this.model = model;
    const moved = model.moved;

    this.field.traverse((o) => {
      if (o.isMesh && GAME_PIECE.test(o.name)) {
        o.visible = false;
      }
    });

    this.movingBalls = moved.map((piece) => {
      const ball = this.#ball(piece);
      ball.position.set(piece.centre[0], piece.centre[1], piece.centre[2]);
      return ball;
    });

    this.staticBalls = model.pieces
        .filter((piece) => !piece.loose && piece.cell === undefined && piece.flower === undefined)
        .map((piece) => {
          const ball = this.#ball(piece);
          ball.position.set(piece.centre[0], piece.centre[1], piece.centre[2]);
          return ball;
        });

    this.hives = model.hives.map((hive) => ({
      group: this.#groupNamedFor(hive.alliance),
      pivot: hive.pivot,
      rest: hive.tilt,
      alliance: hive.alliance
    })).filter((h) => h.group);

    this.robot = this.#robotOf(model.robotIn || 18, model.moved[0] || { colour: '#ffef3f', radius: 1.4 });
    this.scene.add(this.robot);
    this.changed();
  }

  showRobot(pose) {
    if (!this.robot) {
      return;
    }
    this.robot.visible = true;
    this.robot.position.set(pose.x, pose.y, 0);
    this.robot.rotation.z = pose.heading;
    this.changed();
  }

  showMechanisms(mechanisms, wound) {
    if (!this.reginald) {
      return;
    }
    this.reginald.show(mechanisms, wound);
    this.changed();
  }

  showPieces(where) {
    if (!where) {
      return;
    }
    this.changed();
    const spare = this.model.moved[0] || { colour: '#ffef3f', radius: 1.4 };
    while (this.movingBalls.length < where.length) {
      const ball = this.#ball(spare);
      ball.visible = false;
      this.movingBalls.push(ball);
    }
    for (let i = 0; i < this.movingBalls.length; i++) {
      const ball = this.movingBalls[i];
      const to = where[i];
      if (to) {
        ball.visible = true;
        ball.position.set(to[0], to[1], to.length > 2 ? to[2] : ball.userData.radius);
      } else {
        ball.visible = false;
      }
    }
  }

  showTilts(leaning) {
    this.changed();
    for (const hive of this.hives) {
      const said = leaning && leaning[hive.alliance];
      this.#lean(hive, said === undefined || said === null ? hive.rest : said);
    }
  }

  showTrail(points) {
    this.changed();
    if (this.trail) {
      this.scene.remove(this.trail);
      this.trail.geometry.dispose();
      this.trail = null;
    }
    if (points.length < 2) {
      return;
    }
    const line = new Float32Array(points.length * 3);
    points.forEach((p, i) => {
      line[i * 3] = p[0];
      line[i * 3 + 1] = p[1];
      line[i * 3 + 2] = OVERLAY_Z;
    });
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(line, 3));
    this.trail = new THREE.Line(geometry, this.trailPaint);
    this.scene.add(this.trail);
  }

  showOverlay(ops) {
    this.changed();
    for (const drawn of this.overlay.children.slice()) {
      this.overlay.remove(drawn);
      drawn.geometry.dispose();
    }
    let colour = 0x4caf50;
    for (const op of ops) {
      if (op.type === 'STROKE' || op.type === 'FILL') {
        colour = new THREE.Color(op.color).getHex();
      } else {
        for (const ring of ringsOf(op)) {
          this.overlay.add(this.#floorLine(ring, colour, op.type === 'POLYGON' || op.type === 'CIRCLE'));
        }
      }
    }
  }

  drawnFrom(camera) {
    this.renderer.render(this.scene, camera || this.camera);
  }

  // Stands the camera in one place looking one way, and takes the orbit away: no turning round the
  // field, no zooming, no panning. Whoever stood it there turns it by standing it again.
  standAt(eye, facing, fov) {
    this.controls.enabled = false;
    this.camera.fov = fov;
    this.camera.updateProjectionMatrix();
    this.camera.position.set(eye[0], eye[1], eye[2]);
    this.camera.lookAt(eye[0] + facing[0], eye[1] + facing[1], eye[2] + facing[2]);
    this.changed();
  }

  get viewpoint() {
    return {
      eye: this.camera.position.toArray(),
      facing: this.camera.getWorldDirection(new THREE.Vector3()).toArray(),
      orbiting: this.controls.enabled
    };
  }

  fit(width, height) {
    this.renderer.setSize(width, height, false);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.changed();
  }

  background(colour) {
    this.scene.background = new THREE.Color(colour);
    this.changed();
  }

  // The CAD's own piece where there is one, and a sphere only where there is not -- a model with no
  // pieces in it still has to draw them. The shape is the CAD's; the colour is the simulator's,
  // because which alliance a nectar belongs to is not something the one CAD nectar can say.
  #ball(piece) {
    const model = this.pieceModels && this.pieceModels.get(kindOfPiece(piece));
    const ball = model
        ? new THREE.Mesh(model.geometry, new THREE.MeshStandardMaterial({
          color: new THREE.Color(piece.colour), roughness: model.roughness, metalness: model.metalness }))
        : new THREE.Mesh(
            new THREE.SphereGeometry(piece.radius, 20, 14),
            new THREE.MeshStandardMaterial({ color: new THREE.Color(piece.colour), roughness: 0.55 }));
    if (model) {
      ball.scale.setScalar(piece.radius / model.radius);
    }
    ball.userData.fromTheModel = !!model;
    ball.castShadow = true;
    ball.userData.radius = piece.radius;
    this.scene.add(ball);
    return ball;
  }

  // The cube the simulator collides, drawn see-through so the mechanisms inside it can be watched.
  #robotOf(size, pollen) {
    const group = new THREE.Group();
    const shape = new THREE.BoxGeometry(size, size, size);
    const body = new THREE.Mesh(shape, new THREE.MeshStandardMaterial({
      color: 0x2f6fb5, roughness: 0.45, metalness: 0.1, transparent: true, opacity: 0.16, depthWrite: false }));
    body.position.z = size / 2;
    group.add(body);
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(shape), new THREE.LineBasicMaterial({ color: 0x2f6fb5 }));
    edges.position.z = size / 2;
    group.add(edges);

    this.reginald = new Reginald(pollen);
    group.add(this.reginald.group);

    const arrow = new THREE.Group();
    const paint = new THREE.MeshStandardMaterial({ color: 0xffc24a, roughness: 0.5 });
    const shaft = new THREE.Mesh(new THREE.BoxGeometry(size * 0.42, size * 0.12, 0.2), paint);
    shaft.position.set(-size * 0.08, 0, 0);
    const head = new THREE.Mesh(new THREE.ConeGeometry(size * 0.16, size * 0.26, 3), paint);
    head.rotation.z = -Math.PI / 2;
    head.position.set(size * 0.26, 0, 0);
    arrow.add(shaft);
    arrow.add(head);
    arrow.position.z = size + 0.1;
    group.add(arrow);
    return group;
  }

  #batchByMaterial(root) {
    root.updateMatrixWorld(true);

    const buckets = new Map();
    const all = [];
    root.traverse((o) => {
      if (o.isMesh) {
        all.push(o);
      }
    });

    for (const mesh of all) {
      if (GOAL_TAG.test(mesh.name)) {
        continue;
      }
      const under = hiveAbove(mesh) || root;
      const kind = kindOf(mesh.name);
      const key = under.uuid + ' ' + kind + ' ' + mesh.material.uuid;
      const bucket = buckets.get(key) || { under: under, kind: kind, material: mesh.material, meshes: [] };
      bucket.meshes.push(mesh);
      buckets.set(key, bucket);
    }

    for (const bucket of buckets.values()) {
      if (bucket.meshes.length < 2) {
        continue;
      }
      const into = new THREE.Matrix4();
      const parts = bucket.meshes.map((mesh) => {
        const geometry = mesh.geometry.clone();
        for (const name of Object.keys(geometry.attributes)) {
          if (name !== 'position' && name !== 'normal') {
            geometry.deleteAttribute(name);
          }
        }
        into.copy(bucket.under.matrixWorld).invert().multiply(mesh.matrixWorld);
        geometry.applyMatrix4(into);
        return geometry;
      });

      const one = new THREE.Mesh(mergeGeometries(parts, false), bucket.material);
      one.name = bucket.kind + ' ' + colourOf(bucket.material) + ' (' + bucket.meshes.length + ' parts)';
      one.userData.from = bucket.meshes.map((mesh) => mesh.name);
      one.castShadow = bucket.meshes[0].castShadow;
      one.receiveShadow = true;
      bucket.under.add(one);

      for (const geometry of parts) {
        geometry.dispose();
      }
      for (const mesh of bucket.meshes) {
        mesh.removeFromParent();
        mesh.geometry.dispose();
      }
    }

    let meshes = 0;
    let triangles = 0;
    root.traverse((o) => {
      if (o.isMesh) {
        meshes++;
        triangles += trianglesIn(o.geometry);
      }
    });
    return { meshes: meshes, triangles: triangles };
  }

  #groupNamedFor(alliance) {
    let found = null;
    this.field.traverse((o) => {
      if (!found && !o.isMesh && o.name && new RegExp(alliance + '[\\s_-]*Hive', 'i').test(o.name)) {
        found = o;
      }
    });
    return found;
  }

  #lean(hive, degrees) {
    const turn = THREE.MathUtils.degToRad(hive.rest - degrees);
    const [px, py, pz] = hive.pivot;
    hive.group.matrixAutoUpdate = false;
    hive.group.matrix
        .makeTranslation(px, py, pz)
        .multiply(new THREE.Matrix4().makeRotationY(turn))
        .multiply(new THREE.Matrix4().makeTranslation(-px, -py, -pz));
    hive.group.updateMatrixWorld(true);
  }

  #floorLine(ring, colour, close) {
    const points = close ? ring.concat([ring[0]]) : ring;
    const line = new Float32Array(points.length * 3);
    points.forEach((p, i) => {
      line[i * 3] = p[0];
      line[i * 3 + 1] = p[1];
      line[i * 3 + 2] = OVERLAY_Z;
    });
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(line, 3));
    if (!this.overlayPaints.has(colour)) {
      this.overlayPaints.set(colour, new THREE.LineBasicMaterial({ color: colour }));
    }
    return new THREE.Line(geometry, this.overlayPaints.get(colour));
  }
}

function movedBy(was, now) {
  return Math.max(
      was.min.distanceTo(now.min),
      was.max.distanceTo(now.max));
}

function said(box) {
  const round = (v) => v.toFixed(1);
  return round(box.min.x) + '..' + round(box.max.x) + ', ' + round(box.min.y) + '..' + round(box.max.y)
      + ', ' + round(box.min.z) + '..' + round(box.max.z) + ' in';
}

function trianglesIn(geometry) {
  return geometry.index ? geometry.index.count / 3 : geometry.attributes.position.count / 3;
}

function colourOf(material) {
  return material.name || '#' + material.color.getHexString();
}

// A piece of the model, centred on itself so the page can put it where the simulator says.
function pieceModelsIn(root) {
  const models = new Map();
  root.traverse((o) => {
    if (!o.isMesh || !GAME_PIECE.test(o.name)) {
      return;
    }
    const kind = kindOf(o.name);
    if (models.has(kind)) {
      return;
    }
    const geometry = o.geometry.clone();
    geometry.computeBoundingSphere();
    const middle = geometry.boundingSphere.center.clone();
    geometry.translate(-middle.x, -middle.y, -middle.z);
    geometry.computeBoundingSphere();
    models.set(kind, {
      geometry: geometry,
      radius: geometry.boundingSphere.radius,
      roughness: o.material.roughness,
      metalness: o.material.metalness
    });
  });
  return models;
}

function kindOfPiece(piece) {
  const seen = GAME_PIECE.exec(piece.kind || '');
  return seen ? seen[0].toLowerCase() : '';
}

function kindOf(name) {
  const seen = SEE_THROUGH.exec(name) || GAME_PIECE.exec(name) || TAPE.exec(name);
  return seen ? seen[0].toLowerCase().replace(/[\s_]+/g, ' ') : 'part';
}

function hiveAbove(mesh) {
  let above = mesh.parent;
  while (above) {
    if (!above.isMesh && above.name && HIVE.test(above.name)) {
      return above;
    }
    above = above.parent;
  }
  return null;
}

function seeThrough(material, twins) {
  const had = twins.get(material.uuid);
  if (had) {
    return had;
  }
  const twin = material.clone();
  twin.transparent = true;
  twin.opacity = 0.22;
  twin.side = THREE.DoubleSide;
  twin.depthWrite = false;
  twins.set(material.uuid, twin);
  return twin;
}

export function ringsOf(op) {
  switch (op.type) {
    case 'POLYLINE':
    case 'POLYGON':
      return op.xPoints.length ? [op.xPoints.map((x, i) => [x, op.yPoints[i]])] : [];
    case 'CIRCLE': {
      const rim = [];
      for (let i = 0; i < 36; i++) {
        const a = i / 36 * 2 * Math.PI;
        rim.push([op.x + op.radius * Math.cos(a), op.y + op.radius * Math.sin(a)]);
      }
      return [rim];
    }
    case 'SPLINE': {
      const curve = [];
      for (let i = 0; i <= 24; i++) {
        const t = i / 24;
        curve.push([((((op.ax * t + op.bx) * t + op.cx) * t + op.dx) * t + op.ex) * t + op.fx,
                    ((((op.ay * t + op.by) * t + op.cy) * t + op.dy) * t + op.ey) * t + op.fy]);
      }
      return [curve];
    }
    default:
      return [];
  }
}
