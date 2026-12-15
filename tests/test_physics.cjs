'use strict';
// Independent headless test bench. This file is never loaded by the page.
// All trial commands are fixed in advance. Only the assertions query body poses.
const assert = require('node:assert/strict');
const { pathToFileURL } = require('node:url');
global.window = global;
global.document = { baseURI: pathToFileURL(require.resolve('../web/vendor/mujoco.js')).href };
const T = require('../web/vendor/three.min.js');
const K = require('../web/src/kinematics.js');
require('../web/vendor/mujoco.js');
require('../web/src/robot-shapes.js');
require('../web/src/kitchen.js');
require('../web/src/physics.js');

// Obtain the same hollow ceramic collision meshes as the renderer without GL.
const bowlParts = [];
const group = (parent, ...xyz) => {
  const g = new T.Group();
  if (xyz.length) g.position.set(...xyz);
  parent.add(g);
  return g;
};
const blank = () => new T.Group();
buildKitchen(
  {
    T,
    scene: new T.Scene(),
    group,
    box: blank,
    cylinder: blank,
    ceramic: blank,
    torus: blank,
    surface: blank,
    cookies: group,
    rigid: (node, id, mass, shapes, friction) => {
      if (id === 'bowl' || id === 'spare') bowlParts.push({ node, mass, shapes, friction });
    },
  },
  { id: 'bench', start: [0, 0, 0], goal: [0, 0, 0] },
);
assert.equal(bowlParts.length, 2);
assert.deepEqual(bowlParts[0].shapes, bowlParts[1].shapes);
assert.equal(bowlParts[0].mass, bowlParts[1].mass);
assert.equal(bowlParts[0].friction, bowlParts[1].friction);
// Assign unrelated names and locations, with no task ID in the engine.
const props = bowlParts.map((p, i) => ({
  ...p,
  id: 'vessel_' + i,
  quat: [0, 0, 0, 1],
  pos: [0.44, i ? 0.15 : -0.15, 0],
}));
const pad = robotShapes.finger.find((g) => g.pad);
const rubber = pad.friction;
(async () => {
  const mj = await loadPhysicsEngine();
  console.log('MuJoCo', mj.mj_versionString());
  for (const slick of [false, true]) {
    pad.friction = slick ? [0.0001, 0.00001, 0.00001] : rubber;
    const sim = buildPhysics(mj, props);
    const go = (x, y, z) => {
      const current = sim.read().joints;
      const initial = K.fk(current).tcp.p;
      const delta = [x, y, z].map((v, i) => (v - initial[i]) * 1000);
      sim.drive(K.solveIncrement(current, delta.concat(0, 0, 0)));
    };
    try {
      for (const [i, y] of [
        [0, -0.15],
        [1, 0.15],
      ]) {
        for (const dx of [0, 0.064]) {
          sim.reset();
          go(0.44 + dx, y, 0.19);
          go(0.44 + dx, y, 0.032);
          sim.drive(null, 0);
          go(0.44 + dx, y, 0.15);
          sim.advance(500);
          sim.paint();
          const height = props[i].node.position.z * 1000;
          const width = sim.read().width;
          assert(
            props[1 - i].node.position.distanceTo(new T.Vector3(...props[1 - i].pos)) < 0.0002,
          );
          if (!slick && dx === 0) assert(height > 100 && width > 65);
          else assert(Math.abs(height) < 1 && width < 1);
          sim.drive(null, 80);
          sim.advance(500);
          sim.paint();
          assert(Math.abs(props[i].node.position.z) < 0.001);
          console.log(
            slick ? '低摩擦' : '正常摩擦',
            '编号',
            i,
            dx ? '夹空' : '对中',
            '提起高度',
            height.toFixed(2),
            'mm，释放后落回桌面',
          );
        }
      }
    } finally {
      sim.dispose();
      pad.friction = rubber;
    }
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
