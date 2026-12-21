import loadMujoco from 'mujoco-js';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

// Exact continuous-time LQR gain from simulation/controller.py
const LQR_K = [-1.825742, -2.745034, -10.493204, -1.9312];
const R_WHEEL = 0.0325;
const MAX_TORQUE = 0.60;

const MESH_FILES = [
  'floor_1_motor_drivers.stl',
  'floor_2_controller_imu.stl',
  'floor_3_battery_regulator.stl',
  'bts7960_driver.stl',
  'controller_imu_pcb.stl',
  'lm2596s_regulator.stl',
  'battery_3s_18650_pack.stl',
  'motor_bracket.stl',
  'motor_jgb37_520.stl',
  'hex_coupling_6mm.stl',
  'wheel_65mm.stl',
];

const MATS = {
  pla_grey: new THREE.MeshStandardMaterial({ color: 0xb2b8c0, roughness: 0.55, metalness: 0.05 }),
  pcb_blue: new THREE.MeshStandardMaterial({ color: 0x1a6bc7, roughness: 0.40, metalness: 0.1 }),
  pcb_green: new THREE.MeshStandardMaterial({ color: 0x1f753d, roughness: 0.45, metalness: 0.1 }),
  battery_green: new THREE.MeshStandardMaterial({ color: 0x26a052, roughness: 0.35, metalness: 0.1 }),
  motor_metal: new THREE.MeshStandardMaterial({ color: 0x737880, roughness: 0.35, metalness: 0.7 }),
  bracket_dark: new THREE.MeshStandardMaterial({ color: 0x292b2e, roughness: 0.50, metalness: 0.4 }),
  wheel_tire: new THREE.MeshStandardMaterial({ color: 0x1f2124, roughness: 0.85, metalness: 0.05 }),
  brass_hex: new THREE.MeshStandardMaterial({ color: 0xc79e42, roughness: 0.30, metalness: 0.8 }),
};

const statusEl = document.getElementById('status');
const mPitch = document.getElementById('m-pitch');
const mXpos = document.getElementById('m-xpos');
const mVel = document.getElementById('m-vel');
const mTorque = document.getElementById('m-torque');

function setStatus(text, cls = '') {
  statusEl.textContent = text;
  statusEl.className = `status ${cls}`;
}

function quatToPitch(w, x, y, z) {
  const sinp = Math.max(-1.0, Math.min(1.0, 2.0 * (w * y - z * x)));
  return Math.asin(sinp);
}

function makeVisualMesh(geomsByFile, file, pos, quat, mat) {
  const geom = geomsByFile[file];
  const mesh = new THREE.Mesh(geom, mat);
  mesh.scale.set(0.001, 0.001, 0.001);
  mesh.position.set(pos[0], pos[1], pos[2]);
  if (quat) {
    // MuJoCo quat: [w, x, y, z] -> Three.js: (x, y, z, w)
    mesh.quaternion.set(quat[1], quat[2], quat[3], quat[0]);
  }
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

async function init() {
  try {
    const mujoco = await loadMujoco();
    mujoco.FS.mkdir('/working');
    mujoco.FS.mount(mujoco.MEMFS, { root: '.' }, '/working');
    mujoco.FS.mkdir('/working/meshes');

    // Load XML files into virtual FS
    for (const xmlName of ['robot.xml', 'scene.xml']) {
      const text = await (await fetch(`./${xmlName}`)).text();
      mujoco.FS.writeFile(`/working/${xmlName}`, text);
    }

    // Load STL meshes into both MuJoCo MEMFS and Three.js STLLoader
    const stlLoader = new STLLoader();
    const geomsByFile = {};
    await Promise.all(
      MESH_FILES.map(async (file) => {
        const buf = await (await fetch(`./meshes/${file}`)).arrayBuffer();
        mujoco.FS.writeFile(`/working/meshes/${file}`, new Uint8Array(buf));
        geomsByFile[file] = stlLoader.parse(buf);
      })
    );

    const loadXML = mujoco.MjModel.mj_loadXML || mujoco.MjModel.loadFromXML;
    const model = loadXML('/working/scene.xml');
    if (!model) throw new Error('Failed to load scene.xml into MuJoCo WASM');
    const data = new mujoco.MjData(model);

    // Three.js Z-up scene matching MuJoCo coordinates
    const container = document.getElementById('canvas-container');
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0d1117);
    scene.fog = new THREE.Fog(0x0d1117, 1.5, 5.0);

    const camera = new THREE.PerspectiveCamera(42, window.innerWidth / window.innerHeight, 0.005, 50);
    camera.up.set(0, 0, 1);
    camera.position.set(0.36, -0.34, 0.24);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(window.innerWidth, window.innerHeight);
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.target.set(0, 0, 0.12);
    controls.enableDamping = true;

    // Lights & Floor
    scene.add(new THREE.AmbientLight(0xffffff, 0.55));
    const keyLight = new THREE.DirectionalLight(0xfff8f0, 1.4);
    keyLight.position.set(0.6, -0.8, 1.2);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(1024, 1024);
    keyLight.shadow.camera.near = 0.1;
    keyLight.shadow.camera.far = 4.0;
    const d = 0.6;
    keyLight.shadow.camera.left = -d;
    keyLight.shadow.camera.right = d;
    keyLight.shadow.camera.top = d;
    keyLight.shadow.camera.bottom = -d;
    scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight(0xaaccff, 0.55);
    fillLight.position.set(-0.6, 0.6, 0.8);
    scene.add(fillLight);

    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(8, 8),
      new THREE.MeshStandardMaterial({ color: 0x161b22, roughness: 0.85, metalness: 0.1 })
    );
    ground.receiveShadow = true;
    scene.add(ground);

    const grid = new THREE.GridHelper(8, 40, 0x30363d, 0x21262d);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = 0.0005;
    scene.add(grid);

    // Body groups matching simulation/robot.xml bodies (body 1 = chassis, body 2 = left_wheel, body 3 = right_wheel)
    const chassisGroup = new THREE.Group();
    chassisGroup.add(makeVisualMesh(geomsByFile, 'floor_1_motor_drivers.stl', [0, 0, 0.06593], null, MATS.pla_grey));
    chassisGroup.add(makeVisualMesh(geomsByFile, 'floor_2_controller_imu.stl', [0, 0, 0.12693], null, MATS.pla_grey));
    chassisGroup.add(makeVisualMesh(geomsByFile, 'floor_3_battery_regulator.stl', [0, 0, 0.18293], null, MATS.pla_grey));
    chassisGroup.add(makeVisualMesh(geomsByFile, 'bts7960_driver.stl', [-0.00130, -0.03000, 0.09593], [0.707107, 0, 0, 0.707107], MATS.pcb_blue));
    chassisGroup.add(makeVisualMesh(geomsByFile, 'bts7960_driver.stl', [-0.00130, 0.03000, 0.09593], [0.707107, 0, 0, 0.707107], MATS.pcb_blue));
    chassisGroup.add(makeVisualMesh(geomsByFile, 'controller_imu_pcb.stl', [0, -0.01000, 0.14054], [0.707107, 0, 0, 0.707107], MATS.pcb_green));
    chassisGroup.add(makeVisualMesh(geomsByFile, 'lm2596s_regulator.stl', [0, -0.04863, 0.20241], [0.935420, -0.353537, 0, 0], MATS.pcb_blue));
    chassisGroup.add(makeVisualMesh(geomsByFile, 'battery_3s_18650_pack.stl', [0, 0, 0.18893], null, MATS.battery_green));
    chassisGroup.add(makeVisualMesh(geomsByFile, 'motor_bracket.stl', [0.02696, 0.01000, 0.06593], [0.707107, -0.707107, 0, 0], MATS.bracket_dark));
    chassisGroup.add(makeVisualMesh(geomsByFile, 'motor_bracket.stl', [-0.02696, -0.01000, 0.06593], [0, 0, 0.707107, -0.707107], MATS.bracket_dark));
    chassisGroup.add(makeVisualMesh(geomsByFile, 'motor_jgb37_520.stl', [0.00001, 0.05619, 0.03908], [0, 1, 0, 0], MATS.motor_metal));
    chassisGroup.add(makeVisualMesh(geomsByFile, 'motor_jgb37_520.stl', [-0.00001, -0.05619, 0.03908], [0, 0, 1, 0], MATS.motor_metal));
    scene.add(chassisGroup);

    const leftWheelGroup = new THREE.Group();
    leftWheelGroup.add(makeVisualMesh(geomsByFile, 'wheel_65mm.stl', [-0.02329, -0.03856, 0.05019], [0.706204, -0.706204, -0.035713, -0.035713], MATS.wheel_tire));
    leftWheelGroup.add(makeVisualMesh(geomsByFile, 'hex_coupling_6mm.stl', [0.00001, -0.01526, -0.00042], [0.5, -0.5, -0.5, 0.5], MATS.brass_hex));
    scene.add(leftWheelGroup);

    const rightWheelGroup = new THREE.Group();
    rightWheelGroup.add(makeVisualMesh(geomsByFile, 'wheel_65mm.stl', [0.02329, 0.03856, 0.05019], [-0.035713, -0.035713, 0.706204, -0.706204], MATS.wheel_tire));
    rightWheelGroup.add(makeVisualMesh(geomsByFile, 'hex_coupling_6mm.stl', [-0.00001, 0.01526, -0.00042], [0.5, -0.5, 0.5, -0.5], MATS.brass_hex));
    scene.add(rightWheelGroup);

    const bodyGroups = [null, chassisGroup, leftWheelGroup, rightWheelGroup];

    // Interactive state
    let paused = false;
    let targetPos = 0.0;
    let targetVel = 0.0;
    let targetYawRate = 0.0;
    let pushTimer = 0.0;
    let pushForce = 0.0;
    const keys = new Set();

    function resetRobot(tiltDeg = 0) {
      mujoco.mj_resetData(model, data);
      const rad = (tiltDeg * Math.PI) / 180.0;
      data.qpos[0] = 0; data.qpos[1] = 0; data.qpos[2] = 0;
      data.qpos[3] = Math.cos(rad / 2);
      data.qpos[4] = 0;
      data.qpos[5] = Math.sin(rad / 2);
      data.qpos[6] = 0;
      targetPos = 0.0;
      targetVel = 0.0;
      targetYawRate = 0.0;
      pushTimer = 0.0;
      mujoco.mj_forward(model, data);
    }

    resetRobot(6.0);
    setStatus('Live Physics Running (500 Hz LQR)', 'ready');

    // UI Handlers
    document.getElementById('btn-push-fwd').onclick = () => { pushForce = 1.6; pushTimer = 0.12; };
    document.getElementById('btn-push-bwd').onclick = () => { pushForce = -1.6; pushTimer = 0.12; };
    document.getElementById('btn-tilt').onclick = () => resetRobot(6.0);
    document.getElementById('btn-reset').onclick = () => resetRobot(0.0);
    document.getElementById('btn-drive-fwd').onclick = () => { targetVel = 0.22; };
    document.getElementById('btn-drive-bwd').onclick = () => { targetVel = -0.22; };
    document.getElementById('btn-stop').onclick = () => { targetVel = 0.0; targetPos = data.xpos[3]; };
    document.getElementById('btn-pause').onclick = (e) => {
      paused = !paused;
      e.target.textContent = paused ? 'Resume' : 'Pause';
    };

    window.addEventListener('keydown', (e) => {
      keys.add(e.code);
      if (e.code === 'Space') { e.preventDefault(); pushForce = 1.6; pushTimer = 0.12; }
      if (e.code === 'KeyR') resetRobot(6.0);
    });
    window.addEventListener('keyup', (e) => keys.delete(e.code));

    window.addEventListener('resize', () => {
      camera.aspect = window.innerWidth / window.innerHeight;
      camera.updateProjectionMatrix();
      renderer.setSize(window.innerWidth, window.innerHeight);
    });

    const dt = model.opt.timestep;
    const substeps = Math.round((1.0 / 60.0) / dt);
    let lastTorque = 0.0;

    function animate() {
      requestAnimationFrame(animate);

      if (!paused) {
        let driveCmd = targetVel;
        if (keys.has('KeyW') || keys.has('ArrowUp')) driveCmd = 0.25;
        else if (keys.has('KeyS') || keys.has('ArrowDown')) driveCmd = -0.25;

        let yawCmd = 0.0;
        if (keys.has('KeyA') || keys.has('ArrowLeft')) yawCmd = 1.5;
        else if (keys.has('KeyD') || keys.has('ArrowRight')) yawCmd = -1.5;

        for (let s = 0; s < substeps; s++) {
          targetPos += driveCmd * dt;

          // External push disturbance on chassis (body 1 -> offset 6)
          data.xfrc_applied.fill(0);
          if (pushTimer > 0) {
            data.xfrc_applied[6] = pushForce;
            pushTimer -= dt;
          }

          // Sensor layout in robot.xml:
          // imu_quat [0..3], imu_gyro [4..6], imu_acc [7..9], left_pos [10], right_pos [11], left_vel [12], right_vel [13]
          const sd = data.sensordata;
          const pitch = quatToPitch(sd[0], sd[1], sd[2], sd[3]);
          const pitchRate = sd[5];
          const yawRate = sd[6];
          const wlPos = sd[10], wrPos = sd[11];
          const wlVel = sd[12], wrVel = sd[13];

          const wheelAvg = 0.5 * (wlPos + wrPos);
          const wheelVelAvg = 0.5 * (wlVel + wrVel);
          const xEst = (wheelAvg + pitch) * R_WHEEL;
          const vLin = (wheelVelAvg + pitchRate) * R_WHEEL;

          const uTotal = -(
            LQR_K[0] * (xEst - targetPos) +
            LQR_K[1] * (vLin - driveCmd) +
            LQR_K[2] * pitch +
            LQR_K[3] * pitchRate
          );
          const uYaw = 0.06 * (yawCmd - yawRate);

          const tauL = Math.max(-MAX_TORQUE, Math.min(MAX_TORQUE, 0.5 * uTotal - uYaw));
          const tauR = Math.max(-MAX_TORQUE, Math.min(MAX_TORQUE, 0.5 * uTotal + uYaw));
          data.ctrl[0] = tauL;
          data.ctrl[1] = tauR;
          lastTorque = 0.5 * (tauL + tauR);

          mujoco.mj_step(model, data);
        }
      }

      // Sync body transforms
      for (let b = 1; b <= 3; b++) {
        const g = bodyGroups[b];
        g.position.set(data.xpos[b * 3], data.xpos[b * 3 + 1], data.xpos[b * 3 + 2]);
        g.quaternion.set(data.xquat[b * 4 + 1], data.xquat[b * 4 + 2], data.xquat[b * 4 + 3], data.xquat[b * 4]);
      }

      // Follow robot smoothly on X
      const cx = data.xpos[3];
      controls.target.x += (cx - controls.target.x) * 0.08;
      controls.update();

      // Update HUD telemetry
      const pitchDeg = (quatToPitch(data.sensordata[0], data.sensordata[1], data.sensordata[2], data.sensordata[3]) * 180.0) / Math.PI;
      const vLinNow = (0.5 * (data.sensordata[12] + data.sensordata[13]) + data.sensordata[5]) * R_WHEEL;
      mPitch.textContent = `${pitchDeg.toFixed(2)}°`;
      mXpos.textContent = `${cx.toFixed(3)} m`;
      mVel.textContent = `${vLinNow.toFixed(2)} m/s`;
      mTorque.textContent = `${lastTorque.toFixed(3)} N·m`;

      renderer.render(scene, camera);
    }

    animate();
  } catch (err) {
    console.error(err);
    setStatus(`Error: ${err.message}`, 'error');
  }
}

init();
