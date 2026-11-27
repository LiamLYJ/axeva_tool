'use strict';
const $ = id => document.getElementById(id);
const faces = ['x+', 'x-', 'y+', 'y-', 'z+', 'z-'];
const colors = ['#ff998e', '#7cdaa4', '#78baff'];
let state = null, samples = [], since = 0, polling = false, pending = false, lastJob = '', profileKey = '', sourceInitialized = false;
let demoFace = 'z+', activeStep = 'connect';
const robotView = new RobotView($('modelView'));
const steps = ['connect', 'gyro', 'accel', 'mount', 'verify', 'servo', 'records'];
const titles = {connect: '连接设备', gyro: '陀螺仪零偏', accel: '加速度计六面', mount: '安装方向', verify: '独立验证', servo: '舵机标定', records: '记录与参数'};
const subtitles = {connect: '选择数据来源，开始采样。', gyro: '静止采样，消除三轴角速度零偏。', accel: '依次放置六面，校正比例与偏移。', mount: '用独立姿态参考求解安装旋转。', verify: '换一个姿态，复核校正效果。', servo: '按模型关节顺序读取三组姿态。', records: '保存这台机器人的标定参数。'};
function selectStep(step) {
  activeStep = step;
  document.querySelectorAll('[data-panel]').forEach(panel => { panel.hidden = panel.dataset.panel !== step; });
  document.querySelectorAll('[data-step]').forEach(button => { button.classList.toggle('active', button.dataset.step === step); if (button.dataset.step === step) button.setAttribute('aria-current', 'step'); else button.removeAttribute('aria-current'); });
  $('stepTitle').textContent = titles[step]; $('stepSubtitle').textContent = subtitles[step]; $('stepEyebrow').textContent = 'STEP 0' + steps.indexOf(step);
  $('nextStep').hidden = step === 'records'; $('nextStep').textContent = step === 'records' ? '' : '下一步：' + titles[steps[steps.indexOf(step)+1]] + ' →';
  $('poseHint').textContent = {connect: '连接设备后，选择左侧步骤开始标定。', gyro: '将设备放稳，保持静止约 2 秒。', accel: '请以实际传感器的轴标记为准，依次将 X±、Y±、Z± 朝上。', mount: '0°、180° 各采集至少三个不同的俯仰 / 横滚姿态。', verify: '换一个未参与标定的姿态，再保持静止。', servo: '固定机身，用外部量具确定关节参考角。', records: '导出保存后，可将参数应用到后续固件采样路径。'}[step];
  document.querySelector('.editor-content').scrollTop = 0;
}
const number = (x, digits = 4) => Number.isFinite(x) ? x.toFixed(digits) : '—';
const values = v => v.map(x => number(x)).join('   ');

async function api(path, data) {
  const options = data === undefined ? {} : {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(data)};
  const response = await fetch(path, options);
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || `HTTP ${response.status}`);
  return result;
}

function message(text, error = false) {
  $('message').textContent = text;
  $('message').className = error ? 'warning' : '';
}

async function act(path, data = {}) {
  if (pending) return;
  pending = true;
  try {
    const result = await api(path, data);
    if (result && result.profile && result.diagnostics) render(result);
    message('');
    return result;
  } catch (error) { message(error.message, true); }
  finally { pending = false; }
}

function result(id, text, good = false, bad = false) {
  $(id).textContent = text;
  $(id).className = 'result' + (good ? ' good' : bad ? ' bad' : '');
}

function render(next) {
  state = next;
  referenceFields();
  const p = state.profile, d = state.diagnostics, s = state.latest, busy = state.job?.state === 'running';
  const key = JSON.stringify(p);
  if (key !== profileKey) { samples = []; since = 0; profileKey = key; }
  const demo = state.config?.mode === 'demo';
  const simulation = state.config?.mode === 'mujoco';
  const mujocoOption = $('mode').querySelector('option[value="mujoco"]');
  mujocoOption.hidden = mujocoOption.disabled = !state.mujoco_enabled;
  const localOption = $('mode').querySelector('option[value="local"]');
  localOption.hidden = localOption.disabled = !state.local_enabled;
  const demoOption = $('mode').querySelector('option[value="demo"]');
  demoOption.hidden = demoOption.disabled = !state.demo_enabled;
  if (!sourceInitialized) {
    $('mode').value = state.config?.mode ??
      (state.mujoco_enabled ? 'mujoco' : state.local_enabled ? 'local' : 'ssh');
    connectionFields();
    if (state.config) {
      $('host').value = state.config.host;
      $('label').value = state.config.device_label;
      $('bus').value = state.config.bus;
      $('address').value = state.config.address;
      $('probeDir').value = state.config.probe_dir;
    }
    sourceInitialized = true;
  }
  $('dot').className = state.connected ? 'good' : state.error ? 'bad' : '';
  const sourceName = simulation ? 'MuJoCo 仿真' : demo ? '演示数据' :
    state.config?.mode === 'ssh' ? 'SSH 实机 IMU' : '本机实机 IMU';
  $('connection').textContent = state.connected ? sourceName + ' · 已连接' : '未连接';
  $('identity').textContent = state.identity ? `WHO_AM_I 0x${state.identity.who_am_i.toString(16)} · rev 0x${state.identity.revision.toString(16)}` : '';
  $('connect').disabled = state.connected || busy;
  $('new').disabled = state.connected || busy;
  $('disconnect').disabled = !state.connected;
  $('demoControls').hidden = !demo;
  $('demoMountControl').hidden = !demo;
  $('demoUpdate').hidden = simulation;
  const servoPassed = p.quality?.servo_calibration?.holdout?.passed === true;
  const flags = {connect: state.connected, gyro: p.calibrated.gyro, accel: p.calibrated.accel,
    mount: p.calibrated.mount, verify: state.verification.at(-1)?.passed, servo: servoPassed};
  for (const [step, complete] of Object.entries(flags)) { $('step-'+step).textContent = complete ? '✓' : '○'; document.querySelector(`[data-step="${step}"]`).classList.toggle('complete', !!complete); }
  const imuComplete = Object.values(p.calibrated).filter(Boolean).length;
  $('stepProgress').textContent = `IMU ${imuComplete}/3 · 舵机 ${servoPassed ? '已验证' : '未验证'} · ${state.recorded_samples} 个样本`;
  $('frameLabel').textContent = p.calibrated.mount ? '机体坐标 · 已校正' : '传感器坐标';
  document.querySelectorAll('[data-capture], .face, #captureMount, #captureVerify').forEach(b => { b.disabled = !state.connected || busy; });
  $('solveMount').disabled = busy || state.mount.length < 6;
  $('undoMount').disabled = busy || !state.mount.length;
  $('freshness').textContent = s ? `计数 ${s.timestamp_count} · ${number(d.age_s, 2)} s 前` : '等待样本';
  if (s) {
    const c = state.corrected;
    $('accel').textContent = values(c.acceleration_m_s2);
    $('gyro').textContent = values(c.angular_velocity_rad_s);
    $('health').textContent = `${number(s.temperature_c, 2)} °C / ${number(d.effective_hz, 1)} Hz`;
  }
  const warnings = [];
  if (state.error) warnings.push(state.error);
  if (demo) warnings.push('离线演示 · 参数不能用于实机');
  if (d.age_s !== null && d.age_s > .5) warnings.push('数据已过期，请检查连接。');
  if (d.constant_raw) warnings.push('六轴原始值完全固定：拒绝标定，请检查采样来源。');
  if (!p.calibrated.mount) warnings.push('当前曲线为传感器坐标，尚未校正到机体坐标。');
  $('warning').textContent = warnings.join(' ');
  if (busy) message(`正在采集 ${state.job.kind}，请保持静止…`);
  const signature = JSON.stringify(state.job);
  if (state.job?.state === 'error' && signature !== lastJob) message(state.job.error, true);
  if (state.job?.state === 'done' && signature !== lastJob) message('采集完成，记录已保存');
  lastJob = signature;
  result('gyroResult', p.calibrated.gyro ? `零偏 rad/s: ${values(p.gyro_bias_rad_s)}\n参考温度: ${number(p.quality.gyro?.temperature_c, 2)} °C` : '尚未标定', p.calibrated.gyro);
  $('faceProgress').textContent = `${Object.keys(state.faces).length} / 6`;
  faces.forEach(face => {
    const b = document.querySelector(`[data-face="${face}"]`);
    b.className = 'face' + (state.faces[face] ? ' done' : '') + (demoFace === face && demo ? ' active' : '');
    b.textContent = face.toUpperCase() + (state.faces[face] ? ' ✓' : '');
  });
  result('accelResult', p.calibrated.accel ? `比例: ${values(p.accel_matrix.map((r, i) => r[i]))}\n偏移 m/s²: ${values(p.accel_offset)}\n最大六面残差: ${number(p.quality.accel?.max_residual_m_s2)} m/s²` : '尚未完成六面标定', p.calibrated.accel);
  const groups = [0, 180].map(h => `${h}°: ${state.mount.filter(c => c.heading === h).length}`);
  $('mountCount').textContent = groups.join(' · ');
  const mountList = state.mount.map((c, i) => `${i + 1}. ${c.heading}° · ${c.reference_kind} · 温度 ${number(c.temperature_c, 1)}°C`).join('\n');
  result('mountResult', (p.calibrated.mount ? `sensor → body (wxyz): ${values(p.sensor_to_body_wxyz)}\n平均残差 ${number(p.quality.mount?.mean_residual_deg, 3)}°\n` : '尚未解算\n') + mountList, p.calibrated.mount);
  const verification = state.verification.at(-1);
  result('verifyResult', verification ? `重力模长误差 ${number(verification.mean_gravity_error_m_s2)} m/s²\n比力方向误差 ${number(verification.gravity_direction_error_deg, 2)}°\n角速度残余 ${number(verification.mean_gyro_norm_rad_s)} rad/s\n${verification.passed ? '独立姿态验证通过（不代表动态精度已验证）' : '验证未通过，请复核姿态参考和静止状态'}` : '尚未验证', verification?.passed, verification && !verification.passed);
  const jointOrder = state.model?.joint_order || [];
  const defaults = state.model?.policy_default_rad || [];
  const jointRows = jointOrder.map((name, index) =>
    `${index + 1}. ${name}  ·  策略默认 ${number(defaults[index], 4)} rad`);
  $('jointNames').textContent = jointRows.join('\n') || '模型未加载';
  $('jointNamesFallback').textContent = jointOrder.join(' → ') || '模型未加载';
  if (state.model && !$('servoIds').value) $('servoIds').value = state.model.suggested_ids.join(', ');
  const servoCalibration = p.quality?.servo_calibration;
  const mapping = servoCalibration?.mapping || [];
  $('mapping').value = mapping.length ? JSON.stringify(mapping, null, 2) : '';
  for (const pose of ['A','B','C']) {
    const saved = state.servo_poses[pose];
    $('servoPositions'+pose).value = saved ? saved.counts.join(', ') : '';
    $('servoSnapshot'+pose).disabled = !state.connected || demo || busy || (pose === 'C' && !mapping.length);
  }
  $('solveServoZero').disabled = !state.connected || busy || !state.servo_poses.A || !state.servo_poses.B;
  const holdout = servoCalibration?.holdout;
  const select = $('rangeJoint');
  if (select.length !== jointOrder.length) {
    select.replaceChildren(...jointOrder.map((name, i) => new Option(name + ' · ID ' + state.model.suggested_ids[i], name)));
  }
  const joint = mapping.find(row => row.joint === select.value);
  const completed = mapping.filter(row => Array.isArray(row.range_rad)).length;
  $('rangeSimField').hidden = !simulation;
  $('rangeMin').disabled = $('rangeMax').disabled = !state.connected || busy || !holdout?.passed;
  $('exportRanges').disabled = completed !== 14 || !holdout?.passed;
  $('exportRobot').disabled = $('exportRanges').disabled || !state.verification.at(-1)?.passed;
  const pointText = side => joint?.endpoints?.[side]?.count ?? '待采集';
  const rangeText = joint?.range_rad ? values(joint.range_rad) + ' rad' : '待采齐';
  result('rangeResult', `下限计数 ${pointText('min')} · 上限计数 ${pointText('max')}\n范围 ${rangeText} · 完成 ${completed}/14`, !!joint?.range_rad);
  $('step-servo').textContent = holdout?.passed ? '✓' : '○';
  result('servoCalibrationResult', mapping.length ?
    [servoCalibration.simulated ? 'MuJoCo 虚拟编码器（仿真结果）' : 'AX Rust probe 实测编码器',
    '关节  ID  A计数  模型零位  默认姿态计数  方向',
    ...mapping.map(j => [j.joint, j.id, j.reference_counts, j.zero, j.default_count_estimate,
      j.sign > 0 ? '+1' : '-1'].join('  '))].join('\n') : '尚未求解');
  result('servoErrors', holdout ?
    `${holdout.passed ? 'C 验证通过' : 'C 验证失败'} · 门限 ±${number(holdout.limit_deg, 0)}°\n` +
    mapping.map((joint, index) => `${joint.joint}: ${number(holdout.errors_deg[index], 2)}°`).join('\n')
    : '等待独立姿态 C', holdout?.passed, holdout && !holdout.passed);
  $('modelSource').textContent = state.model?.cad_source ? '项目 CAD · 机器人本体' : 'MJCF · 14 关节';
  $('modelStatus').textContent = state.model?.cad_source ?
    `Axeva CAD · ${state.model.cad_archive_sha256.slice(0, 12)} · ${state.model.visuals.length} 个装配件` : state.model ? `MODEL ${state.model.sha256.slice(0, 16)} · 拖动旋转，双击复位` : '模型未加载，可继续使用夹具参考标定';
  if (!state.model) $('modelLoading').textContent = '模型未加载；默认模型需先运行 git submodule update --init --recursive';
  $('audit').textContent = JSON.stringify({device: p.device_label, demo: p.demo, metadata: state.metadata, calibrated: p.calibrated, raw_acceleration_counts: s?.raw_acceleration, raw_angular_velocity_counts: s?.raw_angular_velocity, acceleration_m_s2: s?.acceleration_m_s2, angular_velocity_rad_s: s?.angular_velocity_rad_s, sensor_frame: 'sensor', corrected_frame: p.calibrated.mount ? 'body' : 'sensor', recorded: state.recorded_samples, recording_limit: state.recording_limit}, null, 2);
  for (const sample of state.chart) if (sample.seq > since) { samples.push(sample); since = sample.seq; }
  samples = samples.slice(-300);
  drawChart();
  const model = state.model;
  robotView.setModel(model?.visual_sha256 ? {...model, sha256: model.visual_sha256} : model);
}

function drawChart() {
  const canvas = $('chart'), ctx = canvas.getContext('2d'), w = canvas.width, h = canvas.height;
  ctx.clearRect(0, 0, w, h);
  const traces = [{key: 'acceleration_m_s2', top: 15, height: 80, label: 'a (m/s²)', min: 10.}, {key: 'angular_velocity_rad_s', top: 110, height: 60, label: 'ω (rad/s)', min: .03}];
  for (const t of traces) {
    const max = Math.max(t.min, ...samples.flatMap(s => s[t.key].map(Math.abs))) * 1.15;
    const cy = t.top + t.height / 2;
    ctx.strokeStyle = '#dfe8df'; ctx.beginPath(); ctx.moveTo(75, cy); ctx.lineTo(w - 10, cy); ctx.stroke();
    ctx.fillStyle = '#91a192'; ctx.font = '12px monospace'; ctx.fillText(t.label, 8, t.top + 10); ctx.fillText(`±${number(max, 2)}`, 8, cy + 10);
    for (let axis = 0; axis < 3; axis++) {
      ctx.strokeStyle = colors[axis]; ctx.beginPath();
      samples.forEach((s, i) => {
        const x = 75 + i / 299 * (w - 85), y = cy - s[t.key][axis] / max * t.height / 2;
        i ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
      }); ctx.stroke();
    }
  }
  ctx.font = '12px monospace'; colors.forEach((c, i) => { ctx.fillStyle = c; ctx.fillText('XYZ'[i], w - 110 + i * 30, 184); });
}

async function demoPose(face = null) {
  const data = {moving: $('demoMoving').checked, freeze: $('demoFreeze').checked};
  if (face) data.face = face;
  else data.rpy_deg = [Number($('roll').value), Number($('pitch').value)];
  await api('/api/demo-pose', data);
}

faces.forEach(face => {
  const b = document.createElement('button'); b.className = 'face'; b.dataset.face = face; b.textContent = face.toUpperCase(); $('faces').append(b);
  b.addEventListener('click', async () => {
    try { if (state?.config?.mode === 'demo') { demoFace = face; await demoPose(face); } await act('/api/capture', {kind: 'face', face}); }
    catch (error) { message(error.message, true); }
  });
});
$('connect').onclick = () => act('/api/connect', {mode: $('mode').value, device_label: $('label').value, host: $('host').value, bus: $('bus').value, address: Number($('address').value), probe_dir: $('probeDir').value, metadata: {robot_id: $('robotId').value, imu_id: $('imuId').value, mounting_revision: $('mountRevision').value, payload_mass_kg: $('payloadMass').value === '' ? null : Number($('payloadMass').value), condition_label: $('conditionLabel').value}});
$('disconnect').onclick = () => act('/api/disconnect');
$('new').onclick = async () => { const result = await act('/api/new'); if (result) { samples = []; since = 0; } };
document.querySelectorAll('[data-capture]').forEach(b => b.onclick = () => act('/api/capture', {kind: b.dataset.capture}));
$('captureVerify').onclick = async () => {
  if (!$('verifyReferenceConfirmed').checked) { message('请确认输入的是独立量角参考，且姿态未参与拟合', true); return; }
  const rpy_deg = [Number($('verifyRoll').value), Number($('verifyPitch').value)];
  const data = {kind: 'verify', reference: 'manual', heading: 0, rpy_deg, reference_confirmed: true};
  try {
    if (state?.config?.mode === 'demo') await api('/api/demo-pose', {rpy_deg, moving: $('demoMoving').checked, freeze: $('demoFreeze').checked});
    await act('/api/capture', data);
  } catch (error) { message(error.message, true); }
};
$('captureMount').onclick = () => {
  try {
    const reference = $('reference').value;
    const data = {kind: 'mount', reference, heading: Number($('heading').value), rpy_deg: [Number($('roll').value), Number($('pitch').value)], reference_confirmed: $('referenceConfirmed').checked};
    if (reference === 'angles' || (reference === 'servos' && state.config?.mode === 'mujoco')) data.joint_angles_rad = $('angles').value.trim().split(/[\s,]+/).map(Number);
    if (reference === 'servos') { data.mapping = JSON.parse($('mapping').value); data.servo_port = $('servoPort').value; }
    act('/api/capture', data);
  } catch (error) { message(error.message, true); }
};
$('servoSnapshotA').onclick = () => captureServoSnapshot('A');
$('rangeJoint').onchange = () => {
  $('rangeSimAngle').value = '';
  if (state) render(state);
};
for (const [button, endpoint] of [['rangeMin', 'min'], ['rangeMax', 'max']]) {
  $(button).onclick = async () => {
    const data = {joint: $('rangeJoint').value, endpoint, port: $('servoPort').value};
    if (state?.config?.mode === 'mujoco') {
      data.angle_rad = $('rangeSimAngle').valueAsNumber;
      if (!Number.isFinite(data.angle_rad)) return message('请输入 MuJoCo 摆放角度（rad）', true);
    }
    const captured = await act('/api/servo-endpoint', data);
    if (captured) message(`${captured.joint} 已保存${endpoint === 'min' ? '下限' : '上限'}计数 ${captured.count}`);
  };
}
$('exportRanges').onclick = () => { window.location.href = '/api/export/servo-ranges'; };
$('exportRobot').onclick = () => { window.location.href = '/api/export/robot-calibration'; };
$('servoSnapshotC').onclick = () => captureServoSnapshot('C');
$('servoSnapshotB').onclick = () => captureServoSnapshot('B');
$('solveServoZero').onclick = async () => {
  if (!$('servoReferenceConfirmed').checked) {
    message('请确认两组角度来自外部量具/装配基准，且舵机已卸力', true);
    return;
  }
  const ids = parseNumbers($('servoIds').value, true);
  const outcome = await act('/api/servo-zero', {ids, reference_confirmed: true});
  if (outcome) {
    $('mapping').value = JSON.stringify(outcome.mapping, null, 2);
    result('servoCalibrationResult', JSON.stringify(outcome, null, 2), true);
  }
};
$('solveMount').onclick = () => act('/api/solve');
$('undoMount').onclick = () => act('/api/undo');
$('demoReference').onclick = async () => { try { demoFace = null; await demoPose(); message('演示传感器已设为参考姿态'); } catch (error) { message(error.message, true); } };
$('demoUpdate').onclick = async () => { try { await demoPose(demoFace); } catch (error) { message(error.message, true); } };
$('import').onchange = async event => { try { const p = JSON.parse(await event.target.files[0].text()); await act('/api/import', {profile: p}); } catch (error) { message(error.message, true); } finally { event.target.value = ''; } };
document.querySelectorAll('[data-step]').forEach(button => button.onclick = () => selectStep(button.dataset.step));
$('nextStep').onclick = () => selectStep(steps[Math.min(steps.indexOf(activeStep)+1, steps.length-1)]);
$('connectionSettings').onclick = () => selectStep('connect');
function connectionFields() {
  $('hostField').hidden = $('mode').value !== 'ssh';
  $('probeField').hidden = $('mode').value === 'demo';
  const mode = $('mode').value;
  $('connect').innerHTML = mode === 'demo' ? '启动开发演示 <span>→</span>' :
    mode === 'mujoco' ? '连接 MuJoCo 仿真 <span>→</span>' :
    mode === 'local' ? '连接此 AX650N 的 IMU <span>→</span>' : '连接 SSH 目标 IMU <span>→</span>';
  $('connectionHint').textContent = mode === 'local'
    ? '工作台运行在 AX650N 上时选此项。采集调用本机 /root/axeva_fw/bin/imu-probe。'
    : mode === 'ssh'
      ? '只在工作台运行于另一台 Linux 电脑且已配置免密 SSH 时使用。'
      : mode === 'mujoco'
        ? '软件仿真数据，不能用于生成实机标定参数。'
        : '合成数据仅用于演示流程，不能作为实机标定结果。';
  if (mode === 'mujoco' && $('label').value === 'ax650n-qmi8658a') $('label').value = 'axeva-mujoco-imu';
  if (mode !== 'mujoco' && $('label').value === 'axeva-mujoco-imu') $('label').value = 'ax650n-qmi8658a';
}
$('mode').onchange = connectionFields; connectionFields();
$('demoUpdate').hidden = $('mode').value === 'mujoco';
function referenceFields() {
  const kind = $('reference').value;
  $('manualAngles').hidden = kind !== 'manual'; $('jointInputs').hidden = !(kind === 'angles' || (kind === 'servos' && state?.config?.mode === 'mujoco')); $('servoInputs').hidden = kind !== 'servos'; $('jointOrderInfo').hidden = kind === 'manual';
}
$('reference').onchange = referenceFields; referenceFields();
function parseNumbers(text, integers = false) {
  const values = text.trim().split(/[\s,]+/).filter(Boolean).map(Number);
  return values.length && values.every(value => Number.isFinite(value) && (!integers || Number.isInteger(value)))
    ? values : null;
}
async function captureServoSnapshot(pose) {
  const angles = parseNumbers($('servoAngles' + pose).value);
  const ids = parseNumbers($('servoIds').value, true);
  if (!angles || angles.length !== 14 || !ids || ids.length !== 14) {
    message('请先填入按 MJCF 顺序排列的14个角度和舵机ID', true);
    return;
  }
  const snapshot = await act('/api/servo-snapshot', {
    pose, ids, angles_rad: angles, port: $('servoPort').value
  });
  if (snapshot) {
    $('servoPositions' + pose).value = snapshot.snapshot.positions.join(', ');
    message('姿态 ' + pose + ' 已读取14只 HD-1910 和 ID 34 的卸力状态');
  }
}
document.querySelectorAll('[data-view]').forEach(button => button.onclick = () => { robotView.reset(button.dataset.view); document.querySelectorAll('[data-view]').forEach(b => b.classList.toggle('active', b === button)); });
$('resetView').onclick = () => robotView.reset();
selectStep('connect');
async function poll() {
  if (polling) return;
  polling = true;
  try { render(await api(`/api/state?since=${since}`)); }
  catch (error) { message(`工作台连接失败：${error.message}`, true); }
  finally { polling = false; }
}
poll(); setInterval(poll, 250);
