'use strict';
const $ = id => document.getElementById(id);
const faces = ['x+', 'x-', 'y+', 'y-', 'z+', 'z-'];
const colors = ['#ff998e', '#7cdaa4', '#78baff'];
let state = null, samples = [], since = 0, polling = false, pending = false, lastJob = '', profileKey = '', sourceInitialized = false;
let demoFace = 'z+', activeStep = 'connect';
const robotView = new RobotView($('modelView'));
const steps = ['connect', 'gyro', 'accel', 'mount', 'verify', 'servo', 'records'];
const titles = {connect: '连接设备', gyro: '陀螺仪零偏', accel: '加速度计六面', mount: '安装方向', verify: '独立验证', servo: '舵机标定', records: '记录与参数'};
const subtitles = {connect: '选择数据来源，开始采样。', gyro: '静止采样，消除三轴角速度零偏。', accel: '依次放置六面，校正比例与偏移。', mount: '用独立姿态参考求解安装旋转。', verify: '换一个姿态，复核校正效果。', servo: '记录零位、方向和实测行程。', records: '查看实机归档或保存当前会话。'};
function selectStep(step) {
  activeStep = step;
  document.querySelectorAll('[data-panel]').forEach(panel => { panel.hidden = panel.dataset.panel !== step; });
  document.querySelectorAll('[data-step]').forEach(button => { button.classList.toggle('active', button.dataset.step === step); if (button.dataset.step === step) button.setAttribute('aria-current', 'step'); else button.removeAttribute('aria-current'); });
  $('stepTitle').textContent = titles[step]; $('stepSubtitle').textContent = subtitles[step]; $('stepEyebrow').textContent = 'STEP 0' + steps.indexOf(step);
  $('nextStep').hidden = step === 'records'; $('nextStep').textContent = step === 'records' ? '' : '下一步：' + titles[steps[steps.indexOf(step)+1]] + ' →';
  $('poseHint').textContent = {connect: '连接设备后，选择左侧步骤开始标定。', gyro: '将设备放稳，保持静止约 2 秒。', accel: '请以实际传感器的轴标记为准，依次将 X±、Y±、Z± 朝上。', mount: '0°、180° 各采集至少三个不同的俯仰 / 横滚姿态。', verify: '换一个未参与标定的姿态，再保持静止。', servo: ['mujoco', 'demo'].includes(state?.config?.mode) ? '模型标定按关节顺序录入参考角。' : '支撑机身并摆稳。采 A 定零，再选 B 相对 A 的转动方向。', records: '归档使用操作者定义的关节零位。固件使用模型坐标和独立验证结果。'}[step];
  if (step === 'records') loadRepoArchive();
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

const holdPhases = ['preparing', 'recall_preparing', 'returning', 'recall_settling', 'holding', 'partial_releasing', 'partial_reholding', 'partial', 'awaiting', 'reviewing', 'releasing'];
let releaseRun, axisInFlight = null, threeBusy = false, workbenchOnline = false;
let recallDraft = null, recallInFlight = false;
const threeDrafts = {B: null, C: null};
const endSlots = ['B', 'C'];

function renderRelease(hold, hardware) {
  const select = $('releaseTarget');
  const ids = state.model?.suggested_ids || [];
  const names = state.model?.joint_order || [];
  const capable = hold.supports_axis_release === true && !!hold.run_id && ids.length > 0;
  const key = JSON.stringify([ids, names]);
  if (select.dataset.key !== key) {
    const previous = select.value;
    select.replaceChildren(new Option('全部关节', ''), ...ids.map(id => new Option('', String(id))));
    select.value = ids.includes(Number(previous)) ? previous : '';
    select.dataset.key = key;
  }
  if (releaseRun !== hold.run_id) { select.value = ''; releaseRun = hold.run_id; }
  const released = hold.released_ids || [];
  const active = ['holding', 'partial'].includes(hold.phase);
  for (const [i, id] of ids.entries()) {
    const status = released.includes(id) ? ' · 已卸力' : active ? ' · 保持中' : '';
    const label = `ID ${id} · ${names[i]}${status}`;
    if (select.options[i + 1].text !== label) select.options[i + 1].text = label;
  }
  const available = workbenchOnline && hardware && capable && active && !recallInFlight &&
    hold.pending_release_id == null && hold.pending_rehold_id == null && !axisInFlight;
  const selected = select.value !== '';
  const id = Number(select.value), free = selected && released.includes(id);
  const token = hold.release_tokens?.[id];
  const allowRehold = capable && hold.supports_axis_rehold === true;
  $('releaseTargetLabel').hidden = !capable;
  select.disabled = !available;
  $('holdReleaseAxis').hidden = !capable || !selected;
  $('holdReleaseAxis').disabled = !available || !selected || free;
  $('holdReleaseAxis').textContent = '卸力 ID ' + select.value;
  $('holdReholdAxis').hidden = !allowRehold || !free;
  $('holdReholdAxis').disabled = !available || !allowRehold || !free || !token;
  $('holdReholdAxis').textContent = `确定并保持 ID ${select.value} 当前位置`;
  $('holdReholdAxis').dataset.releaseToken = free && token ? token : '';
  $('axisHint').hidden = !capable || !selected || !active;
  let hint = `ID ${id} 正在保持。`;
  if (free) {
    hint = `ID ${id} 已卸力。`;
    if (allowRehold) hint += token ? '手扶调到所需位置，停稳后点上方按钮重新保持。' : '等待板端确认本次卸力批次。';
  } else if (hold.last_reheld?.id === id) {
    const word = hold.last_reheld.position_raw;
    const count = word & 0x8000 ? -(word & 0x7fff) : word;
    hint = `板端已确认 ID ${id} 按新位置保持，编码器计数 ${count}。`;
  }
  $('axisHint').textContent = hint;
  $('holdRelease').disabled = !hardware;
}

function recallRequest() {
  const pose = $('recallSlot').value;
  const sample_id = state.recall_targets?.[pose];
  const hold = state.pose_hold || {};
  if (!sample_id || !workbenchOnline || !state.connected || !['ssh', 'local'].includes(state.config?.mode) ||
      state.job?.state === 'running' || pending || axisInFlight || threeBusy || recallInFlight) return null;
  const request = {pose, sample_id, port: $('servoPort').value, supported: true};
  if (['idle', 'released', 'failed', 'cancelled'].includes(hold.phase)) return request;
  const released = hold.released_ids, tokens = hold.release_tokens;
  const ids = state.model?.suggested_ids || [];
  if (!hold.run_id || hold.pending_release_id != null || hold.pending_rehold_id != null ||
      !Array.isArray(released) || !tokens || Object.keys(tokens).length !== released.length) return null;
  if (hold.phase === 'holding' && hold.supports_full_hold_recall === true && hold.ready === true &&
      !released.length && typeof hold.hold_token === 'string' && hold.hold_token) {
    return {...request, run_id: hold.run_id, hold_token: hold.hold_token, release_tokens: {}, rearm_released: false};
  }
  if (hold.phase !== 'partial' || hold.supports_live_recall !== true || hold.measure_ready !== true ||
      !released.length || new Set(released).size !== released.length ||
      !released.every(id => ids.includes(id) && typeof tokens[id] === 'string' && tokens[id].length > 0)) return null;
  return {...request, run_id: hold.run_id, release_tokens: {...tokens}, rearm_released: true};
}

function renderRecall(hold, hardware, busy) {
  const select = $('recallSlot'), available = state.recall_targets || {};
  for (const option of select.options) {
    const slot = option.value, sample = available[slot];
    option.disabled = !sample;
    const poses = state.three_pose?.poses;
    const custom = poses?.[slot]?.sample_id === sample;
    const role = {A: '自定零位', B: poses?.B?.is_endpoint === false ? '方向参考' : '行程端点', C: '已采姿态'};
    const label = slot + ' · ' + (!sample ? '未采' : custom ? role[slot] : '模型标定');
    if (option.text !== label) option.text = label;
  }
  if (!available[select.value]) select.value = Object.keys(available)[0] || '';
  const request = recallRequest();
  if (recallDraft && JSON.stringify(request) !== JSON.stringify(recallDraft)) {
    recallDraft = null;
    message('目标样本或保持状态已改变，请重新核对回位操作。', true);
  }
  const label = select.selectedOptions[0]?.text || '';
  select.disabled = !workbenchOnline || !hardware || busy || recallInFlight || !select.value;
  $('holdRecall').disabled = !request || !!recallDraft;
  $('holdRecall').textContent = label ? `慢速回到 ${label} 并保持` : '尚无可返回的姿态';
  const released = hold.released_ids || [];
  let hint = '';
  if (select.value && hold.phase === 'partial') {
    if (hold.supports_live_recall !== true) hint = '当前保持程序需要先全部卸力，再返回姿态。';
    else if (!request && !recallInFlight) hint = '请扶稳已卸力的关节，等待板端反馈稳定后再返回姿态。';
    else if (request) hint = '返回时会给 ID ' + released.join('、') + ' 重新加力，随后 14 轴一起慢速回位。';
  } else if (select.value && hold.phase === 'holding') {
    if (hold.supports_full_hold_recall !== true) hint = '当前保持程序需要先全部卸力，再返回姿态。';
    else if (!request) hint = '等待 14 轴到位并稳定后可切换姿态。';
    else hint = '可从当前保持位置直接切换到所选姿态。';
  }
  $('recallHint').hidden = !hint || !!recallDraft;
  $('recallHint').textContent = hint;
  $('recallReview').hidden = !recallDraft;
  $('confirmRecall').disabled = !recallDraft;
  if (recallDraft) {
    const rearm = recallDraft.rearm_released;
    const ids = Object.keys(recallDraft.release_tokens).join('、');
    const lead = rearm ? `ID ${ids} 将在当前位置重新加力，随后 ` : '';
    $('recallReviewText').textContent = `请支撑机身，让双脚悬空并留出活动空间。${lead}14 轴将慢速回到 ${label} 并持续保持。`;
    $('confirmRecall').textContent = rearm ? '确认加力并整机回位' : '确认切换姿态';
  }
}

function threeIds() {
  const entries = Object.entries(state.three_pose.poses || {});
  return Object.fromEntries(entries.filter(([, sample]) => sample?.sample_id).map(([slot, sample]) => [slot, sample.sample_id]));
}

function savedAngles(pose) {
  return state.model.suggested_ids.map((_, i) => state.three_pose.poses?.[pose]?.angles_deg?.[i] ?? null);
}

function angleInput(pose, i) { return $('threeAngle' + pose + i); }
function inputAngle(input) { return input.value === '' ? null : input.valueAsNumber; }

const directionDrafts = {B: null, C: null};
function supportsDirectionReference(cal) {
  return cal?.supports_direction_reference === true || cal?.encoder_result?.all_directions_ready !== undefined;
}
function singleTurnCount(count) {
  return Number.isInteger(count) ? ((count % 4096) + 4096) % 4096 : null;
}
function directionReady(row) {
  return Boolean(row.sign) && Number.isFinite(row.b_delta_counts) && Math.abs(row.b_delta_counts) >= 8;
}
const directionStatus = {missing_a: '待采 A', missing_b: '待采 B', no_b_motion: 'B 与 A 同计数，方向待定',
  missing_b_direction: '请选择 B 方向', missing_c: '行程待测', duplicate_endpoints: 'B、C 端点重合',
  reference_only_b: 'B 为方向参考，行程待测', c_direction_mismatch: 'C 所选方向与编码器不符，请核对',
  same_side: '实测 C 仍与 B 同侧，请核对摆位', weak_b: 'B 位移不足 8 计数，方向待复核', ok: ''};

// Preview unsaved directions and allow read-only use with an older workbench service.
function previewEncoderJoint(poses, i, bDirection, cDirection) {
  const a = poses?.A?.counts?.[i], b = poses?.B?.counts?.[i], c = poses?.C?.counts?.[i];
  const delta = n => Number.isInteger(n) && Number.isInteger(a) ? n - a : null;
  const db = delta(b), dc = delta(c), unit = 360 / 4096;
  const sign = db && bDirection ? Math.sign(db) * bDirection : null;
  const angle = d => d === 0 ? 0 : d != null && sign ? d * sign * unit : null;
  const qb = angle(db), qc = angle(dc), weak = db != null && db !== 0 && Math.abs(db) < 8;
  let status = 'ok';
  if (!Number.isInteger(a)) status = 'missing_a';
  else if (db == null) status = 'missing_b';
  else if (!db) status = 'no_b_motion';
  else if (!bDirection) status = 'missing_b_direction';
  else if (dc == null) status = 'missing_c';
  else if (cDirection != null && Math.sign(qc) !== cDirection) status = 'c_direction_mismatch';
  else if (poses.B.is_endpoint === false) status = 'reference_only_b';
  else if (db === dc) status = 'duplicate_endpoints';
  else if (db * dc > 0) status = 'same_side';
  else if (weak) status = 'weak_b';
  const residual = (q, measured) => q != null && Number.isFinite(measured) ? q - measured : null;
  return {zero_count: a, sign, b_delta_counts: db, c_delta_counts: dc, b_deg: qb, c_deg: qc, status, weak_b: weak,
    expected_c_direction: poses?.B && poses.B.is_endpoint !== false && bDirection ? -bDirection : null,
    lower_deg: status === 'ok' ? Math.min(qb, qc) : null, upper_deg: status === 'ok' ? Math.max(qb, qc) : null,
    b_residual_deg: residual(qb, poses?.B?.angles_deg?.[i]), c_residual_deg: residual(qc, poses?.C?.angles_deg?.[i])};
}

function savedDirections(pose) { return state.three_pose.poses?.[pose]?.directions ?? null; }
function currentDirections(pose) {
  return directionDrafts[pose]?.values ?? savedDirections(pose) ??
    savedAngles(pose).map(v => pose === 'B' ? Math.sign(v) || null : null);
}
function beginDirectionDraft(pose) {
  const slots = threeIds();
  return {a: slots.A, b: slots.B, sample: slots[pose], previous: savedDirections(pose)?.slice() ?? null,
    references: savedAngles(pose), values: currentDirections(pose).slice()};
}
function directionConflict(pose) {
  const draft = directionDrafts[pose];
  return draft && (JSON.stringify(draft.previous) !== JSON.stringify(savedDirections(pose)) ||
    (draft.previous === null && JSON.stringify(draft.references) !== JSON.stringify(savedAngles(pose))));
}
function directionSelect(id, pose, i) {
  const select = document.createElement('select');
  select.id = (pose === 'B' ? 'encoderDir' : 'encoderCDir') + i;
  select.setAttribute('aria-label', `ID ${id} 姿态 ${pose} 相对 A 的转动方向`);
  select.append(new Option(pose === 'B' ? 'B 待选' : 'C 自动', ''),
    new Option(pose + ' ＋ 正向', '1'), new Option(pose + ' − 负向', '-1'));
  if (pose === 'C') select.append(new Option('C 0 零位', '0'));
  select.onchange = () => {
    const draft = directionDrafts[pose] ??= beginDirectionDraft(pose);
    draft.values[i] = select.value === '' ? null : Number(select.value);
    renderEncoderPanel();
  };
  return select;
}
function buildEncoderRows(ids, names) {
  const body = $('encoderRows'), key = JSON.stringify([ids, names]);
  if (body.dataset.key === key) return;
  body.dataset.key = key; body.replaceChildren(); directionDrafts.B = directionDrafts.C = null;
  ids.forEach((id, i) => {
    const row = body.insertRow(), joint = row.insertCell();
    joint.textContent = `ID ${id}`; joint.title = names[i];
    const name = document.createElement('small'); name.textContent = names[i]; joint.append(name);
    joint.append(directionSelect(id, 'B', i), directionSelect(id, 'C', i));
    const angles = row.insertCell();
    const zero = document.createElement('small'); zero.id = 'encoderZero' + i; angles.append(zero);
    const sign = document.createElement('small'); sign.id = 'encoderSign' + i; angles.append(sign);
    for (const pose of ['B', 'C']) {
      const value = document.createElement('div'); value.id = 'encoder' + pose + i;
      angles.append(value);
      if (pose === 'B') {
        const reference = document.createElement('small'); reference.id = 'encoderRefB' + i; angles.append(reference);
      }
    }
    const range = row.insertCell(), bounds = document.createElement('span'), note = document.createElement('small');
    bounds.id = 'encoderRange' + i; note.id = 'encoderIssue' + i; range.append(bounds, note);
  });
}
const displayDegrees = n => (n > 0 ? '+' : '') + number(n, 2) + '°';
function renderEncoderPanel() {
  const cal = state.three_pose, ids = state.model?.suggested_ids || [], slots = threeIds();
  const capable = Object.hasOwn(cal, 'encoder_result');
  buildEncoderRows(ids, state.model?.joint_order || []);
  const advanced = supportsDirectionReference(cal);
  const showC = advanced && !!slots.C;
  for (const pose of endSlots) {
    const draft = directionDrafts[pose];
    if (draft && (draft.a !== slots.A || draft.b !== slots.B || draft.sample !== slots[pose])) directionDrafts[pose] = null;
  }
  const dirty = endSlots.some(pose => directionDrafts[pose]);
  const bDirs = ids.length ? currentDirections('B') : [], cDirs = ids.length ? currentDirections('C') : [];
  const serverRows = dirty ? null : cal.encoder_result?.joints;
  let ready = 0, directionsReady = 0;
  ids.forEach((id, i) => {
    for (const pose of endSlots) {
      const select = $((pose === 'B' ? 'encoderDir' : 'encoderCDir') + i);
      const dir = pose === 'B' ? bDirs[i] : cDirs[i];
      select.hidden = pose === 'C' && !showC;
      select.disabled = select.hidden || !slots[pose] || threeBusy;
      const value = dir == null ? '' : String(dir);
      if (select.value !== value) select.value = value;
    }
    const row = serverRows?.[i]?.id === id ? serverRows[i] : previewEncoderJoint(cal.poses, i, bDirs[i], cDirs[i]);
    const resolved = directionReady(row);
    if (resolved) directionsReady++;
    $('encoderZero' + i).textContent = Number.isInteger(row.zero_count) ? `A 零位 ${singleTurnCount(row.zero_count)} 单圈计数` : 'A 待采';
    $('encoderSign' + i).textContent = resolved ? `计数增加 → ${row.sign > 0 ? '正角' : '负角'}` : '计数方向待定';
    for (const pose of ['B', 'C']) {
      const p = pose.toLowerCase(), q = row[p + '_deg'], delta = row[p + '_delta_counts'];
      const value = Number.isFinite(q) ? displayDegrees(q) : Number.isFinite(delta) ? `幅度 ${number(Math.abs(delta) * 360 / 4096, 2)}°` : '—';
      const phase = singleTurnCount(cal.poses?.[pose]?.counts?.[i]);
      $('encoder' + pose + i).textContent = `${pose} ${value}` + (phase == null ? '' : ` · 单圈 ${phase}`);
      const measured = cal.poses?.[pose]?.angles_deg?.[i], error = row[p + '_residual_deg'];
      $('encoderRef' + pose + i).textContent = Number.isFinite(measured) ? `实测 ${displayDegrees(measured)}` +
        (Number.isFinite(error) ? `，差 ${displayDegrees(error)}` : '') : '';
    }
    const valid = Number.isFinite(row.lower_deg) && Number.isFinite(row.upper_deg);
    $('encoderRange' + i).textContent = valid ? `${displayDegrees(row.lower_deg)} ～ ${displayDegrees(row.upper_deg)}` : '—';
    const notes = [];
    const expected = row.expected_c_direction;
    if (expected && ['missing_c', 'same_side', 'duplicate_endpoints'].includes(row.status)) {
      notes.push('C 预期' + (expected > 0 ? '正侧' : '负侧') + (row.status === 'missing_c' ? '或零位' : ''));
    }
    notes.push(directionStatus[row.status] || '');
    if (row.weak_b && row.status !== 'weak_b') notes.push(directionStatus.weak_b);
    $('encoderIssue' + i).textContent = notes.filter(Boolean).join('。');
    if (valid) ready++;
  });
  const conflicts = endSlots.filter(directionConflict);
  const locked = !workbenchOnline || threeBusy || !capable;
  $('saveDirections').disabled = locked || !slots.B || conflicts.includes('B') ||
    (!directionDrafts.B && (savedDirections('B') !== null || !bDirs.some(Boolean)));
  $('saveCDirections').hidden = $('cDirectionHint').hidden = !showC;
  $('saveCDirections').disabled = locked || !showC || conflicts.includes('C') || !directionDrafts.C;
  $('exportEncoder').disabled = locked || !slots.A || !slots.B || (!advanced && !slots.C) || dirty;
  $('exportEncoder').textContent = advanced && slots.B && !slots.C ? '导出 A/B 零位与方向 JSON' : '导出当前会话编码器 JSON';
  $('discardDirections').hidden = !dirty;
  $('discardDirections').disabled = threeBusy;
  const summary = `方向可确定 ${directionsReady}/${ids.length} · 端点范围 ${ready}/${ids.length}。`;
  const status = conflicts.length ? `${conflicts.join('、')} 的方向或参考角已在其他页面修改，请撤销本页方向改动后核对。` :
    !capable ? '当前服务仅支持本页预览。' : dirty ? '本页方向改动尚未保存。' : '';
  const origin = !directionDrafts.B && savedDirections('B') === null && bDirs.some(Boolean) ? 'B 方向预填自已保存的 B 实测角。' : '';
  $('encoderStatus').textContent = summary + origin + status;
}

function buildAngleRows(ids, names) {
  const body = $('threeRows');
  const key = JSON.stringify([ids, names]);
  if (body.dataset.key === key) return;
  body.dataset.key = key;
  body.replaceChildren(); $('threeManualCRows').replaceChildren();
  for (const pose of endSlots) threeDrafts[pose] = null;
  ids.forEach((id, i) => {
    for (const pose of endSlots) {
      const row = (pose === 'B' ? body : $('threeManualCRows')).insertRow();
      const name = row.insertCell(); name.textContent = `ID ${id}`;
      const caption = document.createElement('small'); caption.textContent = names[i]; name.append(caption);
      if (pose === 'B') {
        const zero = document.createElement('small'); zero.id = 'threeCountA' + i; name.append(zero);
      }
      const input = document.createElement('input');
      input.id = 'threeAngle' + pose + i; input.type = 'number'; input.step = 'any'; input.placeholder = '待量';
      input.setAttribute('aria-label', `ID ${id} 姿态 ${pose} 相对 A 的实测角（度）`);
      input.oninput = () => {
        if (!threeDrafts[pose]) threeDrafts[pose] = {sample: threeIds()[pose], previous: savedAngles(pose)};
        renderThreePose();
      };
      const count = document.createElement('small'); count.id = 'threeCount' + pose + i;
      const cell = row.insertCell(); cell.append(input, count);
      if (pose === 'C') {
        const reference = document.createElement('small'); reference.id = 'encoderRefC' + i; cell.append(reference);
      }
    }
  });
}

function renderThreePose() {
  const cal = state?.three_pose;
  const applicable = !!cal && !['mujoco', 'demo'].includes(state.config?.mode);
  $('threePosePanel').hidden = !applicable;
  if (!applicable) return;
  const ids = state.model?.suggested_ids || [], names = state.model?.joint_order || [];
  const slots = threeIds(), hold = state.pose_hold || {};
  buildAngleRows(ids, names);
  renderEncoderPanel();
  const locked = !workbenchOnline || threeBusy;
  const canRead = !locked && !axisInFlight && !recallInFlight && state.job?.state !== 'running' && state.connected &&
    ['ssh', 'local'].includes(state.config?.mode) && ids.length === 14 &&
    (['idle', 'released', 'cancelled', 'failed'].includes(hold.phase) ||
     (['holding', 'partial'].includes(hold.phase) && hold.measure_ready));
  const advanced = supportsDirectionReference(cal);
  $('directionReferenceIntro').hidden = !advanced;
  $('legacyEncoderIntro').hidden = advanced;
  $('bIsEndpoint').disabled = locked;
  const bPurpose = $('bIsEndpoint').checked ? '端点' : '方向参考';
  for (const button of document.querySelectorAll('[data-three-capture]')) {
    const slot = button.dataset.threeCapture;
    button.disabled = !canRead || (slot !== 'A' && !slots.A);
    const purpose = slot === 'A' ? '零位' : !advanced ? '端点' : slot === 'B' ? bPurpose : '（选填）';
    button.textContent = (slots[slot] ? '重采 ' : '采 ') + slot + ' ' + purpose;
  }
  const bLabel = !slots.B ? 'B 待采' : cal.poses.B.is_endpoint === false ? 'B 已采方向参考' : 'B 已采端点';
  const cLabel = slots.C ? 'C 已采' : advanced ? 'C 选填' : 'C 待采';
  $('threeSlots').textContent = [slots.A ? 'A 已采' : 'A 待采', bLabel, cLabel].join('  ·  ');
  ids.forEach((_, i) => {
    for (const slot of ['A', 'B', 'C']) {
      const count = singleTurnCount(cal.poses?.[slot]?.counts?.[i]);
      $('threeCount' + slot + i).textContent = count == null ? '' : (slot === 'A' ? 'A 单圈计数 ' : '单圈计数 ') + count;
    }
  });
  const progress = [], issues = [], missing = [], conflicts = [];
  for (const pose of endSlots) {
    let draft = threeDrafts[pose];
    if (draft && draft.sample !== slots[pose]) draft = threeDrafts[pose] = null;
    const saved = ids.length ? savedAngles(pose) : [];
    if (draft && JSON.stringify(saved) !== JSON.stringify(draft.previous)) conflicts.push(pose);
    let filled = 0, invalid = false;
    ids.forEach((_, i) => {
      const input = angleInput(pose, i);
      if (!draft && (input.validity.badInput || inputAngle(input) !== saved[i])) input.value = saved[i] ?? '';
      input.disabled = locked || !slots[pose];
      if (!slots.B || !slots.C) input.removeAttribute('aria-invalid');
      if (Number.isFinite(inputAngle(input))) filled++;
      if (input.validity.badInput || (!Number.isFinite(input.valueAsNumber) && input.value !== '')) invalid = true;
    });
    if (invalid) issues.push(`请检查 ${pose} 中的数字`);
    progress.push(`${pose} ${filled}/${ids.length}${draft ? '（未保存）' : ''}`);
    if (pose === 'B') $('threeBStatus').textContent = `已填 ${filled}/${ids.length} 个 B 实测角` + (draft ? '（未保存）' : '');
    document.querySelector(`[data-three-save="${pose}"]`).disabled = locked || !slots[pose] || !draft || invalid || conflicts.includes(pose);
  }
  if (slots.B && slots.C) ids.forEach((id, i) => {
    const b = inputAngle(angleInput('B', i)), c = inputAngle(angleInput('C', i));
    let issue = '';
    if (b == null || c == null) missing.push(id);
    else if (b === c) issue = '两个端点角度相同';
    else if (b * c > 0) issue = '两个端点都在零位同一侧';
    if (issue) issues.push(`ID ${id} ${issue}`);
    for (const pose of endSlots) angleInput(pose, i).setAttribute('aria-invalid', String(!!issue));
  });
  const dirty = endSlots.some(pose => threeDrafts[pose]);
  $('threeDraftStatus').textContent = progress.join(' · ');
  $('threeReload').hidden = !conflicts.length;
  $('threeReload').disabled = locked;
  const done = !dirty && !!cal.result?.joints?.length;
  $('threeSolve').disabled = locked || ids.length !== 14 || !slots.A || !slots.B || !slots.C || dirty || !!issues.length || !!missing.length;
  const hint = conflicts.length ? `${conflicts.join('、')} 的角度已在其他页面更新。重新载入后再编辑。` : issues.length ? issues.join('\n') :
    dirty ? '请保存已填写的角度，可分次填写。' : !slots.A ? '先采集自定零位 A。' : !slots.B || !slots.C ? '采集 B、C 并分别填写实测角。' :
    missing.length ? '待补角度 ID ' + missing.join('、') : done ? (cal.result.all_fits_ok ? '已计算，各轴编码器与量角吻合。' : '已计算，请复测表中标记的关节。') : '角度已齐，可计算零位与活动范围。';
  result('threeStatus', hint, done && cal.result.all_fits_ok, !!issues.length || !!conflicts.length);
  $('threeResult').hidden = !done;
  $('threeExport').disabled = locked || !done;
  const resultKey = JSON.stringify(done ? cal.result.joints : null);
  const body = $('threeResultRows');
  if (body.dataset.key !== resultKey) {
    body.dataset.key = resultKey; body.replaceChildren();
    if (done) for (const joint of cal.result.joints) {
      const row = body.insertRow();
      const sign = joint.sign === 1 ? '增' : joint.sign === -1 ? '减' : '待定';
      const fit = `${sign} / ${number(joint.max_error_deg, 2)}°` + (joint.fit_ok ? '' : ' · 待复测');
      for (const text of [joint.id, singleTurnCount(joint.zero_count), `${number(joint.lower_deg, 2)} ～ ${number(joint.upper_deg, 2)}`, fit]) row.insertCell().textContent = text;
    }
  }
}

async function threeAction(path, data) {
  if (threeBusy || !workbenchOnline) return false;
  threeBusy = true; renderThreePose();
  try {
    await api(path, data);
    await poll();
    return true;
  } catch (error) { message(error.message, true); return false; }
  finally { threeBusy = false; renderThreePose(); }
}

function render(next) {
  for (const pose of ['A', 'B', 'C']) {
    const id = next.hold_drafts?.[pose]?.sample_id;
    if (state && id && state.hold_drafts?.[pose]?.sample_id !== id) $('servoAngles'+pose).value = '';
  }
  state = next;
  $('servoModeStatus').textContent = state.servo_calibration
    ? '舵机标定模式 · 支持多圈计数，保持和回位时关闭行程与 IMU 运动保护'
    : '常规模式 · 单圈行程，启用机身运动保护';
  referenceFields();
  const imuUnavailable = state.connected && !!state.imu_error;
  const p = state.profile, d = state.diagnostics, s = imuUnavailable ? null : state.latest, busy = state.job?.state === 'running';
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
  $('connection').textContent = imuUnavailable ? '设备已连接 · IMU 暂不可用' : state.connected ? sourceName + ' · 已连接' : '未连接';
  $('identity').textContent = state.identity ? `WHO_AM_I 0x${state.identity.who_am_i.toString(16)} · rev 0x${state.identity.revision.toString(16)}` : '';
  $('connect').disabled = state.connected || busy;
  $('new').disabled = state.connected || busy;
  $('import').disabled = state.connected || busy;
  $('disconnect').disabled = !state.connected;
  $('demoControls').hidden = !demo;
  $('demoMountControl').hidden = !demo;
  $('demoUpdate').hidden = simulation;
  const servoPassed = p.quality?.servo_calibration?.holdout?.passed === true;
  const customServo = !simulation && !demo && !!state.three_pose?.poses?.A;
  const enc = state.three_pose?.encoder_result;
  const referenceOnly = state.three_pose?.poses?.B?.is_endpoint === false;
  const servoComplete = customServo ? (referenceOnly ? enc?.all_directions_ready : enc?.all_ranges_ready) === true : servoPassed;
  let servoProgress = `舵机 ${servoPassed ? '已验证' : '未验证'}（模型映射）`;
  if (customServo) {
    servoProgress = enc ? `舵机方向 ${enc.directions_ready_count ?? enc.joints.filter(directionReady).length}/${enc.joints.length} · 范围 ${enc.joints.filter(row => row.status === 'ok').length}/${enc.joints.length}` :
      `舵机已采姿态 ${Object.keys(state.three_pose.poses).length}/3`;
  }
  const flags = {connect: state.connected, gyro: p.calibrated.gyro, accel: p.calibrated.accel,
    mount: p.calibrated.mount, verify: state.verification.at(-1)?.passed, servo: servoComplete};
  for (const [step, complete] of Object.entries(flags)) { $('step-'+step).textContent = complete ? '✓' : '○'; document.querySelector(`[data-step="${step}"]`).classList.toggle('complete', !!complete); }
  const imuComplete = Object.values(p.calibrated).filter(Boolean).length;
  $('stepProgress').textContent = `IMU ${imuComplete}/3 · ${servoProgress} · ${state.recorded_samples} 个样本`;
  $('frameLabel').textContent = p.calibrated.mount ? '机体坐标 · 已校正' : '传感器坐标';
  document.querySelectorAll('[data-capture], .face, #captureMount, #captureVerify').forEach(b => { b.disabled = !state.connected || imuUnavailable || busy; });
  $('solveMount').disabled = busy || state.mount.length < 6;
  $('undoMount').disabled = busy || !state.mount.length;
  $('freshness').textContent = imuUnavailable ? 'IMU 暂不可用' : s ? `计数 ${s.timestamp_count} · ${number(d.age_s, 2)} s 前` : '等待样本';
  if (s) {
    const c = state.corrected;
    $('accel').textContent = values(c.acceleration_m_s2);
    $('gyro').textContent = values(c.angular_velocity_rad_s);
    $('health').textContent = `${number(s.temperature_c, 2)} °C / ${number(d.effective_hz, 1)} Hz`;
  } else {
    $('accel').textContent = $('gyro').textContent = $('health').textContent = '—';
  }
  const warnings = [];
  if (state.error) warnings.push(state.error);
  if (imuUnavailable) warnings.push('IMU 采样暂停：' + state.imu_error);
  if (demo) warnings.push('离线演示 · 参数不能用于实机');
  if (!imuUnavailable && d.age_s !== null && d.age_s > .5) warnings.push('数据已过期，请检查连接。');
  if (!imuUnavailable && d.constant_raw) warnings.push('六轴原始值完全固定：拒绝标定，请检查采样来源。');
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
  const hold = state.pose_hold || {phase: 'offline'};
  const hardware = state.connected && ['ssh', 'local'].includes(state.config?.mode);
  const holding = holdPhases.includes(hold.phase);
  $('poseHoldPanel').hidden = $('legacyHoldInputs').hidden = simulation || demo;
  const legacyOnly = !state.three_pose || simulation || demo;
  if ($('legacyServo').dataset.legacyOnly !== String(legacyOnly)) {
    $('legacyServo').open = legacyOnly;
    $('legacyServo').dataset.legacyOnly = String(legacyOnly);
  }
  $('holdStart').disabled = !hardware || busy || holding || recallInFlight;
  renderRelease(hold, hardware);
  renderThreePose();
  renderRecall(hold, hardware, busy);
  $('holdFreeze').disabled = recallInFlight || !!axisInFlight || !(hardware && hold.phase === 'holding' && hold.ready) || busy ||
    ($('holdSlot').value === 'C' && !mapping.length);
  const released = hold.released_ids || [];
  const confirmed = released.length ? ' · 已确认卸力 ID ' + released.join('、') : '';
  const holdText = {idle: '等待手摆姿态', offline: '设备已断开', preparing: '正在检查并锁定，请扶稳',
    recall_preparing: '正在核对返回目标及各轴当前位置，请扶稳，等待板端确认加力',
    returning: '14 轴正在慢速返回姿态 ' + hold.target_pose,
    recall_settling: '正在复核姿态 ' + hold.target_pose + ' 的到位反馈，请等待稳定',
    holding: (hold.target_pose ? '姿态 ' + hold.target_pose + (hold.ready ? ' 已到位 · ' : ' 正在确认到位 · ') : '') + '14 轴已保持 · 已持续 '  + Math.floor(hold.elapsed_ms / 1000) + ' 秒' + (hold.ready ? ' · 可记录' : ' · 等待稳定'),
    partial: (jointOrder.length - released.length) + ' 轴保持' + confirmed + (hold.measure_ready ? ' · 可记录' : ' · 等待反馈稳定'),
    partial_releasing: '等待板端确认 ID ' + hold.pending_release_id + ' 卸力' + confirmed,
    partial_reholding: '正在按当前位置保持 ID ' + hold.pending_rehold_id + '，请扶稳，等待板端确认',
    reviewing: '正在复核 ID ' + hold.last_review_id + ' 的编码器反馈，暂停记录',
    awaiting: '等待板端新反馈，请支撑机身', releasing: '正在确认卸力，请支撑机身', released: '板端已确认卸力',
    cancelled: '已取消，保持程序尚未启动', failed: '未启动保持', unconfirmed: '卸力状态未确认，请支撑机身并检查板端'};
  result('holdStatus', (holdText[hold.phase] || '') + (hold.reviews ? ' · 已恢复瞬时报警 ' + hold.reviews + ' 次' : '') + (hold.error ? ' · ' + hold.error : '') + (hold.rehold_error ? ' · ' + hold.rehold_error : ''),
         (hold.phase === 'holding' && hold.ready) || (hold.phase === 'partial' && hold.measure_ready), !!hold.error || !!hold.rehold_error || hold.phase === 'unconfirmed');
  $('mapping').value = mapping.length ? JSON.stringify(mapping, null, 2) : '';
  for (const pose of ['A','B','C']) {
    const saved = state.servo_poses[pose];
    const draft = state.hold_drafts?.[pose];
    $('servoPositions'+pose).value = (draft?.counts || saved?.counts || []).map(singleTurnCount).join(', ');
    $('servoSnapshot'+pose).textContent = draft ? '保存角度并配对已记录的反馈 ' + pose :
      (simulation ? '采集仿真姿态 ' : '采集卸力姿态 ') + pose;
    $('servoSnapshot'+pose).disabled = !state.connected || demo || busy || (!draft && holding) || (pose === 'C' && !mapping.length);
  }
  $('solveServoZero').disabled = !state.connected || busy || !state.servo_poses.A || !state.servo_poses.B ||
    !!(state.hold_drafts?.A || state.hold_drafts?.B);
  const holdout = servoCalibration?.holdout;
  const select = $('rangeJoint');
  if (select.length !== jointOrder.length) {
    select.replaceChildren(...jointOrder.map((name, i) => new Option(name + ' · ID ' + state.model.suggested_ids[i], name)));
  }
  const joint = mapping.find(row => row.joint === select.value);
  const completed = mapping.filter(row => Array.isArray(row.range_rad)).length;
  $('rangeSimField').hidden = !simulation;
  $('rangeMin').disabled = $('rangeMax').disabled = !state.connected || busy || holding || !holdout?.passed;
  $('exportRanges').disabled = completed !== 14 || !holdout?.passed;
  $('exportRobot').disabled = $('exportRanges').disabled || !state.verification.at(-1)?.passed;
  const pointText = side => joint?.endpoints?.[side]?.count ?? '待采集';
  const rangeText = joint?.range_rad ? values(joint.range_rad) + ' rad' : '待采齐';
  result('rangeResult', `下限计数 ${pointText('min')} · 上限计数 ${pointText('max')}\n范围 ${rangeText} · 完成 ${completed}/14`, !!joint?.range_rad);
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
  if (imuUnavailable) {
    samples = [];
    if (state.chart.length) since = state.chart.at(-1).seq;
  } else {
    for (const sample of state.chart) if (sample.seq > since) { samples.push(sample); since = sample.seq; }
  }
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
$('holdStart').onclick = async () => {
  if (!window.confirm('机身已支撑，手摆姿态已放稳？确认后 14 个关节将持续原位保持。量完请点“全部卸力”。')) return;
  $('holdStart').disabled = true;
  await act('/api/hold-start', {port: $('servoPort').value, supported: true});
};
$('recallSlot').onchange = () => { if (state) render(state); };
$('servoPort').addEventListener('input', () => { if (recallDraft) render(state); });
async function submitRecall(request) {
  recallDraft = null; recallInFlight = true; render(state);
  try { await act('/api/hold-recall', request); }
  finally { recallInFlight = false; await poll(); }
}
$('holdRecall').onclick = async () => {
  const request = recallRequest();
  if (!request || recallDraft) return;
  if (request.run_id) {
    recallDraft = request;
    render(state);
    return;
  }
  const label = $('recallSlot').selectedOptions[0].text;
  if (window.confirm(`机身已支撑、双脚悬空且关节活动空间已清空？确认后 14 轴将慢速回到 ${label} 并持续保持。`)) {
    await submitRecall(request);
  }
};
$('confirmRecall').onclick = async () => {
  if (!recallDraft || JSON.stringify(recallDraft) !== JSON.stringify(recallRequest())) {
    recallDraft = null; render(state);
    message('回位目标或卸力批次已改变，请重新确认。', true);
    return;
  }
  await submitRecall(recallDraft);
};
$('cancelRecall').onclick = () => { recallDraft = null; render(state); };
$('releaseTarget').onchange = () => renderRelease(state.pose_hold, state.connected && ['ssh', 'local'].includes(state.config?.mode));
async function adjustSelectedAxis(rehold) {
  const hold = state?.pose_hold;
  const select = $('releaseTarget');
  const button = rehold ? $('holdReholdAxis') : $('holdReleaseAxis');
  if (button.disabled || button.hidden || !select.value || !workbenchOnline || axisInFlight || recallInFlight ||
      !hold?.run_id || releaseRun !== hold.run_id || hold.supports_axis_release !== true ||
      !['holding', 'partial'].includes(hold.phase) || hold.pending_release_id != null || hold.pending_rehold_id != null) return;
  const id = Number(select.value);
  if (!state.model?.suggested_ids.includes(id) || rehold !== (hold.released_ids || []).includes(id)) return;
  const request = {id, run_id: hold.run_id};
  if (rehold) {
    const token = button.dataset.releaseToken;
    if (hold.supports_axis_rehold !== true || !token || token !== hold.release_tokens?.[id]) return;
    Object.assign(request, {confirmed: true, release_token: token});
  }
  axisInFlight = request;
  select.disabled = $('holdReleaseAxis').disabled = $('holdReholdAxis').disabled = $('holdFreeze').disabled = true;
  renderThreePose();
  try { await api(rehold ? '/api/hold-rehold' : '/api/hold-release', request); await poll(); }
  catch (error) { message(error.message, true); }
  finally { axisInFlight = null; }
}
$('holdReleaseAxis').onclick = () => adjustSelectedAxis(false);
$('holdReholdAxis').onclick = () => adjustSelectedAxis(true);
for (const button of document.querySelectorAll('[data-three-capture]')) {
  button.onclick = async () => {
    if (button.disabled) return;
    const pose = button.dataset.threeCapture, sample_ids = threeIds();
    const warning = {A: '重采 A 会清空 B、C 的采样、方向、实测角和计算结果。继续？',
      B: '重采 B 会替换 B 计数，清空 B 方向、B 实测角和上次计算结果。继续？',
      C: '重采 C 会替换 C 计数，清空 C 方向核对和手量角。继续？'}[pose];
    if (sample_ids[pose] && !window.confirm(warning)) return;
    const data = {pose, port: $('servoPort').value, sample_ids};
    if (pose === 'B' && supportsDirectionReference(state.three_pose)) data.is_endpoint = $('bIsEndpoint').checked;
    if (holdPhases.includes(state.pose_hold?.phase)) data.run_id = state.pose_hold.run_id;
    if (await threeAction('/api/three-pose-capture', data)) message(`已读取姿态 ${pose} 的编码器反馈`);
  };
}
for (const button of document.querySelectorAll('[data-three-save]')) {
  button.onclick = async () => {
    const pose = button.dataset.threeSave, draft = threeDrafts[pose];
    if (button.disabled || !draft) return;
    const angles_deg = state.model.suggested_ids.map((_, i) => inputAngle(angleInput(pose, i)));
    const data = {pose, sample_ids: threeIds(), angles_deg, previous_angles_deg: draft.previous};
    if (await threeAction('/api/three-pose-angles', data)) {
      if (threeDrafts[pose] === draft) threeDrafts[pose] = null;
      message(`姿态 ${pose} 已保存 ${angles_deg.filter(Number.isFinite).length} 个实测角`);
      await poll();
    }
  };
}
$('threeReload').onclick = () => {
  if (!window.confirm('放弃冲突列中本页未保存的角度，载入已保存的角度？')) return;
  for (const pose of endSlots) {
    const draft = threeDrafts[pose];
    if (draft && JSON.stringify(savedAngles(pose)) !== JSON.stringify(draft.previous)) threeDrafts[pose] = null;
  }
  renderThreePose();
};
$('threeSolve').onclick = async () => {
  if (!$('threeSolve').disabled && await threeAction('/api/three-pose-solve', {sample_ids: threeIds()})) message('自定坐标标定已计算');
};
$('bIsEndpoint').onchange = renderThreePose;
$('discardDirections').onclick = () => { directionDrafts.B = directionDrafts.C = null; renderEncoderPanel(); };
for (const pose of endSlots) {
  const button = $(pose === 'B' ? 'saveDirections' : 'saveCDirections');
  button.onclick = async () => {
    if (button.disabled || !Object.hasOwn(state.three_pose, 'encoder_result')) return;
    const draft = directionDrafts[pose] ?? beginDirectionDraft(pose);
    if (directionConflict(pose)) return;
    const data = {pose, sample_ids: threeIds(), directions: draft.values.slice(), previous_directions: draft.previous};
    if (draft.previous === null) {
      data.previous_angles_deg = draft.references;
      if (pose === 'B') data.previous_b_angles_deg = draft.references;
    }
    if (await threeAction('/api/three-pose-directions', data)) {
      if (directionDrafts[pose] === draft) directionDrafts[pose] = null;
      message(pose + ' 转动方向已保存'); await poll();
    }
  };
}
$('exportEncoder').onclick = () => {
  if (!$('exportEncoder').disabled && Object.hasOwn(state.three_pose, 'encoder_result')) window.location.href = '/api/export/three-pose-encoder';
};
$('threeExport').onclick = () => { if (!$('threeExport').disabled) window.location.href = '/api/export/three-pose'; };
$('holdRelease').onclick = async () => {
  recallDraft = null;
  try {
    const release = api('/api/hold-release', {});
    $('recallReview').hidden = true; $('confirmRecall').disabled = true;
    await release;
  }
  catch (error) { message(error.message, true); }
};
$('holdFreeze').onclick = async () => {
  const pose = $('holdSlot').value;
  if (state.hold_drafts?.[pose] && !window.confirm('替换姿态 ' + pose + ' 的待配对反馈？')) return;
  const data = await act('/api/hold-freeze', {pose, run_id: state.pose_hold.run_id, port: $('servoPort').value});
  if (data) {
    $('servoAngles'+pose).value = '';
    message('已记录姿态 ' + pose + ' 的反馈，可在卸力后填写这组姿态的实测角度');
    await poll();
  }
};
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
let repoLoad, repoEncoder, previewFile = null;

function showEncoderPreview(data, source) {
  if (data?.schema !== 'axeva_tool.three_pose_encoder_ranges' || data.schema_version !== 1 ||
      data.reference !== 'operator_zero_at_A' || !Array.isArray(data.joints) || data.joints.length !== 14 ||
      !data.joints.every(row => row && Number.isInteger(row.id) && typeof row.joint === 'string' &&
        (row.zero_count === null || Number.isInteger(row.zero_count)) && [null, 1, -1].includes(row.sign) &&
        (row.status !== 'ok' || (Number.isFinite(row.lower_deg) && Number.isFinite(row.upper_deg) &&
          row.lower_deg < row.upper_deg))) || new Set(data.joints.map(row => row.id)).size !== 14) {
    throw Error('请选择工作台导出的 14 轴编码器 JSON。');
  }
  const complete = data.joints.filter(row => row.status === 'ok').length;
  const directions = data.joints.filter(directionReady).length;
  const updated = new Set(Object.values(data.poses || {}).flatMap(pose =>
    Object.keys(pose?.provenance?.per_axis_evidence || {})));
  $('previewRows').replaceChildren();
  for (const joint of data.joints) {
    const row = $('previewRows').insertRow();
    const name = row.insertCell(); name.textContent = 'ID ' + joint.id;
    const detail = document.createElement('small');
    detail.textContent = joint.joint + (updated.has(String(joint.id)) ? ' · 单轴重测' : '');
    name.append(detail);
    for (const count of [joint.zero_count, joint.b_count, joint.c_count]) {
      row.insertCell().textContent = singleTurnCount(count) ?? '—';
    }
    row.insertCell().textContent = joint.sign === 1 ? '+1' : joint.sign === -1 ? '−1' : '—';
    row.insertCell().textContent = joint.status === 'ok' ? displayDegrees(joint.lower_deg) + ' ～ ' + displayDegrees(joint.upper_deg)
      : directionStatus[joint.status] || '待核对';
  }
  $('previewTable').hidden = false;
  $('encoderPreviewStatus').textContent = source + ' · ' + (data.identity?.device_label || '设备未标注') +
    ' · 方向 ' + directions + '/14 · 范围 ' + complete + '/14。角度相对 A。';
}

async function loadRepoArchive() {
  if (repoLoad) return repoLoad;
  repoLoad = (async () => {
    const [servo, imu] = await Promise.allSettled([api('/api/archive/encoder'), api('/api/archive/imu')]);
    if (servo.status === 'fulfilled') {
      repoEncoder = servo.value;
      $('repoEncoder').hidden = false;
    }
    if (!previewFile) showRepoPreview();
    $('restoreRepo').hidden = !previewFile || !repoEncoder;
    if (imu.status === 'fulfilled') {
      $('repoImu').hidden = false;
      const c = imu.value.calibrated;
      $('repoImuStatus').textContent = '归档 IMU · 陀螺仪零偏' + (c.gyro ? '已标定' : '待标定') +
        ' · 加速度计六面' + (c.accel ? '已标定' : '待标定') + ' · 安装方向' + (c.mount ? '已应用' : '待验证');
    } else {
      $('repoImuStatus').textContent = '当前服务无法读取归档 IMU 参数。';
    }
  })();
  return repoLoad;
}

function showRepoPreview() {
  previewFile = null;
  $('restoreRepo').hidden = $('previewTable').hidden = true;
  if (repoEncoder) {
    try { showEncoderPreview(repoEncoder, '仓库归档'); }
    catch (error) { $('encoderPreviewStatus').textContent = error.message; }
  } else {
    $('encoderPreviewStatus').textContent = '当前服务无法读取实机归档，可选择本地编码器 JSON。';
  }
}

$('viewArchivedEncoder').onclick = () => {
  selectStep('records');
  if (repoEncoder) showRepoPreview();
};
$('restoreRepo').onclick = showRepoPreview;
$('previewFile').onchange = async event => {
  const file = event.target.files[0]; if (!file) return;
  previewFile = file;
  event.target.value = '';
  $('restoreRepo').hidden = !repoEncoder;
  $('previewTable').hidden = true;
  try {
    const data = JSON.parse(await file.text());
    if (previewFile === file) showEncoderPreview(data, file.name);
  } catch (error) {
    if (previewFile === file) $('encoderPreviewStatus').textContent = file.name + ' · ' + error.message;
  }
};
$('import').onchange = async event => { try { const p = JSON.parse(await event.target.files[0].text()); await act('/api/import', {profile: p}); } catch (error) { message(error.message, true); } finally { event.target.value = ''; } };
document.querySelectorAll('[data-step]').forEach(button => button.onclick = () => selectStep(button.dataset.step));
$('nextStep').onclick = () => selectStep(steps[Math.min(steps.indexOf(activeStep)+1, steps.length-1)]);
$('connectionSettings').onclick = () => selectStep('connect');
function connectionFields() {
  $('hostField').hidden = $('mode').value !== 'ssh';
  $('probeField').hidden = $('mode').value === 'demo';
  const mode = $('mode').value;
  const servoConnection = state?.servo_calibration && ['local', 'ssh'].includes(mode);
  $('connect').innerHTML = servoConnection ? '连接 AX 标定设备 <span>→</span>' :
    mode === 'demo' ? '启动开发演示 <span>→</span>' :
    mode === 'mujoco' ? '连接 MuJoCo 仿真 <span>→</span>' :
    mode === 'local' ? '连接此 AX650N 的 IMU <span>→</span>' : '连接 SSH 目标 IMU <span>→</span>';
  $('connectionHint').textContent = servoConnection
    ? '连接后可进入「05 舵机标定」。IMU 可用时同时采集六轴数据。'
    : mode === 'local'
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
    pose, ids, angles_rad: angles, port: $('servoPort').value, hold_sample_id: state.hold_drafts?.[pose]?.sample_id
  });
  if (snapshot) {
    $('servoPositions' + pose).value = snapshot.snapshot.positions.map(singleTurnCount).join(', ');
    message('姿态 ' + pose + ' 的实测角度和编码器反馈已保存');
  }
}
document.querySelectorAll('[data-view]').forEach(button => button.onclick = () => { robotView.reset(button.dataset.view); document.querySelectorAll('[data-view]').forEach(b => b.classList.toggle('active', b === button)); });
$('resetView').onclick = () => robotView.reset();
selectStep('connect');
async function poll() {
  if (polling) return;
  polling = true;
  try {
    const next = await api(`/api/state?since=${since}`);
    workbenchOnline = true; render(next);
  }
  catch (error) {
    workbenchOnline = false; recallDraft = null;
    $('recallReview').hidden = true; $('confirmRecall').disabled = true;
    $('recallSlot').disabled = true;
    $('holdStart').disabled = $('holdRecall').disabled = $('holdFreeze').disabled = true;
    $('releaseTarget').disabled = $('holdReleaseAxis').disabled = $('holdReholdAxis').disabled = true;
    $('axisHint').hidden = true;
    if (state) renderThreePose();
    result('holdStatus', '工作台通信中断，保持状态未知，请支撑机身', false, true);
    message(`工作台连接失败：${error.message}`, true);
  }
  finally { polling = false; }
}
poll(); setInterval(poll, 250);
