/* Shared tactical map for measured Gazebo states and separate 2D previews. */
const comparison = DATA.comparison;
const realCanvas = $('realMap');
const compareCanvas = $('compareMap');
const requiredGap = Number(match.required_center_distance_m) || 2.18;
let liveMode = 'camera';
let activeView = 'live';
let compareCase = 'jes_vs_marl';
let comparePosition = 0;
let comparePlaying = false;
let previousCompareTime = 0;
let lastRealFrame = -1;
let lastCompareFrame = -1;

function drawBattle(canvas, states, index, gap) {
  if (!states?.length) return;
  const rect = canvas.getBoundingClientRect();
  if (rect.width < 1 || rect.height < 1) return;
  const dpi = Math.min(2, window.devicePixelRatio || 1);
  const width = Math.round(rect.width * dpi), height = Math.round(rect.height * dpi);
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpi, 0, 0, dpi, 0, 0);
  const w = rect.width, h = rect.height;
  const scale = Math.min((w - 42) / 16, (h - 42) / 16);
  const centerX = w / 2, centerY = h / 2;
  const point = (x, y) => [centerX + x * scale, centerY - y * scale];
  const state = states[Math.max(0, Math.min(states.length - 1, index))];
  const pose = state.pose || {};
  const hp = state.hp || {};
  const tactical = state.tactics || {};
  const color = name => name.startsWith('red') ? '#f27670' : '#70c7e1';
  ctx.fillStyle = '#111d1b';
  ctx.fillRect(0, 0, w, h);
  ctx.lineWidth = 1;
  for (let i = -8; i <= 8; i++) {
    ctx.strokeStyle = i === 0 ? '#4d625d' : '#263b37';
    ctx.beginPath();
    ctx.moveTo(...point(i, -8));
    ctx.lineTo(...point(i, 8));
    ctx.moveTo(...point(-8, i));
    ctx.lineTo(...point(8, i));
    ctx.stroke();
  }
  ctx.strokeStyle = '#81978d';
  ctx.lineWidth = 2;
  ctx.strokeRect(...point(-8, 8), 16 * scale, 16 * scale);

  for (const name of names) {
    if (!pose[name]) continue;
    ctx.beginPath();
    let started = false;
    for (let j = Math.max(0, index - 35); j <= index; j += 2) {
      const p = states[j]?.pose?.[name];
      if (!p) continue;
      const [x, y] = point(p[0], p[1]);
      if (!started) { ctx.moveTo(x, y); started = true; }
      else ctx.lineTo(x, y);
    }
    ctx.strokeStyle = color(name) + '88';
    ctx.lineWidth = 1.5;
    ctx.stroke();
    const target = tactical.targets?.[name];
    if (target && pose[target] && hp[name] > 0) {
      ctx.setLineDash([4, 6]);
      ctx.strokeStyle = color(name) + '77';
      ctx.beginPath();
      ctx.moveTo(...point(pose[name][0], pose[name][1]));
      ctx.lineTo(...point(pose[target][0], pose[target][1]));
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }
  for (let a = 0; a < names.length; a++) {
    for (let b = a + 1; b < names.length; b++) {
      const p = pose[names[a]], q = pose[names[b]];
      if (!p || !q || Math.hypot(p[0] - q[0], p[1] - q[1]) >= gap) continue;
      ctx.strokeStyle = '#f1ca83';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(...point(p[0], p[1]));
      ctx.lineTo(...point(q[0], q[1]));
      ctx.stroke();
    }
  }
  for (const name of names) {
    const p = pose[name];
    if (!p) continue;
    const [x, y] = point(p[0], p[1]);
    if (hp[name] > 0) {
      ctx.beginPath();
      ctx.arc(x, y, gap * scale / 2, 0, Math.PI * 2);
      ctx.setLineDash([3, 5]);
      ctx.strokeStyle = (tactical.safety?.yielding || []).includes(name) ? '#f1ca83' : '#b6cbb064';
      ctx.lineWidth = 1;
      ctx.stroke();
      ctx.setLineDash([]);
    }
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(-p[2]);
    if (hp[name] > 0) {
      ctx.fillStyle = '#f1ca8330';
      ctx.strokeStyle = '#f1ca83aa';
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.arc(0, 0, .82 * scale, .75 * Math.PI, 1.25 * Math.PI);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
    ctx.fillStyle = hp[name] > 0 ? color(name) : '#687571';
    ctx.fillRect(-.38 * scale, -.29 * scale, .76 * scale, .58 * scale);
    ctx.fillStyle = '#eaf1eb';
    ctx.fillRect(.24 * scale, -.045 * scale, .34 * scale, .09 * scale);
    ctx.restore();
    ctx.fillStyle = '#f4f5ef';
    ctx.font = '700 11px Microsoft YaHei, sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(carName(name), x, y - .55 * scale);
    for (let i = 0; i < 2; i++) {
      ctx.fillStyle = i < hp[name] ? '#a8dcc0' : '#4b5551';
      ctx.fillRect(x - 11 + i * 12, y + .5 * scale, 10, 3);
    }
  }
  for (const bullet of state.bullets || []) {
    ctx.fillStyle = color(bullet.owner || 'red');
    ctx.beginPath();
    ctx.arc(...point(bullet.x, bullet.y), Math.max(2, scale * .07), 0, Math.PI * 2);
    ctx.fill();
  }
  ctx.textAlign = 'left';
  ctx.font = '11px Microsoft YaHei, sans-serif';
  ctx.fillStyle = '#c9d6cf';
  ctx.fillText('目标连线  ·  后方弱区  ·  2.18 米安全圈', 14, h - 13);
}

function setLiveMode(mode) {
  liveMode = mode;
  $('stage').classList.toggle('map-mode', mode === 'map');
  for (const [id, selectedMode] of [['cameraMode', 'camera'], ['mapMode', 'map']]) {
    const on = mode === selectedMode;
    $(id).classList.toggle('active', on);
    $(id).setAttribute('aria-pressed', String(on));
  }
  $('stageId').textContent = mode === 'map' ? 'Gazebo 实测位姿 / 战术解析' : carName(selected) + ' · 前置相机';
  lastRealFrame = -1;
}

function setView(view) {
  activeView = view;
  $('liveView').hidden = view !== 'live';
  $('compareView').hidden = view !== 'compare';
  for (const [id, target] of [['liveTab', 'live'], ['compareTab', 'compare']]) {
    const on = view === target;
    $(id).classList.toggle('active', on);
    $(id).setAttribute('aria-selected', String(on));
  }
  if (view === 'compare') {
    playing = false;
    allVideos().forEach(v => v.pause());
    $('play').innerHTML = '&#9654;';
    $('play').title = '播放';
    $('play').setAttribute('aria-label', '播放');
    lastCompareFrame = -1;
  } else {
    comparePlaying = false;
    $('comparePlay').innerHTML = '&#9654;';
    $('comparePlay').title = '播放';
    $('comparePlay').setAttribute('aria-label', '播放');
    lastRealFrame = -1;
  }
}

const minGap = Number(match.minimum_measured_center_distance_m);
const breaches = Number(match.measured_spacing_violations) || 0;
const requirement = Number(match.required_center_distance_m) || 2.18;
$('realSafetyText').textContent = `要求车心距 ≥ ${requirement.toFixed(2)} 米；本回合最小 ${minGap.toFixed(3)} 米，${breaches} 个采样时刻低于阈值。`;
if (!breaches) $('realSafetyNote').classList.add('neutral');
$('cameraMode').onclick = () => setLiveMode('camera');
$('mapMode').onclick = () => setLiveMode('map');
$('liveTab').onclick = () => setView('live');
$('compareTab').onclick = () => setView('compare');
if (!comparison) $('compareTab').hidden = true;

const actionName = action => ({PRESS:'正面压制',FLANK_LEFT:'左翼迂回',FLANK_RIGHT:'右翼迂回',DEFEND:'防守',AIM:'瞄准'})[action] || action || '--';
function renderComparisonTable() {
  if (!comparison) return;
  const body = $('comparisonResults');
  body.replaceChildren();
  for (const data of Object.values(comparison)) {
    const row = document.createElement('tr');
    const cells = [
      `红 ${data.red_method} / 蓝 ${data.blue_method}`,
      data.events.filter(e => e.event === 'shot').length,
      data.events.filter(e => e.event === 'armor_block').length,
      data.events.filter(e => e.event === 'rear_hit').length,
      Number(data.min_center_distance).toFixed(3) + ' 米',
      data.distance_violations,
      data.winner === 'draw' ? '平局' : carName(data.winner) + '获胜',
    ];
    for (const value of cells) {
      const cell = document.createElement('td');
      cell.textContent = String(value);
      row.append(cell);
    }
    body.append(row);
  }
}

function renderComparison() {
  if (!comparison || activeView !== 'compare') return;
  const data = comparison[compareCase];
  const index = Math.max(0, Math.min(data.states.length - 1, Math.floor(comparePosition)));
  const state = data.states[index];
  if (lastCompareFrame !== index || compareCanvas.width !== Math.round(compareCanvas.clientWidth * Math.min(2, devicePixelRatio || 1))) {
    drawBattle(compareCanvas, data.states, index, 2.18);
    lastCompareFrame = index;
  }
  const visible = data.events.filter(e => e.time <= state.t);
  $('compareShots').textContent = visible.filter(e => e.event === 'shot').length;
  $('compareBlocks').textContent = visible.filter(e => e.event === 'armor_block').length;
  $('compareHits').textContent = visible.filter(e => e.event === 'rear_hit').length;
  $('compareSpacing').textContent = Number(data.min_center_distance).toFixed(3) + ' 米';
  $('compareViolations').textContent = data.distance_violations;
  $('compareMoving').textContent = Math.round(data.moving_fraction * 100) + '%';
  $('compareClock').textContent = fmt(state.t) + ' / ' + fmt(data.states.at(-1).t);
  $('compareSeek').value = index;
  const yielding = state.tactics?.safety?.yielding || [];
  const breakout = state.tactics?.breakout || [];
  $('comparePhase').textContent = yielding.length ? '安全让行' : breakout.length ? '突围换道' : '攻防机动';
  $('compareResult').textContent = data.winner === 'draw' ? '最终平局' : carName(data.winner) + '获胜';
  const roster = $('compareRoster');
  roster.replaceChildren();
  for (const name of names) {
    const item = document.createElement('div');
    item.className = 'compare-unit' + (name.startsWith('blue') ? ' blue' : '');
    const heading = document.createElement('strong');
    heading.textContent = carName(name) + '  ' + (state.hp[name] ?? 0) + '/2';
    const detail = document.createElement('small');
    detail.textContent = actionName(state.tactics?.macro_actions?.[name]);
    item.append(heading, detail);
    roster.append(item);
  }
}

function setupComparison(key) {
  if (!comparison) return;
  compareCase = key;
  comparePosition = 0;
  comparePlaying = false;
  $('compareSeek').max = comparison[key].states.length - 1;
  $('comparePlay').innerHTML = '&#9654;';
  $('comparePlay').title = '播放';
  $('comparePlay').setAttribute('aria-label', '播放');
  for (const [id, value] of [['caseA', 'jes_vs_marl'], ['caseB', 'marl_vs_jes']]) {
    $(id).classList.toggle('active', key === value);
    $(id).setAttribute('aria-pressed', String(key === value));
  }
  lastCompareFrame = -1;
  renderComparison();
}

$('caseA').onclick = () => setupComparison('jes_vs_marl');
$('caseB').onclick = () => setupComparison('marl_vs_jes');
$('comparePlay').onclick = () => {
  if (comparePosition >= comparison[compareCase].states.length - 1) comparePosition = 0;
  comparePlaying = !comparePlaying;
  $('comparePlay').innerHTML = comparePlaying ? '&#10074;&#10074;' : '&#9654;';
  $('comparePlay').title = comparePlaying ? '暂停' : '播放';
  $('comparePlay').setAttribute('aria-label', comparePlaying ? '暂停' : '播放');
};
$('compareReset').onclick = () => setupComparison(compareCase);
$('compareHit').onclick = () => {
  const hit = comparison[compareCase].events.find(e => e.event === 'rear_hit');
  if (!hit) return;
  const states = comparison[compareCase].states;
  let lo = 0, hi = states.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (states[mid].t < hit.time) lo = mid + 1;
    else hi = mid;
  }
  comparePosition = lo;
  comparePlaying = false;
  $('comparePlay').innerHTML = '&#9654;';
  $('comparePlay').title = '播放';
  $('comparePlay').setAttribute('aria-label', '播放');
  renderComparison();
};
$('compareSeek').oninput = e => {
  comparePosition = Number(e.target.value);
  comparePlaying = false;
  $('comparePlay').innerHTML = '&#9654;';
  $('comparePlay').title = '播放';
  $('comparePlay').setAttribute('aria-label', '播放');
  renderComparison();
};

function tacticsTick(now) {
  if (activeView === 'live' && liveMode === 'map') {
    const frame = frameAtVideoTime(videos.overview.currentTime || 0);
    const state = stateAt(stamps[frame].simulation_time_s);
    const index = match.states.indexOf(state);
    if (index !== lastRealFrame || realCanvas.width !== Math.round(realCanvas.clientWidth * Math.min(2, devicePixelRatio || 1))) {
      drawBattle(realCanvas, match.states, index, requiredGap);
      lastRealFrame = index;
    }
  }
  if (activeView === 'compare' && comparison) {
    if (previousCompareTime && comparePlaying) {
      const end = comparison[compareCase].states.length - 1;
      comparePosition = Math.min(end, comparePosition + (now - previousCompareTime) / 1000 * 10 * Number($('compareSpeed').value));
      if (comparePosition >= end) {
        comparePlaying = false;
        $('comparePlay').innerHTML = '&#9654;';
        $('comparePlay').title = '播放';
        $('comparePlay').setAttribute('aria-label', '播放');
      }
    }
    renderComparison();
  }
  previousCompareTime = now;
  requestAnimationFrame(tacticsTick);
}

renderComparisonTable();
if (comparison) setupComparison(compareCase);
requestAnimationFrame(tacticsTick);
