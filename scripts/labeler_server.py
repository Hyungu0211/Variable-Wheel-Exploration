#!/usr/bin/env python3
"""
배관 탐사 로봇 v5 — 초고속 로컬 YOLO 라벨러 (연속 주행 프레임 특화).
브라우저에서 http://127.0.0.1:8765 접속.
"""

import json
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse, parse_qs

WORK_ROOT = Path(r"c:\Users\qsxdr\capstone_robot\yolo_data\work")
IMG_DIR = WORK_ROOT / "images"
LBL_DIR = WORK_ROOT / "labels"
DONE_PATH = WORK_ROOT / "done.json"
META_PATH = WORK_ROOT / "meta.json"
CLASSES_PATH = WORK_ROOT / "classes.txt"


def load_classes():
    if CLASSES_PATH.exists():
        lines = [x.strip() for x in CLASSES_PATH.read_text(encoding="utf-8").splitlines() if x.strip()]
        if lines:
            return lines
    return ["tape", "bolt", "hole"]


def load_done():
    if DONE_PATH.exists():
        try:
            return set(json.loads(DONE_PATH.read_text(encoding="utf-8")))
        except Exception:
            pass
    return set()


def save_done(done_set):
    DONE_PATH.write_text(json.dumps(sorted(done_set), ensure_ascii=False, indent=2), encoding="utf-8")


def load_meta():
    if META_PATH.exists():
        try:
            return json.loads(META_PATH.read_text(encoding="utf-8"))
        except Exception:
            pass
    return {}


def read_boxes(stem):
    p = LBL_DIR / f"{stem}.txt"
    boxes = []
    if not p.exists():
        return boxes
    for line in p.read_text(encoding="utf-8").splitlines():
        parts = line.strip().split()
        if len(parts) >= 5:
            try:
                cls = int(parts[0])
                cx, cy, w, h = map(float, parts[1:5])
                boxes.append({"cls": cls, "cx": cx, "cy": cy, "w": w, "h": h})
            except Exception:
                pass
    return boxes


def write_boxes(stem, boxes):
    p = LBL_DIR / f"{stem}.txt"
    lines = []
    for b in boxes:
        cls = int(b["cls"])
        cx = max(0.0, min(1.0, float(b["cx"])))
        cy = max(0.0, min(1.0, float(b["cy"])))
        w = max(0.002, min(1.0, float(b["w"])))
        h = max(0.002, min(1.0, float(b["h"])))
        lines.append(f"{cls} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}")
    p.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")


HTML = """<!doctype html>
<html lang="ko">
<head>
<meta charset="utf-8">
<title>배관 결함 YOLO 초고속 라벨러</title>
<style>
  * { box-sizing:border-box; }
  body { margin:0; background:#12151c; color:#e2e8f0; font-family:'Malgun Gothic',sans-serif; user-select:none; }
  .top { display:flex; align-items:center; gap:10px; padding:10px 14px; background:#1b202b; border-bottom:1px solid #2d3748; flex-wrap:wrap; }
  .top h1 { margin:0; font-size:16px; color:#38bdf8; }
  .pill { background:#0f172a; border:1px solid #334155; padding:4px 10px; border-radius:6px; font-size:13px; font-family:Consolas,monospace; }
  .main { display:flex; height:calc(100vh - 54px); }
  .stage-wrap { flex:1; overflow:auto; display:flex; align-items:center; justify-content:center; background:#0b0e14; position:relative; }
  canvas { border:2px solid #334155; cursor:crosshair; background:#000; display:block; }
  .side { width:320px; background:#1b202b; border-left:1px solid #2d3748; padding:12px; overflow-y:auto; display:flex; flex-direction:column; gap:10px; }
  h3 { margin:4px 0; font-size:13px; color:#94a3b8; border-top:1px solid #2d3748; padding-top:8px; }
  h3:first-child { border-top:none; padding-top:0; }
  .row { display:flex; gap:6px; align-items:center; }
  button { padding:8px 10px; border:none; border-radius:6px; background:#2d3748; color:#fff; font-weight:bold; font-size:13px; cursor:pointer; }
  button:hover { background:#3b495e; }
  button.primary { background:#0284c7; }
  button.primary:hover { background:#0369a1; }
  button.green { background:#15803d; }
  button.green:hover { background:#166534; }
  button.danger { background:#b91c1c; }
  .cls-btn { flex:1; border:2px solid transparent; padding:10px 6px; }
  .cls-btn.active { border-color:#fff; transform:scale(1.03); }
  select { background:#0f172a; color:#fff; border:1px solid #475569; border-radius:6px; padding:6px 8px; font-size:13px; }
  .box-list { max-height:170px; overflow-y:auto; background:#0f172a; border:1px solid #334155; border-radius:6px; padding:4px; font-size:12px; font-family:Consolas,monospace; }
  .box-item { display:flex; justify-content:space-between; align-items:center; padding:4px 6px; border-radius:4px; cursor:pointer; }
  .box-item.sel { background:#1e3a5f; }
  .box-item button { padding:2px 6px; font-size:11px; background:#7f1d1d; }
  .keys { font-size:12px; color:#cbd5e1; line-height:1.65; background:#0f172a; padding:8px 10px; border-radius:6px; }
  .keys b { color:#38bdf8; }
  .status-ok { color:#4ade80; font-weight:bold; }
  .status-todo { color:#fbbf24; font-weight:bold; }
  label.chk { display:flex; align-items:center; gap:6px; font-size:13px; cursor:pointer; }
</style>
</head>
<body>
<div class="top">
  <h1>배관 결함 YOLO 라벨러</h1>
  <select id="filterSel" onchange="applyFilter(); this.blur();">
    <option value="defect_all" selected>결함 전체</option>
    <option value="defect_todo">결함 미완료만</option>
    <option value="stride5">빠른 1차 학습용 (5장 간격 ~60장)</option>
    <option value="defect_done">결함 완료만</option>
    <option value="all">정상 포함 전체</option>
  </select>
  <span class="pill" id="progPill">0 / 0</span>
  <span class="pill" id="namePill">-</span>
  <span class="pill" id="metaPill">ToF: -</span>
  <span style="flex:1;"></span>
  <button onclick="setZoom(1)">1x</button>
  <button onclick="setZoom(1.4)">1.4x</button>
  <button onclick="setZoom(1.8)">1.8x</button>
</div>

<div class="main">
  <div class="stage-wrap" id="stageWrap">
    <canvas id="cv" width="800" height="600"></canvas>
  </div>
  <div class="side">
    <h3>클래스 선택 (숫자키 1 / 2 / 3)</h3>
    <div class="row" id="clsRow"></div>

    <h3>이동 & 연속 복사</h3>
    <div class="row">
      <button style="flex:1;" onclick="go(-1)">← 이전 (A)</button>
      <button style="flex:1;" class="primary" onclick="go(1)">저장+다음 (D) →</button>
    </div>
    <div class="row">
      <button style="flex:1;" class="green" onclick="copyPrevBoxes()">F: 직전 사진 박스 복사</button>
    </div>
    <div class="row">
      <button style="flex:1;" onclick="markEmptyAndNext()">X: 결함 없음(빈 라벨) & 다음</button>
    </div>
    <label class="chk">
      <input type="checkbox" id="autoCopyChk" onchange="this.blur()">
      미완료 사진 넘길 때 직전 박스 자동 복사
    </label>

    <h3>현재 사진 박스 (<span id="boxCnt">0</span>개)</h3>
    <div class="box-list" id="boxList"></div>
    <div class="row">
      <button style="flex:1;" onclick="undo()">Z: 실행취소</button>
      <button style="flex:1;" class="danger" onclick="clearBoxes()">전체 지우기</button>
    </div>

    <h3>단축키 안내</h3>
    <div class="keys">
      • <b>드래그</b>: 새 박스 그리기<br>
      • <b>박스 안 드래그</b>: 위치 이동<br>
      • <b>모서리 네모 드래그</b>: 크기 조절<br>
      • <b>1 / 2 / 3</b>: tape / bolt / hole (선택 박스 변경)<br>
      • <b>F</b>: 직전 프레임 박스 그대로 복사<br>
      • <b>D / →</b>: 저장 + 다음 &nbsp;|&nbsp; <b>A / ←</b>: 이전<br>
      • <b>X</b>: 결함 없음 확정 + 다음<br>
      • <b>Del / 우클릭</b>: 선택 박스 삭제 &nbsp;|&nbsp; <b>Z</b>: 취소
    </div>
    <div id="saveMsg" style="font-size:12px;color:#4ade80;min-height:18px;"></div>
  </div>
</div>

<script>
const COLORS = ['#f97316', '#38bdf8', '#22c55e', '#e879f9', '#facc15'];
const IMG_W = 800, IMG_H = 600;
let classes = ['tape', 'bolt', 'hole'];
let allItems = [];
let viewItems = [];
let curIdx = 0;
let curCls = 0;
let boxes = [];
let undoStack = [];
let selIdx = -1;
let zoom = 1.0;
let imgObj = new Image();
let imgReady = false;
let lastSavedBoxes = [];
let lastSession = null;

// interaction state
let mode = null; // 'draw', 'move', 'resize'
let resizeCorner = null; // 'tl','tr','bl','br'
let startPt = null;
let origBox = null;
let drawRect = null;

const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');

async function init() {
  const r = await fetch('/api/list');
  const d = await r.json();
  classes = d.classes;
  allItems = d.items;
  buildClassButtons();
  applyFilter();
}

function buildClassButtons() {
  const row = document.getElementById('clsRow');
  row.innerHTML = '';
  classes.forEach((name, i) => {
    const b = document.createElement('button');
    b.className = 'cls-btn' + (i === curCls ? ' active' : '');
    b.style.background = COLORS[i % COLORS.length];
    b.style.color = '#000';
    b.textContent = `${i+1}: ${name}`;
    b.onclick = () => selectClass(i);
    b.id = 'clsBtn' + i;
    row.appendChild(b);
  });
}

function selectClass(i) {
  if (i < 0 || i >= classes.length) return;
  curCls = i;
  classes.forEach((_, idx) => {
    const el = document.getElementById('clsBtn' + idx);
    if (el) el.classList.toggle('active', idx === curCls);
  });
  if (selIdx >= 0 && selIdx < boxes.length) {
    pushUndo();
    boxes[selIdx].cls = curCls;
    render();
    renderBoxList();
  }
}

function applyFilter() {
  const f = document.getElementById('filterSel').value;
  const defects = allItems.filter(x => !x.is_normal);
  if (f === 'defect_all') viewItems = defects;
  else if (f === 'defect_todo') viewItems = defects.filter(x => !x.done);
  else if (f === 'defect_done') viewItems = defects.filter(x => x.done);
  else if (f === 'stride5') viewItems = defects.filter((_, idx) => idx % 5 === 0);
  else viewItems = allItems.slice();
  curIdx = 0;
  loadCurrent(false);
}

function setZoom(z) {
  zoom = z;
  cv.width = Math.round(IMG_W * zoom);
  cv.height = Math.round(IMG_H * zoom);
  render();
}

async function loadCurrent(allowAutoCopy) {
  updateTopBar();
  if (viewItems.length === 0) {
    boxes = [];
    selIdx = -1;
    imgReady = false;
    ctx.clearRect(0, 0, cv.width, cv.height);
    ctx.fillStyle = '#94a3b8';
    ctx.font = '20px Malgun Gothic';
    ctx.fillText('표시할 이미지가 없습니다 (필터를 변경해 보세요)', 120, 300);
    renderBoxList();
    return;
  }
  const it = viewItems[curIdx];
  const r = await fetch('/api/item?stem=' + encodeURIComponent(it.stem));
  const d = await r.json();
  boxes = d.boxes || [];
  undoStack = [];
  selIdx = boxes.length > 0 ? 0 : -1;

  if (allowAutoCopy && document.getElementById('autoCopyChk').checked && !it.done && boxes.length === 0 && lastSavedBoxes.length > 0 && lastSession === it.session) {
    boxes = lastSavedBoxes.map(b => ({...b}));
    selIdx = 0;
    document.getElementById('saveMsg').textContent = '직전 사진 박스 자동 복사됨 (위치만 조정하세요)';
  }

  imgReady = false;
  imgObj = new Image();
  imgObj.onload = () => { imgReady = true; render(); };
  imgObj.src = '/image/' + encodeURIComponent(it.stem) + '.jpg';
  renderBoxList();
  updateTopBar();
}

function updateTopBar() {
  const defTotal = allItems.filter(x => !x.is_normal).length;
  const defDone = allItems.filter(x => !x.is_normal && x.done).length;
  const pill = document.getElementById('progPill');
  pill.innerHTML = `현재 ${viewItems.length ? (curIdx+1) : 0}/${viewItems.length} | 결함 완료 <span class="status-ok">${defDone}/${defTotal}</span>`;
  if (viewItems.length > 0) {
    const it = viewItems[curIdx];
    document.getElementById('namePill').innerHTML = `${it.stem} ${it.done ? '<span class="status-ok">[완료]</span>' : '<span class="status-todo">[미완료]</span>'}`;
    document.getElementById('metaPill').textContent = `ToF: ${it.tof_mm || '-'}mm | Roll: ${it.roll_deg || '-'}°`;
  }
}

function toPx(b) {
  const x = (b.cx - b.w / 2) * cv.width;
  const y = (b.cy - b.h / 2) * cv.height;
  const w = b.w * cv.width;
  const h = b.h * cv.height;
  return {x, y, w, h};
}

function fromPx(x, y, w, h) {
  if (w < 0) { x += w; w = -w; }
  if (h < 0) { y += h; h = -h; }
  x = Math.max(0, Math.min(cv.width, x));
  y = Math.max(0, Math.min(cv.height, y));
  w = Math.max(4, Math.min(cv.width - x, w));
  h = Math.max(4, Math.min(cv.height - y, h));
  return {
    cx: (x + w / 2) / cv.width,
    cy: (y + h / 2) / cv.height,
    w: w / cv.width,
    h: h / cv.height
  };
}

function render() {
  ctx.clearRect(0, 0, cv.width, cv.height);
  if (imgReady) ctx.drawImage(imgObj, 0, 0, cv.width, cv.height);
  boxes.forEach((b, idx) => {
    const {x, y, w, h} = toPx(b);
    const col = COLORS[b.cls % COLORS.length];
    const isSel = idx === selIdx;
    ctx.strokeStyle = col;
    ctx.lineWidth = isSel ? 3 : 2;
    ctx.strokeRect(x, y, w, h);
    ctx.fillStyle = col + (isSel ? '33' : '1a');
    ctx.fillRect(x, y, w, h);
    const label = `${b.cls+1}:${classes[b.cls] || b.cls}`;
    ctx.font = 'bold 13px Consolas, sans-serif';
    const tw = ctx.measureText(label).width + 8;
    const ly = y >= 18 ? y - 18 : y + 2;
    ctx.fillStyle = col;
    ctx.fillRect(x, ly, tw, 17);
    ctx.fillStyle = '#000';
    ctx.fillText(label, x + 4, ly + 13);
    if (isSel) {
      const hs = 8;
      ctx.fillStyle = '#fff';
      ctx.strokeStyle = '#000';
      ctx.lineWidth = 1;
      [[x,y],[x+w,y],[x,y+h],[x+w,y+h]].forEach(([hx,hy]) => {
        ctx.fillRect(hx - hs/2, hy - hs/2, hs, hs);
        ctx.strokeRect(hx - hs/2, hy - hs/2, hs, hs);
      });
    }
  });
  if (drawRect) {
    const col = COLORS[curCls % COLORS.length];
    ctx.strokeStyle = col;
    ctx.lineWidth = 2;
    ctx.setLineDash([5, 4]);
    ctx.strokeRect(drawRect.x, drawRect.y, drawRect.w, drawRect.h);
    ctx.setLineDash([]);
  }
}

function renderBoxList() {
  document.getElementById('boxCnt').textContent = boxes.length;
  const list = document.getElementById('boxList');
  list.innerHTML = '';
  boxes.forEach((b, i) => {
    const div = document.createElement('div');
    div.className = 'box-item' + (i === selIdx ? ' sel' : '');
    div.onclick = () => { selIdx = i; render(); renderBoxList(); };
    const col = COLORS[b.cls % COLORS.length];
    div.innerHTML = `<span><b style="color:${col}">■</b> ${classes[b.cls]} (${Math.round(b.w*IMG_W)}x${Math.round(b.h*IMG_H)})</span>`;
    const del = document.createElement('button');
    del.textContent = '삭제';
    del.onclick = (e) => { e.stopPropagation(); deleteBox(i); };
    div.appendChild(del);
    list.appendChild(div);
  });
}

function pushUndo() {
  undoStack.push(boxes.map(b => ({...b})));
  if (undoStack.length > 30) undoStack.shift();
}

function undo() {
  if (undoStack.length === 0) return;
  boxes = undoStack.pop();
  selIdx = boxes.length > 0 ? Math.min(selIdx, boxes.length - 1) : -1;
  render();
  renderBoxList();
}

function deleteBox(i) {
  if (i < 0 || i >= boxes.length) return;
  pushUndo();
  boxes.splice(i, 1);
  selIdx = boxes.length > 0 ? Math.min(i, boxes.length - 1) : -1;
  render();
  renderBoxList();
}

function clearBoxes() {
  if (boxes.length === 0) return;
  pushUndo();
  boxes = [];
  selIdx = -1;
  render();
  renderBoxList();
}

function copyPrevBoxes() {
  if (lastSavedBoxes.length === 0) {
    document.getElementById('saveMsg').textContent = '복사할 직전 박스가 아직 없습니다';
    return;
  }
  pushUndo();
  boxes = lastSavedBoxes.map(b => ({...b}));
  selIdx = 0;
  render();
  renderBoxList();
  document.getElementById('saveMsg').textContent = `직전 박스 ${boxes.length}개 복사됨`;
}

function getPt(e) {
  const r = cv.getBoundingClientRect();
  return { x: e.clientX - r.left, y: e.clientY - r.top };
}

function hitCorner(pt, b) {
  const {x, y, w, h} = toPx(b);
  const thr = 10;
  const corners = {tl:[x,y], tr:[x+w,y], bl:[x,y+h], br:[x+w,y+h]};
  for (const [k, [cx, cy]] of Object.entries(corners)) {
    if (Math.abs(pt.x - cx) <= thr && Math.abs(pt.y - cy) <= thr) return k;
  }
  return null;
}

function hitBox(pt) {
  // Check selected box first
  if (selIdx >= 0 && selIdx < boxes.length) {
    const c = hitCorner(pt, boxes[selIdx]);
    if (c) return { idx: selIdx, corner: c };
  }
  for (let i = boxes.length - 1; i >= 0; i--) {
    const c = hitCorner(pt, boxes[i]);
    if (c) return { idx: i, corner: c };
    const {x, y, w, h} = toPx(boxes[i]);
    if (pt.x >= x && pt.x <= x + w && pt.y >= y && pt.y <= y + h) {
      return { idx: i, corner: null };
    }
  }
  return null;
}

cv.addEventListener('contextmenu', e => {
  e.preventDefault();
  const hit = hitBox(getPt(e));
  if (hit) deleteBox(hit.idx);
});

cv.addEventListener('mousedown', e => {
  if (e.button !== 0 || !imgReady) return;
  const pt = getPt(e);
  const hit = hitBox(pt);
  if (hit) {
    selIdx = hit.idx;
    pushUndo();
    origBox = toPx(boxes[selIdx]);
    startPt = pt;
    if (hit.corner) {
      mode = 'resize';
      resizeCorner = hit.corner;
    } else {
      mode = 'move';
    }
    render();
    renderBoxList();
  } else {
    mode = 'draw';
    startPt = pt;
    drawRect = { x: pt.x, y: pt.y, w: 0, h: 0 };
    selIdx = -1;
    render();
    renderBoxList();
  }
});

window.addEventListener('mousemove', e => {
  if (!mode) return;
  const pt = getPt(e);
  if (mode === 'draw') {
    drawRect.w = pt.x - startPt.x;
    drawRect.h = pt.y - startPt.y;
    render();
  } else if (mode === 'move' && selIdx >= 0) {
    const dx = pt.x - startPt.x;
    const dy = pt.y - startPt.y;
    const nb = fromPx(origBox.x + dx, origBox.y + dy, origBox.w, origBox.h);
    boxes[selIdx] = { cls: boxes[selIdx].cls, ...nb };
    render();
  } else if (mode === 'resize' && selIdx >= 0) {
    let x1 = origBox.x, y1 = origBox.y, x2 = origBox.x + origBox.w, y2 = origBox.y + origBox.h;
    if (resizeCorner.includes('l')) x1 = pt.x;
    if (resizeCorner.includes('r')) x2 = pt.x;
    if (resizeCorner.includes('t')) y1 = pt.y;
    if (resizeCorner.includes('b')) y2 = pt.y;
    const nb = fromPx(x1, y1, x2 - x1, y2 - y1);
    boxes[selIdx] = { cls: boxes[selIdx].cls, ...nb };
    render();
  }
});

window.addEventListener('mouseup', () => {
  if (!mode) return;
  if (mode === 'draw' && drawRect) {
    if (Math.abs(drawRect.w) >= 6 && Math.abs(drawRect.h) >= 6) {
      pushUndo();
      const nb = fromPx(drawRect.x, drawRect.y, drawRect.w, drawRect.h);
      boxes.push({ cls: curCls, ...nb });
      selIdx = boxes.length - 1;
    }
    drawRect = null;
  }
  mode = null;
  render();
  renderBoxList();
});

async function saveCurrent(markDone) {
  if (viewItems.length === 0) return;
  const it = viewItems[curIdx];
  const shouldDone = markDone || boxes.length > 0;
  const r = await fetch('/api/save', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({ stem: it.stem, boxes, mark_done: shouldDone })
  });
  const d = await r.json();
  if (d.ok) {
    it.done = d.done;
    const orig = allItems.find(x => x.stem === it.stem);
    if (orig) orig.done = d.done;
    if (boxes.length > 0) {
      lastSavedBoxes = boxes.map(b => ({...b}));
      lastSession = it.session;
    }
    document.getElementById('saveMsg').textContent = `저장됨: ${it.stem} (${boxes.length}박스)`;
    updateTopBar();
  }
}

async function go(delta) {
  if (viewItems.length === 0) return;
  await saveCurrent(boxes.length > 0);
  const next = curIdx + delta;
  if (next >= 0 && next < viewItems.length) {
    curIdx = next;
    await loadCurrent(delta > 0);
  } else if (delta > 0) {
    document.getElementById('saveMsg').textContent = '마지막 사진입니다! 수고하셨습니다!';
  }
}

async function markEmptyAndNext() {
  if (viewItems.length === 0) return;
  boxes = [];
  await saveCurrent(true);
  if (curIdx + 1 < viewItems.length) {
    curIdx += 1;
    await loadCurrent(false);
  }
}

window.addEventListener('keydown', e => {
  if (e.target && ['INPUT', 'SELECT', 'TEXTAREA'].includes(e.target.tagName)) return;
  const k = e.key.toLowerCase();
  if (k === '1') selectClass(0);
  else if (k === '2') selectClass(1);
  else if (k === '3') selectClass(2);
  else if (k === 'd' || e.key === 'ArrowRight') { e.preventDefault(); go(1); }
  else if (k === 'a' || e.key === 'ArrowLeft') { e.preventDefault(); go(-1); }
  else if (k === 'f') { e.preventDefault(); copyPrevBoxes(); }
  else if (k === 'x') { e.preventDefault(); markEmptyAndNext(); }
  else if (k === 's') { e.preventDefault(); saveCurrent(true); }
  else if (k === 'z') { e.preventDefault(); undo(); }
  else if (e.key === 'Delete' || e.key === 'Backspace') {
    e.preventDefault();
    if (selIdx >= 0) deleteBox(selIdx);
  }
});

init();
</script>
</body>
</html>
"""


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _json(self, obj, code=200):
            data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            u = urlparse(self.path)
            path = u.path
            if path == "/":
                data = HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif path == "/api/list":
                done_set = load_done()
                meta = load_meta()
                items = []
                for p in sorted(IMG_DIR.glob("*.jpg")):
                    stem = p.stem
                    m = meta.get(stem, {})
                    items.append({
                        "stem": stem,
                        "session": m.get("session", ""),
                        "is_normal": bool(m.get("is_normal", stem.startswith("s0_"))),
                        "done": stem in done_set,
                        "tof_mm": m.get("tof_mm", ""),
                        "roll_deg": m.get("roll_deg", ""),
                    })
                self._json({"classes": load_classes(), "items": items})
            elif path == "/api/item":
                q = parse_qs(u.query)
                stem = (q.get("stem") or [""])[0]
                self._json({"stem": stem, "boxes": read_boxes(stem)})
            elif path.startswith("/image/"):
                fname = Path(path[len("/image/"):]).name
                fp = IMG_DIR / fname
                if not fp.exists():
                    self.send_error(404)
                    return
                data = fp.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_error(404)

        def do_POST(self):
            path = urlparse(self.path).path
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length) if length > 0 else b"{}"
            data = json.loads(body.decode("utf-8")) if body else {}
            if path == "/api/save":
                stem = Path(str(data.get("stem", ""))).name
                boxes = data.get("boxes", [])
                mark_done = bool(data.get("mark_done", False))
                write_boxes(stem, boxes)
                done_set = load_done()
                if mark_done or len(boxes) > 0:
                    done_set.add(stem)
                    save_done(done_set)
                self._json({"ok": True, "done": stem in done_set})
            else:
                self.send_error(404)

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    print(f"YOLO labeler ready on http://127.0.0.1:{port}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
