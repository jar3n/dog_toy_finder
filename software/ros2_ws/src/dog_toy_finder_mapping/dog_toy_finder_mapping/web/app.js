// Dependency-free top-down map viewer. This intentionally uses Canvas2D only:
// no WebGL, no module imports, and no Three.js. The grid, probability ramp,
// obstacle provenance, and robot marker all render with plain canvas calls.
(() => {
  'use strict';

  const info = document.getElementById('info');
  const canvas = document.createElement('canvas');
  canvas.id = 'map-canvas';
  document.body.insertBefore(canvas, document.body.firstChild);
  const ctx = canvas.getContext('2d');
  if (!ctx) {
    info.textContent = 'This browser does not support Canvas2D';
    return;
  }

  addEventListener('error', event => {
    info.textContent = `Viewer error: ${event.message}`;
  });
  addEventListener('unhandledrejection', event => {
    info.textContent = `Viewer error: ${event.reason}`;
  });

  const DEFAULT_MAP = {
    stamp: 0.0,
    waiting: true,
    resolution: 0.05,
    width: 200,
    height: 200,
    origin: { x: -5.0, y: -5.0 },
    data: new Array(200 * 200).fill(-1),
  };
  const DEFAULT_SOURCES = {
    version: 0,
    waiting: true,
    data: new Array(200 * 200).fill(0),
  };
  const DEFAULT_SEARCHED = {
    version: 0,
    waiting: true,
    data: new Array(200 * 200).fill(0),
  };

  // /map_sources labels. /map itself is a full occupancy probability:
  // -1 unknown, 0 certain free, 1..99 probable free, 100 definite occupied.
  const SOURCE_LAYERS = [
    { key: 'toy', value: 60, color: '#22bb66' },
    { key: 'vision', value: 70, color: '#3377dd' },
    { key: 'depth', value: 75, color: '#9944cc' },
    { key: 'both', value: 85, color: '#ffaa22' },
    { key: 'ir', value: 100, color: '#cc3333' },
  ];
  const SOURCE_COLORS = new Map(
    SOURCE_LAYERS.map(layer => [layer.value, layer.color]));

  // Bright blue means highly probable free space; dark blue means the 10%
  // free floor. Occupancy 0 (certain free) is drawn white separately.
  function probabilityColor(occupancy) {
    const t = Math.max(0, Math.min(1, (occupancy - 1) / 98));
    const free = 1 - t;
    const red = Math.round(20 + 30 * free);
    const green = Math.round(60 + 160 * free);
    const blue = Math.round(140 + 115 * free);
    return `rgb(${red},${green},${blue})`;
  }

  let map = DEFAULT_MAP;
  let sources = DEFAULT_SOURCES;
  let searched = DEFAULT_SEARCHED;
  let path = { points: [] };
  let toys = [];
  let frontier = null;
  let robot = { stamp: 0.0, waiting: true, x: 0.0, y: 0.0, yaw: 0.0 };
  let zoom = 1.0;
  let panX = 0;
  let panY = 0;
  let dragging = false;
  let lastX = 0;
  let lastY = 0;
  let lastStateKey = '';
  let polling = false;
  let lastPoll = 0;
  const POLL_MS = 300;

  function transform() {
    const mapW = map.width * map.resolution;
    const mapH = map.height * map.resolution;
    const usableW = Math.max(1, innerWidth - 40);
    const usableH = Math.max(1, innerHeight - 90);
    const base = Math.min(usableW / mapW, usableH / mapH);
    const scale = base * zoom;
    return {
      scale,
      cx: innerWidth / 2 + panX,
      cy: innerHeight / 2 + panY,
      centerX: map.origin.x + mapW / 2,
      centerY: map.origin.y + mapH / 2,
    };
  }

  function worldToScreen(x, y, t) {
    return [t.cx + (x - t.centerX) * t.scale,
            t.cy - (y - t.centerY) * t.scale];
  }

  function drawRobot(t) {
    const [sx, sy] = worldToScreen(robot.x, robot.y, t);
    const radius = Math.max(6, Math.min(16, t.scale * 0.07));
    ctx.fillStyle = '#ff33cc';
    ctx.beginPath();
    ctx.arc(sx, sy, radius, 0, 2 * Math.PI);
    ctx.fill();

    // ROS yaw is CCW from +X; canvas Y points down, so screen Y is -sin(yaw).
    const dx = Math.cos(robot.yaw || 0);
    const dy = -Math.sin(robot.yaw || 0);
    const tipX = sx + dx * radius * 2.4;
    const tipY = sy + dy * radius * 2.4;
    ctx.strokeStyle = '#ff33cc';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.lineTo(tipX, tipY);
    ctx.stroke();

    const angle = Math.atan2(tipY - sy, tipX - sx);
    const head = radius * 0.9;
    ctx.beginPath();
    ctx.moveTo(tipX, tipY);
    ctx.lineTo(tipX - head * Math.cos(angle - 0.5),
               tipY - head * Math.sin(angle - 0.5));
    ctx.lineTo(tipX - head * Math.cos(angle + 0.5),
               tipY - head * Math.sin(angle + 0.5));
    ctx.closePath();
    ctx.fill();
  }

  function drawFrontier(t) {
    if (!frontier) return;
    const [sx, sy] = worldToScreen(frontier.x, frontier.y, t);
    const radius = Math.max(8, Math.min(18, t.scale * 0.10));
    ctx.strokeStyle = '#ff9f1c';
    ctx.fillStyle = 'rgba(255, 159, 28, 0.22)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(sx, sy, radius, 0, 2 * Math.PI);
    ctx.fill();
    ctx.stroke();

    // Crosshair so the target stays visible on top of bright map cells.
    ctx.beginPath();
    ctx.moveTo(sx - radius - 5, sy);
    ctx.lineTo(sx + radius + 5, sy);
    ctx.moveTo(sx, sy - radius - 5);
    ctx.lineTo(sx, sy + radius + 5);
    ctx.stroke();
  }

  function updateInfo(counts) {
    const waiting = map.waiting ? '  ·  waiting for /map' : '';
    const robotText = robot
      ? `  ·  robot (${robot.x.toFixed(2)}, ${robot.y.toFixed(2)}) `
        + `${Math.round((robot.yaw || 0) * 180 / Math.PI)}\u00b0`
      : '';
    info.textContent = `Map ${map.width}\u00d7${map.height} @ ${map.resolution} m/cell`
      + `  \u00b7  certain-free ${counts.certain}`
      + `  \u00b7  probable ${counts.probable}`
      + `  \u00b7  IR ${counts.ir}`
      + `  \u00b7  vision ${counts.vision}`
      + `  \u00b7  depth ${counts.depth}`
      + `  \u00b7  agreement ${counts.both}`
      + `  \u00b7  toy cells ${counts.toy}`
      + `  \u00b7  toys ${toys.length}`
      + `  \u00b7  checked no toy ${counts.searched}`
      + (frontier
        ? `  \u00b7  frontier (${frontier.x.toFixed(2)}, `
          + `${frontier.y.toFixed(2)})`
        : '')
      + robotText + waiting;
  }

  function draw() {
    ctx.fillStyle = '#111111';
    ctx.fillRect(0, 0, innerWidth, innerHeight);

    const t = transform();
    const cell = map.resolution * t.scale;
    const [left, bottom] = worldToScreen(map.origin.x, map.origin.y, t);
    const [right, top] = worldToScreen(
      map.origin.x + map.width * map.resolution,
      map.origin.y + map.height * map.resolution, t);

    ctx.fillStyle = '#242424';
    ctx.fillRect(left, top, right - left, bottom - top);

    const data = map.data || [];
    const sourceData = sources.data || [];
    const searchedData = searched.data || [];
    const counts = {
      certain: 0, probable: 0, ir: 0, vision: 0, depth: 0, both: 0, toy: 0,
      searched: 0,
    };
    const size = Math.ceil(cell) + 0.5;
    for (let r = 0; r < map.height; r++) {
      for (let c = 0; c < map.width; c++) {
        const index = r * map.width + c;
        const value = data[index];
        const source = sourceData[index] || 0;
        let color = null;
        if (value === undefined || value === -1) {
          color = null;
        } else if (value === 100) {
          color = SOURCE_COLORS.get(source) || '#cc3333';
          const layer = SOURCE_LAYERS.find(item => item.value === source);
          if (layer) counts[layer.key]++;
        } else if (value === 0) {
          color = '#e8e8e8';
          counts.certain++;
        } else if (value > 0 && value <= 99) {
          color = probabilityColor(value);
          counts.probable++;
        }
        // Map row 0 is the lowest world Y. Canvas Y grows downward, so invert
        // the row before drawing; otherwise obstacles appear mirrored across
        // the robot's left/right axis.
        const x = left + c * cell;
        const y = bottom - (r + 1) * cell;
        if (color) {
          ctx.fillStyle = color;
          ctx.fillRect(x, y, size, size);
        }
        // A translucent orange wash marks squares a toy check observed and
        // found empty. It is drawn over the occupancy/source colour so that
        // the underlying shading is still visible.
        if (searchedData[index]) {
          ctx.fillStyle = 'rgba(255, 140, 0, 0.38)';
          ctx.fillRect(x, y, size, size);
          counts.searched++;
        }
      }
    }

    // Grid lines; coarsen when cells get too small to see individually.
    const step = Math.max(1, Math.ceil(8 / cell));
    ctx.beginPath();
    for (let c = 0; c <= map.width; c += step) {
      const x = left + c * cell;
      ctx.moveTo(x, top);
      ctx.lineTo(x, bottom);
    }
    for (let r = 0; r <= map.height; r += step) {
      const y = top + r * cell;
      ctx.moveTo(left, y);
      ctx.lineTo(right, y);
    }
    ctx.strokeStyle = 'rgba(150, 150, 150, 0.45)';
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.strokeStyle = 'rgba(220, 220, 220, 0.75)';
    ctx.strokeRect(left, top, right - left, bottom - top);

    if (path.points && path.points.length) {
      ctx.beginPath();
      path.points.forEach((point, i) => {
        const [x, y] = worldToScreen(point.x, point.y, t);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.strokeStyle = '#3366ff';
      ctx.lineWidth = 2;
      ctx.stroke();
    }

    toys.forEach(toy => {
      const [x, y] = worldToScreen(toy.x, toy.y, t);
      ctx.fillStyle = '#99ffbb';
      ctx.beginPath();
      ctx.arc(x, y, Math.max(4, Math.min(10, cell * 1.5)), 0, 2 * Math.PI);
      ctx.fill();
    });

    drawFrontier(t);
    drawRobot(t);
    updateInfo(counts);
  }

  function resizeCanvas() {
    const dpr = Math.max(1, window.devicePixelRatio || 1);
    canvas.width = Math.max(1, Math.floor(innerWidth * dpr));
    canvas.height = Math.max(1, Math.floor(innerHeight * dpr));
    canvas.style.width = `${innerWidth}px`;
    canvas.style.height = `${innerHeight}px`;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw();
  }

  async function fetchJSON(url) {
    const response = await fetch(url, { cache: 'no-store' });
    if (!response.ok) return null;
    return response.json();
  }

  async function poll() {
    if (polling || nowTooSoon()) return;
    polling = true;
    lastPoll = performance.now();
    try {
      const [nextMap, nextSources, nextSearched, nextPath, nextToys,
        nextFrontier, nextRobot] = await Promise.all([
          fetchJSON('/map.json'),
          fetchJSON('/sources.json'),
          fetchJSON('/searched.json'),
          fetchJSON('/path.json'),
          fetchJSON('/toys.json'),
          fetchJSON('/frontier.json'),
          fetchJSON('/robot.json'),
        ]);
      if (!nextMap) {
        info.textContent = 'Map server unreachable; retrying\u2026';
        return;
      }
      map = nextMap;
      sources = (nextSources && nextSources.data) ? nextSources : DEFAULT_SOURCES;
      searched = (nextSearched && nextSearched.data)
        ? nextSearched : DEFAULT_SEARCHED;
      path = nextPath || { points: [] };
      toys = (nextToys && nextToys.toys) || [];
      frontier = (nextFrontier && nextFrontier.frontier) || null;
      robot = nextRobot || robot;

      const last = path.points.length ? path.points[path.points.length - 1] : null;
      const key = [
        Number(map.stamp || 0).toFixed(3),
        map.waiting ? 'waiting' : 'live',
        Number(sources.version || 0),
        Number(searched.version || 0),
        path.points.length,
        last ? `${last.x.toFixed(3)},${last.y.toFixed(3)}` : '',
        toys.length,
        frontier ? `${frontier.x.toFixed(3)},${frontier.y.toFixed(3)}` : '',
        robot.x.toFixed(3), robot.y.toFixed(3),
        Number(robot.yaw || 0).toFixed(3),
      ].join('|');
      if (key !== lastStateKey) {
        lastStateKey = key;
        draw();
      }
    } catch (error) {
      info.textContent = `Map server unreachable; retrying\u2026 (${error.message})`;
    } finally {
      polling = false;
    }
  }

  function nowTooSoon() {
    return performance.now() - lastPoll < POLL_MS;
  }

  canvas.addEventListener('pointerdown', event => {
    dragging = true;
    lastX = event.clientX;
    lastY = event.clientY;
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener('pointermove', event => {
    if (!dragging) return;
    panX += event.clientX - lastX;
    panY += event.clientY - lastY;
    lastX = event.clientX;
    lastY = event.clientY;
    draw();
  });
  canvas.addEventListener('pointerup', () => { dragging = false; });
  canvas.addEventListener('pointercancel', () => { dragging = false; });
  canvas.addEventListener('wheel', event => {
    event.preventDefault();
    const factor = event.deltaY < 0 ? 1.15 : 1 / 1.15;
    zoom = Math.max(0.25, Math.min(20, zoom * factor));
    draw();
  }, { passive: false });

  document.getElementById('save').addEventListener('click', () => {
    const link = document.createElement('a');
    link.href = canvas.toDataURL('image/png');
    const now = new Date();
    const pad = n => String(n).padStart(2, '0');
    const stamp = `${now.getFullYear()}${pad(now.getMonth() + 1)}`
      + `${pad(now.getDate())}-${pad(now.getHours())}${pad(now.getMinutes())}`
      + `${pad(now.getSeconds())}`;
    link.download = `dog-toy-map-${stamp}.png`;
    document.body.appendChild(link);
    link.click();
    link.remove();
  });
  document.getElementById('reset').addEventListener('click', () => {
    zoom = 1.0;
    panX = 0;
    panY = 0;
    draw();
  });
  addEventListener('resize', resizeCanvas);

  resizeCanvas();
  poll();
  setInterval(poll, POLL_MS);
})();
