// Still renders made from Transformation_Viewer.html, so they match what the viewer shows.
// Needs Node and Playwright with Chromium (not part of requirements.txt).
//     node capture.js          (from this folder, after python viewer.py)   -> renders/*.jpg
const { chromium } = require('playwright');
const fs = require('fs'), path = require('path');
const HERE = __dirname, OUT = path.join(HERE, 'renders');
const DPR = 2;
const MODES = { rover: 0, map: 1, blockout: 2, overlay: 3 };

async function sheet(pg, file, W, H, title, cells, foot) {
  // cells: [{x, y, w, h, set, label, sub}] in CSS px on a W x H sheet
  await pg.evaluate(({ W, H, title, DPR }) => {
    const c = document.createElement('canvas'); c.width = W * DPR; c.height = H * DPR;
    const g = c.getContext('2d'); g.scale(DPR, DPR); g.fillStyle = '#f5f8f7'; g.fillRect(0, 0, W, H);
    g.fillStyle = '#e77635'; g.fillRect(24, 22, 5, 30);
    g.fillStyle = '#18302e'; g.font = '750 24px -apple-system,Segoe UI,Arial,sans-serif'; g.fillText(title[0], 40, 44);
    g.fillStyle = '#526965'; g.font = '13px -apple-system,Segoe UI,Arial,sans-serif'; g.fillText(title[1], 40, 66);
    window.__sheet = c;
  }, { W, H, title, DPR });
  for (const cell of cells) {
    const strip = cell.strip || 0;
    await pg.setViewportSize({ width: cell.w, height: cell.h - strip });
    await pg.evaluate(({ cell, DPR, strip }) => {
      viewer.set(Object.assign({ bare: true }, cell.set));
      const cv = document.getElementById('model'), g = window.__sheet.getContext('2d');
      g.setTransform(1, 0, 0, 1, 0, 0);
      g.fillStyle = '#ffffff'; g.fillRect(cell.x * DPR, cell.y * DPR, cell.w * DPR, strip * DPR);
      g.fillStyle = '#eef3f2'; g.fillRect(cell.x * DPR, (cell.y + strip) * DPR, cell.w * DPR, (cell.h - strip) * DPR);
      g.drawImage(cv, cell.x * DPR, (cell.y + strip) * DPR, cell.w * DPR, (cell.h - strip) * DPR);
      g.scale(DPR, DPR);
      if (cell.label) {
        g.fillStyle = '#105843'; g.font = '700 11px -apple-system,Segoe UI,Arial,sans-serif';
        g.fillText(cell.label.toUpperCase(), cell.x + 10, cell.y + 18);
      }
      if (cell.sub) {
        g.fillStyle = '#18302e'; g.font = '12.5px -apple-system,Segoe UI,Arial,sans-serif';
        const words = cell.sub.split(' '); let line = '', y = cell.y + 35;
        for (const w of words) {
          const t = line ? line + ' ' + w : w;
          if (g.measureText(t).width > cell.w - 20 && line) { g.fillText(line, cell.x + 10, y); line = w; y += 16; } else line = t;
        }
        if (line) g.fillText(line, cell.x + 10, y);
      }
      g.strokeStyle = '#d8e2df'; g.lineWidth = 1; g.strokeRect(cell.x + .5, cell.y + .5, cell.w - 1, cell.h - 1);
    }, { cell, DPR, strip });
  }
  if (foot) await pg.evaluate(({ foot, H }) => {
    const g = window.__sheet.getContext('2d'); g.fillStyle = '#526965'; g.font = '12px -apple-system,Segoe UI,Arial,sans-serif';
    foot.forEach((t, i) => g.fillText(t, 24, H - 14 - 17 * (foot.length - 1 - i)));
  }, { foot, H });
  const url = await pg.evaluate(() => window.__sheet.toDataURL('image/jpeg', 0.9));
  fs.writeFileSync(path.join(OUT, file), Buffer.from(url.split(',')[1], 'base64'));
  console.log('wrote', file);
}

(async () => {
  fs.mkdirSync(OUT, { recursive: true });
  const b = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const pg = await b.newPage({ viewport: { width: 600, height: 600 }, deviceScaleFactor: DPR });
  const errors = []; pg.on('pageerror', e => errors.push(String(e)));
  await pg.goto('file://' + path.join(HERE, 'Transformation_Viewer.html'));
  await pg.waitForFunction(() => window.viewer);
  const info = await pg.evaluate(() => viewer.info());
  const names = info.map(c => c.name);

  // 1. compare: robot and truck, Rover paint and part map
  const cw = 520, top = 86;
  for (const [file, mode, title] of [
    ['compare_rover.jpg', MODES.rover, 'Rover parts in their own paint; red, blue, silver and white are new block-out parts'],
    ['compare_partmap.jpg', MODES.map, 'Part map: each Rover body region has one colour; pale grey-blue parts are new (not on the Rover)']]) {
    const rows = [['Robot', { p: 0, az: 29, el: 14 }, 560], ['Robot, from behind', { p: 0, az: 205, el: 16 }, 560],
                  ['Truck', { p: 1, az: 29, el: 18, zoom: 1.7 }, 380], ['Truck, rear three-quarter', { p: 1, az: 215, el: 22, zoom: 1.7 }, 380],
                  ['Truck, side', { p: 1, az: 90, el: 0, zoom: 1.6 }, 290]];
    const cells = []; let y = top;
    for (const [lab, set, h] of rows) {
      info.forEach((c, i) => {
        const s = set.p * (c.N + 1);
        cells.push({ x: 24 + i * (cw + 10), y, w: cw, h, set: { concept: i, s, az: set.az, el: set.el, zoom: set.zoom || 1, mode, hl: false, forceHL: null, trueSize: false },
                     label: names[i], sub: lab, strip: 44 });
      });
      y += h + 10;
    }
    await sheet(pg, file, 24 * 2 + info.length * cw + (info.length - 1) * 10, y + 40, [info.map(c => c.key).join(' vs ') + ' with the real Rover parts', title], cells,
                ['Rover Mk II meshes at ×1.6 on the M0 block-out. Pieces are squeezed in X and Y to their block-out part where the print is bigger (see the viewer\'s True Rover sizes).']);
  }

  // 2. the three sequences side by side at the same fraction of the way
  {
    const fr = [0, .2, .4, .6, .8, 1], cwm = 330, h = 440, cells = [];
    info.forEach((c, i) => fr.forEach((f, j) => {
      const s = f * (c.N + 1), k = Math.min(Math.floor(s + 1e-9), c.N);
      const st = f === 0 ? 'Robot' : f === 1 ? 'Truck' : (k < c.N ? `Stroke ${k} of ${c.N} done` : 'Setting down');
      const next = f > 0 && f < 1 && k < c.N ? 'next: ' + c.strokes[k].split(': ')[1] : '';
      cells.push({ x: 24 + j * (cwm + 8), y: top + i * (h + 10), w: cwm, h, set: { concept: i, s: Math.round(s), az: f === 1 ? 29 : 58, el: 18, zoom: f === 1 ? 1.25 : 1, mode: MODES.rover, hl: false, forceHL: null },
                   label: `${c.key} · ${Math.round(f * 100)}%`, sub: st + (next ? ' — ' + next : ''), strip: 62 });
    }));
    await sheet(pg, 'compare_sequence.jpg', 48 + 6 * cwm + 40, top + info.length * (h + 10) + 40, ['The transformations side by side', 'Each row from robot to truck, at the stroke nearest 0, 20, 40, 60, 80 and 100 % of the way'], cells);
  }

  // 3. one storyboard per concept: every stroke, with the parts that just moved highlighted
  for (const [i, c] of info.entries()) {
    const cols = 6, cwS = 320, h = 420, cells = [];
    const frames = [{ s: 0, label: 'Robot', sub: 'Robot mode', hlk: null }]
      .concat(c.strokes.map((t, k) => ({ s: k + 1, label: `${k + 1} · ${t.split(': ')[0]}`, sub: t.split(': ').slice(1).join(': '), hlk: k })))
      .concat([{ s: c.N + 1, label: 'Truck', sub: 'Set down on its wheels', hlk: null }]);
    frames.forEach((fr, j) => cells.push({ x: 24 + (j % cols) * (cwS + 8), y: top + Math.floor(j / cols) * (h + 8), w: cwS, h,
      set: { concept: i, s: fr.s, az: fr.s > c.N ? 29 : 58, el: 18, zoom: fr.s > c.N ? 1.25 : 1, mode: MODES.rover, hl: true, forceHL: fr.hlk }, label: fr.label, sub: fr.sub, strip: 52 }));
    const rows = Math.ceil(frames.length / cols);
    const file = 'storyboard_' + c.key.replace('+', '_plus').replace(/\s+/g, '_') + '.jpg';
    await sheet(pg, file, 48 + cols * cwS + 5 * 8, top + rows * (h + 8) + 40, [c.name + ': every stroke', 'Real Rover parts on the block-out; the parts that moved in each stroke are tinted blue'], cells);
  }
  console.log(errors.length ? errors : 'no page errors');
  await b.close();
})();
