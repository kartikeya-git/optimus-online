// node shots_h.js Truck_to_Rover.html outdir name:s:az:el[:zoom[:dx[:dy[:preset[:hl]]]]] ...
//   s = stroke position ('T' truck, 'R' robot); preset = a pose preset name from model_h.PRESETS ('' for none, spaces as _);
//   or a pose written knee=30/0,hip=45/0 (side A / side B); hl = part names to highlight, joined with '+'; unlock = 1 shows hip and knee unlocked; focus = part[@dx,dy,dz] centres the view on that part (offset in its own frame)
const { chromium } = require('playwright'); const fs = require('fs'), path = require('path');
(async () => {
  const [file, outdir, ...specs] = process.argv.slice(2);
  fs.mkdirSync(outdir, { recursive: true });
  const b = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const pg = await b.newPage({ viewport: { width: 1000, height: 640 }, deviceScaleFactor: 1.5 });
  const errs = []; pg.on('pageerror', e => errs.push(String(e))); pg.on('console', m => { if (m.type() === 'error') errs.push(m.text()); });
  await pg.goto('file://' + path.resolve(file)); await pg.waitForFunction(() => window.viewer, null, { timeout: 120000 }); await pg.waitForTimeout(800);
  const info = await pg.evaluate(() => viewer.info());
  for (const sp of specs) {
    const [name, s, az, el, zoom = 1, dx = 0, dy = 0, preset = '', hl = '', unl = '0', foc = ''] = sp.split(':');
    const sv = s === 'R' ? info.END : s === 'T' ? 0 : parseFloat(s);
    const o = { s: sv, az: +az, el: +el, zoom: +zoom, dx: +dx, dy: +dy, bare: true, hl: !!hl, hlParts: hl ? hl.split('+') : null, unlock: unl === '1', focus: foc ? [foc.split('@')[0], ...(foc.split('@')[1] || '0,0,0').split(',').map(Number)] : null };
    if (preset.includes('=')) o.pose = Object.fromEntries(preset.split(',').map(kv => { const [k, v] = kv.split('='); return [k, v.split('/').map(Number)]; }));
    else o.preset = preset.replace(/_/g, ' ') || 'Reset';
    await pg.evaluate(o => viewer.set(o), o);
    await pg.waitForTimeout(150);
    await pg.screenshot({ path: path.join(outdir, name + '.png') });
  }
  if (errs.length) console.log('ERRORS', errs.slice(0, 5));
  console.log('N strokes', info.N); await b.close();
})();
