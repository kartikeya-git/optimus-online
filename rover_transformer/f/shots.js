// node shots.js Truck_Viewer.html outdir name:s:az:el[:zoom[:dx[:dy]]] ...   (s = stroke position, N+1 = truck; use 'T' for truck, 'R' robot)
const { chromium } = require('playwright'); const fs = require('fs'), path = require('path');
(async () => {
  const [file, outdir, ...specs] = process.argv.slice(2);
  fs.mkdirSync(outdir, { recursive: true });
  const b = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const pg = await b.newPage({ viewport: { width: 1000, height: 640 }, deviceScaleFactor: 1.5 });
  const errs = []; pg.on('pageerror', e => errs.push(String(e))); pg.on('console', m => { if (m.type() === 'error') errs.push(m.text()); });
  await pg.goto('file://' + path.resolve(file)); await pg.waitForFunction(() => window.viewer, null, { timeout: 120000 }); await pg.waitForTimeout(800);
  const info = await pg.evaluate(() => viewer.info()); const N = info.N;
  for (const sp of specs) {
    const [name, s, az, el, zoom = 1, dx = 0, dy = 0] = sp.split(':');
    const sv = s === 'R' ? info.END : s === 'T' ? 0 : parseFloat(s);
    await pg.evaluate(o => viewer.set(o), { s: sv, az: +az, el: +el, zoom: +zoom, dx: +dx, dy: +dy, bare: true, hl: false });
    await pg.waitForTimeout(150);
    await pg.screenshot({ path: path.join(outdir, name + '.png') });
  }
  if (errs.length) console.log('ERRORS', errs.slice(0, 5));
  console.log('N strokes', N); await b.close();
})();
