const { chromium } = require('playwright');
const fs = require('fs');
const path = require('path');
(async () => {
  const browser = await chromium.launch();
  const page = await browser.newPage({ viewport: { width: 2400, height: 1600 }, deviceScaleFactor: 2 });
  await page.goto('file://' + path.resolve('render.html'));
  await page.evaluate(async () => {
    await Promise.all([400, 500, 700].map(w => document.fonts.load(w + ' 16px "Noto Sans KR"', '가나다 사용자 abc')));
    await document.fonts.ready;
    mermaid.initialize({
      startOnLoad: false, theme: 'default', securityLevel: 'loose',
      fontFamily: '"Noto Sans KR", sans-serif',
      flowchart: { useMaxWidth: false, htmlLabels: true },
      sequence: { useMaxWidth: false },
      state: { useMaxWidth: false },
    });
  });
  for (const name of process.argv.slice(2)) {
    const code = fs.readFileSync(`src/${name}.mmd`, 'utf8');
    const size = await page.evaluate(async ({ code, name }) => {
      const { svg } = await mermaid.render('g_' + name.replace(/[^a-z]/g, ''), code);
      const out = document.getElementById('out');
      out.innerHTML = svg;
      await document.fonts.ready;
      const r = out.querySelector('svg').getBoundingClientRect();
      return { w: Math.round(r.width), h: Math.round(r.height) };
    }, { code, name });
    await page.waitForTimeout(300);
    const el = await page.$('#out');
    await el.screenshot({ path: `out/${name}.png` });
    console.log(name, JSON.stringify(size));
  }
  await browser.close();
})();
