const { chromium } = require('playwright');
const path = require('path');
(async () => {
  const browser = await chromium.launch();
  const page = await browser.newPage({ viewport: { width: 2400, height: 1600 }, deviceScaleFactor: 2 });
  for (const name of process.argv.slice(2)) {
    await page.goto('file://' + path.resolve(name + '.html'));
    await page.evaluate(() => document.fonts.ready);
    await page.waitForTimeout(400);
    const el = await page.$('#out');
    const b = await el.boundingBox();
    await el.screenshot({ path: `out/${name}.png` });
    console.log(name, Math.round(b.width), Math.round(b.height));
  }
  await browser.close();
})();
