import { readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const srcDir = '/home/minsu/RM/hnurmvision_edu/deliverables/build/html_src';
const outFile = '/home/minsu/RM/hnurmvision_edu/deliverables/RoboMaster自瞄系统交互学习手册.html';
const read = (f) => readFileSync(join(srcDir, f), 'utf8');

const css = read('01_head.css');
let html = read('02_body_top.html').split('__CSS__').join(css);
html += read('03_body_mid.html');
html += read('04_body_end.html');
const data = read('05_data.js');
const app = [read('06_app_core.js'), read('07_app_labs.js'), read('08_app_ui.js')].join('\n');

if (!html.includes('__DATA__') || !html.includes('__APP__')) throw new Error('placeholders missing');
html = html.split('__DATA__').join(data).split('__APP__').join(app);
writeFileSync(outFile, html, 'utf8');

const issues = [];
const checks = [
  [/https?:\/\//i, '外链 http(s)://'],
  [/\bTODO\b/, 'TODO'],
  [/占位/, '占位'],
  [/示例数据/, '示例数据'],
  [/<script[^>]+src=/i, '外部脚本'],
  [/<link[^>]+href=/i, '外部样式/字体'],
  [/<img[^>]+src=/i, '外部图片'],
];
for (const [re, name] of checks) {
  const m = html.match(re);
  if (m) issues.push(name + ' -> ' + String(m[0]).slice(0, 80));
}
console.log('written', outFile);
console.log('bytes', Buffer.byteLength(html), 'lines', html.split('\n').length);
console.log('issues', issues.length ? issues : 'none');
