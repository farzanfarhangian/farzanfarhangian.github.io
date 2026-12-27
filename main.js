// Each row of assets/wall.webp: [film, the second of each frame].
const ROWS = [["e3",[14,16,19,22,25,28,31,33,36,39,42,45]],["e1",[5,8,11,14,18,21,24,28,31,34,38,41]],["sky",[20,35,51,67,83,98,114,130,146,161,177,193]],["e5",[12,15,18,22,25,29,32,36,39,43,46,50]],["e6",[4,8,13,18,23,28,32,37,42,47,52,56]],["e2",[4,8,12,16,20,24,28,32,36,40,44,49]],["us",[0,0,0,0,0,0,0,0,0,0,0,0]],["e4",[9,12,16,19,23,26,30,33,37,40,44,48]],["sky",[209,225,240,256,272,288,303,319,335,351,367,382]],["e3",[47,50,53,56,59,62,64,67,70,73,76,79]],["e5",[53,56,60,63,67,70,74,77,81,84,88,91]],["e1",[44,48,51,54,57,61,64,67,71,74,77,81]],["e6",[61,66,71,76,80,85,90,95,100,104,109,114]],["sky",[398,414,430,445,461,477,493,508,524,540,556,572]],["e2",[53,57,61,65,69,73,77,81,85,89,93,98]],["e4",[51,55,58,62,65,69,72,76,79,83,86,90]],["e3",[81,84,87,90,93,96,98,101,104,107,110,113]],["e4",[94,97,101,104,108,111,115,118,122,125,129,133]]];
const FILMS = {
  e1: ['Khosrow and Shirin, episode 1', 'ecZl4L7NmpQ'],
  e2: ['Khosrow and Shirin, episode 2', 'gTmIiFBBgtM'],
  e3: ['Khosrow and Shirin, episode 3', 'peD1XFx9-GA'],
  e4: ['Khosrow and Shirin, episode 4', 'h0NnXUmXvaM'],
  e5: ['Khosrow and Shirin, episode 5', '1V2bBK1VO-Y'],
  e6: ['Khosrow and Shirin, episode 6', null, '#series'], // add the YouTube id here when it is out
  sky: ['Let Me Be in the Sky', '1WoJmSX7KpQ'],
  us: ['On the set of Every One of Us', null, '#every-one-of-us']
};
const COLS = 12, WALL_W = 2880, WALL_H = 1764;

/* Motion: on by default. Where the device asks for less motion, nothing moves until the visitor presses a button. */
const calm = matchMedia('(prefers-reduced-motion: reduce)');
let saved = null; try { saved = localStorage.getItem('motion'); } catch {}
let moving = calm.matches ? saved === 'on' : true;
const switches = document.querySelectorAll('.motion');
function setMotion(on) {
  moving = on; try { localStorage.setItem('motion', on ? 'on' : 'off'); } catch {}
  showSwitches(); playRiver();
}
function showSwitches(force) {
  switches.forEach(b => { if (force || calm.matches) b.hidden = false; b.textContent = moving && !force ? 'Pause animation' : 'Play animation'; });
}
switches.forEach(b => b.addEventListener('click', e => { e.stopPropagation(); setMotion(b.textContent === 'Play animation'); }));

/* The player */
const player = document.querySelector('.player'), frame = player.querySelector('.frame');
function play(id, at = 0) {
  const f = document.createElement('iframe');
  f.src = `https://www.youtube-nocookie.com/embed/${id}?autoplay=1&rel=0&start=${at}`;
  f.title = 'Film'; f.allow = 'autoplay; encrypted-media; picture-in-picture; fullscreen';
  f.allowFullscreen = true; f.referrerPolicy = 'strict-origin-when-cross-origin';
  frame.replaceChildren(f);
  player.querySelector('.yt').href = `https://www.youtube.com/watch?v=${id}&t=${at}s`;
  player.showModal();
}
player.addEventListener('close', () => frame.replaceChildren());
player.querySelector('.close').addEventListener('click', () => player.close());
document.querySelectorAll('[data-yt]').forEach(a => a.addEventListener('click', e => {
  if (e.metaKey || e.ctrlKey || e.shiftKey) return;
  e.preventDefault(); play(a.dataset.yt);
}));

/* The wall: light follows the pointer, a click plays the film from that frame */
const hero = document.querySelector('.hero');
let x = innerWidth * .62, y = innerHeight * .3, tx = x, ty = y, movedAt = -1e9, visible = true;
function cellAt(px, py) {
  const w = hero.clientWidth, h = hero.clientHeight, s = Math.max(w / WALL_W, h / WALL_H);
  const col = Math.floor((px - (w - WALL_W * s) / 2) / (WALL_W * s / COLS));
  const row = Math.floor(py / (WALL_H * s / ROWS.length));
  const r = ROWS[row]; return r && r[1][col] !== undefined ? { film: r[0], t: r[1][col], key: row + ':' + col } : null;
}
function draw() {
  hero.style.setProperty('--x', x + 'px'); hero.style.setProperty('--y', y + 'px');
}
function tick(now) {
  if (visible && !document.hidden) {
    const idle = now - movedAt > 2500;
    if (moving && idle) { // the light wanders by itself whenever the pointer rests
      const w = hero.clientWidth, h = hero.clientHeight;
      tx = w * (.5 + .36 * Math.sin(now / 5200)); ty = h * (.3 + .17 * Math.sin(now / 3700));
    }
    const k = !moving ? 1 : idle ? .03 : .12;
    x += (tx - x) * k; y += (ty - y) * k; draw();
  }
  requestAnimationFrame(tick);
}
function point(e) {
  const b = hero.getBoundingClientRect(); movedAt = performance.now(); tx = e.clientX - b.left; ty = e.clientY - b.top;
}
hero.addEventListener('pointermove', point);
let tapped = '';
hero.addEventListener('click', e => {
  if (e.target.closest('a')) return;
  const b = hero.getBoundingClientRect(), c = cellAt(e.clientX - b.left, e.clientY - b.top);
  if (!c) return;
  if (e.pointerType === 'touch' && tapped !== c.key) { tapped = c.key; point(e); return; } // first tap lights, second plays
  const f = FILMS[c.film];
  f[1] ? play(f[1], c.t) : document.querySelector(f[2]).scrollIntoView();
});
new IntersectionObserver(([e]) => visible = e.isIntersecting).observe(hero);
addEventListener('resize', () => draw());
draw(); requestAnimationFrame(tick);

/* The river loop plays only while it is on screen */
const river = document.querySelector('.loop video');
let riverSeen = false;
function playRiver() {
  if (riverSeen && moving) river.play().catch(e => { if (e.name === 'NotAllowedError') showSwitches(true); }); // some browsers wait for a click
  else river.pause();
}
new IntersectionObserver(([e]) => { riverSeen = e.isIntersecting; playRiver(); }, { threshold: .15 }).observe(river);
showSwitches();

/* The message */
const form = document.querySelector('form');
form.addEventListener('submit', e => {
  e.preventDefault();
  const d = new FormData(form);
  location.href = 'mailto:farzanfarhangian@gmail.com?subject=' + encodeURIComponent(`${d.get('kind')}, from ${d.get('name')}`) + '&body=' + encodeURIComponent(`${d.get('idea')}\n\n${d.get('name')}`);
  form.querySelector('.hint').textContent = 'Your email app should open now. If it does not, write to farzanfarhangian@gmail.com.';
});
