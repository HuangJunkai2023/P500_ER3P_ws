'use strict';

const $ = (selector, root = document) => root.querySelector(selector);
const $$ = (selector, root = document) => Array.from(root.querySelectorAll(selector));
const nav = $('#nav');
const menu = $('.menu');
const links = $$('a', nav);
const sections = links.map(link => $(link.hash));
const language = $('#language');
let english = false;
const local = (zh, en) => english ? en : zh;

function setMenu(open) {
  nav.classList.toggle('open', open);
  menu.setAttribute('aria-expanded', String(open));
  $('use', menu).setAttribute('href', open ? '#close' : '#bars');
}

menu.addEventListener('click', () => setMenu(!nav.classList.contains('open')));
document.addEventListener('click', e => {
  if (!menu.contains(e.target)) setMenu(false);
});
document.addEventListener('keydown', e => {
  if (e.key === 'Escape' && nav.classList.contains('open')) {
    setMenu(false);
    menu.focus();
  }
});
document.addEventListener('focusin', e => {
  if (!e.target.closest('.topbar')) setMenu(false);
});

function highlightSection() {
  const atEnd = window.scrollY + innerHeight >= document.documentElement.scrollHeight - 3;
  const current = atEnd ? links.length - 1 :
    Math.max(0, sections.findLastIndex(section => section.getBoundingClientRect().top <= innerHeight * .3));
  links.forEach((link, i) => {
    if (current === i) link.setAttribute('aria-current', 'location');
    else link.removeAttribute('aria-current');
  });
}

const hero = $('.hero');
const shots = $$('.shot');
const hotspot = $('.hotspot');
const note = $('.popover');
const hardware = [
  ['ER3Pro · 七轴协作臂', 'ER3Pro · 7-axis arm',
    '机械臂通过 xCore SDK 接收动作指令，末端通过 RS485 控制 Jodell EPG 电动平行夹爪。',
    'The xCore SDK drives the arm. A wrist-mounted RS485 interface controls the Jodell EPG parallel gripper.'],
  ['P500 · 移动底盘','P500 · Mobile base',
    '控制程序把目标位姿转换为移动速度，通过 ROS 1 的 /cmd_vel 话题发送给 P500 底盘。',
    'The controller converts target poses to velocities and sends them to the P500 via the ROS 1 /cmd_vel topic.'],
  ['整机 · 移动操作平台','Integrated platform',
    '基座和腕部相机从两个视角观察任务。采集程序把画面与机器人状态、示教动作一起保存，供模仿学习使用。',
    'Base and wrist cameras capture each task from two viewpoints. The recorder pairs images with robot states and demonstrations for imitation learning.']
];
let shotIndex = 0;
function showNote(show) {
  hotspot.setAttribute('aria-expanded', String(show));
  note.hidden = !show;
}
function renderHardware() {
  const [zh,en,description,translation] = hardware[shotIndex];
  $('h3',note).textContent = local(zh,en);
  $('.hardware-name').textContent = local(['机械臂示意图','底盘示意图','整机示意图'][shotIndex],
    ['Arm illustration','Base illustration','Full assembly'][shotIndex]);
  $('p',note).textContent = local(description,translation);
}
function changeShot(dir) {
  showNote(false);
  shotIndex = (shotIndex + shots.length + dir) % shots.length;
  hero.dataset.shot = shotIndex;
  shots.forEach((shot,n) => {
    shot.classList.toggle('active',n === shotIndex);
    shot.setAttribute('aria-hidden',String(n !== shotIndex));
  });
  $('.counter span').textContent = '0' + (shotIndex+1);
  $('.counter i').style.transform = 'translateX(' + shotIndex*100 + '%)';
  renderHardware();
}
$('.previous').onclick = () => changeShot(-1);
$('.next').onclick = () => changeShot(1);
hotspot.onclick = () => showNote(note.hidden);
document.addEventListener('click',e => {
  if (!e.target.closest('.hardware-note')) showNote(false);
});
document.addEventListener('keydown',e => {
  if (e.key === 'Escape' && !note.hidden) showNote(false);
  if (!viewer.open && scrollY < hero.offsetHeight/2 && !e.altKey && !e.ctrlKey && !e.metaKey && !e.target.closest('input,[role=tab],video')) {
    if (e.key === 'ArrowRight') changeShot(1);
    if (e.key === 'ArrowLeft') changeShot(-1);
  }
});
let startPointer;
const studio = $('.studio');
studio.onpointerdown = e => {
  if (e.isPrimary && e.button===0) {
    startPointer = [e.clientX,e.clientY];
    studio.setPointerCapture(e.pointerId);
  }
};
studio.onpointercancel = () => {startPointer = null;};
studio.onpointerup = e => {
  if (!startPointer || !e.isPrimary) return;
  const dx = e.clientX-startPointer[0];
  const dy = e.clientY-startPointer[1];
  if (Math.abs(dx)>45 && Math.abs(dx)>Math.abs(dy)*1.35) changeShot(dx<0?1:-1);
  startPointer = null;
};

// The short reel responds to viewport visibility, the full clips stay on demand.
const film = $('.film');
const reel = $('video',film);
const timeline = $('input',film);
const toggle = $('.film-toggle');
const fullscreen = $('.expand');
const reduced = matchMedia('(prefers-reduced-motion: reduce)');
const saveData = navigator.connection?.saveData;
let manualPlayback = null;
let inView = false;
function updateReelLabel() {
  $('use',toggle).setAttribute('href',reel.paused?'#play':'#pause');
  toggle.setAttribute('aria-label',reel.paused?local('播放短片','Play reel'):local('暂停短片','Pause reel'));
  fullscreen.setAttribute('aria-label',document.fullscreenElement ? local('退出全屏','Exit full screen'):local('全屏观看短片','Full screen'));
}
function playReel() {
  if (!reel.src) reel.src = reel.dataset.src;
  reel.play().catch(updateReelLabel);
}
function syncReel() {
  const canPlay = inView && !viewer.open && !document.hidden;
  if (canPlay && (manualPlayback ?? (!reduced.matches && !saveData))) playReel();
  else reel.pause();
}
toggle.onclick = () => {
  manualPlayback = reel.paused;
  if (manualPlayback) playReel();
  else reel.pause();
};
reel.onplay = reel.onpause = updateReelLabel;
function updateTime(seconds) {
  $('.clock',film).textContent = '00:' + String(Math.floor(seconds)).padStart(2,'0');
  timeline.value = seconds;
  timeline.style.setProperty('--position',100 * seconds/timeline.max+'%');
}
reel.ontimeupdate = () => updateTime(reel.currentTime);
timeline.oninput = () => {
  if (!reel.src) reel.src = reel.dataset.src;
  reel.preload = 'auto';
  reel.currentTime = Number(timeline.value);
  updateTime(reel.currentTime);
};
if (!film.requestFullscreen && !reel.webkitEnterFullscreen) fullscreen.hidden = true;
fullscreen.onclick = async () => {
  if (document.fullscreenElement) await document.exitFullscreen();
  else {
    if (!reel.src) playReel();
    if (film.requestFullscreen) await film.requestFullscreen();
    else reel.webkitEnterFullscreen();
  }
};
document.addEventListener('fullscreenchange',updateReelLabel);
document.addEventListener('visibilitychange',syncReel);
new IntersectionObserver(entries=>{
  inView = entries[0].intersectionRatio >= .3;
  syncReel();
},{threshold:[0,.3]}).observe(film);

const previews = $$('.player');
previews.forEach(link=>{
  let preview;
  link.addEventListener('pointerenter',e=>{
    if (e.pointerType !== 'mouse' || saveData || reduced.matches || viewer.open) return;
    if (!preview) {
      preview = document.createElement('video');
      preview.muted = preview.loop = preview.playsInline = true;
      preview.setAttribute('aria-hidden','true');
      preview.src = link.href;
      link.append(preview);
    }
    preview.play().then(()=>{
      if (!preview.paused) link.classList.add('preview');
    }).catch(()=>{});
  });
  function stop() {
    if (preview) preview.pause();
    link.classList.remove('preview');
  }
  link.addEventListener('pointerleave',stop);
  link.addEventListener('click',stop);
});

const topbar = $('.topbar');
let frame;
function scrollMotion() {
  frame = null;
  topbar.classList.toggle('scrolled', scrollY > 14);
  highlightSection();
  const pos = film.getBoundingClientRect().top;
  if (pos < -innerHeight && !reduced.matches) return;
  const progress = reduced.matches ? 0 : Math.min(1, Math.max(0, (pos-innerHeight*.14) / (innerHeight*.83)));
  film.style.setProperty('--gutter', (progress*6.4).toFixed(2)+'%');
  film.style.setProperty('--radius',(progress*24).toFixed(2)+'px');
  film.style.setProperty('--move',(progress*28).toFixed(1)+'px');
  hero.style.setProperty('--drift', reduced.matches ? '0px' : Math.max(0,scrollY)*.135+'px');
}
function requestMotion() {
  if (!frame) frame = requestAnimationFrame(scrollMotion);
}
window.addEventListener('scroll',requestMotion,{passive:true});
window.addEventListener('resize',()=>{
  if (innerWidth > 810) setMenu(false);
  requestMotion();
});
reduced.addEventListener('change',()=>{
  manualPlayback = null;
  syncReel();
  requestMotion();
});
const metrics = $('.metrics');
if (!reduced.matches) {
  const revealMetrics = new IntersectionObserver(([entry],observer)=>{
    if (!entry.isIntersecting) return;
    observer.disconnect();
    if (reduced.matches) return;
    $$('.metrics b').forEach(el=>{
      const value = Number(el.textContent);
      const digits = document.createElement('i');
      digits.textContent = Array.from({length:value+1},(_,i)=>i).join('\n');
      digits.setAttribute('aria-hidden','true');
      el.setAttribute('aria-label',String(value));
      el.style.setProperty('--steps',value);
      el.classList.add('odometer');
      el.replaceChildren(digits);
      digits.addEventListener('animationend',()=>{
        el.textContent = value;
        el.classList.remove('odometer');
      },{once:true});
    });
    metrics.classList.add('playing');
  },{threshold:.28});
  revealMetrics.observe(metrics);
}
const reveal = new IntersectionObserver(entries=>{
  for (const entry of entries) if(entry.isIntersecting) {
    entry.target.classList.add('visible');
    reveal.unobserve(entry.target);
  }
},{rootMargin:'0px 0px 30px 0px'});
if (!reduced.matches) {
  $$('.demo-head,.videos article,.section-heading,.getting-started').forEach(el=>{
    el.classList.add('motion-ready');
    reveal.observe(el);
  });
}
scrollMotion();

const viewer = $('#viewer');
const video = $('video', viewer);
const chapters = $('.chapters', viewer);
const clips = {
  pickup: [[0,'准备','Setup'], [4,'下探','Reach'], [10,'夹取','Grasp'], [18,'放置','Place']],
  teleop: [[0,'主臂示教','Leader arm'], [7,'靠近目标','Approach'], [12,'抬臂','Lift arm']]
};
function play() {
  video.play().catch(() => {
    // Native controls remain available if the browser prevents playback.
    if (video.error) $('.summary', viewer).textContent = local('视频加载失败，请稍后重试。','Video unavailable. Please try again.');
  });
}
$$('.player').forEach(link => link.addEventListener('click', e => {
  if (e.metaKey || e.ctrlKey || e.shiftKey || e.altKey || !viewer.showModal) return;
  e.preventDefault();
  const article = link.closest('article');
  const steps = clips[link.dataset.video];
  $('#video-title').textContent = $('h3', article).textContent;
  $('.summary', viewer).textContent = $('p', article).textContent;
  video.setAttribute('aria-label', $('#video-title').textContent);
  video.poster = $('img', link).src;
  video.src = link.href;
  chapters.replaceChildren(...steps.map(([time, zh, en]) => {
    const button = document.createElement('button');
    const stamp = document.createElement('span');
    stamp.textContent = '00:' + String(time).padStart(2,'0');
    button.append(stamp, local(zh, en));
    button.onclick = () => { video.currentTime = time; play(); };
    return button;
  }));
  video.ontimeupdate = () => {
    const active = steps.findLastIndex(([time]) => video.currentTime >= time);
    $$('button', chapters).forEach((button,i) => {
      if (active === i) button.setAttribute('aria-current', 'step');
      else button.removeAttribute('aria-current');
    });
  };
  reel.pause();
  viewer.showModal();
  play();
}));
$('.viewer-heading button').onclick = () => viewer.close();
viewer.onclick = e => {
  if (e.target !== viewer) return;
  const rect = viewer.getBoundingClientRect();
  if (e.clientX < rect.left || e.clientX > rect.right || e.clientY < rect.top || e.clientY > rect.bottom) viewer.close();
};
viewer.onclose = () => {
  video.ontimeupdate = null;
  video.pause();
  video.removeAttribute('src');
  video.load();
  syncReel();
};

const copy = $('.copy');
let copyTimer;
function resetCopy() {
  clearTimeout(copyTimer);
  $('span',copy).textContent = local('复制','Copy');
  $('use',copy).setAttribute('href','#copy');
}
copy.onclick = async () => {
  const code = $('code');
  let copied = false;
  try {
    await navigator.clipboard.writeText(code.textContent);
    copied = true;
  } catch {
    const range = document.createRange();
    range.selectNodeContents(code);
    const selection = window.getSelection();
    selection.removeAllRanges();
    selection.addRange(range);
    try { copied = document.execCommand('copy'); } catch {}
    if (copied) selection.removeAllRanges();
  }
  clearTimeout(copyTimer);
  $('span',copy).textContent = copied ? local('已复制','Copied') : local('已选中，请手动复制','Selected. Copy manually.');
  if (copied) $('use',copy).setAttribute('href','#check');
  copyTimer = setTimeout(resetCopy, 2400);
};

const translated = $$('[data-en],[data-label],[data-alt]').map(el => {
  const field = el.hasAttribute('data-label') ? 'aria-label' : el.hasAttribute('data-alt') ? 'alt' : null;
  const zh = field ? el.getAttribute(field) : el.textContent;
  const en = el.dataset.en || el.dataset.label || el.dataset.alt;
  return () => field ? el.setAttribute(field, local(zh, en)) : el.textContent = local(zh, en);
});
function setLanguage(en) {
  english = en;
  document.documentElement.lang = local('zh-CN', 'en');
  document.title = 'P500 + ER3Pro · ' + local('移动操作平台','Mobile Manipulation');
  language.setAttribute('aria-label', local('Switch to English', '切换到中文'));
  $('span',language).textContent = local('EN','中文');
  translated.forEach(render => render());
  resetCopy();
  window.renderArchitecture(english);
  renderHardware();
  updateReelLabel();
  highlightSection();
}
language.onclick = () => {
  setLanguage(!english);
  try { localStorage.setItem('p500.language', document.documentElement.lang); } catch {}
};
let initialEnglish = false;
try { initialEnglish = localStorage.getItem('p500.language') === 'en'; } catch {}
setLanguage(initialEnglish);
