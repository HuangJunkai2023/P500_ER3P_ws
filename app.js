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

window.addEventListener('scroll', highlightSection, {passive:true});
window.addEventListener('resize', () => {
  if (innerWidth > 810) setMenu(false);
  highlightSection();
});

// Keep source links aligned with the submodule revisions recorded in P500_ER3P_ws.
const owner = 'https://github.com/HuangJunkai2023/';
const tidybot = owner + 'tidybot2/blob/3a55c5b4e37e3310e15558ac837d40d2b0f342b9/';
const workflows = [
  {
    nodes: [
      ['control','操作输入','Control input','手机 / 手柄 / UArm','Phone / Gamepad / UArm'],
      ['command','动作映射','Action mapping','tidybot2','tidybot2'],
      ['flow','硬件接口','Interfaces','ROS 1 / xCore SDK','ROS 1 / xCore SDK'],
      ['chip','实机执行','Robot','P500 + ER3Pro','P500 + ER3Pro']
    ],
    details: [
      '操作员通过手机、手柄或 UArm 主臂示教。tidybot2 将操作输入转换为动作，底盘通过 ROS 1 接收速度指令，机械臂通过 xCore SDK 执行运动，末端夹爪由 RS485 控制。',
      'The operator uses a phone, gamepad or UArm leader. Tidybot2 maps these inputs to actions. ROS 1 delivers velocity commands to the base, the xCore SDK drives the arm, and RS485 controls the gripper.'
    ],
    source: tidybot + 'main.py'
  },
  {
    nodes: [
      ['camera','双视角图像','Camera views','基座与腕部相机','Base and wrist'],
      ['chip','状态与动作','State and actions','位姿与夹爪开度','Pose and gripper width'],
      ['database','示教记录','Demonstrations','Episode / LeRobot','Episode / LeRobot'],
      ['flow','训练数据','Training data','HDF5 / Zarr','HDF5 / Zarr']
    ],
    details: [
      '采集程序记录相机画面、机器人状态和示教动作。常规示教保存为 Episode，随后转换为 HDF5。独立的 UArm 采集程序直接生成 LeRobot 数据集，随后转换为 Zarr。',
      'The recorder saves images, robot states and actions. The standard pipeline converts episodes to HDF5. The separate UArm recorder creates a LeRobot dataset for conversion to Zarr.'
    ],
    source: tidybot + 'record_lerobot_uarm_er3pro.py'
  },
  {
    nodes: [
      ['database','示教数据集','Demonstrations','HDF5 / Zarr','HDF5 / Zarr'],
      ['flow','任务配置','Task settings','观测与动作字段','Observations and actions'],
      ['chip','模仿学习','Imitation learning','Diffusion Policy','Diffusion Policy'],
      ['database','模型权重','Model weights','Checkpoint','Checkpoint']
    ],
    details: [
      '为数据集选择匹配的任务配置，把相机图像和机器人状态作为观测，用示教动作训练 Diffusion Policy。训练保存的模型权重可供策略服务加载。',
      'A task configuration maps images and robot state to observations. Diffusion Policy learns from the demonstrated actions and saves model checkpoints for the policy server.'
    ],
    source: owner + 'diffusion_policy/blob/eca0797fde09abb0a5022e4c7834307a35bccd1a/train.py'
  },
  {
    nodes: [
      ['camera','实时观测','Observations','图像与机器人状态','Images and robot state'],
      ['flow','远程请求','Policy request','ZeroMQ','ZeroMQ'],
      ['chip','策略推理','Inference','Policy Server','Policy Server'],
      ['control','动作执行','Execution','机器人控制端','Robot controller']
    ],
    details: [
      '控制端把相机画面和机器人状态通过 ZeroMQ 发送给策略服务。服务加载与任务匹配的模型，预测动作并返回给控制端。控制端将动作下发给硬件，再读取下一次观测。',
      'The controller sends images and robot state to the policy server over ZeroMQ. The server uses a matching checkpoint to predict the next actions. The controller executes them and collects the next observation.'
    ],
    source: tidybot + 'policy_server.py'
  }
];

const tabs = $$('[role="tab"]');
const panel = $('#panel');
let workflow = 0;
function showFlow(index) {
  workflow = index;
  const data = workflows[workflow];
  tabs.forEach((tab, i) => {
    tab.setAttribute('aria-selected', String(i === index));
    tab.tabIndex = i === index ? 0 : -1;
  });
  panel.setAttribute('aria-labelledby', tabs[index].id);
  $('.pipeline', panel).innerHTML = data.nodes.map(([icon, zh, en, zhSub, enSub]) =>
    '<div><svg aria-hidden="true"><use href="#' + icon + '"/></svg><b>' + local(zh, en) +
    '</b><span>' + local(zhSub, enSub) + '</span></div>'
  ).join('<svg aria-hidden="true"><use href="#arrow"/></svg>');
  $('p', panel).textContent = local(...data.details);
  $('a', panel).href = data.source;
}
tabs.forEach((tab, index) => {
  tab.addEventListener('click', () => showFlow(index));
  tab.addEventListener('keydown', e => {
    const next = { ArrowLeft: (index + tabs.length - 1) % tabs.length, ArrowRight: (index + 1) % tabs.length,
      Home: 0, End: tabs.length - 1 }[e.key];
    if (next === undefined) return;
    e.preventDefault();
    tabs[next].focus();
    showFlow(next);
  });
});

// Only load an MP4 after the visitor has chosen one of the two demonstrations.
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
  showFlow(workflow);
  highlightSection();
}
language.onclick = () => {
  setLanguage(!english);
  try { localStorage.setItem('p500.language', document.documentElement.lang); } catch {}
};
let initialEnglish = false;
try { initialEnglish = localStorage.getItem('p500.language') === 'en'; } catch {}
setLanguage(initialEnglish);
