(() => {
  'use strict';

  const root = document.getElementById('architecture');
  if (!root) return;

  // These URLs follow the submodule commits pinned by P500_ER3P_ws.
  const owner = 'https://github.com/HuangJunkai2023/';
  const tidybot = owner + 'tidybot2/blob/3a55c5b4e37e3310e15558ac837d40d2b0f342b9/';
  const stages = [
    {
      title: ['遥操作', 'Teleoperation'],
      nodes: [
        ['input', '操作输入', 'Control input', '手机 / 手柄 / UArm', 'Phone / Gamepad / UArm'],
        ['pose', '动作映射', 'Action mapping', 'tidybot2'],
        ['board', '硬件接口', 'Hardware interfaces', 'ROS 1 / xCore SDK'],
        ['robot', '实机执行', 'Robot motion', 'P500 + ER3Pro']
      ],
      description: [
        '操作员用手机、手柄或 UArm 主臂示教。tidybot2 把输入转换成动作指令，通过 ROS 1 控制底盘速度，通过 xCore SDK 驱动机械臂。机械臂末端的 RS485 接口控制夹爪开合。',
        'The operator uses a phone, gamepad or UArm leader. Tidybot2 maps these inputs to commands. ROS 1 delivers velocity commands to the base, the xCore SDK drives the arm, and RS485 controls the gripper.'
      ],
      source: tidybot + 'main.py'
    },
    {
      title: ['数据采集', 'Recording'],
      nodes: [
        ['camera', '双视角图像', 'Camera views', '基座与腕部相机', 'Base and wrist'],
        ['gripper', '状态与动作', 'State and actions', '位姿与夹爪开度', 'Pose and gripper width'],
        ['frames', '示教记录', 'Demonstrations', 'Episode / LeRobot'],
        ['data', '训练数据', 'Training data', 'HDF5 / Zarr']
      ],
      description: [
        '采集程序同时记录相机画面、机器人状态和示教动作。常规示教按回合保存，随后转换为 HDF5。独立的 UArm 采集程序直接生成 LeRobot 数据集，随后转换为 Zarr。',
        'The recorder pairs camera images with robot states and actions. The standard pipeline converts recorded episodes to HDF5. The separate UArm recorder creates a LeRobot dataset for conversion to Zarr.'
      ],
      source: tidybot + 'record_lerobot_uarm_er3pro.py'
    },
    {
      title: ['策略训练', 'Training'],
      nodes: [
        ['data', '示教数据集', 'Demonstrations', 'HDF5 / Zarr'],
        ['settings', '任务配置', 'Task settings', '观测与动作字段', 'Observations and actions'],
        ['network', '模仿学习', 'Imitation learning', 'Diffusion Policy'],
        ['weights', '模型权重', 'Model weights', 'Checkpoint']
      ],
      description: [
        '任务配置指定模型要读取的相机图像、机器人状态和示教动作。Diffusion Policy 从示教中学习如何根据观测预测动作，并将模型权重保存为检查点，供推理服务加载。',
        'The task configuration defines which images, robot states and actions to read. Diffusion Policy learns to predict actions from these observations and saves model checkpoints for the policy server.'
      ],
      source: owner + 'diffusion_policy/blob/eca0797fde09abb0a5022e4c7834307a35bccd1a/train.py'
    },
    {
      title: ['在线推理', 'Inference'],
      nodes: [
        ['camera', '实时观测', 'Observations', '图像与机器人状态', 'Images and robot state'],
        ['transfer', '远程请求', 'Policy request', 'ZeroMQ'],
        ['server', '策略推理', 'Inference', 'Policy server'],
        ['robot', '动作执行', 'Execution', '机器人控制端', 'Robot controller']
      ],
      description: [
        '控制端通过 ZeroMQ 把相机画面和机器人状态发给策略服务。服务加载与任务匹配的模型，预测动作并返回给控制端。控制端将动作下发给硬件，再读取下一次观测。',
        'The controller sends images and robot state to the policy server over ZeroMQ. The server uses a matching checkpoint to predict the next actions. The controller executes them and collects the next observation.'
      ],
      source: tidybot + 'policy_server.py'
    }
  ];

  // Each drawing uses a 180 × 140 view box. Reuse the same hardware across stages.
  const repeat = (n, draw) => Array.from({length:n}, (_, i) => draw(i)).join('');
  function rack(y) {
    return `<g transform="translate(0 ${y})">
      <path d="M24 53v14l82 24 50-22V55"/>
      <path class="ar-shade" d="M106 77v14l50-22V55Z"/>
      <path d="m24 53 50-22 82 24-50 22Z"/>
      <path class="ar-fine" d="m37 53 38-17 67 19-37 17Z"/>
      <path class="ar-dark" d="M31 59l26 7.6v5L31 64Z"/>
      <path class="ar-line" d="m86 76 12 3.5"/>
      <path class="ar-thin" d="${repeat(10,i=>'M'+(112+4*i)+' '+(78.5-1.75*i)+'v6')}"/>
    </g>`;
  }
  const art = {
    input: `<g transform="rotate(-15 58 65)">
        <rect class="ar-shade" x="30" y="14" width="55" height="98" rx="8"/>
        <rect x="33" y="12" width="55" height="98" rx="8"/>
        <path class="ar-heavy" d="M55 18h11M54 104h14"/>
        <circle class="ar-fine" cx="60" cy="58" r="17"/>
        <path class="ar-dash" d="M60 33v50M36 58h48"/>
        <path class="ar-spot" d="m51 68 8-22 9 21-9-5Z"/>
      </g>
      <g transform="rotate(10 108 84)">
        <path class="ar-dark" d="m64 67 3-9q5-5 16-4l2 5m43-1 2-5q11-1 16 5l3 9"/>
        <path class="ar-shade" d="M61 72c-8 22-12 52-4 55 9 4 19-13 27-21h46c9 8 20 25 28 19 7-5 1-36-5-53Z"/>
        <path d="M60 73Q65 54 84 58q22 5 44 0 20-4 25 15c7 22 11 46 4 49-8 5-18-12-26-20H82c-8 8-18 26-26 20-7-4-2-32 4-49Z"/>
        <path class="ar-dark" d="M75 66h6v6h6v6h-6v6h-6v-6h-6v-6h6Z"/>
        <path d="M94 66h25l-3 12H97Z"/>
        <circle cx="134" cy="74" r="2.5"/><circle cx="141" cy="67" r="2.5"/>
        <circle cx="141" cy="81" r="2.5"/><circle class="ar-spot" cx="148" cy="74" r="2.5"/>
        ${[91,122].map(x=>`<circle class="ar-shade" cx="${x}" cy="94" r="9"/><circle cx="${x}" cy="91" r="7"/>`).join('')}
      </g>`,
    pose: `<path class="ar-dash" d="m90 9 59 27v67l-59 27-59-27V36ZM31 36l59 27 59-27M90 63v67M31 103l59-28 59 28"/>
      <ellipse class="ar-fine" cx="90" cy="74" rx="62" ry="25"/>
      <ellipse class="ar-fine" cx="90" cy="74" rx="32" ry="53" transform="rotate(31 90 74)"/>
      <path class="ar-open" d="M17 109 90 74l73 35M90 74V8M81 17l9-9 9 9M20 99l-3 10 11 2M152 111l11-2-3-10"/>
      <path class="ar-line" d="m90 74 41-43m-13 1 13-1 1 13"/>
      <circle class="ar-dark" cx="90" cy="74" r="4"/>
      <circle cx="46" cy="56" r="3"/><circle cx="55" cy="102" r="3"/>`,
    board: `<path class="ar-shade" d="M19 71v6l93 39 49-35v-6"/>
      <path d="m19 71 51-34 91 38-49 35Z"/>
      <path class="ar-thin" d="M112 110v6M48 54l28 12m-32-9 26 11m-30-8 26 11m29-22-7 5V60m13-8-7 5v5m16-6-8 6v6m10 6 22 9m-27-6 22 9M85 85l-7 5m12-3-7 6"/>
      <path class="ar-shade" d="M64 71v7l29 12 22-15v-7"/>
      <path d="m64 71 22-15 29 12-22 15Z"/>
      <path class="ar-spot" d="m78 70 9-6 12 5-9 6Z"/>
      <path class="ar-thin" d="M70 74v6m5-4v6m5-4v6m5-4v6m14-7v6m5-10v6m5-9v6"/>
      ${[0,1].map(i=>`<g transform="translate(${i*25} ${i*10.5})">
        <path d="M29 62v16l20 8 15-10V60l-20-8Z"/><path class="ar-open" d="m29 62 20 8 15-10M49 70v16"/>
        <path class="ar-dark" d="m33 68 12 5v7l-12-5Z"/></g>`).join('')}
      <path d="M107 45v9l36 15 9-6V54l-36-15Z"/><path class="ar-open" d="m107 45 36 15 9-6m-9 6v9"/>
      <path class="ar-thin" d="${repeat(7,i=>'M'+(113+4.5*i)+' '+(43.5+1.9*i)+'v-9')}"/>
      <path class="ar-line" d="m99 88 14 6 9-6M102 85l10 4 6-4"/>
      <ellipse cx="111" cy="103" rx="3" ry="1.6"/><ellipse cx="147" cy="76" rx="3" ry="1.6"/>`,
    robot: `<path class="ar-shade" d="m36 100 2 14q1 4 6 5l56 13q6 1 11-1l36-13q6-2 6-7V96"/>
      <path d="m36 93 1 18q0 4 6 5l59 13q5 1 10-1l35-13q5-2 5-6V94"/>
      <path class="ar-dark" d="M36 93v6q1 4 6 5l57 12q8 2 13 0l36-13q6-2 5-8Z"/>
      <path d="M39 92q-7 4 3 6l57 13q7 2 14-1l36-13q9-4 0-6L91 79q-5-1-12 0Z"/>
      <ellipse class="ar-dark" cx="65" cy="117" rx="7" ry="9" transform="rotate(-22 65 117)"/>
      <ellipse class="ar-shade" cx="65" cy="117" rx="4" ry="6" transform="rotate(-22 65 117)"/>
      <path class="ar-spot" d="m120 117 20-7v3l-20 7Z"/>
      <ellipse class="ar-shade" cx="109" cy="92" rx="16" ry="5"/>
      <path d="M98 91V66l21-3 1 28c0 5-22 5-22 0Z"/>
      <path d="M99 77c-9-18 10-18 3-38l21-3c11 23-8 21-3 40-3 5-18 6-21 1Z"/>
      <path class="ar-open" d="M100 80q10 5 19-1M103 49q10 6 22 0m-22 2q10 6 22 0"/>
      <path d="M52 19c14 9 25 2 37 4 15 2 22 10 32 7l-4 21c-16-4-27-9-39-7-12 3-19-6-32-3Z"/>
      <path class="ar-open" d="M82 23q-6 10-3 21m6-21q-6 10-3 21M104 27q-6 6-6 18"/>
      <ellipse cx="115" cy="39" rx="11" ry="12"/><path class="ar-fine" d="M107 39a8 8 0 0 0 13 7"/>
      <path d="M54 18C37 8 32 19 32 28S24 42 27 55l16 1c-2-21 11-11 16-20s1-15-5-18Z"/>
      <ellipse cx="45" cy="27" rx="10" ry="11"/><path class="ar-fine" d="M38 26q1 9 9 9"/>
      <path d="M27 49q7 4 16 1v17q-5 5-16 0Z"/>
      <path class="ar-open" d="M27 52q7 4 16 1M42 65q18-2 4-21"/>
      <path d="M29 68v9l13 1v-9"/><path class="ar-heavy" d="M31 79v6m9-6v6"/>`,
    camera: `<g transform="rotate(-10 90 69)">
      <path class="ar-shade" d="M20 54 47 41h97q16 0 16 19t-12 21l-19 9H32Z"/>
      <rect x="19" y="53" width="123" height="39" rx="17"/>
      <rect class="ar-shade" x="23" y="57" width="115" height="31" rx="14"/>
      <path class="ar-thin" d="m138 60 17-12M36 53l24-11"/>
      ${[41,117].map(x=>`<circle class="ar-dark" cx="${x}" cy="72" r="11"/>
        <circle cx="${x}" cy="72" r="8"/><circle class="ar-dark" cx="${x}" cy="72" r="4"/>`).join('')}
      <circle cx="72" cy="72" r="6"/><circle class="ar-spot" cx="92" cy="72" r="2"/>
      <path class="ar-dash" d="m41 84-24 30m24-30 24 30m52-30-24 30m24-30 24 30"/>
      </g>`,
    gripper: `<ellipse cx="90" cy="33" rx="30" ry="11"/>
      <path d="M60 33v28q30 20 60 0V33q-30 20-60 0Z"/>
      <ellipse class="ar-shade" cx="90" cy="31" rx="22" ry="7"/>
      <path class="ar-open" d="M60 50q30 20 60 0M60 54q30 20 60 0"/>
      <path d="M49 73 71 61l60 7-21 12Z"/>
      <path class="ar-shade" d="M49 73v16l61 7 21-12V68l-21 12Z"/>
      <path d="M49 73v16l61 7V80Z"/>
      <circle cx="56" cy="82" r="1.5"/><circle cx="103" cy="87" r="1.5"/>
      ${[0,44].map(x=>`<g transform="translate(${x} ${x * .11})"><path class="ar-dark" d="M54 90v27l6 2 7-4V91Z"/><path class="ar-shade" d="M60 92v25l5-3V92Z"/></g>`).join('')}
      <path class="ar-line" d="m78 109-5 5 5 5m-5-5 20 2m-5-5 5 5-5 5"/>`,
    frames: repeat(3,i=>`<g transform="translate(${26-i*13} ${-12+i*12})">
      <path class="ar-shade" d="M23 51 130 27v72l-107 24Z"/>
      <path d="M20 48 127 24v72L20 120Z"/>
      <path class="ar-thin" d="${repeat(11,j=>'M'+(25+9*j)+' '+(53-2*j)+'l4-1M'+(25+9*j)+' '+(112-2*j)+'l4-1')}"/>
      <path d="m29 61 89-20v43l-89 20Z"/>
      <path class="ar-shade" d="m29 98 21-23 17 6 23-25 28 17v11l-89 20Z"/>
      <circle class="ar-spot" cx="50" cy="66" r="5"/>
    </g>`),
    data: repeat(3,i=>`<g transform="translate(0 ${52-i*26})">
      <path d="M39 36v21c1 23 101 23 102 0V36"/>
      <ellipse cx="90" cy="36" rx="51" ry="17"/>
      <ellipse class="ar-fine" cx="90" cy="36" rx="42" ry="12"/>
      <path class="ar-thin" d="M47 48v11m5-8v11m5-9v11"/>
      <path class="ar-line" d="m116 60 9-3"/>
    </g>`),
    settings: `<path class="ar-dash" d="m22 77 63-57 72 34-63 66Z"/>
      ${[1,2,3].map((n,i)=>`<g transform="translate(${-24*i} ${23*i})">
        <path d="m72 28 10-9 76 32-10 9Z"/>
        <g transform="translate(${[12,48,26][i]} ${[5,20,11][i]})">
        <path class="ar-shade" d="m73 25 1-14 18 8v14Z"/>
        <path d="m74 11 8-7 18 8-8 7Z"/><path d="m92 19 8-7v13l-8 8Z"/>
        <path class="ar-line" d="m80 20 6 3"/>
        </g>
      </g>`).join('')}`,
    network: `<path class="ar-fine" d="${repeat(3,i=>repeat(4,j=>'M34 '+(40+30*i)+' 90 '+(21+32*j)+' '+146+' '+(40+30*i)))}"/>
      <path class="ar-line" d="M34 70 90 53 146 100"/>
      ${[34,146].map(x=>repeat(3,i=>`<circle cx="${x}" cy="${40+i*30}" r="7"/>`)).join('')}
      ${repeat(4,i=>`<circle cx="90" cy="${21+i*32}" r="7"/>`)}
      <circle class="ar-spot" cx="90" cy="53" r="4"/>`,
    weights: `<path class="ar-shade" d="m90 14 50 26v60l-50 26-50-26V40Z"/>
      <path d="m40 40 50-26 50 26-50 26Z"/>
      <path d="m40 40 50 26v60l-50-26Z"/>
      <path class="ar-fine" d="${repeat(3,j=>`M${52.5+j*12.5} ${46.5+j*6.5}l50-26M${102.5+j*12.5} ${59.5-j*6.5}l-50-26`)}
      ${repeat(3,i=>`M40 ${55+15*i}l50 26 50-26M${52.5+i*12.5} ${46.5+6.5*i}v60M${102.5+i*12.5} ${59.5-6.5*i}v60`)}"/>
      <path class="ar-spot" d="m90 66 12.5-6.5v15L90 81Z"/>`,
    transfer: `<ellipse class="ar-shade" cx="32" cy="70" rx="19" ry="47"/>
      <ellipse cx="38" cy="70" rx="19" ry="47"/>
      <ellipse class="ar-shade" cx="142" cy="70" rx="19" ry="47"/>
      <ellipse cx="148" cy="70" rx="19" ry="47"/>
      <path class="ar-dash" d="M38 70h110"/>
      <path class="ar-open" d="M148 83H48m10-9L48 83l10 9"/>
      <path class="ar-line" d="M38 56h101m-10-9 10 9-10 9"/>
      <path class="ar-spot" d="M75 51h18v10H75Z"/><path d="M95 78h18v10H95Z"/>`,
    server: rack(30) + rack(8) + rack(-14)
  };

  let selected = 0;
  let lang = 0;
  const connector = (i) => {
    if (selected === 1 && i === 0) return '<span class="ar-plus" aria-hidden="true">+</span>';
    return `<span class="ar-flow" aria-hidden="true" style="--delay:${-2.4+i*.8}s">
      <svg viewBox="0 0 100 8" fill="none" preserveAspectRatio="none">
        <path d="M0 4H100"/><path class="ar-signal" d="M0 4H100"/>
      </svg></span>`;
  };

  function select(index) {
    selected = index;
    const stage = stages[index];
    const tabs = root.querySelectorAll('[role=tab]');
    tabs.forEach((tab, i) => {
      tab.setAttribute('aria-selected', String(i === index));
      tab.tabIndex = i === index ? 0 : -1;
    });
    root.style.setProperty('--stage', index);
    const panel = root.querySelector('[role=tabpanel]');
    panel.setAttribute('aria-labelledby', tabs[index].id);
    panel.innerHTML = `<ol class="ar-steps">${stage.nodes.map(([icon, zh, en, sub, translation], i) =>
      `<li><div class="ar-image">
        <svg class="ar-art" aria-hidden="true" fill="white" viewBox="0 0 180 140">${art[icon]}</svg>
        ${i < stage.nodes.length - 1 ? connector(i) : ''}
      </div><div class="ar-caption"><strong>${lang ? en : zh}</strong>
      <span>${lang && translation ? translation : sub}</span></div></li>`
    ).join('')}</ol>
    <div class="ar-info"><p>${stage.description[lang]}</p>
      <a target="_blank" rel="noopener" href="${stage.source}">
        ${lang ? 'View source' : '查看源码'}
        <svg viewBox="0 0 20 20" aria-hidden="true"><path d="M4 16 16 4M5 4h11v11"/></svg>
      </a>
    </div>`;
  }

  window.renderArchitecture = function (english) {
    lang = english ? 1 : 0;
    root.innerHTML = `<div class="ar-tabs" role="tablist" aria-label="${lang ? 'Workflow stages' : '工作步骤'}">
      ${stages.map((s,i) => `<button type="button" id="ar-tab-${i}" role="tab" aria-controls="ar-panel"><span aria-hidden="true">0${i+1}</span>${s.title[lang]}</button>`).join('')}
    </div><div id="ar-panel" role="tabpanel" tabindex="0"></div>`;
    const tabs = root.querySelectorAll('[role=tab]');
    tabs.forEach((tab, i) => {
      tab.addEventListener('click', () => select(i));
      tab.addEventListener('keydown', e => {
        const count = tabs.length;
        const next = { ArrowRight: (i + 1) % count, ArrowLeft: (i + count - 1) % count,
          Home: 0, End: count - 1 }[e.key];
        if (next === undefined) return;
        e.preventDefault();
        select(next);
        tabs[next].focus();
      });
    });
    select(selected);
  };
})();
