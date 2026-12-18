/* Offline reader. No requests, telemetry, dependencies, or hardware interfaces. */
"use strict";
(() => {
  const D = window.MODE_KNOWLEDGE;
  const main = document.getElementById("main");
  if (!D) { main.textContent = "知识数据未加载。请保留 index.html、explorer.css、explorer.js、data.js 在同一目录。"; return; }
  const $ = (s, root = document) => root.querySelector(s);
  const esc = s => String(s ?? "").replace(/[&<>"']/g, c => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]));
  const pill = (text, tone = "") => `<span class="pill ${tone}">${esc(text)}</span>`;
  const mono = s => `<code>${esc(s)}</code>`;
  const sourceByPath = new Map(D.sources.map(s => [s.path, s]));
  const controlPrivate = D.functions.filter(f => f.private && f.path.includes("/Control/")).length;
  let homeFamily = "全部", toastTimer;
  const tabTypes = ["全部", "模式", "需求", "参数", "函数", "问题", "文档"];

  function route() {
    const raw = location.hash.replace(/^#\/?/, "") || "overview";
    const [path, query = ""] = raw.split("?");
    return { path, params: new URLSearchParams(query) };
  }
  function go(path) { if (location.hash === "#" + path) render(); else location.hash = path; }
  function toast(message) {
    const el = $("#toast"); el.textContent = message; el.classList.add("visible");
    clearTimeout(toastTimer); toastTimer = setTimeout(() => el.classList.remove("visible"), 2300);
  }
  function header(eyebrow, title, description, extra = "") {
    return `<div class="hero"><div><div class="eyebrow">${esc(eyebrow)}</div><h1>${title}</h1><p>${description}</p></div>${extra}</div>`;
  }
  function table(headings, values) {
    return `<div class="table-wrap"><table><thead><tr>${headings.map(h => `<th>${esc(h)}</th>`).join("")}</tr></thead><tbody>${values.map(row => `<tr>${row.map(c => `<td>${c}</td>`).join("")}</tr>`).join("")}</tbody></table></div>`;
  }
  function section(id, number, title, content, lead = "") {
    return `<section class="article-section" id="section-${id}"><h2><span class="section-number">${number}</span>${title}</h2>${lead ? `<p class="section-lead">${lead}</p>` : ""}${content}</section>`;
  }
  function stateTone(value) {
    if (/未用于|遗留|本模式不用/.test(value)) return "gray";
    if (/固定|常参/.test(value)) return "blue";
    if (/待确认|条件/.test(value)) return "amber";
    return "";
  }
  function modeCard(m) {
    return `<a href="#mode/${m.id}" class="mode-card"><div class="card-top"><span class="mode-no">${m.code === null ? "SUPERVISION" : "MODE " + String(m.code).padStart(2, "0")}</span>${pill(m.family)}<span class="card-arrow">↗</span></div><h3>${esc(m.name)}<small>${esc(m.english)}</small></h3><p>${esc(m.summary)}</p><div class="feature-line">${m.features.slice(0, 3).map(f => `<span>${esc(f)}</span>`).join("")}</div></a>`;
  }
  function findingCard(f) {
    return `<article class="finding" id="finding-${f.id}"><div class="finding-head">${pill(f.id + " · " + f.priority, f.priority === "P0" ? "red" : "amber")}<h3>${esc(f.title)}</h3></div><p>${inline(f.evidence)}</p>${f.recommendation ? `<p class="recommendation">建议 · ${inline(f.recommendation)}</p>` : ""}</article>`;
  }
  function functionLink(f, selected = false) {
    return `<a class="function-link ${selected ? "selected" : ""}" href="#functions?file=${encodeURIComponent(f.path)}&fn=${encodeURIComponent(f.name)}"><code>${esc(f.name)}()</code><small>${esc(f.brief)} <span class="muted">· L${f.line}</span></small></a>`;
  }

  function navigation() {
    const groups = ["动态步态", "脉冲助力", "跨侧助力", "选择策略", "特殊模式", "独立监督"];
    $("#navigation").innerHTML = `<a class="nav-item" href="#overview" data-nav="overview"><span class="nav-icon">◫</span>知识库总览</a>` + groups.map(group =>
      `<div class="nav-group-label">${esc(group)}</div>` + D.modes.filter(m => m.family === group).map(m => `<a class="nav-item" href="#mode/${m.id}" data-nav="mode/${m.id}"><span class="nav-code">${m.code === null ? "WD" : String(m.code).padStart(2, "0")}</span>${esc(m.name)}${m.id === "wear" ? `<span class="nav-tag">例外</span>` : ""}</a>`).join("")
    ).join("") + `<div class="nav-group-label">参考与追溯</div><a class="nav-item" href="#parameters" data-nav="parameters"><span class="nav-icon">≋</span>全局字段审计<span class="nav-tag">${D.fields.length}</span></a><a class="nav-item" href="#functions" data-nav="functions"><span class="nav-icon">⌘</span>源码与函数<span class="nav-tag">${D.functions.length}</span></a><a class="nav-item" href="#doc/0" data-nav="doc/0"><span class="nav-icon">▤</span>逆向需求原文</a><a class="nav-item" href="#issues" data-nav="issues"><span class="nav-icon">◇</span>问题与优化评估<span class="nav-tag">${D.issues.length}</span></a>`;
  }

  function overview() {
    const families = ["全部", "动态步态", "脉冲助力", "跨侧助力", "选择策略", "特殊模式", "独立监督"];
    main.innerHTML = header("CONTROL LOGIC / LOCAL REFERENCE", "模式控制知识库", "把历史代码拆成可检索的行为、公式与证据。看清每一段助力从哪里来，以及哪些规则仍需要确认。",
      `<div class="hero-date"><b>SNAPSHOT · ${D.date}</b>${pill("逆向重建 · 待确认草案", "amber")}</div>`) +
      `<div class="metrics"><div class="metric"><strong>10</strong><span class="metric-foot">个模式</span><span class="metric-label">另有独立穿戴监督</span></div><div class="metric"><strong>${controlPrivate}</strong><span class="metric-foot">个私有函数</span><span class="metric-label">用途与状态变化已注释</span></div><div class="metric"><strong>16</strong><span class="metric-foot">项 S2 评估</span><span class="metric-label">区分旧问题与迁移问题</span></div><div class="metric"><strong>${D.evidence.records.length}</strong><span class="metric-foot">条主机复现</span><span class="metric-label">有输入、有结果、有源码指纹</span></div></div>` +
      `<div class="start-panel"><div><h3>从一个变量，追到最终力矩</h3><p>支持中文、变量名、函数名和需求编号。按 Ctrl K 快速检索。</p></div><div class="suggestions">${["Ktime", "little_step_timer", "固定为1", "N-03"].map(q => `<button data-search="${q}">${q} ↗</button>`).join("")}</div></div>` +
      `<div class="section-head"><h2>模式目录 <span class="muted" style="font:10px var(--mono);margin-left:8px">MODE INDEX</span></h2><div class="chips">${families.map(f => `<button class="chip ${homeFamily === f ? "active" : ""}" data-family="${f}">${f}</button>`).join("")}</div></div><div class="mode-grid">${D.modes.filter(m => homeFamily === "全部" || m.family === homeFamily).map(modeCard).join("")}</div>` +
      `<div class="section-head"><h2>阅读前，先区分事实与意图</h2><a class="sub" href="#doc/0">查看完整需求 ↗</a></div>` +
      table(["标签", "含义", "阅读方式"], [[pill("U · 已明确"), "会话明确的实现约束", "正常纯力矩 MIT；穿戴探测允许速度和 KD。"], [pill("C · 代码事实", "blue"), "程序确实这样计算", "不等于产品需求合理或已被批准。"], [pill("I / P · 推测与建议", "amber"), "意图推断 / 候选需求", "确认后才能据此改变控制行为。"], [pill("Q · 待决", "gray"), "现有证据不足", "保留问题，不能用经验数字或测试通过填空。"]]) +
      `<div class="notice"><b>当前边界：</b>算法已提取，业务模式入口、IMU / 识别生产链、真实力矩反馈与恢复流程仍未完整接通。本页公式演算为阅读辅助，不能替代新机构标定或实机验证。</div>`;
  }

  function modePage(id) {
    const m = D.modes.find(item => item.id === id);
    if (!m) return missing();
    const headings = [["inputs", "01", "输入依赖"], ["logic", "02", "计算过程"], ["formula", "03", "公式与演算"], ["states", "04", "状态与时间"], ["parameters", "05", "参数作用审计"], ["code", "06", "实现与源码"], ["questions", "07", "需求与已知问题"]];
    let content = section("inputs", "01", "输入依赖", table(["输入", "定义", "条件 / 限制"], m.inputs.map(r => r.map(esc))));
    content += section("logic", "02", "当前计算过程", `<div class="steps">${m.steps.map((s, i) => `<div class="step"><span class="step-dot">${String(i + 1).padStart(2, "0")}</span><div><h3>${esc(s[0].split(" · ").slice(1).join(" · ") || s[0])}</h3><p>${esc(s[1])}</p></div></div>`).join("")}</div>`, "以下依据有效语句与调用顺序重建，不把旧注释当作已批准需求。");
    content += section("formula", "03", "公式与演算", m.formulas.map(f => `<div class="formula-block"><div class="formula-label">${esc(f[0])}</div><div class="formula-expression">${esc(f[1])}</div><div class="formula-note">${esc(f[2])}</div></div>`).join("") + labMarkup(m));
    content += section("states", "04", "状态与时间", table(["阶段", "含义", "进入 / 退出规则"], m.states.map(r => r.map(esc))));
    content += section("parameters", "05", "参数作用审计", table(["变量 / 参数", "当前值 / 来源", "状态", "如何影响计算"], m.parameters.map(r => [mono(r[0]), esc(r[1]), pill(r[2], stateTone(r[2])), esc(r[3])])), "有引用不等于有调节作用。固定为 1、条件生效和未用于输出已分别标注。");
    content += section("code", "06", "实现与源码", m.sources.map(path => {
      const src = sourceByPath.get(path); if (!src) return "";
      const funcs = D.functions.filter(f => f.path === path);
      const entries = funcs.filter(f => !f.private || !f.name.includes("_phase_")).slice(0, 7);
      return `<div class="source-label">${esc(path)} · ${src.lines} LINES</div><div class="function-list">${(entries.length ? entries : funcs.slice(0, 3)).map(f => functionLink(f)).join("")}</div><div style="margin:8px 0 20px"><a class="row-action" href="#functions?file=${encodeURIComponent(path)}">查看本文件全部 ${funcs.length} 个函数 ↗</a></div>`;
    }).join(""));
    content += section("questions", "07", "需求与已知问题", `<div class="req-links">${m.requirements.map(q => `<a href="#doc/0?find=${encodeURIComponent(q)}">${esc(q)} ↗</a>`).join("")}</div><div style="margin:20px 0">${m.issues.map(id => D.issues.find(f => f.id === id)).filter(Boolean).map(findingCard).join("")}</div><div class="questions"><h3>仍需确认</h3><ul>${m.questions.map(q => `<li>${esc(q)}</li>`).join("")}</ul></div>`);
    main.innerHTML = header(`${m.code === null ? "SUPERVISION" : "MODE " + String(m.code).padStart(2, "0")} / ${m.english}`, esc(m.name), esc(m.summary), `<div class="hero-date">${pill(m.family)}<div style="margin-top:8px">${pill(m.id === "exercise" ? "当前阻尼功能未保留" : "算法现状 · 非批准规格", "amber")}</div></div>`) +
      `<div class="feature-summary">${m.features.map(f => pill(f, "gray")).join("")}</div><div class="article-layout"><div class="article-content">${content}</div><aside class="article-toc"><div class="toc-label">ON THIS PAGE</div>${headings.map(([key, number, title]) => `<a href="#mode/${m.id}?at=${key}">${number} &nbsp; ${title}</a>`).join("")}<div style="margin-top:20px">${m.id !== "wear" ? `<a href="#mode/wear">独立穿戴监督 ↗</a>` : ""}<a href="#doc/0">逆向需求原文 ↗</a><a href="#overview">返回模式目录 ↗</a></div></aside></div>`;
    updateLab(m);
  }

  function range(name, title, value, min, max, step, unit = "") {
    return `<label><span>${title}<output data-output="${name}">${value}${unit}</output></span><input type="range" name="${name}" value="${value}" min="${min}" max="${max}" step="${step}" data-unit="${unit}" aria-label="${title}"></label>`;
  }
  function numeric(name, title, value, min, max, step) {
    return `<label><span>${title}</span><input type="number" name="${name}" value="${value}" min="${min}" max="${max}" step="${step}" aria-label="${title}"></label>`;
  }
  function labMarkup(m) {
    if (!m.lab || m.lab === "wear" || m.lab === "exercise") return "";
    let controls = "", label = "公式演算";
    if (m.lab === "gait") {
      label = "只改变时间包络，观察主体乘积";
      controls = range("gain", "挡位角差增益", .7, .2, .9, .1) + range("amplitude", "锁存角差幅值", 20, 0, 70, 1, "°") + range("position", "位置修正", .7, .3, 1, .05) + range("angle", "摆角幅度修正", .6, 0, 1, .05) + range("t1", "上升结束 t1", .2, .05, .6, .05, "s") + range("t2", "包络结束 t2", 1, .7, 2, .1, "s");
      if (m.soft) controls += range("down", "柔和渐入", .6, .2, 1, .05);
    } else if (m.lab === "pulse" || m.lab === "weak") {
      label = m.lab === "weak" ? "等待正向运动之后的延迟与助力段" : "触发之后的一次正弦段";
      controls = range("amplitude", "主力矩幅值 A", 5, 1, 8, 1, " N·m") + range("period", "周期参数 T", 1.2, .2, 3, .1, "s");
      if (m.gain) controls += range("gain", "本侧增益", 1, 0, 4, .1);
    } else if (m.lab === "demo") {
      label = "固定一组反馈，计算本周期力矩";
      controls = range("time", "轨迹相位 t", .25, 0, 1, .01, "s") + numeric("position", "单侧实测位置 / deg", -30, -180, 180, 1) + numeric("velocity", "单侧实测速度 / rpm", 0, -200, 200, 1) + range("p", "主控内部 P", .05, .05, .3, .01) + range("d", "主控内部 D", .06, .04, .08, .001);
    } else if (m.lab === "ai") {
      label = "旧规则的候选计数选择器";
      controls = range("count", "连续候选次数", 20, 0, 40, 1) + `<label><span>当前识别类别</span><select name="candidate"><option value="yes">候选：步行 / 上楼 / 骑行</option><option value="no">非候选：站立 / 散步 / 下楼</option></select></label><label><span>此前子模式</span><select name="previous"><option value="soft">柔和</option><option value="strong">强力</option></select></label>`;
    }
    return `<div class="lab" data-lab="${m.lab}"><div class="lab-header"><h3>${label}</h3><span>READ-ONLY / 教学示意</span></div><div class="lab-body"><div class="lab-controls">${controls}</div><div><div id="lab-chart"></div><div id="lab-numbers" class="lab-number"></div><p class="plot-caption">仅演示本段公式，未模拟完整触发器、真实反馈、仲裁、执行器限制或电机闭环。滑块不会修改固件参数，也不发送硬件命令。</p></div></div></div>`;
  }
  function plot(series, duration, yMax, markers = []) {
    const w = 550, h = 230, left = 44, right = 15, top = 20, bottom = 35;
    const xx = t => left + t / duration * (w - left - right);
    const yy = value => top + (yMax - value) / (2 * yMax) * (h - top - bottom);
    let svg = `<svg class="plot" viewBox="0 0 ${w} ${h}" role="img" aria-label="力矩或包络随时间变化的公式示意图">`;
    for (let i = 0; i <= 4; i++) {
      const v = yMax - 2 * yMax * i / 4;
      svg += `<line class="grid" x1="${left}" x2="${w - right}" y1="${yy(v)}" y2="${yy(v)}"/><text x="${left - 8}" y="${yy(v) + 3}" text-anchor="end">${v.toFixed(1)}</text>`;
      const t = duration * i / 4;
      svg += `<line class="grid" y1="${top}" y2="${h - bottom}" x1="${xx(t)}" x2="${xx(t)}"/><text x="${xx(t)}" y="${h - 15}" text-anchor="middle">${t.toFixed(2)}</text>`;
    }
    for (const s of markers) svg += `<line x1="${xx(s.t)}" x2="${xx(s.t)}" y1="${top}" y2="${h - bottom}" stroke="#c7b28d" stroke-dasharray="3 4"/><text x="${xx(s.t)+4}" y="${top+9}">${esc(s.name)}</text>`;
    series.forEach((s, index) => {
      const points = Array.from({length: 201}, (_, i) => { const t = duration * i / 200; return `${xx(t).toFixed(2)},${yy(s.fn(t)).toFixed(2)}`; }).join(" ");
      svg += `<polyline class="curve ${index ? "secondary" : ""}" points="${points}"/>`;
    });
    svg += `<text x="${w-right}" y="${h-2}" text-anchor="end">时间 / s</text></svg><div class="legend">${series.map(s => `<span>${esc(s.label)}</span>`).join("")}</div>`;
    return svg;
  }
  function updateLab(m) {
    const lab = $(".lab"); if (!lab) return;
    const values = {};
    lab.querySelectorAll("input,select").forEach(input => {
      if (input.type === "range" || input.type === "number") {
        let value = Number(input.value);
        if (!Number.isFinite(value)) value = Number(input.min) || 0;
        value = Math.min(Number(input.max), Math.max(Number(input.min), value));
        values[input.name] = value;
        const out = lab.querySelector(`[data-output="${input.name}"]`); if (out) out.textContent = value + (input.dataset.unit || "");
      } else values[input.name] = input.value;
    });
    let graph = "", numbers = [];
    if (m.lab === "gait") {
      const peak = values.gain * values.amplitude * values.position * values.angle * (m.soft ? values.down : 1);
      const env = t => t <= values.t1 ? t / values.t1 : t <= values.t2 ? (values.t2-t)/(values.t2-values.t1) : 0;
      graph = plot([{label:"主体力矩 / N·m", fn:t=>peak*env(t)}], values.t2 * 1.15, Math.max(1, peak*1.2), [{t:values.t1,name:"t1"},{t:values.t2,name:"t2"}]);
      numbers = [[peak.toFixed(2), "主体峰值 / N·m"], [values.t1.toFixed(2), "上升时长 / s"], [values.t2.toFixed(2), "本次有效期 / s"]];
    } else if (m.lab === "pulse" || m.lab === "weak") {
      const duration = values.period, delay = m.lab === "weak" ? .2 * duration : 0, H = (m.lab === "weak" ? .85 : .9) * duration;
      const amp = values.amplitude * (m.gain ? values.gain : 1), ratio = m.lab === "weak" ? -.25 : -.3;
      const fn = t => { const a = t-delay; return a >= 0 && a < H ? -amp*Math.sin(Math.PI*a/H) : 0; };
      graph = plot([{label:"主侧意图 / N·m",fn},{label:"配合侧意图 / N·m",fn:t=>ratio*fn(t)}], delay+duration*1.1, Math.max(1,amp*1.15), [{t:delay+H,name:"H"},{t:delay+duration,name:"T"}]);
      numbers = [[amp.toFixed(2), "主侧名义峰值 / N·m"], [H.toFixed(2), "正弦有效段 / s"], [delay.toFixed(2), "固定延迟 / s"]];
    } else if (m.lab === "demo") {
      const f = t => values.p * (-30+50*Math.sin(2*Math.PI*t)-values.position)-values.d*values.velocity;
      const torque = f(values.time), reference = -30+50*Math.sin(2*Math.PI*values.time);
      graph = plot([{label:"固定反馈下的未限幅左侧力矩 / N·m",fn:f}],1,Math.max(1,Math.abs(values.p*(-30-values.position)-values.d*values.velocity)+50*values.p)*1.15,[{t:values.time,name:"当前"}]);
      numbers = [[reference.toFixed(2), "参考角度 / deg"], [(reference-values.position).toFixed(2), "位置误差 / deg"], [torque.toFixed(2), "未限幅意图 / N·m"]];
    } else if (m.lab === "ai") {
      const selected = values.candidate === "no" ? "柔和" : values.count >= 40 ? "强力" : values.previous === "strong" ? "强力" : "柔和";
      graph = `<div style="padding:30px 12px"><div class="eyebrow">SELECTED ALGORITHM</div><h2 style="font-size:42px;color:#356944;margin:10px 0">${selected}</h2><p class="muted" style="font-size:12px">${values.candidate === "no" ? "非候选结果：计数清零，立即选择柔和。" : values.count >= 40 ? "候选达到40次：选择强力。" : "候选不足40次：保留此前子模式，而不是每次强制选柔和。"}</p><div style="height:7px;background:#edf2e7;border-radius:4px;overflow:hidden"><div style="height:100%;width:${values.candidate === "no" ? 0 : values.count/40*100}%;background:#6fa182"></div></div></div>`;
      numbers = [[String(values.candidate === "no" ? 0 : values.count), "候选计数 / 次"], [(values.count*.03).toFixed(2), "标称累计时间 / s"]];
    }
    $("#lab-chart").innerHTML = graph;
    $("#lab-numbers").innerHTML = numbers.map(n=>`<div><b>${esc(n[0])}</b><span>${esc(n[1])}</span></div>`).join("");
  }

  function inline(text) {
    let value = esc(text);
    value = value.replace(/`([^`]+)`/g, "<code>$1</code>").replace(/\*\*([^*]+)\*\*/g,"<strong>$1</strong>");
    value = value.replace(/\[([^\]]+)\]\(([^)]+)\)/g, (_, label, target) => {
      const doc = D.documents.find(d=>d.filename===target);
      if (doc) return `<a href="#doc/${doc.id}">${label}</a>`;
      if (target === "control_review_evidence.json") return `<a href="../control_review_evidence.json" download>${label}</a>`;
      return label;
    });
    return value;
  }
  function markdown(text, prefix) {
    const lines = text.split(/\r?\n/); let out = "", list = false, code = false, codeLines = [], heading = 0;
    const closeList = () => { if(list){out+="</ul>";list=false;} };
    for (let i=0;i<lines.length;i++) {
      const line=lines[i];
      if (line.startsWith("```")) {closeList();if(code){out+=`<pre><code>${esc(codeLines.join("\n"))}</code></pre>`;codeLines=[];}code=!code;continue;}
      if(code){codeLines.push(line);continue;}
      if(!line.trim()){closeList();continue;}
      if(/^\|/.test(line)) {
        closeList();const tableLines=[];while(i<lines.length&&/^\|/.test(lines[i]))tableLines.push(lines[i++]);i--;
        const cells = row=>row.trim().replace(/^\||\|$/g,"").split("|").map(c=>c.trim());
        const data=tableLines.map(cells);const head=data.shift()||[];if(data.length&&data[0].every(c=>/^:?-+:?$/.test(c)))data.shift();
        out+=table(head,data.map(row=>row.map(inline)));continue;
      }
      const h=/^(#{1,4})\s+(.*)/.exec(line);
      if(h){closeList();out+=`<h${h[1].length} id="${prefix}-h-${heading++}">${inline(h[2])}</h${h[1].length}>`;continue;}
      if(/^[-*] |^\d+\. /.test(line)){if(!list){out+="<ul>";list=true;}out+=`<li>${inline(line.replace(/^[-*] |^\d+\. /,""))}</li>`;continue;}
      if(line.startsWith(">")){closeList();out+=`<blockquote>${inline(line.replace(/^>\s?/,""))}</blockquote>`;continue;}
      closeList();out+=`<p>${inline(line)}</p>`;
    }
    closeList();return out;
  }
  function docPage(id, params) {
    const doc=D.documents.find(d=>d.id===id);if(!doc)return missing();
    const head = header("REQUIREMENTS & REVIEW",esc(doc.title),"保留完整原文。C 是代码事实，P 是候选要求；旧行为和经验数值不自动成为批准规格。");
    const headings=[...doc.text.matchAll(/^##\s+(.+)$/gm)].map(m=>m[1]);
    main.innerHTML=head+`<div class="doc-picker">${D.documents.map(d=>`<a class="${d.id===id?"active":""}" href="#doc/${d.id}">${esc(d.title)}</a>`).join("")}</div><div class="toolbar"><span class="reading-note">本地快照 · ${D.date}</span><button class="button" data-download-doc="${id}">下载 Markdown ↧</button></div><div class="doc-layout"><article class="markdown">${markdown(doc.text,"document")}</article><aside class="article-toc"><div class="toc-label">DOCUMENT SECTIONS</div>${headings.map((h,i)=>`<a href="#doc/${id}?at=heading-${i}">${esc(h)}</a>`).join("")}</aside></div>`;
    const find=params.get("find");
    if(find) requestAnimationFrame(()=>highlightDocument(find));
    const at=params.get("at");
    if(at?.startsWith("heading-"))requestAnimationFrame(()=>{const idx=Number(at.split("-")[1]);const target=$$(".markdown h2")[idx];target?.scrollIntoView();});
  }
  function $$(s,root=document){return [...root.querySelectorAll(s)];}
  function highlightDocument(term) {
    const root=$(".markdown");if(!root)return;
    const walker=document.createTreeWalker(root,NodeFilter.SHOW_TEXT);const nodes=[];while(walker.nextNode())nodes.push(walker.currentNode);
    for(const node of nodes){const idx=node.textContent.toLowerCase().indexOf(term.toLowerCase());if(idx>=0){const frag=document.createDocumentFragment();frag.append(node.textContent.slice(0,idx));const mark=document.createElement("mark");mark.textContent=node.textContent.slice(idx,idx+term.length);frag.append(mark,node.textContent.slice(idx+term.length));node.replaceWith(frag);mark.scrollIntoView({block:"center"});break;}}
  }

  function fieldPage(params) {
    const category=params.get("filter")||"全部",query=params.get("q")||"";
    main.innerHTML=header("STATE & PARAMETER AUDIT","全局字段审计","132 个字段中，只有一部分必须跨周期保存。按输入、状态、临时量、固定参数与遗留量检索，避免把“计算过”当作“影响输出”。")+
      `<div class="notice teal"><b>一个静态实例 · 1,400 B。</b> 920 B 为数组。不是每个模式各分配一份；循环下标、临时中间量和无效旧链仍有精简空间。</div><div class="chips">${["全部","状态","输入","派生","临时","常参","遗留"].map(c=>`<button class="chip ${category===c?"active":""}" data-field-filter="${c}">${c}</button>`).join("")}</div><input class="local-search" id="field-search" placeholder="在字段中检索，例如 damping、角差、计时…" value="${esc(query)}" aria-label="筛选字段"><div id="field-results"></div>`;
    fieldResults(category,query);
  }
  function fieldResults(category,query){
    const terms=splitTerms(query);const fields=D.fields.filter(f=>(category==="全部"||f.category===category)&&terms.every(t=>(f.name+" "+f.description).toLowerCase().includes(t)));
    $("#field-results").innerHTML=`<div class="field-count">${fields.length} / ${D.fields.length} FIELDS</div>`+(fields.length?table(["字段","类型","分类","用途、单位与现状"],fields.map(f=>[mono(f.name),mono(f.type),pill(f.category,stateTone(f.category)),esc(f.description.replace(/^\[.*?\]\s*/,""))])):`<div class="empty-state"><strong>没有匹配的字段</strong>试试变量名的一部分，或切换到全部分类。</div>`);
  }
  function functionPage(params){
    const path=params.get("file")||"",name=params.get("fn")||"",query=params.get("q")||"";
    let funcs=D.functions.filter(f=>(!path||f.path===path)&&splitTerms(query).every(t=>(f.name+" "+f.brief+" "+f.documentation).toLowerCase().includes(t)));
    let selected=funcs.find(f=>f.name===name)||funcs[0];
    main.innerHTML=header("SOURCE SNAPSHOT & FUNCTION INDEX","源码与函数","搜索函数名、用途或状态变量；查看当前快照的真实函数体与逐函数注释。源文件指纹用于核对版本，不表示算法已通过实机验证。")+
      `<div class="toolbar"><select id="source-file" aria-label="选择源文件"><option value="">全部源文件</option>${D.sources.map(s=>`<option value="${esc(s.path)}" ${path===s.path?"selected":""}>${esc(s.path)}</option>`).join("")}</select><span class="field-count">${funcs.length} FUNCTIONS · ${controlPrivate} CONTROL PRIVATE</span></div><input id="function-search" class="local-search" placeholder="筛选函数名或注释，例如 phase_31、时间包络…" value="${esc(query)}" aria-label="筛选函数"><div class="function-browser"><div class="function-sidebar" id="function-list">${funcs.map(f=>functionLink(f,f===selected)).join("")||"没有匹配函数"}</div><div id="function-detail">${selected?sourceDetail(selected):'<div class="empty-state">尝试其他文件或关键字</div>'}</div></div>`;
  }
  function sourceDetail(f){
    const src=sourceByPath.get(f.path), lines=src.text.split("\n");const first=Math.max(1,f.docLine),last=Math.min(lines.length,f.endLine);
    return `<div class="code-panel"><div class="code-panel-head"><div><code>${esc(f.name)}()</code><div style="font-size:9px;margin-top:6px">${esc(f.path)} · L${f.line}–${f.endLine} ${f.private?"· STATIC":""}</div></div><div><button class="button" data-copy-ref="${esc(f.path+':'+f.line)}">复制位置</button> <button class="button" data-download-source="${esc(f.path)}">下载源码</button></div></div>${f.brief!==f.name?`<div class="code-explanation">${esc(f.documentation.replace(/^\/\*\*\s*/,""))}</div>`:""}<div class="code-scroll"><pre class="source-code">${lines.slice(first-1,last).map((line,i)=>`<span class="code-line ${/^\s*(\/\*|\*|\/\/)/.test(line)?"comment":""} ${first+i===f.line?"focus-line":""}" data-line="${first+i}">${esc(line)||" "}</span>`).join("")}</pre></div><div class="hash-note">SHA-256 ${esc(src.sha256)}</div></div>`;
  }
  function issuesPage(params){
    const severity=params.get("severity")||"全部";
    const issues=D.issues.filter(f=>severity==="全部"||f.priority===severity);
    main.innerHTML=header("FINDINGS & EVIDENCE","问题与优化评估","先修配置、输出边界和生命周期，再简化经验公式。既有回归证明其覆盖范围内的行为，不能证明算法合理或物理效果有效。")+
      `<div class="notice"><b>P0</b> 是完整实机运动验收前须闭合的条件；<b>P1</b> 是重要行为/接口问题；<b>P2</b> 是结构与维护性。优先级不代替正式风险分析。</div><div class="section-head"><h2>当前发现</h2><div class="chips">${["全部","P0","P1","P2","旧版"].map(p=>`<button class="chip ${severity===p?"active":""}" data-severity="${p}">${p}</button>`).join("")}</div></div><div class="issue-grid">${issues.map(findingCard).join("")}</div><div class="section-head"><h2>主机复现证据</h2><a href="#doc/1" class="sub">完整优化路线 ↗</a></div><div class="compare-grid">${evidenceCards()}</div><div class="notice teal">仅主机仿真，没有发送硬件命令。原始记录包含源文件 SHA-256。<a href="../control_review_evidence.json" download>下载证据 JSON ↧</a></div>`;
    const at=params.get("at");if(at)requestAnimationFrame(()=>$("#finding-"+at)?.scrollIntoView());
  }
  function evidenceCards(){
    const labels={deadband_after_slew:["死区后的发送变化","配置 0.05 N·m / 周期，最大报文跳变",r=>r.maximum_sent_step_nm+" N·m"],normal_to_probe:["正常转探测","此前 3 N·m，下一帧前馈直接为0，变化",r=>r.sent_step_nm+" N·m"],soft_low_physical_limit:["低上限挡位异常","M=1 N·m 时，柔和1挡 / 8挡上限",r=>r.gear1_limit_nm+" / "+r.gear8_limit_nm+" N·m"],demo_without_imu:["演示额外依赖IMU","公式不使用IMU，但统一校验拒绝",r=>"Step = "+r.step_accepted],exercise:["锻炼阻尼未保留","输出有效，但左右力矩均为零",()=>"0 / 0 N·m"]};
    return D.evidence.records.map(r=>{const l=labels[r.case];return `<div class="evidence-card"><div class="case-name">${esc(r.case)}</div><h3>${esc(l[0])}</h3><p>${esc(l[1])}</p><strong>${esc(l[2](r))}</strong></div>`;}).join("");
  }

  function splitTerms(query){return query.trim().toLowerCase().split(/\s+/).filter(Boolean);}
  const records=[];
  D.modes.forEach(m=>records.push({kind:"模式",title:m.name+" · "+m.english,text:JSON.stringify(m),description:m.summary,meta:m.family,url:"mode/"+m.id}));
  D.fields.forEach(f=>records.push({kind:"参数",title:f.name,text:f.name+" "+f.description,description:f.description,meta:f.category,url:"parameters?q="+encodeURIComponent(f.name)}));
  D.functions.forEach(f=>{const src=sourceByPath.get(f.path);records.push({kind:"函数",title:f.name+"()",text:f.name+" "+f.brief+" "+f.documentation+" "+src.text.split("\n").slice(f.line-1,f.endLine).join("\n"),description:f.brief,meta:f.path+":"+f.line,url:"functions?file="+encodeURIComponent(f.path)+"&fn="+encodeURIComponent(f.name)});});
  D.issues.forEach(f=>records.push({kind:"问题",title:f.id+" · "+f.title,text:JSON.stringify(f),description:f.evidence,meta:f.priority,url:"issues?at="+f.id}));
  D.documents.forEach(doc=>{
    doc.sections.forEach(s=>records.push({kind:"文档",title:s.title,text:s.markdown,description:s.markdown.replace(/[#*`|]/g," ").slice(0,200),meta:doc.title,url:"doc/"+doc.id+"?find="+encodeURIComponent(s.title)}));
    doc.text.split("\n").forEach(line=>{
      const id=/(?:\*\*|\|\s*)([UCPQI]-(?:[A-Z]+-)?\d{2})/.exec(line);
      if(id)records.push({kind:"需求",title:id[1],text:line,description:line.replace(/[#*`|]/g," "),meta:doc.title,url:"doc/"+doc.id+"?find="+id[1]});
    });
  });
  function highlight(text,terms){
    text=String(text);const ranges=[];
    for(const term of terms){let at=text.toLowerCase().indexOf(term),round=0;while(at>=0&&round++<8){ranges.push([at,at+term.length]);at=text.toLowerCase().indexOf(term,at+term.length);}}
    ranges.sort((a,b)=>a[0]-b[0]);let result="",cursor=0;
    for(const [a,b] of ranges){if(a<cursor)continue;result+=esc(text.slice(cursor,a))+"<mark>"+esc(text.slice(a,b))+"</mark>";cursor=b;}
    return result+esc(text.slice(cursor));
  }
  function excerpt(record,terms){
    const raw=record.kind==="函数"?record.description+" "+record.text:record.kind==="模式"?record.description+" "+record.text:record.text;
    let at=-1;for(const t of terms){const index=raw.toLowerCase().indexOf(t);if(index>=0&&(at<0||index<at))at=index;}
    const start=Math.max(0,at-35);return (start?"…":"")+raw.slice(start,start+190).replace(/[{}\[\]"]/g," ")+(raw.length>start+190?"…":"");
  }
  function searchPage(params){
    const query=params.get("q")||"",kind=params.get("kind")||"全部",terms=splitTerms(query);
    $("#global-search").value=query;
    let found=terms.length?records.filter(r=>(kind==="全部"||r.kind===kind)&&terms.every(t=>r.text.toLowerCase().includes(t)||r.title.toLowerCase().includes(t))):[];
    found.sort((a,b)=>{const score=r=>(r.title.toLowerCase()===query.toLowerCase()?100:0)+terms.reduce((s,t)=>s+(r.title.toLowerCase().includes(t)?10:0),0)+(r.kind==="模式"?4:0)+(r.kind==="参数"?2:0);return score(b)-score(a);});
    main.innerHTML=header("GLOBAL KNOWLEDGE SEARCH","检索知识库",query?`关键字 ${mono(query)} · 多个词以空格分隔，需同时匹配。`:"输入模式、变量、函数或需求编号。所有检索均在本地完成。")+`<div class="chips">${tabTypes.map(k=>`<button class="chip ${kind===k?"active":""}" data-search-kind="${k}">${k}</button>`).join("")}</div><div class="result-count" role="status">${found.length} RESULTS ${found.length>100?"· 显示前100条，请增加关键字缩小范围":""}</div>`+
      (found.length?found.slice(0,100).map(r=>`<a class="search-result" href="#${esc(r.url)}"><div class="result-meta">${pill(r.kind,r.kind==="问题"?"amber":"")}<span>${esc(r.meta)}</span></div><h3>${highlight(r.title,terms)}</h3><p>${highlight(excerpt(r,terms),terms)}</p></a>`).join(""):`<div class="empty-state"><strong>${terms.length?"没有匹配结果":"从一个具体问题开始"}</strong>${terms.length?"尝试较短的变量名，或切换到全部类型。":"例如 Ktime、角差、little_step_timer 或 C-GAIT-06。"}</div>`);
  }
  function missing(){main.innerHTML='<div class="empty-state"><strong>找不到这个页面</strong><a href="#overview">返回知识库总览</a></div>';}
  function render(){
    const r=route();document.body.classList.remove("nav-open");$("#menu-button").setAttribute("aria-expanded","false");
    $$("[data-nav]").forEach(el=>el.classList.toggle("active",el.dataset.nav===r.path));
    let crumb="总览",title="模式控制知识库";
    if(r.path.startsWith("mode/")){const m=D.modes.find(m=>m.id===r.path.split("/")[1]);crumb=m?.name||"模式";title=crumb;modePage(r.path.split("/")[1]);}
    else if(r.path.startsWith("doc/")){crumb="需求与实现原文";docPage(r.path.split("/")[1],r.params);}
    else if(r.path==="parameters"){crumb="全局字段审计";fieldPage(r.params);}
    else if(r.path==="functions"){crumb="源码与函数";functionPage(r.params);}
    else if(r.path==="issues"){crumb="问题与优化评估";issuesPage(r.params);}
    else if(r.path==="search"){crumb="全文检索";searchPage(r.params);}
    else if(r.path==="overview")overview();
    else missing();
    $("#breadcrumb").innerHTML=`知识库 <span>/</span> <b>${esc(crumb)}</b>`;
    document.title=title+" · X1 → S2 本地知识库";
    if(r.path!=="search")$("#global-search").value="";
    const at=r.params.get("at");
    if(at&&r.path.startsWith("mode/"))requestAnimationFrame(()=>$("#section-"+at)?.scrollIntoView());
    else if(!at&&!r.params.get("find"))window.scrollTo(0,0);
  }

  function download(name,text,type="text/plain;charset=utf-8"){
    const url=URL.createObjectURL(new Blob([text],{type}));const a=document.createElement("a");a.href=url;a.download=name;document.body.append(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(url),1000);
  }
  async function copy(text){
    try{if(navigator.clipboard?.writeText)await navigator.clipboard.writeText(text);else{const t=document.createElement("textarea");t.value=text;document.body.append(t);t.select();if(!document.execCommand("copy"))throw Error("copy");t.remove();}toast("已复制源码位置");}catch{toast("浏览器未允许复制，请手动选择源码位置。");}
  }
  document.addEventListener("click",event=>{
    const target=event.target.closest("button,[data-route]");if(!target)return;
    if(target.dataset.search!==undefined)go("search?q="+encodeURIComponent(target.dataset.search));
    if(target.dataset.family){homeFamily=target.dataset.family;overview();}
    if(target.dataset.searchKind){const r=route();r.params.set("kind",target.dataset.searchKind);go("search?"+r.params);}
    if(target.dataset.fieldFilter){const r=route();r.params.set("filter",target.dataset.fieldFilter);go("parameters?"+r.params);}
    if(target.dataset.severity)go("issues?severity="+encodeURIComponent(target.dataset.severity));
    if(target.dataset.copyRef)copy(target.dataset.copyRef);
    if(target.dataset.downloadDoc){const d=D.documents.find(d=>d.id===target.dataset.downloadDoc);if(d)download(d.filename,d.text,"text/markdown;charset=utf-8");}
    if(target.dataset.downloadSource){const s=sourceByPath.get(target.dataset.downloadSource);if(s)download(s.name,s.text);}
  });
  let searchTimer;
  $("#global-search").addEventListener("input",event=>{clearTimeout(searchTimer);searchTimer=setTimeout(()=>{const path="search?q="+encodeURIComponent(event.target.value);history.replaceState(null,"","#"+path);render();},100);});
  document.addEventListener("input",event=>{
    if(event.target.closest(".lab")){const m=D.modes.find(m=>"mode/"+m.id===route().path);if(m)updateLab(m);}
    if(event.target.id==="field-search"){const r=route();r.params.set("q",event.target.value);history.replaceState(null,"","#parameters?"+r.params);fieldResults(r.params.get("filter")||"全部",event.target.value);}
    if(event.target.id==="function-search"){
      const r=route();r.params.set("q",event.target.value);history.replaceState(null,"","#functions?"+r.params);
      const path=r.params.get("file")||"",terms=splitTerms(event.target.value);
      const funcs=D.functions.filter(f=>(!path||f.path===path)&&terms.every(t=>(f.name+" "+f.brief+" "+f.documentation).toLowerCase().includes(t)));
      $("#function-list").innerHTML=funcs.map(f=>functionLink(f)).join("")||'<div class="reading-note">没有匹配函数</div>';
      $("#function-detail").innerHTML=funcs[0]?sourceDetail(funcs[0]):'<div class="empty-state">尝试其他关键字</div>';
    }
  });
  document.addEventListener("change",event=>{
    if(event.target.id==="source-file")go("functions?file="+encodeURIComponent(event.target.value));
    if(event.target.closest(".lab")){const m=D.modes.find(m=>"mode/"+m.id===route().path);if(m)updateLab(m);}
  });
  $("#menu-button").addEventListener("click",()=>{const open=document.body.classList.toggle("nav-open");$("#menu-button").setAttribute("aria-expanded",String(open));});
  $("#nav-overlay").addEventListener("click",()=>{document.body.classList.remove("nav-open");$("#menu-button").setAttribute("aria-expanded","false");});
  $("#print-button").addEventListener("click",()=>window.print());
  document.addEventListener("keydown",event=>{
    if((event.ctrlKey||event.metaKey)&&event.key.toLowerCase()==="k"){event.preventDefault();$("#global-search").focus();$("#global-search").select();}
    if(event.key==="Escape"){document.body.classList.remove("nav-open");$("#menu-button").setAttribute("aria-expanded","false");if(document.activeElement===$("#global-search"))$("#global-search").blur();}
  });
  window.addEventListener("hashchange",render);
  navigation();render();
})();
