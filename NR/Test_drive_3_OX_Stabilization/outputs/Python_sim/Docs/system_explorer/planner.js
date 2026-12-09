'use strict';
/* UI for the reviewed planner snapshot. It performs no network requests. */
window.ExplorerPlanner = (() => {
  const P = window.ADCS_PLANNER;
  const D = window.ADCS;
  const esc = value => String(value ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  const filters = {subsystem:'all', state:'all', query:''};
  const sections = ['overview', 'tasks', 'decisions', 'history'];
  const labels = {overview:'Project Overview', tasks:'Task Board', decisions:'Open Decisions', history:'Review History'};
  const taskById = id => P.tasks.find(task => task.id === id);
  const decisionById = id => P.decisions.find(decision => decision.id === id);
  const stateBadge = state => `<span class="task-state state-${esc(state)}">${esc(P.taskStates[state] || state)}</span>`;
  const count = state => P.tasks.filter(task => task.state === state).length;
  const section = (title, body) => `<section class="planner-section"><h3>${esc(title)}</h3>${body}</section>`;
  const list = values => `<ul>${values.map(value => `<li>${esc(value)}</li>`).join('')}</ul>`;
  const date = value => new Intl.DateTimeFormat('en-GB', {dateStyle:'medium', timeStyle:'short', timeZone:'Europe/Lisbon'}).format(new Date(value));
  const safeUrl = value => {
    try {const url = new URL(value); return url.origin === 'https://github.com' && url.pathname.startsWith('/Simons-3/cube-adcs-2026/') ? url.href : null;}
    catch {return null;}
  };
  function evidence(ids) {
    return `<div class="evidence-list">${ids.map(id => {
      const entry = P.evidence[id];
      const url = safeUrl(entry.url);
      return `<div class="evidence-item"><span class="evidence-kind">${esc(entry.kind.replaceAll('_',' '))}</span>${url ? `<a href="${esc(url)}" target="_blank" rel="noopener noreferrer">${esc(entry.title)} ↗</a>` : esc(entry.title)}${entry.sourceId ? `<button class="source-button" data-source="${esc(entry.sourceId)}">Read bundled source ↗</button>` : ''}${entry.note ? `<small>${esc(entry.note)}</small>` : ''}</div>`;
    }).join('')}</div>`;
  }
  function notes(id) {
    const entries = P.teamNotes[id] || [];
    return section('Team notes', entries.length ? entries.map(note => `<div class="team-note"><p>${esc(note.text)}</p>${note.author ? `<small>${esc(note.author)}</small>` : ''}</div>`).join('') : '<p class="muted">No team notes recorded. Human-authored notes are preserved separately from automated observations.</p>');
  }
  function blocks(ids) {
    return `<div class="related-blocks">${ids.map(id => `<a href="#map/${D.nodes[id].home}/node/${id}">◈ ${esc(D.nodes[id].name)} ↗</a>`).join('')}</div>`;
  }
  function snapshot() {
    return `<div class="planner-snapshot"><span class="snapshot-dot"></span><span>Reviewed <b>${esc(P.repository.branch)}</b> at <a href="${esc(P.repository.url)}/commit/${esc(P.repository.analyzedCommit)}" target="_blank" rel="noopener noreferrer"><code>${esc(P.repository.analyzedCommit.slice(0,7))}</code> ↗</a></span><span>${esc(date(P.repository.checkedAt))} · Lisbon</span></div>`;
  }
  function intro(title, description) {
    return `<div class="intro"><div><h2>${esc(title)}</h2><p>${esc(description)}</p></div><span class="pill">Evidence-led planning</span></div>${snapshot()}`;
  }
  function overview() {
    const open = P.decisions.filter(decision => decision.state === 'open').length;
    return intro('Where the project stands', 'Implementation, validation and unresolved decisions, linked to the system architecture.') + window.ExplorerGuidance.capabilityOverview() +
      `<div class="planner-stats"><a href="#tasks"><strong>${count('implemented')}</strong><span>Implemented scopes</span></a><a href="#tasks"><strong>${count('blocked')}</strong><span>Blocked tasks</span></a><a href="#decisions"><strong>${open}</strong><span>Open decisions</span></a><a href="#tasks"><strong>${count('unknown')}</strong><span>Delivery not verified</span></a></div>
      <div class="planner-overview-grid"><div><div class="subsystem-grid">${Object.entries(P.subsystems).map(([id,name]) => {
        const tasks = P.tasks.filter(task => task.subsystem === id);
        return `<article class="subsystem-card"><span class="detail-kicker">SUBSYSTEM</span><h3>${esc(name)}</h3><p>${tasks.filter(task=>task.state==='implemented').length} implemented · ${tasks.filter(task=>task.state==='blocked').length} blocked · ${tasks.length} tracked scopes</p><div class="state-dots">${tasks.map(task=>`<a href="#tasks/${task.id}" class="task-dot state-${task.state}" title="${esc(task.id+': '+task.title+' — '+P.taskStates[task.state])}" aria-label="${esc(task.id+': '+task.title)}"></a>`).join('')}</div><a class="text-link" href="#tasks/subsystem/${id}">Review tasks ↗</a></article>`;
      }).join('')}</div>${section('Review scope', `<p>${esc(P.repository.scope)}</p>${list(P.repository.limitations)}`)}</div>
      </div>
      <div class="notice">An implemented scope can still lack physical validation. There is no inferred project-completion percentage. Planned items describe the agreed scope; absence from main does not mean nobody has started them.</div>`;
  }
  function validationTable(task) {
    return `<div class="table-scroll"><table><thead><tr><th>Evidence dimension</th><th>State</th><th>Basis</th></tr></thead><tbody>${task.validation.map(item=>`<tr><td>${esc(P.validationKinds[item.kind])}</td><td><span class="validation-state ${esc(item.state)}">${esc(P.validationStates[item.state])}</span></td><td>${esc(item.note)}${item.evidence.length ? evidence(item.evidence) : ''}</td></tr>`).join('')}</tbody></table></div>`;
  }
  function taskDetail(task) {
    return `<article class="planner-detail" id="planner-detail"><div class="detail-kicker">TASK / ${esc(task.id)}</div><div class="planner-title-row"><h2>${esc(task.title)}</h2>${stateBadge(task.state)}</div><p>${esc(task.description)}</p><div class="planner-meta"><span>Owner / role <b>${esc(task.owner || 'Not assigned')}</b></span><span>Subsystem <b>${esc(P.subsystems[task.subsystem])}</b></span></div>
      ${section('Observation scope',`<p>${esc(task.observationScope)}</p>`)}
      ${window.ExplorerGuidance.dependencyGraph(task.id)}
      ${section('Validation is separate from implementation',validationTable(task))}
      ${task.dependsOn.length ? section('Dependencies',`<div class="related-blocks">${task.dependsOn.map(id=>`<a href="#tasks/${id}">${esc(id)} · ${esc(taskById(id).title)} ↗</a>`).join('')}</div>`) : ''}
      ${task.decisions.length ? section('Decisions affecting this task',`<div class="related-blocks">${task.decisions.map(id=>`<a href="#decisions/${id}">${esc(id)} · ${esc(decisionById(id).title)} ↗</a>`).join('')}</div>`) : ''}
      ${section('Documented acceptance / next evidence',list(task.acceptance))}${section('Related architecture blocks',blocks(task.blocks))}${notes(task.id)}${section('Evidence',evidence(task.evidence))}</article>`;
  }
  function taskBoard(selected) {
    const visible = P.tasks.filter(task => (filters.subsystem==='all'||task.subsystem===filters.subsystem) && (filters.state==='all'||task.state===filters.state) && `${task.id} ${task.title} ${task.description} ${task.owner||''}`.toLocaleLowerCase('en').includes(filters.query.toLocaleLowerCase('en')));
    return intro('Tasks, dependencies and evidence', 'Choose a task to inspect its documented scope, blockers, validation record and related blocks.') +
      `<div class="planner-filters"><label>Subsystem<select id="task-subsystem"><option value="all">All subsystems</option>${Object.entries(P.subsystems).map(([id,name])=>`<option value="${id}" ${filters.subsystem===id?'selected':''}>${esc(name)}</option>`).join('')}</select></label><label>State<select id="task-state"><option value="all">All states</option>${Object.entries(P.taskStates).map(([id,name])=>`<option value="${id}" ${filters.state===id?'selected':''}>${esc(name)}</option>`).join('')}</select></label><label class="task-search-label">Search tasks<input id="task-query" value="${esc(filters.query)}" placeholder="Task ID, topic or owner"></label><button id="clear-task-filters">Clear filters</button><span id="task-count" role="status">${visible.length} of ${P.tasks.length} tasks</span></div>
      <div class="task-board" id="task-board">${Object.entries(P.taskStates).filter(([id])=>filters.state==='all'||filters.state===id).map(([id,name])=>{
        const tasks=visible.filter(task=>task.state===id);
        return `<section class="task-column"><div class="column-heading">${stateBadge(id)}<span>${tasks.length}</span></div>${tasks.length ? tasks.map(task=>`<a class="task-card ${selected===task.id?'selected':''}" href="#tasks/${task.id}"><code>${esc(task.id)}</code><h3>${esc(task.title)}</h3><p>${esc(task.description)}</p><small>${esc(task.owner||'Not assigned')}</small><span class="task-card-bottom">${task.dependsOn.length ? task.dependsOn.length+' dependencies' : 'Review evidence'} ↗</span></a>`).join('') : '<p class="column-empty">No tasks in this view.</p>'}</section>`;
      }).join('')}</div>${visible.length ? '' : '<div class="notice" role="status">No tasks match these filters.</div>'}${taskById(selected) ? taskDetail(taskById(selected)) : '<div class="notice info-note">Select a card to inspect evidence. “Not verified” is distinct from “Planned”; ongoing work outside the reviewed scope is not inferred.</div>'}`;
  }
  function decisionDetail(item) {
    const affected = P.tasks.filter(task=>task.decisions.includes(item.id));
    return `<article class="planner-detail" id="planner-detail"><div class="detail-kicker">DECISION / ${esc(item.id)}</div><div class="planner-title-row"><h2>${esc(item.title)}</h2><span class="task-state state-${item.state==='open'?'blocked':'implemented'}">${item.state==='open'?'Open':'Resolved'}</span></div><p>${esc(item.question)}</p>${section('Decision owners / roles',`<p>${esc(item.owner||'Not assigned')}</p>`)}${section(item.resolution?'Earlier proposal · superseded by recorded adoption':'Documented proposal · not a decision',`<p>${esc(item.proposal)}</p>`)}${section(item.state==='open'&&item.resolution?'Adopted scope / remaining evidence':'Resolution',`<p>${esc(item.resolution||'No approved resolution recorded.')}</p>`)}${affected.length ? section('Affected tasks',`<div class="related-blocks">${affected.map(task=>`<a href="#tasks/${task.id}">${task.id} · ${esc(task.title)} ↗</a>`).join('')}</div>`) : ''}${section('Related blocks',blocks(item.blocks))}${notes(item.id)}${section('Evidence',evidence(item.evidence))}</article>`;
  }
  function decisions(selected) {
    return intro('Decisions and remaining evidence', `${P.decisions.filter(item=>item.state==='open').length} open evidence questions · ${P.decisions.filter(item=>item.state==='resolved').length} resolved choices. Recorded adoption and implementation are separate.`)+
      `<div class="decision-layout"><div class="decision-list">${P.decisions.map(item=>`<a class="decision-card ${item.id===selected?'selected':''}" href="#decisions/${item.id}"><span class="detail-kicker">${esc(item.id)} · ${item.state==='open'?'OPEN':'RESOLVED'}</span><h3>${esc(item.title)}</h3><p>${esc(item.question)}</p><small>${esc(item.owner||'Not assigned')}</small></a>`).join('')}</div><div>${decisionById(selected) ? decisionDetail(decisionById(selected)) : '<div class="planner-detail"><h2>Select a decision</h2><p>Read the adopted resolution, earlier proposal, affected work and versioned evidence. Plant/hardware questions remain open only for identification and validation; their architectural scope is already defined.</p></div>'}</div></div>`;
  }
  function history() {
    return intro('What changed between reviews', 'Engineering progress is separated from documentation updates. The first entry is a baseline, not an inferred weekly delta.')+
      `<div class="history-list">${[...P.history].reverse().map(entry=>`<article class="history-card"><div class="history-date">${esc(entry.date)}</div><h3>${esc(entry.summary)}</h3><div class="history-range">${entry.publicationState==='pending_merge' ? `Decision overlay at <code>${esc(entry.sourceCommit.slice(0,7))}</code> · recorded review status: PR #12 pending merge at ${esc(entry.date)} (historical observation) · implementation review unchanged at that time` : entry.fromCommit ? `<code>${esc(entry.fromCommit.slice(0,7))}</code> → <code>${esc(entry.toCommit.slice(0,7))}</code>` : `Initial baseline at <code>${esc(entry.toCommit.slice(0,7))}</code> · no earlier comparison`}</div>${entry.changes.map(change=>`<div class="history-change"><span class="evidence-kind">${esc(change.category)}</span><p>${esc(change.text)}</p>${change.tasks.length ? `<div class="related-blocks">${change.tasks.map(id=>`<a href="#tasks/${id}">${esc(id)} ↗</a>`).join('')}</div>` : ''}${evidence(change.evidence)}</div>`).join('')}</article>`).join('')}</div><div class="notice info-note">Each requested review compares against the last successfully reviewed commit, regardless of the interval. An explorer-only update is documentation activity, not a new ADCS capability.</div>`;
  }
  function render(tab, parts, target) {
    const selected=parts[1];
    if(tab==='tasks'&&selected==='subsystem'&&P.subsystems[parts[2]]){filters.subsystem=parts[2];filters.state='all';filters.query='';}
    target.innerHTML=tab==='overview'?overview():tab==='tasks'?taskBoard(selected):tab==='decisions'?decisions(selected):history();
    if(tab==='tasks') {
      const rerender=()=>render(tab,['tasks',selected],target);
      target.querySelector('#task-subsystem').onchange=event=>{filters.subsystem=event.target.value;rerender();};
      target.querySelector('#task-state').onchange=event=>{filters.state=event.target.value;rerender();};
      target.querySelector('#task-query').oninput=event=>{
        const position=event.target.selectionStart;
        filters.query=event.target.value;rerender();
        const input=target.querySelector('#task-query');input.focus();input.setSelectionRange(position,position);
      };
      target.querySelector('#clear-task-filters').onclick=()=>{filters.subsystem='all';filters.state='all';filters.query='';rerender();};
    }
  }
  function blockSection(id) {
    const tasks=P.tasks.filter(task=>task.blocks.includes(id));
    const decisions=P.decisions.filter(item=>item.blocks.includes(id));
    if(!tasks.length&&!decisions.length)return '';
    return `<section class="detail-section planner-block-section"><h3>Project planning</h3>${tasks.map(task=>`<a class="interface-link" href="#tasks/${task.id}">${esc(task.id)} · ${esc(task.title)}<span>${esc(P.taskStates[task.state])} ↗</span></a>`).join('')}${decisions.map(item=>`<a class="interface-link" href="#decisions/${item.id}">${esc(item.title)}<span>${item.state==='open'?'Open evidence':'Resolved decision'} ↗</span></a>`).join('')}</section>`;
  }
  function search(query) {
    const tasks=P.tasks.filter(task=>`${task.id} ${task.title} ${task.description}`.toLocaleLowerCase('en').includes(query)).map(task=>({title:`${task.id} · ${task.title}`,sub:`Task · ${P.taskStates[task.state]}`,url:`#tasks/${task.id}`}));
    const decisions=P.decisions.filter(item=>`${item.id} ${item.title} ${item.question}`.toLocaleLowerCase('en').includes(query)).map(item=>({title:`${item.id} · ${item.title}`,sub:`Decision · ${item.state}`,url:`#decisions/${item.id}`}));
    return [...tasks,...decisions];
  }
  return {sections, labels, render, blockSection, search};
})();
