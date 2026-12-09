'use strict';
/* Interpretation aids. Task state always comes from the reviewed planner. */
window.ExplorerGuidance = (() => {
  const G = window.ADCS_GUIDANCE, D = window.ADCS, P = window.ADCS_PLANNER;
  const esc = value => String(value ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  function reviewNotice() {
    const r=P.repository;
    return `<aside class="notice info-note decision-review" aria-label="Reviewed integrated implementation"><b>Integrated main snapshot · <code>${esc(r.analyzedCommit.slice(0,7))}</code></b><p>Ideal mathematical dynamics, the Python host demonstration, scoped webcam/replay/virtual-camera code and Windows launchers are integrated. Parameters and physical calibration remain unverified. Canonical S1, onboard algorithms, native C ABI/ctypes, the GS application and ESP32 operation remain separate work.</p><p>Reviewed ${esc(r.checkedAt)}. ${r.openPullRequests.length} open PRs and ${r.openIssues.length} open issues were returned at that check; private work is not inferred. PRs #12/#13/#14/#15/#16 were verified merged. This offline edition does not poll GitHub.</p>${sources(['webcam3d','plant3d','contract3d','launchers'])}</aside>`;
  }
  const sections = ['walkthroughs','glossary'];
  const labels = {walkthroughs:'Guided Walkthroughs',glossary:'Glossary'};
  const task = id => P.tasks.find(item => item.id === id);
  const taskLink = item => `<a class="dependency-card" data-dependency="${esc(item.id)}" href="#tasks/${esc(item.id)}"><code>${esc(item.id)}</code><b>${esc(item.title)}</b><span class="task-state state-${esc(item.state)}">${esc(P.taskStates[item.state])}</span></a>`;
  const sources = ids => `<div class="guidance-sources">${ids.map(id => `<button class="source-button" data-source="${esc(id)}">↗ ${esc(window.ADCS_SOURCES[id].title)}</button>`).join('')}</div>`;
  const termButton = id => `<button class="term-button" data-term="${esc(id)}">${esc(G.glossary[id].title)} <span aria-hidden="true">?</span></button>`;
  function nodeScope(id) {
    const implemented = P.tasks.filter(item => item.state === 'implemented' && item.blocks.includes(id));
    const context = G.contextScopes[id];
    if (!implemented.length && context && task(context.task).state === 'implemented') return {label:context.label, tasks:[context.task],context:true,explanation:context.description};
    if (!implemented.length) return null;
    return {label:implemented.map(item=>G.scopeLabels[item.id] || item.title).join(' · '),tasks:implemented.map(item=>item.id),context:false};
  }
  function scopeDetail(id) {
    const scope = nodeScope(id);
    if (!scope) return '';
    return `<section class="detail-section scope-detail"><h3>Implemented scope</h3><b>${esc(scope.label)}</b>${scope.context ? `<p>${esc(scope.explanation || 'Implemented code is projected into this architectural role; complete hardware or native integration is not implied.')}</p>` : ''}${scope.tasks.map(id=>`<p>${esc(task(id).observationScope)} <a class="text-link" href="#tasks/${id}">Review ${esc(id)} evidence ↗</a></p>`).join('')}</section>`;
  }
  function flowLegend() {
    return `<div class="flow-legend" aria-label="Interface legend">${Object.entries(G.flowTypes).map(([id,label])=>`<span class="flow-key flow-${id}"><i aria-hidden="true"></i>${esc(label)}</span>`).join('')}<span class="flow-key flow-mixed"><i aria-hidden="true"></i>Mixed categories · inspect directions</span></div>`;
  }
  const flowClass = id => `flow-${G.interfaces[id].flows.length>1?'mixed':G.interfaces[id].flows[0]}`;
  function interfaceDetails(edge) {
    const info=G.interfaces[edge.id];
    const row=(name,value)=>`<dt>${esc(name)}</dt><dd>${esc(value)}</dd>`;
    return `<section class="detail-section interface-facts"><h3>Interface at a glance</h3><div class="flow-tags">${info.flows.map(id=>`<span class="flow-key flow-${id}"><i aria-hidden="true"></i>${esc(G.flowTypes[id])}</span>`).join('')}</div><dl>${row('Medium',info.medium)}${row('Encoding / contract',info.encoding)}${row('Forward',info.forward)}${info.reverse?row('Return',info.reverse):''}${row('Rate / timing',info.frequency)}</dl>${info.signals.length ? `<div class="table-scroll"><table><caption>Documented signal examples · not a complete field layout</caption><thead><tr><th>Signal</th><th>Unit</th><th>Meaning</th></tr></thead><tbody>${info.signals.map(signal=>`<tr><td><code>${esc(signal.name)}</code></td><td>${esc(signal.unit)}</td><td>${esc(signal.meaning)}</td></tr>`).join('')}</tbody></table></div>` : `<p class="muted">${info.flows.includes('physical')?'This physical relationship does not define message fields.':'Exact fields and units: to be defined in the referenced contract.'}</p>`}</section>`;
  }
  function capabilityOverview() {
    const implemented=P.tasks.filter(item=>item.state==='implemented');
    return `<section class="capability-summary" aria-label="Project capabilities"><article><span class="detail-kicker">IMPLEMENTED SCOPES</span><h3>What exists today</h3>${implemented.map(taskLink).join('') || '<p>No implemented scopes recorded.</p>'}<p>Implementation and validation are tracked separately. Inspect each task for host, target-build and physical evidence.</p></article><article><span class="detail-kicker">NEXT DOCUMENTED DEMONSTRATION</span><h3>${esc(G.nextDemonstration.title)}</h3><p>${esc(G.nextDemonstration.description)}</p>${G.nextDemonstration.tasks.map(id=>taskLink(task(id))).join('')}${sources(G.nextDemonstration.sources)}</article><article><span class="detail-kicker">CURRENT BLOCKERS</span><h3>What needs to move first</h3>${P.tasks.filter(item=>item.state==='blocked').map(taskLink).join('')}<p>Open a task to follow its prerequisites and see what it affects.</p></article></section>`;
  }
  function downstream(id) {
    const seen=new Set([id]), result=[];
    function visit(parent,depth) {
      for (const item of P.tasks.filter(item=>item.dependsOn.includes(parent))) {
        if (seen.has(item.id)) continue;
        seen.add(item.id);result.push({task:item,depth});visit(item.id,depth+1);
      }
    }
    visit(id,1);return result;
  }
  function dependencyGraph(id) {
    const selected=task(id), upstream=new Set();
    function branch(item,path) {
      if (path.has(item.id)) return '<li>Dependency cycle · inspect planner data</li>';
      upstream.add(item.id);
      const next=new Set([...path,item.id]);
      return `<li>${taskLink(item)}${item.dependsOn.length?`<ul>${item.dependsOn.map(id=>branch(task(id),next)).join('')}</ul>`:''}</li>`;
    }
    const tree=selected.dependsOn.map(id=>branch(task(id),new Set([selected.id]))).join('');
    const decisions=P.decisions.filter(item=>item.state==='open' && [selected,...[...upstream].map(task)].some(t=>t.decisions.includes(item.id)));
    const impact=downstream(id);
    return `<section class="planner-section dependency-map"><h3>Dependencies and downstream impact</h3><p>Read prerequisites from left to right. Arrows express documented prerequisites, not a delivery schedule. An open decision is listed separately from task state.</p><div class="dependency-columns"><div><h4>Prerequisites</h4>${tree?`<ul class="dependency-tree">${tree}</ul>`:'<p class="muted">No task prerequisites recorded.</p>'}</div><div class="dependency-focus"><span aria-hidden="true">→</span>${taskLink(selected)}<span aria-hidden="true">→</span></div><div><h4>Affected work</h4>${impact.length?impact.map(entry=>`<div class="impact-item" data-impact="${entry.task.id}"><small>${selected.dependsOn.includes(entry.task.id)?'Inspect dependency cycle':entry.task.dependsOn.includes(id)?'Direct dependent':'Indirect dependent'}</small>${taskLink(entry.task)}</div>`).join(''):'<p class="muted">No downstream tasks recorded.</p>'}</div></div><div class="dependency-decisions"><h4>Open decisions in this prerequisite chain</h4>${decisions.length?decisions.map(item=>`<a class="decision-chip" href="#decisions/${item.id}">${esc(item.id)} · ${esc(item.title)} ↗</a>`).join(''):'<p class="muted">None recorded.</p>'}</div></section>`;
  }
  function blockGlossary(id) {
    const terms=G.blockTerms[id] || [];
    return terms.length?`<section class="detail-section"><h3>Terms in this block</h3><div class="term-list">${terms.map(termButton).join('')}</div></section>`:'';
  }
  function termDetail(id) {
    const term=G.glossary[id];
    if (!term) return null;
    return {title:term.title,body:`<p><b>${esc(term.short)}</b></p><p>${esc(term.detail)}</p><div class="related-blocks">${term.blocks.map(id=>`<a href="#map/${D.nodes[id].home}/node/${id}">${esc(D.nodes[id].name)} ↗</a>`).join('')}</div>${sources(term.sources)}<p><a class="text-link" href="#glossary/${esc(id)}">Open glossary entry ↗</a></p>`};
  }
  function edgePath(a,b,route) {
    const ac={x:a.x+102,y:a.y+68},bc={x:b.x+102,y:b.y+68};
    if(route==='outer-left')return `M ${ac.x} ${a.y+141} V ${a.y+175} H 8 V ${bc.y} H ${b.x}`;
    if(route==='outer-bottom')return `M ${ac.x} ${a.y+141} V 570 H ${bc.x} V ${b.y+141}`;
    if(route==='down-right'||route==='down-left'){const y=a.y+141,ty=b.y;return `M ${ac.x} ${y} V ${(y+ty)/2} H ${bc.x} V ${ty}`;}
    if(route==='up-left'||route==='up-right'){const y=a.y,ty=b.y+141;return `M ${ac.x} ${y} V ${(y+ty)/2} H ${bc.x} V ${ty}`;}
    if(Math.abs(ac.x-bc.x)<20)return ac.y<bc.y?`M ${ac.x} ${a.y+141} V ${b.y}`:`M ${ac.x} ${a.y} V ${b.y+141}`;
    const forward=ac.x<bc.x,sx=forward?a.x+204:a.x,tx=forward?b.x:b.x+204;
    return `M ${sx} ${ac.y} H ${(sx+tx)/2} V ${bc.y} H ${tx}`;
  }
  function stepDiagram(step) {
    const view=D.views[step.view], placements=Object.fromEntries(view.items.map(item=>[item.id,item]));
    const colors={command:'#3769a1',telemetry:'#17785b',data:'#98702d',physical:'#727875',mixed:'#6a55a0'};
    return `<div class="walk-diagram"><svg viewBox="0 0 930 610" role="group" aria-labelledby="walk-diagram-title"><title id="walk-diagram-title">${esc(view.title)} · highlighted step: ${esc(step.title)}</title><defs>${Object.entries(colors).map(([id,color])=>`<marker id="walk-arrow-${id}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 0 L 10 5 L 0 10 z" fill="${color}"/></marker>`).join('')}</defs>${view.links.map(link=>{
      const edge=D.edges[link.id],active=step.edges.includes(edge.id),kind=G.interfaces[edge.id].flows.length>1?'mixed':G.interfaces[edge.id].flows[0];
      return `<path class="walk-edge ${active?'active '+flowClass(edge.id):''}" data-walk-edge="${edge.id}" d="${edgePath(placements[edge.from],placements[edge.to],link.route)}" ${active?`marker-end="url(#walk-arrow-${kind})" ${edge.bidirectional?`marker-start="url(#walk-arrow-${kind})"`:''}`:''}/>`;
    }).join('')}${view.items.map(item=>{
      const node=D.nodes[item.id],active=step.nodes.includes(item.id),words=node.name.split(' '),lines=[''];
      for (const word of words) {if ((lines[lines.length-1]+' '+word).trim().length>22)lines.push(word);else lines[lines.length-1]=(lines[lines.length-1]+' '+word).trim();}
      return `<a href="#map/${step.view}/node/${node.id}" class="walk-node ${active?'active':''}" data-walk-node="${node.id}" aria-label="Inspect ${esc(node.name)}"><rect x="${item.x}" y="${item.y}" width="204" height="141" rx="10"/><text x="${item.x+14}" y="${item.y+43}">${lines.map((line,i)=>`<tspan x="${item.x+14}" dy="${i?22:0}">${esc(line)}</tspan>`).join('')}</text><text class="walk-node-role" x="${item.x+14}" y="${item.y+119}">${active?'STEP FOCUS':'CONTEXT'}</text></a>`;
    }).join('')}</svg></div>`;
  }
  function walkthrough(parts) {
    const flow=G.walkthroughs.find(item=>item.id===parts[1]) || G.walkthroughs[0];
    const requested=Number(parts[2]);
    const index=Number.isInteger(requested)?Math.max(0,Math.min(flow.steps.length-1,requested-1)):0;
    const step=flow.steps[index], url=n=>`#walkthroughs/${flow.id}/${n+1}`;
    return `<div class="intro"><div><h2>Follow a capability through the system</h2><p>Move through documented responsibilities, data and missing implementation one step at a time.</p></div><span class="pill">Documentary walkthrough</span></div><nav class="walk-tabs" aria-label="Choose a walkthrough">${G.walkthroughs.map(item=>`<a href="#walkthroughs/${item.id}/1" ${item===flow?'aria-current="page"':''}>${esc(item.title)}</a>`).join('')}</nav><div class="notice info-note">These paths explain the architecture. They do not execute commands or replay hardware measurements. Task badges show the reviewed implementation scope.</div><div class="walk-layout"><div><div class="walk-title"><span class="detail-kicker">STEP ${index+1} / ${flow.steps.length}</span><h3>${esc(step.title)}</h3></div>${stepDiagram(step)}${flowLegend()}<a class="text-link" href="#map/${step.view}">Explore the full ${esc(D.views[step.view].title)} map ↗</a></div><article class="walk-detail"><h3>What happens here</h3><p>${esc(step.description)}</p><h4>Information passed</h4><ul>${step.data.map(item=>`<li>${esc(item)}</li>`).join('')}</ul><h4>Implementation / dependencies</h4>${step.tasks.map(id=>taskLink(task(id))).join('')}<h4>Source of this explanation</h4>${sources(step.sources)}</article></div><nav class="walk-stepper" aria-label="Walkthrough steps">${index>0?`<a data-walk-prev href="${url(index-1)}">← Previous</a>`:'<span>Start</span>'}<ol>${flow.steps.map((item,n)=>`<li><a href="${url(n)}" ${n===index?'aria-current="step"':''} aria-label="Step ${n+1}: ${esc(item.title)}">${n+1}</a></li>`).join('')}</ol>${index<flow.steps.length-1?`<a data-walk-next href="${url(index+1)}">Next →</a>`:'<span>End of walkthrough</span>'}</nav>`;
  }
  function glossary(selected) {
    return `<div class="intro"><div><h2>Shared language for the project</h2><p>Short explanations linked to the blocks and sources where each term matters. Use the sidebar search to find a term.</p></div><span class="pill">${Object.keys(G.glossary).length} terms</span></div><div class="glossary-grid">${Object.entries(G.glossary).map(([id,term])=>`<article class="glossary-card ${selected===id?'selected':''}" id="term-${id}"><h3><a href="#glossary/${id}" ${selected===id?'aria-current="location"':''}>${esc(term.title)}</a></h3><p><b>${esc(term.short)}</b></p><p>${esc(term.detail)}</p><div class="related-blocks">${term.blocks.map(id=>`<a href="#map/${D.nodes[id].home}/node/${id}">${esc(D.nodes[id].name)} ↗</a>`).join('')}</div>${sources(term.sources)}</article>`).join('')}</div>`;
  }
  function render(tab,parts,target) {
    target.innerHTML=tab==='walkthroughs'?walkthrough(parts):glossary(parts[1]);
    target.querySelector('.walk-diagram')?.addEventListener('click',event=>{
      const link=event.target.closest('a[href^="#map/"]');
      if(link){event.preventDefault();location.hash=link.getAttribute('href');}
    });
    if(tab==='glossary' && G.glossary[parts[1]])target.querySelector(`#term-${parts[1]}`).scrollIntoView?.({block:'nearest'});
  }
  function search(query) {
    return [...Object.entries(G.glossary).filter(([,item])=>`${item.title} ${item.short} ${item.detail}`.toLowerCase().includes(query)).map(([id,item])=>({title:item.title,sub:'Glossary',url:`#glossary/${id}`})),...G.walkthroughs.filter(item=>`${item.title} ${item.steps.map(step=>step.title+' '+step.description).join(' ')}`.toLowerCase().includes(query)).map(item=>({title:item.title,sub:'Guided walkthrough',url:`#walkthroughs/${item.id}/1`}))];
  }
  return {reviewNotice,sections,labels,nodeScope,scopeDetail,flowLegend,flowClass,interfaceDetails,capabilityOverview,dependencyGraph,downstream,blockGlossary,termDetail,edgePath,render,search};
})();
