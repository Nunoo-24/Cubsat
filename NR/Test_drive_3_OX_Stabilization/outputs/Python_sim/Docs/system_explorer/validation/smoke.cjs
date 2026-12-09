/* Offline interaction checks. jsdom has no layout engine: this is not visual QA. */
const {JSDOM,VirtualConsole}=require('jsdom');
const fs=require('node:fs');
const path=require('node:path');
const assert=require('node:assert/strict');
const APP=path.resolve(__dirname,'..');
const errors=[];
const consoleCapture=new VirtualConsole();
consoleCapture.on('jsdomError',e=>errors.push(String(e)));
const dom=new JSDOM(fs.readFileSync(path.join(APP,'index.html'),'utf8'),{
  url:'file:///'+path.join(APP,'index.html').replaceAll('\\','/'),
  runScripts:'outside-only',pretendToBeVisual:true,virtualConsole:consoleCapture,
});
const w=dom.window,d=w.document;
w.ResizeObserver=class {observe(){} disconnect(){}};
w.HTMLDialogElement.prototype.showModal=function(){this.open=true;};
w.HTMLDialogElement.prototype.close=function(){this.open=false;};
Object.defineProperty(w.HTMLElement.prototype,'clientWidth',{get(){return this.id==='viewport'?760:0;}});
Object.defineProperty(w.HTMLElement.prototype,'clientHeight',{get(){return this.id==='viewport'?500:0;}});
let copied=null;
Object.defineProperty(w.navigator,'clipboard',{value:{writeText:async s=>{copied=s;}}});
let checks=0;
function check(condition,message){assert.ok(condition,message);checks++;}
const text=selector=>d.querySelector(selector)?.textContent||'';
const wait=async()=>{await new Promise(r=>setTimeout(r,0));await new Promise(r=>w.requestAnimationFrame(r));await new Promise(r=>setTimeout(r,0));};
async function go(hash){w.location.hash=hash;await wait();}
async function click(selector){const element=d.querySelector(selector);check(element,`Missing control ${selector}`);element.dispatchEvent(new w.MouseEvent('click',{bubbles:true,cancelable:true}));await wait();}
// Follow the actual offline entrypoint order so missing/reordered scripts fail here.
for(const script of d.querySelectorAll('script[src]'))w.eval(fs.readFileSync(path.join(APP,script.getAttribute('src')),'utf8'));
(async()=>{
  await wait();
  check(text('h1')==='System map','Initial page title');
  check(d.querySelectorAll('.node').length===5,'Initial five blocks');
  await click('[data-node="cube"]');
  check(text('#detail h2')==='ADCS cube','Select cube');
  await click('#detail .primary-button');
  check(w.location.hash==='#map/cube','Explore cube');
  await click('[data-explore="firmware"]');
  check(w.location.hash==='#map/firmware','Explore firmware');
  await click('[data-explore="communications"]');
  check(w.location.hash==='#map/communications','Explore TMTC');
  for(const v of Object.values(w.ADCS.views)){
    await go('#map/'+v.id);
    check(d.querySelectorAll('.node').length===v.items.length,`Cards in ${v.id}`);
    for(const n of v.items){
      await click(`[data-node="${n.id}"]`);
      check(text('#detail h2')===w.ADCS.nodes[n.id].name,`Details ${v.id}/${n.id}`);
      check(d.querySelector('.node.selected [data-node]').dataset.node===n.id,'Selected block matches panel');
    }
    for(const link of v.links){
      await click(`button[data-edge="${link.id}"]`);
      check(text('#detail h2')===w.ADCS.edges[link.id].name,`Interface ${v.id}/${link.id}`);
      check(d.querySelectorAll('path.edge-line.selected').length===1,'One selected edge');
    }
  }
  await go('#map/system');
  await click('button[data-edge="gs-sim"]');
  check(text('#detail').includes('Block A')&&text('#detail').includes('Block B'),'Bidirectional endpoint labels');
  check(d.querySelector('path.edge-line.selected').hasAttribute('marker-start'),'Bidirectional arrow markers');
  await go('#map/communications/edge/dispatch-map');
  check(!d.querySelector('#detail a[href="#messages/GET_STATUS"]'),'Response result excludes inbound command');
  check(d.querySelector('#detail a[href="#messages/ACK"]'),'Response result includes acknowledgement');
  await go('#map/system');
  const zoomBefore=text('#zoom-label');await click('#zoom-in');
  const zoomAfter=text('#zoom-label');check(zoomAfter!==zoomBefore,'Zoom changes scale');
  await click('[data-node="cube"]');check(text('#zoom-label')===zoomAfter,'Selection preserves zoom');
  await click('#fit');check(text('#zoom-label')===zoomBefore,'Fit restores scale');
  for(const message of w.ADCS.messages){
    await go('#messages/'+message.id);
    check(text('.message-detail h2')===message.id,'Message route');
    await click('#copy-example');
    const parsed=JSON.parse(copied);
    check(parsed.msg_id===message.id&&parsed.version===1,'Copied example matches message');
    check(copied.endsWith('\n'),'NDJSON ends in LF');
    check((copied.match(/\n/g)||[]).length===1,'NDJSON has exactly one LF delimiter');
    check(Buffer.byteLength(copied,'utf8')-1<=1024,'NDJSON example respects protocol byte limit');
    if(message.id==='GET_STATUS')check(Object.keys(parsed.data).length===0,'GET_STATUS payload empty');
  }
  await go('#messages/GET_STATUS');await click('a[href="#map/communications/trace/GET_STATUS"]');
  check(d.querySelectorAll('path.edge-line.selected').length===5,'Trace highlights five interfaces');
  check(text('#content').includes('Documentary GET_STATUS trace'),'Trace is marked documentary');
  const search=d.querySelector('#search');
  search.value='GET_STATUS';search.dispatchEvent(new w.Event('input'));
  check(!d.querySelector('#search-results').hidden,'Search opens');
  check(text('#search-results a')?.includes('GET_STATUS'),'Search finds command');
  search.dispatchEvent(new w.KeyboardEvent('keydown',{key:'Enter',bubbles:true}));await wait();
  check(w.location.hash==='#messages/GET_STATUS','Search opens command');
  search.value='CAN';search.dispatchEvent(new w.Event('input'));
  check(text('#search-results').includes('CAN-FD'),'Search finds protocol');
  search.value='zzzz-no-match';search.dispatchEvent(new w.Event('input'));
  check(text('.no-results').includes('No results'),'Empty search state');
  search.dispatchEvent(new w.KeyboardEvent('keydown',{key:'Escape',bubbles:true}));
  check(d.querySelector('#search-results').hidden,'Escape dismisses search');
  await go('#sources');
  check(d.querySelectorAll('.source-card').length===Object.keys(w.ADCS_SOURCES).length,'All bundled source cards');
  for(const [id,source] of Object.entries(w.ADCS_SOURCES)){
    await click(`[data-source="${id}"]`);
    check(d.querySelector('#modal').open,'Source reader opens');
    check(text('#modal-title')===source.title,'Source title');
    const displayed=text('#modal-body pre'),expected=source.content;
    const diff=Array.from(expected).findIndex((c,i)=>c!==displayed[i]);
    check(displayed===expected,`Full source text ${id}; first difference ${diff}, displayed=${JSON.stringify(displayed.slice(Math.max(0,diff-10),diff+30))}, expected=${JSON.stringify(expected.slice(Math.max(0,diff-10),diff+30))}, lengths ${displayed.length}/${expected.length}`);
    await click('#close-modal');check(!d.querySelector('#modal').open,'Source closes');
  }
  await go('#messages/GET_STATUS');
  w.navigator.clipboard.writeText=async()=>{throw new Error('Clipboard unavailable');};
  await click('#copy-example');
  check(d.querySelector('#modal').open&&text('#modal-title')==='Copy JSON example','Clipboard denial has manual-copy fallback');
  check(JSON.parse(text('#modal-body pre')).msg_id==='GET_STATUS','Fallback preserves example');
  check((text('#modal-body pre').match(/\n/g)||[]).length===1,'Manual-copy fallback preserves one NDJSON delimiter');
  await click('#close-modal');
  await click('#help');check(d.querySelector('#modal').open,'Help opens');await click('#close-modal');
  await go('#overview');
  check(text('h1')==='Project Overview','Planner overview route');
  check(d.querySelectorAll('.subsystem-card').length===Object.keys(w.ADCS_PLANNER.subsystems).length,'All project subsystems represented');
  check(text('.planner-snapshot').includes(w.ADCS_PLANNER.repository.analyzedCommit.slice(0,7)),'Exact reviewed baseline visible');
  await go('#tasks');
  check(d.querySelectorAll('.task-card').length===w.ADCS_PLANNER.tasks.length,'All tasks on board');
  for(const task of w.ADCS_PLANNER.tasks){
    await go('#tasks/'+task.id);
    check(text('#planner-detail h2')===task.title,'Task detail '+task.id);
    check(d.querySelectorAll('#planner-detail .validation-state').length===3,'Validation separate from implementation '+task.id);
    check(d.querySelector('#planner-detail a[href^="#map/"]'),'Task links to architecture '+task.id);
  }
  let subsystem=d.querySelector('#task-subsystem');subsystem.value='ground_station';subsystem.dispatchEvent(new w.Event('change'));
  check(d.querySelectorAll('.task-card').length===w.ADCS_PLANNER.tasks.filter(t=>t.subsystem==='ground_station').length,'Subsystem filter');
  check(text('.decision-review').includes('Integrated main snapshot'),'Integrated snapshot notice survives in-place task filtering');
  await click('#clear-task-filters');
  let state=d.querySelector('#task-state');state.value='implemented';state.dispatchEvent(new w.Event('change'));
  check(d.querySelectorAll('.task-card').length===w.ADCS_PLANNER.tasks.filter(t=>t.state==='implemented').length,'Implementation state filter');
  await click('#clear-task-filters');
  let query=d.querySelector('#task-query');query.value='zzzz-empty';query.dispatchEvent(new w.Event('input'));
  check(d.querySelectorAll('.task-card').length===0&&text('#content').includes('No tasks match'),'Task search empty state');
  await click('#clear-task-filters');
  await go('#tasks/subsystem/firmware');
  check(d.querySelector('#task-subsystem').value==='firmware','Subsystem deep link');
  await click('#clear-task-filters');
  for(const decision of w.ADCS_PLANNER.decisions){
    await go('#decisions/'+decision.id);
    check(text('#planner-detail h2')===decision.title,'Decision detail '+decision.id);
    check(text('#planner-detail').includes(decision.resolution||'No approved resolution recorded.'),'Decision resolution is explicit');
  }
  await go('#history');
  check(text('.history-list').includes('Initial baseline'),'Baseline is not an invented weekly delta');
  check(text('.history-list').includes('documentation'),'Documentation separated from engineering history');
  await go('#map/communications/node/dispatcher');
  check(d.querySelector('#detail a[href="#tasks/C2"]'),'Architecture links to planner');
  await click('#detail a[href="#tasks/C2"]');
  check(text('#planner-detail h2').includes('GET_STATUS'),'Block-to-task navigation');
  await click('#planner-detail a[href="#decisions/D-C2-01"]');
  check(text('#planner-detail h2')==='Wire mode values','Task-to-decision navigation');
  search.value='D-C2-04';search.dispatchEvent(new w.Event('input'));
  check(text('#search-results').includes('D-C2-04'),'Global search includes decisions');
  search.value='C1-S1';search.dispatchEvent(new w.Event('input'));
  check(text('#search-results').includes('Task · Blocked'),'Global search includes planner tasks');
  const initialNotes=w.ADCS_PLANNER.teamNotes;
  w.ADCS_PLANNER.teamNotes={C1:[{text:'Human note: <b>keep this literal</b>',author:'Team'}]};
  await go('#tasks/C1');
  check(text('#planner-detail').includes('Human note: <b>keep this literal</b>'),'Human notes preserved as plain text');
  check(!d.querySelector('.team-note b'),'Human note markup is escaped');
  w.ADCS_PLANNER.teamNotes=initialNotes;
  // New interpretation aids must work with the same canonical architecture/planner.
  const G=w.ADCS_GUIDANCE,P=w.ADCS_PLANNER;
  await go('#overview');
  check(d.querySelectorAll('.capability-summary>article').length===3,'Capability summary has implementation, next demonstration and blockers');
  check(text('.capability-summary').includes(G.nextDemonstration.title),'Next documented demonstration visible');
  for(const task of P.tasks.filter(item=>item.state==='implemented'))check(d.querySelector(`.capability-summary>article:first-child [data-dependency="${task.id}"]`),'Implemented scope linked '+task.id);
  for(const task of P.tasks.filter(item=>item.state==='blocked'))check(d.querySelector(`.capability-summary>article:last-child [data-dependency="${task.id}"]`),'Blocker linked '+task.id);
  await go('#map/system?mode=current');
  check(d.querySelector('[data-map-mode="current"]').hasAttribute('aria-current'),'Current perspective deep link');
  check(d.querySelectorAll('.node').length===5,'Current view retains navigable context');
  check(d.querySelectorAll('.node.recorded-scope').length===w.ADCS.views.system.items.filter(item=>w.ExplorerGuidance.nodeScope(item.id)).length,'System view highlights only recorded host/startup scopes');
  check(d.querySelector('[data-node="cube"]').closest('.node').textContent.includes('Firmware startup code only'),'Cube scope does not claim physical operation');
  check(d.querySelector('svg.current-links'),'Current perspective marks links as documentary');
  await click('[data-explore="cube"]');
  check(w.location.hash==='#map/cube?mode=current','Perspective persists during drill-down');
  check(d.querySelector('[data-node="firmware"]').closest('.node').textContent.includes('C1 startup only'),'Firmware has narrow C1 badge');
  await click('[data-node="firmware"]');
  check(text('.scope-detail').includes('C1 startup only'),'Scope explanation in block detail');
  check(d.querySelector('#detail a[href="#tasks/C1"]'),'Scope links to validation evidence');
  await click('[data-map-mode="planned"]');
  check(w.location.hash==='#map/cube/node/firmware','Switching perspective preserves selected block');
  check(!d.querySelector('.context-node'),'Architecture perspective restores normal node presentation');
  await click('[data-map-mode="current"]');
  check(w.location.hash==='#map/cube/node/firmware?mode=current','Switch back to current perspective');
  for(const view of Object.values(w.ADCS.views)){
    await go(`#map/${view.id}?mode=current`);
    check(d.querySelectorAll('.recorded-scope').length===view.items.filter(item=>w.ExplorerGuidance.nodeScope(item.id)).length,'Only recorded code highlighted '+view.id);
    for(const link of view.links){
      await click(`button[data-edge="${link.id}"]`);
      check(d.querySelector('#detail .interface-facts'),'Standard interface facts '+link.id);
      check(text('.interface-facts').includes(G.interfaces[link.id].medium),'Medium from documented facts '+link.id);
      check(text('.interface-facts').includes(G.interfaces[link.id].frequency),'Explicit timing/TBD '+link.id);
      check(d.querySelector('path.edge-line.selected').classList.contains(w.ExplorerGuidance.flowClass(link.id)),'Consistent flow category '+link.id);
    }
  }
  await go('#map/communications/node/codec');
  await click('[data-term="codec"]');
  check(d.querySelector('#modal').open&&text('#modal-title')===G.glossary.codec.title,'Contextual term opens definition');
  check(text('#modal-body').includes('does not create a socket'),'Codec scope explained');
  await click('#modal-body [data-source="icd"]');
  check(text('#modal-title')===w.ADCS_SOURCES.icd.title,'Glossary links to source reader');
  await click('#close-modal');
  await go('#glossary/body-rate');
  check(d.querySelectorAll('.glossary-card').length===Object.keys(G.glossary).length,'Every glossary definition visible');
  check(d.querySelector('.glossary-card.selected').id==='term-body-rate','Glossary deep link selects term');
  for(const [id,term] of Object.entries(G.glossary)){
    await go('#glossary/'+id);
    check(text('.glossary-card.selected').includes(term.detail),'Definition details '+id);
  }
  search.value='Processor-in-the-Loop';search.dispatchEvent(new w.Event('input'));
  check(d.querySelector('#search-results a[href="#glossary/pil"]'),'Global search finds glossary');
  search.value='visual pointing';search.dispatchEvent(new w.Event('input'));
  check(d.querySelector('#search-results a[href="#walkthroughs/pointing/1"]'),'Global search finds walkthrough');
  for(const walk of G.walkthroughs){
    for(const [index,step] of walk.steps.entries()){
      await go(`#walkthroughs/${walk.id}/${index+1}`);
      check(text('h1')==='Guided Walkthroughs','Walkthrough title');
      check(text('.walk-title h3')===step.title,'Correct walkthrough step');
      check(d.querySelectorAll('.walk-node.active').length===step.nodes.length,'Focused blocks match step');
      check(d.querySelectorAll('.walk-edge.active').length===step.edges.length,'Focused links match step');
      check(d.querySelector('[aria-current="step"]').textContent===String(index+1),'Stepper identifies current step');
      check(!!d.querySelector('[data-walk-prev]')===(index>0),'Previous boundary');
      check(!!d.querySelector('[data-walk-next]')===(index<walk.steps.length-1),'Next boundary');
      for(const id of step.tasks)check(text(`.walk-detail [data-dependency="${id}"]`).includes(P.taskStates[P.tasks.find(t=>t.id===id).state]),'Step shows actual task state '+id);
    }
    await go(`#walkthroughs/${walk.id}/1`);await click('[data-walk-next]');
    check(w.location.hash===`#walkthroughs/${walk.id}/2`,'Next step navigation');
    await click('[data-walk-prev]');check(w.location.hash===`#walkthroughs/${walk.id}/1`,'Previous step navigation');
  }
  await go('#walkthroughs/status/999');check(text('.walk-title').includes('STEP 5 / 5'),'Out-of-range step clamps to last');
  await go('#walkthroughs/unknown/-5');check(text('.walk-title').includes('STEP 1 / 5'),'Unknown walkthrough and negative step fall back');
  await go('#walkthroughs/status/invalid');check(text('.walk-title').includes('STEP 1 / 5'),'Invalid step fallback');
  await go('#walkthroughs/status/2');await click('.walk-node[data-walk-node="codec"]');
  check(w.location.hash==='#map/communications/node/codec','Walkthrough node opens full map');
  for(const selected of P.tasks){
    await go('#tasks/'+selected.id);
    check(d.querySelector('.dependency-map'),'Task has visual dependency map '+selected.id);
    const expected=new Set(),queue=[selected.id];
    while(queue.length){const id=queue.shift();for(const item of P.tasks.filter(t=>t.dependsOn.includes(id)))if(!expected.has(item.id)){expected.add(item.id);queue.push(item.id);}}
    const rendered=[...d.querySelectorAll('[data-impact]')].map(item=>item.dataset.impact);
    check(rendered.length===expected.size&&rendered.every(id=>expected.has(id)),'Downstream impact matches documented dependencies '+selected.id);
    for(const id of selected.dependsOn)check(d.querySelector(`.dependency-tree [data-dependency="${id}"]`),'Direct prerequisite shown '+id);
  }
  await go('#tasks/C2');
  check(d.querySelector('.dependency-tree [data-dependency="S1"]'),'Transitive S1 prerequisite for C2');
  check(!d.querySelector('.dependency-decisions a[href="#decisions/D-C2-01"]'),'Resolved adoption is no longer an open blocker');
  await click('.dependency-tree [data-dependency="S1"]');
  check(w.location.hash==='#tasks/S1','Dependency map cards navigate');
  await click('.dependency-map [data-impact="C2"] a');check(w.location.hash==='#tasks/C2','Downstream impact navigates');
  await go('#messages/SYSTEM_STATUS');
  check(JSON.parse(d.querySelector('.message-detail pre').textContent).data.mode==='STANDBY','Adopted status example uses STANDBY');
  check(text('.message-detail').includes('9007199254740991'),'Adopted integer bound visible');
  await go('#messages/GET_STATUS');
  check(text('.message-detail').includes('negative ACK only'),'Rejected command example explained');
  check(text('.message-detail').includes('without response'),'Fatal/reserved direction has no ACK loop');
  for(const hash of ['#overview','#tasks/C2','#decisions/D-PLANT','#messages/ATTITUDE_DATA','#map/simulation','#sources','#glossary/abi','#walkthroughs/pointing/2']){
    await go(hash);
    check(text('.decision-review').includes('Integrated main snapshot')&&text('.decision-review').includes('does not poll GitHub'),'Reviewed integrated status is explicit and offline on '+hash);
    check(text('.decision-review').includes(w.ADCS_PLANNER.repository.analyzedCommit.slice(0,7)),'Main baseline remains separate '+hash);
  }
  await go('#decisions/D-PLANT');
  check(text('#planner-detail').includes('Coupled three-wheel architecture is adopted') && text('#planner-detail').includes('Parameter identification remains open'),'Plant open scope is identification, not architecture');
  check(text('#planner-detail').includes('Adopted scope / remaining evidence'),'Partial resolution displayed without a third state');
  await go('#tasks/C2');
  check(d.querySelector('.dependency-tree [data-dependency="TMTC-MIGRATION"]'),'Protocol migration is visible as delivery prerequisite');
  await go('#map/system?mode=current');
  check(d.querySelector('[data-node="dynamics"]').closest('.node').classList.contains('recorded-scope'),'Integrated Dynamics highlighted in System Overview');
  await click('[data-node="dynamics"]');check(text('#detail').includes('PLANT-ID'),'Model detail retains separate physical identification gap');
  await go('#map/simulation?mode=current');
  for(const id of ['dynamics','sim-io','sim-runtime'])check(d.querySelector(`[data-node="${id}"]`).closest('.node').classList.contains('recorded-scope'),'Integrated simulator component highlighted '+id);
  check(!d.querySelector('[data-node="portable-core"]').closest('.node').classList.contains('recorded-scope'),'Native algorithms remain context only');
  await click('button[data-edge="io-runtime"]');check(text('#detail').includes('not TMTC'),'Local host input link does not imply a native/wire path');
  await go('#map/cube/node/camera?mode=current');check(text('.scope-detail').includes('Physical/onboard'),'Host camera context explains the unverified physical scope');
  await go('#tasks/PLANT');check(text('#planner-detail').includes('hypothetical'),'Implemented model is explicitly hypothetical');
  await go('#tasks/PLANT-ID');check(text('#planner-detail').includes('Identify actual inertia'),'Physical identification is a retained planned scope');
  await go('#overview');check(!text('.decision-review').includes('pending review/merge'),'Current banner no longer says integrated feature is unmerged');
  // Derived highlights/decisions must respond to future reviewed data without hardcoded states.
  const c1=P.tasks.find(item=>item.id==='C1'),c1State=c1.state;
  c1.state='planned';await go('#map/cube?mode=current');
  check(!d.querySelector('[data-node="firmware"]').closest('.node').classList.contains('recorded-scope'),'No firmware highlight when C1 evidence no longer marks it implemented');
  check(d.querySelector('[data-node="camera"]').closest('.node').classList.contains('recorded-scope'),'Independent host camera context remains implemented');c1.state=c1State;
  const decision=P.decisions.find(item=>item.id==='D-C2-01'),decisionState=decision.state;
  decision.state='open';await go('#tasks/C2');
  check(d.querySelector('.dependency-decisions a[href="#decisions/D-C2-01"]'),'Newly reopened decision appears as blocker');
  decision.state='resolved';await go('#tasks/C1');await go('#tasks/C2');
  check(!d.querySelector('.dependency-decisions a[href="#decisions/D-C2-01"]'),'Resolved decisions drop out of blocker map');decision.state=decisionState;
  await go('#map/unknown/node/nope');check(d.querySelectorAll('.node').length===5,'Unknown view falls back');
  check(!d.querySelector('script[src^="http"]'),'No remote scripts');
  check(!fs.readFileSync(path.join(APP,'styles.css'),'utf8').includes('@import'),'No remote stylesheet imports');
  check(errors.length===0,errors.join('\n'));
  const report=`${checks} offline interaction checks passed. Architecture, messages, planner, perspectives, walkthroughs, interface facts, glossary, dependencies and navigation checked. No runtime errors.\nLIMIT: jsdom does not render layout. Browser visual review was blocked by the browser file-URL policy.\n`;
  console.log(report);
  dom.window.close();
})().catch(error=>{console.error(error);dom.window.close();process.exitCode=1;});
