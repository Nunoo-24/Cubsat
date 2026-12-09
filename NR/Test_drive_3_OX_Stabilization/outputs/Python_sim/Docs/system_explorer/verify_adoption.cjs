/* Regression checks for a documentation-only adoption over the earlier main review. */
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),assert=require('node:assert/strict');
const c={window:{}};vm.createContext(c);
for(const f of ['sources.js','data.js','planner-data.js','guidance-data.js'])vm.runInContext(fs.readFileSync(path.join(__dirname,f),'utf8'),c);
const {ADCS:D,ADCS_PLANNER:P,ADCS_SOURCES:S,ADCS_GUIDANCE:G}=c.window;
const adopted=JSON.parse(S['decision-handoff'].content),review=P.decisionReview;
let checks=0;const check=(ok,msg)=>{assert.ok(ok,msg);checks++;};
check(review&&['pending_merge','integrated'].includes(review.publicationState),'Separate adoption publication metadata');
check(/^[a-f0-9]{40}$/.test(review.sourceCommit)&&/^[a-f0-9]{40}$/.test(review.baseCommit),'Exact adoption and base commits');
check(!Number.isNaN(Date.parse(review.checkedAt)),'Separate decision-only check time');
check(review.sourceCommit!==P.repository.analyzedCommit||review.publicationState==='integrated','Unmerged source is not claimed as analyzed main');
for(const d of adopted.decisions){
  const actual=P.decisions.find(item=>item.id===d.id);
  check(actual&&actual.state===d.suggestedPlannerState,`Adopted decision disposition ${d.id}`);
  check(actual.resolution&&actual.resolution.includes('explicit user delegation'),`Recorded authority ${d.id}`);
  check(actual.resolution.includes(d.adoptedChoice),`Adopted choice ${d.id}`);
  check(actual.evidence.includes('decisions')&&actual.evidence.includes('decision-handoff'),`Versioned resolution evidence ${d.id}`);
  for(const id of ['decisions','decision-handoff','icd02','contract-current'])check(P.evidence[id].url.includes('/'+review.sourceCommit+'/'),`Pinned source ${id}`);
}
check(adopted.decisions.filter(d=>P.decisions.find(item=>item.id===d.id)?.state==='resolved').length===7,'Seven original adopted choices resolved');
check(adopted.decisions.filter(d=>P.decisions.find(item=>item.id===d.id)?.state==='open').length===2,'Original identification/validation choices remain open');
for(const id of ['D-PLANT','D-HARDWARE'])check(P.decisions.find(d=>d.id===id).resolution.includes('Remaining delivery/evidence:'),`Narrow remaining evidence ${id}`);
check(JSON.stringify(G.adoptedProfile)===JSON.stringify(adopted.configuration),'Guidance profile matches the versioned decision handoff');
const messages=Object.fromEntries(D.messages.map(m=>[m.id,m]));
check(messages.SYSTEM_STATUS.payload.mode===adopted.configuration.initialWireMode,'Adopted status spelling');
check(Object.keys(messages.GET_STATUS.payload).length===0,'Accepted GET_STATUS example is exactly empty');
check(messages.GET_STATUS.notes.join(' ').includes('negative ACK'),'Command rejection is explicit');
check(messages.ATTITUDE_DATA.notes.join(' ').includes('>=500 ms'),'Stale boundary is inclusive');
check(messages.ATTITUDE_DATA.notes.join(' ').includes('250000 us'),'Publisher source age explicit');
check(messages.ATTITUDE_DATA.notes.join(' ').includes('new connection clears'),'Reconnect clears availability');
check(G.interfaces['io-core'].medium.includes('ctypes')&&G.interfaces['io-core'].medium.includes('C ABI'),'Selected bridge reflected');
check(G.interfaces['gs-cube'].medium.includes('Wi-Fi'),'Selected physical transport reflected');
check(G.interfaces['runtime-plant'].frequency.includes('1 ms')&&G.interfaces['runtime-plant'].frequency.includes('test'),'Integration period is a test setting');
const historicalMain='e6cd7f72a46881dab8b4bdc2fdf1ee3a91f350a9';
if(P.repository.analyzedCommit===historicalMain){
  const states={'C1':'implemented','TMTC-ENVELOPE':'implemented','S1':'unknown','C1-S1':'blocked','C2':'blocked','GS-CLIENT':'planned','SIM-ENDPOINT':'planned','PLANT':'planned','SIM-BRIDGE':'blocked','SENSORS':'planned','ESTIMATION':'planned','ACTUATION':'planned','YAW-CONTROL':'planned','VISION':'planned','HW-TRANSPORT':'planned','LEVEL-VALIDATION':'planned','TMTC-MIGRATION':'planned'};
  for(const [id,state] of Object.entries(states)){
    const task=P.tasks.find(t=>t.id===id);check(task?.state===state,`No implementation promotion from adoption: ${id}`);
    for(const item of task.validation){
      const recorded=(id==='C1'&&['native','target_build'].includes(item.kind))||(id==='TMTC-ENVELOPE'&&item.kind==='native');
      check(item.state===(recorded?'recorded_pass':'not_verified'),`No validation promotion from adoption ${id}/${item.kind}`);
    }
  }
  check(P.repository.checkedAt==='2026-10-22T10:11:48Z','Earlier implementation review timestamp preserved');
}
const overlay=P.history.find(h=>h.id==='decision-overlay-2026-10-22');
check(overlay&&overlay.sourceCommit===review.sourceCommit,'Decision history pins its actual source');
check(overlay.changes.every(change=>['decision','documentation'].includes(change.category)),'Adoption creates no engineering/validation history claim');
for(const id of ['decisions','decision-handoff','icd02','contract-current'])check(S[id].original_path.startsWith('docs/')&&!S[id].original_path.includes('chat_outputs'),'New authority is versioned, not a local handoff');
console.log(`${checks} adoption checks passed. Original adoption subset, successor evidence, profile propagation and delivery boundaries validated.`);
