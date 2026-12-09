/* Guard the distinction between integrated host code and pending physical/native scopes. */
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),assert=require('node:assert/strict');
const c={window:{}};vm.createContext(c);
for(const f of ['sources.js','data.js','planner-data.js','guidance-data.js','guidance.js'])vm.runInContext(fs.readFileSync(path.join(__dirname,f),'utf8'),c);
const {ADCS:D,ADCS_PLANNER:P,ADCS_GUIDANCE:G,ADCS_SOURCES:S,ExplorerGuidance:UI}=c.window;
let checks=0;const check=(v,m)=>{assert.ok(v,m);checks++;};const T=Object.fromEntries(P.tasks.map(t=>[t.id,t]));
check(require('node:crypto').createHash('sha256').update(JSON.stringify(P.history.slice(0,3))).digest('hex')==='83835584717dc43a4ec00ae78ca49553765b953b25d11b01a0bb596e7308845a','Earlier review history is preserved exactly');
for(const file of ['README.md','VALIDATION.md','REVIEW_2026-10-23.md']){
 const text=fs.readFileSync(path.join(__dirname,file),'utf8');
 for(const match of text.matchAll(/\]\(([^)]+)\)/g))if(!/^(?:https?:|#)/.test(match[1]))check(fs.existsSync(path.resolve(__dirname,match[1].split('#')[0])),`Documentation link exists: ${file}/${match[1]}`);
}
for(const evidence of Object.values(P.evidence)){
 const u=new URL(evidence.url);
 if(u.pathname.includes('/blob/')||u.pathname.includes('/tree/'))check(/\/(?:blob|tree)\/[a-f0-9]{40}(?:\/|$)/.test(u.pathname),'Source links are exact immutable commits');
 check(!evidence.url.includes('chat_outputs'),'Local output logs are not shared evidence URLs');
}
for(const source of Object.values(S))if(source.source_commit)check(/^[a-f0-9]{40}$/.test(source.source_commit),'Source snapshot commit is exact');
const newHistory=P.history.find(h=>h.id==='full-main-review-2026-10-23');
check(newHistory&&newHistory.fromCommit==='da3c6662fbafa9e41bda4f4382ebe071a2a66f69','Review compares with actual previous reviewed commit');
check(P.history.at(-1).toCommit===P.repository.analyzedCommit,'Latest history and current review agree');
check(P.decisions.some(d=>d.id==='D-CONTRACT-3D'&&d.state==='resolved'),'Already adopted successor is recorded without a new technical choice');
check(G.walkthroughs.find(w=>w.id==='host-demo').steps.every(s=>!s.edges.includes('io-core')),'Implemented host walk does not claim the pending native bridge');
check(D.edges['io-runtime']&&G.interfaces['io-runtime'].encoding.includes('not TMTC'),'Host scene path remains separate from wire/ABI');
check(D.messages.find(m=>m.id==='ATTITUDE_DATA').fields.find(f=>f[0]==='yaw_rate_rad_s')[3].includes('projection'),'Legacy rate is a projection, not body-Z in general 3D');
check(G.glossary['world-up'].detail.includes('does not observe'),'Point observability limit is explicit');
check(G.glossary['soft-guard'].detail.includes('not a hardware safety proof'),'Soft guard is not hardware acceptance');
if(P.repository.analyzedCommit==='4db5432bc01f49c4f231ee62e638c5288c508519'){
 check(P.featureReview.publicationState==='integrated'&&P.decisionReview.publicationState==='integrated','Merged feature/adoption are not presented as pending');
 for(const id of ['C1','TMTC-ENVELOPE','SIM-ENDPOINT','PLANT','SIM-3D-DEMO','HOST-VISION','APP-LAUNCHERS'])check(T[id]?.state==='implemented',`Implemented scope ${id}`);
 for(const id of ['PLANT-ID','VISION','SENSORS','ACTUATION','ESTIMATION','YAW-CONTROL','HW-TRANSPORT','GS-CLIENT'])check(T[id]?.state==='planned',`Pending delivery/evidence ${id}`);
 check(T.S1.state==='unknown'&&T['C1-S1'].state==='blocked'&&T.C2.state==='blocked'&&T['SIM-BRIDGE'].state==='blocked','Canonical native prerequisites remain undelivered');
 check(T['TMTC-MIGRATION'].state==='in_progress','Cross-consumer migration is partial');
 check(T['SIM-ENDPOINT'].dependsOn.includes('TMTC-ENVELOPE')&&!T['SIM-ENDPOINT'].dependsOn.includes('TMTC-MIGRATION'),'Host endpoint does not depend on unfinished GS/C++ migration');
 for(const id of ['dynamics','simulator','sim-io','sim-runtime','camera','vision'])check(UI.nodeScope(id),`Scoped host implementation visible: ${id}`);
 for(const id of ['portable-core','inertial','imu-driver','mag-driver','motor-adapter','moteus','wheel','samples','snapshot'])check(!UI.nodeScope(id),`No false physical/native highlight: ${id}`);
 check(UI.nodeScope('cube').label==='Firmware startup code only','Cube highlight remains C1 only');
 check(UI.nodeScope('camera').context&&UI.nodeScope('camera').label.includes('Host'),'Camera context means host input, not hardware');
 for(const id of ['PLANT','SIM-3D-DEMO','HOST-VISION','SIM-ENDPOINT'])check(T[id].validation.find(v=>v.kind==='hardware').state!=='recorded_pass',`No physical validation inferred: ${id}`);
 check(T.C1.validation.find(v=>v.kind==='target_build').evidence.includes('pr7'),'C1 compilation remains historical PR7 evidence');
 check(P.reviewExecution.pythonTests===152&&P.reviewExecution.networkEnabled&&P.reviewExecution.realWebcamExecuted===false&&P.reviewExecution.targetBuildExecuted===false,'Current host execution is not webcam/firmware execution');
 check(UI.reviewNotice().includes('Integrated main snapshot')&&!UI.reviewNotice().includes('pending review/merge'),'Banner records the integrated snapshot');
 const a=T.PLANT.state,b=T['SIM-3D-DEMO'].state;T.PLANT.state='planned';T['SIM-3D-DEMO'].state='planned';
 check(!UI.nodeScope('dynamics'),'Removing all implemented model scopes removes its highlight');T.PLANT.state=a;T['SIM-3D-DEMO'].state=b;
}
console.log(`${checks} full-review checks passed: immutable evidence, current scoped highlights, native/physical gaps, projection and history.`);
