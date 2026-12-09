/* Validate cross-links and evidence, without inferring engineering completion. */
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');
const context = {window:{}};
vm.createContext(context);
for(const file of ['data.js','sources.js','planner-data.js']) vm.runInContext(fs.readFileSync(path.join(__dirname,file),'utf8'),context);
const {ADCS:D, ADCS_SOURCES:S, ADCS_PLANNER:P}=context.window;
let checks=0;
function check(condition,message){assert.ok(condition,message);checks++;}
const ids=new Set(),taskIds=new Set(P.tasks.map(task=>task.id)),decisionIds=new Set(P.decisions.map(item=>item.id));
check(P.schemaVersion===1,'Supported planner schema');
check(/^[a-f0-9]{40}$/.test(P.repository.analyzedCommit),'Exact analyzed commit');
check(!Number.isNaN(Date.parse(P.repository.checkedAt)),'Analysis timestamp');
check(P.repository.branch==='main','Integrated baseline is main');
function references(values,type){check(values.length>0,`${type} needs evidence`);for(const id of values)check(P.evidence[id],`Unknown evidence ${id}`);}
for(const [id,item] of Object.entries(P.evidence)){
  const url=new URL(item.url);
  check(url.origin==='https://github.com'&&url.pathname.startsWith('/Simons-3/cube-adcs-2026/'),`Evidence destination ${id}`);
  check(!item.sourceId||S[item.sourceId],`Unknown bundled source ${id}`);
}
for(const task of P.tasks){
  check(!ids.has(task.id)&&/^[A-Z0-9-]+$/.test(task.id),`Unique task ID ${task.id}`);ids.add(task.id);
  check(P.taskStates[task.state]&&P.subsystems[task.subsystem],`Valid task classification ${task.id}`);
  check(task.description&&task.observationScope&&task.acceptance.length,`Task scope ${task.id}`);
  references(task.evidence,task.id);
  for(const id of task.blocks)check(D.nodes[id],`Unknown block ${id}`);
  for(const id of task.dependsOn)check(taskIds.has(id)&&id!==task.id,`Unknown dependency ${id}`);
  for(const id of task.decisions)check(decisionIds.has(id),`Unknown decision ${id}`);
  check(new Set(task.validation.map(item=>item.kind)).size===Object.keys(P.validationKinds).length,`Separate validation dimensions ${task.id}`);
  for(const item of task.validation){
    check(P.validationKinds[item.kind]&&P.validationStates[item.state],`Validation state ${task.id}`);
    for(const id of item.evidence)check(P.evidence[id],`Unknown validation evidence ${id}`);
    if(item.state==='recorded_pass'||item.state==='failed')references(item.evidence,`Validation ${task.id}`);
    check(item.note,`Validation context ${task.id}`);
  }
  if(task.state==='blocked')check(task.dependsOn.some(id=>P.tasks.find(t=>t.id===id).state!=='implemented')||task.decisions.some(id=>P.decisions.find(d=>d.id===id).state==='open'),`Blocked task has an unresolved dependency ${task.id}`);
  const seen=new Set();
  function visit(id,active){check(!active.has(id),`Dependency cycle at ${id}`);if(seen.has(id))return;const next=new Set(active).add(id);for(const parent of P.tasks.find(t=>t.id===id).dependsOn)visit(parent,next);seen.add(id);}
  visit(task.id,new Set());
}
for(const item of P.decisions){
  check(!ids.has(item.id)&&/^[A-Z0-9-]+$/.test(item.id),`Unique decision ID ${item.id}`);ids.add(item.id);
  check(['open','resolved'].includes(item.state),`Decision state ${item.id}`);
  check(item.question&&item.proposal,`Decision semantics ${item.id}`);
  if(item.state==='resolved')check(item.resolution,`Approved resolution required ${item.id}`);
  references(item.evidence,item.id);
  for(const id of item.blocks)check(D.nodes[id],`Unknown decision block ${id}`);
}
for(const [id,notes] of Object.entries(P.teamNotes)){
  check(ids.has(id)&&Array.isArray(notes),`Human notes target ${id}`);
  for(const note of notes)check(typeof note.text==='string'&&note.text.trim(),`Note text ${id}`);
}
const historyIds=new Set();
for(const item of P.history){
  check(!historyIds.has(item.id),`Unique review entry ${item.id}`);historyIds.add(item.id);
  check(/^[a-f0-9]{40}$/.test(item.toCommit)&&(!item.fromCommit||/^[a-f0-9]{40}$/.test(item.fromCommit)),`Review commit range ${item.id}`);
  for(const change of item.changes){
    check(['engineering','documentation','decision','validation'].includes(change.category),'Separate change categories');
    references(change.evidence,'History');for(const id of change.tasks)check(taskIds.has(id),`History task ${id}`);
  }
}
check(P.history.length>0&&P.history.at(-1).toCommit===P.repository.analyzedCommit,'History and latest analysis agree');
const raw=JSON.parse(fs.readFileSync(path.join(__dirname,'planner.json'),'utf8'));
const notes=JSON.parse(fs.readFileSync(path.join(__dirname,'planner-notes.json'),'utf8'));
check(JSON.stringify({...raw,teamNotes:notes.notes})===JSON.stringify(P),'Bundle matches data and separate human notes');
for(const file of ['planner.js','planner-data.js'])new vm.Script(fs.readFileSync(path.join(__dirname,file),'utf8'),{filename:file});
console.log(`${checks} planner checks passed; ${P.tasks.length} tasks, ${P.decisions.length} decisions, ${P.history.length} review records.`);
