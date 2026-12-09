/* Content/relationship checks for interpretation aids. No browser or network. */
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),assert=require('node:assert/strict');
const context={window:{}};vm.createContext(context);
for(const name of ['sources.js','data.js','planner-data.js','guidance-data.js','guidance.js'])vm.runInContext(fs.readFileSync(path.join(__dirname,name),'utf8'),context,{filename:name});
const {ADCS:D,ADCS_PLANNER:P,ADCS_GUIDANCE:G,ADCS_SOURCES:S,ExplorerGuidance:UI}=context.window;
let checks=0;
function check(value,message){assert.ok(value,message);checks++;}
const tasks=new Set(P.tasks.map(task=>task.id));
function refs(ids,collection,label){check(Array.isArray(ids)&&ids.length>0,`${label} has references`);for(const id of ids)check(collection[id],`${label}: ${id}`);}
const taskMap=Object.fromEntries(P.tasks.map(task=>[task.id,task]));
check(Object.keys(G.interfaces).length===Object.keys(D.edges).length,'Facts cover every interface');
for(const [id,info] of Object.entries(G.interfaces)){
  const edge=D.edges[id];check(edge,`Interface exists: ${id}`);
  refs(info.flows,G.flowTypes,`Flow categories ${id}`);
  for(const name of ['medium','encoding','forward','frequency'])check(typeof info[name]==='string'&&info[name].length>0,`Explicit ${name}: ${id}`);
  check(!!edge.bidirectional===!!info.reverse,`Return direction matches diagram: ${id}`);
  for(const signal of info.signals)for(const name of ['name','unit','meaning'])check(typeof signal[name]==='string'&&signal[name].length>0,`Signal ${name}: ${id}`);
  refs(edge.sources,S,`Interface provenance ${id}`);
}
const walkthroughIds=new Set();
for(const walk of G.walkthroughs){
  check(/^[a-z-]+$/.test(walk.id)&&!walkthroughIds.has(walk.id),'Unique walkthrough ID');walkthroughIds.add(walk.id);
  check(walk.title&&walk.summary&&walk.steps.length>1,`Walkthrough scope: ${walk.id}`);
  for(const [index,step] of walk.steps.entries()){
    const label=`${walk.id}/${index+1}`,view=D.views[step.view];check(view,`View: ${label}`);
    check(step.title&&step.description&&step.data.length,`Step explanation: ${label}`);
    refs(step.nodes,D.nodes,`Nodes: ${label}`);refs(step.edges,D.edges,`Edges: ${label}`);refs(step.tasks,taskMap,`Tasks: ${label}`);refs(step.sources,S,`Sources: ${label}`);
    for(const id of step.nodes)check(view.items.some(item=>item.id===id),`Node visible: ${label}/${id}`);
    for(const id of step.edges){check(view.links.some(item=>item.id===id),`Edge visible: ${label}/${id}`);check(step.nodes.includes(D.edges[id].from)&&step.nodes.includes(D.edges[id].to),`Both focused endpoints: ${label}/${id}`);}
  }
}
for(const [id,term] of Object.entries(G.glossary)){
  check(/^[a-z-]+$/.test(id)&&term.title&&term.short&&term.detail,`Glossary definition: ${id}`);
  refs(term.blocks,D.nodes,`Glossary blocks ${id}`);refs(term.sources,S,`Glossary sources ${id}`);
}
for(const [id,terms] of Object.entries(G.blockTerms)){check(D.nodes[id],`Contextual glossary block: ${id}`);refs(terms,G.glossary,`Contextual terms ${id}`);}
for(const [id,label] of Object.entries(G.scopeLabels))check(tasks.has(id)&&label,`Named code scope ${id}`);
for(const [id,scope] of Object.entries(G.contextScopes))check(D.nodes[id]&&tasks.has(scope.task)&&scope.label,`Context projection ${id}`);
refs(G.nextDemonstration.tasks,taskMap,'Next demonstration tasks');refs(G.nextDemonstration.sources,S,'Next demonstration sources');
for(const node of Object.values(D.nodes)){
  const scope=UI.nodeScope(node.id);
  if(scope)for(const id of scope.tasks)check(taskMap[id].state==='implemented',`Highlight supported by implementation: ${node.id}`);
}
const c1=taskMap.C1,oldState=c1.state;
c1.state='planned';check(!UI.nodeScope('startup')&&!UI.nodeScope('firmware')&&!UI.nodeScope('cube'),'Changing planner state removes C1 highlights, including parent context');c1.state=oldState;
check(UI.nodeScope('firmware').label==='C1 startup only','Parent firmware badge names limited scope');
check(UI.nodeScope('cube').context,'Parent physical cube only projects nested code evidence');
for(const selected of P.tasks){
  const expected=new Set(),queue=[selected.id];
  while(queue.length){const id=queue.shift();for(const task of P.tasks.filter(t=>t.dependsOn.includes(id)))if(!expected.has(task.id)){expected.add(task.id);queue.push(task.id);}}
  const actual=UI.downstream(selected.id).map(entry=>entry.task.id);
  check(actual.length===new Set(actual).size&&actual.length===expected.size&&actual.every(id=>expected.has(id)),`Complete downstream closure: ${selected.id}`);
}
for(const file of ['guidance.js','guidance-data.js'])new vm.Script(fs.readFileSync(path.join(__dirname,file),'utf8'),{filename:file});
check(!/https?:\/\/|@import/.test(fs.readFileSync(path.join(__dirname,'guidance.css'),'utf8')),'Guidance stylesheet is offline');
console.log(`${checks} guidance checks passed. Interface facts, walkthrough references, glossary, scoped highlights and downstream dependencies validated.`);

// Review-specific interpretation guards also run through the existing CI entrypoint.
require('./verify_review.cjs');
