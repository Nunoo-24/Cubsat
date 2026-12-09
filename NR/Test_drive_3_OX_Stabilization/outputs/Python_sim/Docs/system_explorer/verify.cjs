/* Content integrity checks, independent of browser rendering. Run: node verify.cjs */
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');
const crypto = require('node:crypto');
const context = {window:{}};
vm.createContext(context);
for (const file of ['sources.js','data.js']) vm.runInContext(fs.readFileSync(path.join(__dirname,file),'utf8'),context);
const {ADCS:D,ADCS_SOURCES:S} = context.window;
const root=path.resolve(__dirname,'../..');
let checks=0;
function check(condition,message){assert.ok(condition,message);checks++;}
for(const [id,s] of Object.entries(S)){
  check(s.path.startsWith('docs/system_explorer/sources/'),`Source must be bundled: ${id}`);
  const canonical=fs.readFileSync(path.join(root,s.path),'utf8').replace(/\r\n?/g,'\n');
  check(crypto.createHash('sha256').update(canonical).digest('hex')===s.sha256,`Stale source: ${id}`);
  check(s.content===canonical,`Reader text differs from source: ${id}`);
  check(/^[a-f0-9]{64}$/.test(s.original_sha256),`Missing original provenance: ${id}`);
}
for(const [id,n] of Object.entries(D.nodes)){
  check(n.id===id&&n.name&&n.description,`Incomplete node ${id}`);
  check(D.statuses[n.status],`Unknown status ${id}`);
  check(!n.view||D.views[n.view],`Missing child view ${id}`);
  check(D.views[n.home]?.items.some(p=>p.id===id),`Invalid search destination ${id}`);
  for(const s of n.sources)check(S[s],`Missing source ${s}`);
}
for(const [id,e] of Object.entries(D.edges)){
  check(D.nodes[e.from]&&D.nodes[e.to],`Dangling edge ${id}`);
  check(D.statuses[e.status],`Unknown edge status ${id}`);
  for(const s of e.sources)check(S[s],`Missing edge source ${s}`);
}
for(const [id,v] of Object.entries(D.views)){
  const nodes = new Set(v.items.map(n=>n.id));
  check(nodes.size===v.items.length,`Duplicate placements ${id}`);
  const ancestry=new Set();for(let parent=v;parent;parent=D.views[parent.parent]){check(!ancestry.has(parent.id),`Cyclic hierarchy ${id}`);ancestry.add(parent.id);check(!parent.parent||D.views[parent.parent],`Missing parent ${id}`);}
  for(const n of v.items){check(D.nodes[n.id],`Unknown placement ${id}/${n.id}`);check(n.x>=0&&n.y>=0&&n.x+204<=930&&n.y+145<=610,`Placement outside map ${id}/${n.id}`);}
  for(const l of v.links){const e=D.edges[l.id];check(e&&nodes.has(e.from)&&nodes.has(e.to),`Edge crosses unavailable nodes ${id}/${l.id}`);}
}
for(const m of D.messages){
  check(['GET_STATUS','ACK','SYSTEM_STATUS','ATTITUDE_DATA','ATTITUDE_3D_DATA'].includes(m.id),`Unexpected message ${m.id}`);
  check(JSON.stringify(m.payload).length<1024,`Oversize example ${m.id}`);
  check(m.fields.every(f=>Object.hasOwn(m.payload,f[0])),`Missing example field ${m.id}`);
  for(const s of m.sources)check(S[s],`Missing message source ${s}`);
}
check(Object.keys(D.views).length===8,'Expected 8 views');
check(D.messages.length===5,'Four legacy messages plus additive 3D message');
check(fs.readFileSync(path.join(__dirname,'index.html'),'utf8').includes('lang="en"'),'English document language');
for(const file of ['index.html','app.js','data.js']){
  check(!/[çãõáéêíóúâàô]/i.test(fs.readFileSync(path.join(__dirname,file),'utf8')),`Untranslated Portuguese accent in ${file}`);
}
for(const file of ['app.js','data.js','sources.js'])new vm.Script(fs.readFileSync(path.join(__dirname,file),'utf8'),{filename:file});
console.log(`${checks} content checks passed; ${Object.keys(D.nodes).length} nodes, ${Object.keys(D.edges).length} interfaces, 8 views, 5 messages. JavaScript syntax valid.`);
