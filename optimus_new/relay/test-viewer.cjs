// Headless logic and embedded buffer checks. No GPU or browser required.
const fs=require('node:fs'), assert=require('node:assert/strict'), vm=require('node:vm')
const html=fs.readFileSync('output/inspect.html','utf8')
const code=html.slice(html.indexOf('<script>')+8,html.indexOf('</script>'))
const nodes={}
let draws=0, packed=0
const gl=new Proxy({
 getShaderParameter:()=>true,getProgramParameter:()=>true,
 bufferData:(_,a)=>{packed=a.length/12},
 uniformMatrix4fv:(_,x,a)=>{assert.equal(a.length,16);assert(a.every(Number.isFinite))},
 uniform2f:(_,x,y)=>assert(x>0&&y>0&&isFinite(x+y)),
 drawArrays:(_,start,n)=>{assert(n>0&&start>=0&&start+n<=packed&&n%3===0);draws++}
},{get:(obj,k)=>k in obj?obj[k]:()=>0})
function elem(){return {clientWidth:1024,clientHeight:780,value:'all',children:[],dataset:{},setAttribute(){},appendChild(x){this.children.push(x)},add(x){this.children.push(x)},getContext:()=>gl}}
const document={createElement:elem,getElementById:id=>nodes[id]??=elem()}
const ctx=vm.createContext({atob,document,devicePixelRatio:1,window:{},Option:function(){}})
vm.runInContext(code,ctx)
const count=fs.readFileSync('output/motion.csv','utf8').trim().split('\n').length-1
assert.equal(nodes.sequence.children.length,count)
for(let i=0;i<count;i++){
 nodes.scrub.oninput({target:{value:i}})
 assert(fs.existsSync('output/'+nodes.guide.src))
 for(const filter of ['all','roof','lift','arm','bench','nose','open','legs','body','active']){
  nodes.filter.value=filter
  draws=0
  nodes.filter.onchange()
  assert(draws>0)
 }
}
for(const b of nodes.nav.children)b.onclick()
assert.equal(nodes.sequence.value,count-1)
for(const id of ['prev','next','front','rear','side','top','fit','paint'])nodes[id].onclick()
console.log('Drawing data and control logic pass for',count,'poses, ten filters and',packed/3,'triangles')
const plan=fs.readFileSync('output/assembly.html','utf8')
const body=plan.slice(plan.indexOf('<script>')+8,plan.indexOf('</script>'))
for(const k of Object.keys(nodes))delete nodes[k]
vm.runInContext(body,vm.createContext({atob,document,devicePixelRatio:1,window:{},Option:function(){}}))
const paths=JSON.parse(fs.readFileSync('output/checks/assembly.json')).paths
assert.equal(nodes.sequence.children.length,paths.length)
for(const [i,path] of paths.entries()){
 nodes.sequence.onchange({target:{value:i}})
 for(const p of [...path.moving,...path.stationary]){
  assert(nodes.bits.innerHTML.includes('parts/'+p+'.stl'))
  assert(fs.existsSync('output/prototype/parts/'+p+'.stl'))
 }
 for(const act of ['detail','out','seat','detail','fit','front','side','top']){
  draws=0
  nodes[act].onclick()
  assert.equal(draws,path.moving.length+path.stationary.length)
 }
}
console.log('Assembly viewer passes for',paths.length,'approaches')
