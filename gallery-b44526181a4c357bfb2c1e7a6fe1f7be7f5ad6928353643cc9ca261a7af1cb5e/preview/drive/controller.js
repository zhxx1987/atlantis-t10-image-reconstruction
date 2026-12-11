import {Vector3,Matrix4,PropertyBinding} from 'three';
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
function minimumPitch(yaw){const t=clamp((Math.abs(yaw)-1.35)/.85,0,1);return -.115+.155*t*t*(3-2*t);}
// Same authoring curve and link pitch; no expanded mesh regeneration per frame.
const start=[-.711,-.309],segments=[
 [[-.49,-.309],[-.06,-.309],[.138,-.309]],[[.174,-.309],[.252,-.258],[.309,-.215]],
 [[.343,-.189],[.347,-.161],[.331,-.137]],[[.318,-.115],[.294,-.109],[.266,-.113]],
 [[.188,-.122],[.020,-.127],[-.079,-.123]],[[-.167,-.123],[-.258,-.135],[-.355,-.123]],
 [[-.443,-.122],[-.548,-.136],[-.642,-.123]],[[-.703,-.122],[-.809,-.126],[-.875,-.115]],
 [[-.917,-.109],[-.952,-.140],[-.955,-.180]],[[-.959,-.215],[-.935,-.242],[-.912,-.252]],
 [[-.850,-.282],[-.752,-.309],start]];
function trackCurve(){let p=start,rows=[p],dist=[0];for(const [b,c,d]of segments){for(let k=1;k<=64;k++){const t=k/64,u=1-t,q=[0,1].map(i=>u*u*u*p[i]+3*u*u*t*b[i]+3*u*t*t*c[i]+t*t*t*d[i]);dist.push(dist.at(-1)+Math.hypot(q[0]-rows.at(-1)[0],q[1]-rows.at(-1)[1]));rows.push(q);}p=d;}return{rows,dist,total:dist.at(-1)};}
const curve=trackCurve();
function onCurve(s,path=curve){s=((s%path.total)+path.total)%path.total;let lo=0,hi=path.dist.length-1;while(hi-lo>1){let m=(lo+hi)>>1;if(path.dist[m]<s)lo=m;else hi=m;}const a=path.rows[lo],b=path.rows[hi],t=(s-path.dist[lo])/(path.dist[hi]-path.dist[lo]),dx=b[0]-a[0],dy=b[1]-a[1],n=Math.hypot(dx,dy);return [a[0]+t*dx,a[1]+t*dy,dx/n,dy/n];}
function linkFrame(s,pitch,z,path=curve){const[x,y]=onCurve(s,path),a=onCurve(s-.45*pitch,path),b=onCurve(s+.45*pitch,path),dx=b[0]-a[0],dy=b[1]-a[1],n=Math.hypot(dx,dy),tx=dx/n,ty=dy/n;return new Matrix4().set(tx,-ty,0,x,ty,tx,0,y,0,0,1,z,0,0,0,1);}
const wheelX=[-.70225,-.56875,-.42525,-.2835,-.14,0,.14175],com=new Vector3(wheelX.reduce((a,b)=>a+b)/7,0,.016);
function contactCurve(wheels){
  if(!wheels?.length)return curve;
  const ys=wheelX.map((_,i)=>wheels.find(w=>w.index===i+1)?.offset??0);
  const rows=curve.rows.map(([x,y])=>{let i=0;while(i<5&&x>wheelX[i+1])i++;const t=clamp((x-wheelX[i])/(wheelX[i+1]-wheelX[i]),0,1),offset=ys[i]*(1-t)+ys[i+1]*t;const ends=clamp((x+.89)/.15,0,1)*clamp((.31-x)/.15,0,1),lower=clamp((-.14-y)/.09,0,1);return[x,y+offset*ends*lower];});
  const dist=[0];for(let i=1;i<rows.length;i++)dist.push(dist.at(-1)+Math.hypot(rows[i][0]-rows[i-1][0],rows[i][1]-rows[i-1][1]));return{rows,dist,total:dist.at(-1)};
}

export async function install({viewer:v,root,read,base,output,help,mode,loadAssets}){
 const hostURL=p=>new URL(p,document.baseURI).href;
 const [{PythonLogic},{inputs},E,{LAYERS},{createMeshMaterial}]=await Promise.all([
  import(hostURL('./src/python-logic.js')),import(hostURL('./src/vehicle-host.js')),
  import(hostURL('./atlantis-renderer/vendor/tidewater/src/engine/index.js')),
  import(hostURL('./atlantis-renderer/vendor/tidewater/src/engine/webgpu.js')),
  import(hostURL('./atlantis-renderer/frontend/webgpu/mesh_material.js'))
 ]);
 const rows=await read('joints.json'),joints=new Map(),bind=new Map();
 for(const id of Object.keys(rows)){
  const node=root.getObjectByName(id);if(!node)throw Error('Missing T-10 joint '+id);
  if(!node.matrixAutoUpdate)node.matrix.decompose(node.position,node.quaternion,node.scale);
  node.matrixAutoUpdate=true;joints.set(id,node);bind.set(id,node.position.clone());
 }
 const tracks={left:[],right:[]};
 root.traverse(o=>{const m=o.name.match(/__(left|right)_track_link_(\d+)$/);if(m){if(o.matrixAutoUpdate)o.updateMatrix();o.matrixAutoUpdate=false;tracks[m[1]].push({o,k:+m[2],base:o.matrix.clone()});}});
 for(const[side,list]of Object.entries(tracks)){list.sort((a,b)=>a.k-b.k);const pitch=curve.total/list.length,z=(side==='left'?1:-1)*.253+.016;for(const r of list)r.inverse=linkFrame((r.k+.5)*pitch,pitch,z).invert();}
 const assets=await loadAssets(),flash=assets.flash;
 flash.matrixAutoUpdate=true;
 const smokeGeometry=new E.BufferGeometry(),sp=[],sn=[],su=[],si=[];
 for(let j=0;j<=8;j++)for(let i=0;i<=12;i++){const a=2*Math.PI*i/12,b=Math.PI*j/8,x=Math.cos(a)*Math.sin(b),y=Math.cos(b),z=Math.sin(a)*Math.sin(b);sp.push(x,y,z);sn.push(x,y,z);su.push(i/12,j/8);}
 for(let j=0;j<8;j++)for(let i=0;i<12;i++){const a=j*13+i,b=a+13;si.push(a,a+1,b,a+1,b+1,b);}
 smokeGeometry.setAttribute('position',new E.BufferAttribute(new Float32Array(sp),3));smokeGeometry.setAttribute('normal',new E.BufferAttribute(new Float32Array(sn),3));smokeGeometry.setAttribute('uv',new E.BufferAttribute(new Float32Array(su),2));smokeGeometry.setIndex(new E.BufferAttribute(new Uint32Array(si),1));
 const smoke=Array.from({length:9},(_,i)=>{const mat=createMeshMaterial({name:'muzzle-smoke-'+i,alphaMode:'BLEND',pbrMetallicRoughness:{baseColorFactor:[.39,.40,.41,.12],metallicFactor:0,roughnessFactor:1}}),mesh=new E.Mesh(smokeGeometry,mat);mesh.layers.set(LAYERS.TRANSPARENT);mesh.castShadow=false;v.scene.add(mesh);mesh.visible=false;return mesh;});

 let last=null,disposed=false,wireOn=false,wireLoading=null,wireNodes=[],wireGeometry=[],originalMaterials=new Map();
 const material=(color,topology='triangle-list')=>createMeshMaterial({name:'T-10 quad inspection',doubleSided:true,extensions:{KHR_materials_unlit:{}},pbrMetallicRoughness:{baseColorFactor:[...color,1]}},{topology,hasNormal:true,uvSets:[0]});
 // The Gallery uses reversed depth: negative fill bias exposes coplanar quad edges.
 const dark=material([.003,.008,.012]),cyan=material([.08,.72,.86],'line-list');dark.depthBias=-2;dark.depthBiasSlopeScale=-1;cyan.receiveShadows=false;dark.receiveShadows=false;
 const section=output.parentElement,wireButton=document.createElement('button');wireButton.className='interaction-button';wireButton.textContent='Inspect Wireframe';wireButton.setAttribute('aria-pressed','false');section.insertBefore(wireButton,output);
 async function prepareWire(){
  const [meta,response]=await Promise.all([read('quad-edges.json'),fetch(new URL('quad-edges.bin',base))]);if(!response.ok)throw Error('Could not load authoring quad edges');
  const data=await response.arrayBuffer(),geometries=new Map();
  for(const[key,p]of Object.entries(meta.prototypes)){
   const g=new E.BufferGeometry(),position=new Float32Array(data,p.positionOffset,p.vertices*3);
   g.setAttribute('position',new E.BufferAttribute(position,3));g.setAttribute('normal',new E.BufferAttribute(new Float32Array(position.length),3));g.setAttribute('uv',new E.BufferAttribute(new Float32Array(p.vertices*2),2));g.setIndex(new E.BufferAttribute(new Uint32Array(data,p.indexOffset,p.indices),1));g.computeBoundingBox();g.computeBoundingSphere();geometries.set(key,g);wireGeometry.push(g);
  }
  // Match retained native part groups by the Gallery's source-node mapping.
  const sourceNodes=[];root.traverse(o=>sourceNodes.push(o));const groups=new Map();
  v.meshAsset.root.traverse(o=>{if(!o.isMesh&&Number.isInteger(o.userData?.galleryNode)){const source=sourceNodes[o.userData.galleryNode];if(source)groups.set(source.name,o);}});
  const matched=Object.entries(meta.parts).map(([id,key])=>({id,key,parent:groups.get(id)??groups.get(PropertyBinding.sanitizeNodeName(id))}));
  if(matched.some(r=>!r.parent)||new Set(matched.map(r=>r.parent)).size!==matched.length)throw Error('Authoring part mapping is incomplete or ambiguous');
  for(const{id,key,parent}of matched){
   parent.traverse(o=>{if(o.isMesh&&o.geometry&&!originalMaterials.has(o))originalMaterials.set(o,o.material);});
   const mesh=new E.Mesh(geometries.get(key),cyan);mesh.name='quad-edges:'+id;mesh.layers.set(LAYERS.OPAQUE);mesh.visible=false;mesh.castShadow=false;parent.add(mesh);wireNodes.push(mesh);
  }
  v.canvas.dataset.quadWireParts=String(wireNodes.length);v.canvas.dataset.quadWireQuads=String(meta.quads);
 }
 async function setWire(on){
  if(on&&mode.active)mode.set(false);wireButton.disabled=true;
  try{
   if(on)await(wireLoading??=prepareWire());
   wireOn=on;for(const[o,m]of originalMaterials)o.material=on?dark:m;for(const o of wireNodes)o.visible=on;
   v.invalidateScene();await v.compile();
   wireButton.textContent=on?'Show Materials':'Inspect Wireframe';wireButton.setAttribute('aria-pressed',String(on));v.canvas.dataset.quadWire=String(on);
  }catch(e){output.textContent=String(e);throw e;}finally{wireButton.disabled=false;}
 }
 wireButton.onclick=()=>setWire(!wireOn).catch(console.error);
 help.textContent='WASD drive · Space brake · Mouse aim · Wheel zoom · Click fire · H hatches · V camera · R reset · Esc inspect. Inspect Wireframe shows authoring quad edges.';
 let input,previousKeys=new Set();
 const event=e=>logic.event('event',e);
 function pose(s){
  if(disposed)return;last=s;
  for(const[id,o]of joints){o.position.copy(bind.get(id));o.quaternion.identity();}
  const vehicle=joints.get('vehicle_root');vehicle.rotation.set(s.roll,s.heading,(s.body_pitch??0)+s.kick,'YXZ');
  const rotated=com.clone().applyQuaternion(vehicle.quaternion),yawed=com.clone().applyAxisAngle(new Vector3(0,1,0),s.heading);
  vehicle.position.add(yawed.sub(rotated)).add(new Vector3(s.x,s.heave,s.z));
  const rotate=(id,val)=>joints.get(id).quaternion.setFromAxisAngle(new Vector3(...rows[id].axis).normalize(),clamp(val,...rows[id].limits));
  rotate('turret_yaw',s.turret);rotate('gun_pitch',Math.max(s.pitch,minimumPitch(s.turret)));joints.get('barrel_recoil').position.x+=clamp(s.recoil,-.028,0);
  const driver=Math.abs(s.turret)>.54?(s.driver_hatch??s.hatch):0;rotate('front_hull_hatch_hinge',driver*rows.front_hull_hatch_hinge.limits[1]);
  for(const id of ['aft_hinged_hatch_hinge','forward_hinged_hatch_hinge'])rotate(id,s.hatch*rows[id].limits[1]);
  for(const[id,o]of joints)if(/roadwheel|idler|sprocket|return_roller/.test(id)){
   const d=id.startsWith('left')?s.left:s.right,r=/roadwheel/.test(id)?.058:/return_roller/.test(id)?.025:.060;o.quaternion.setFromAxisAngle(new Vector3(0,0,1),-d/r);if(/roadwheel/.test(id))o.position.y+=s.wheels?.find(w=>w.id===id)?.offset??0;
  }
  for(const[side,list]of Object.entries(tracks)){
   const path=contactCurve(s.wheels?.filter(w=>w.side===side)),pitch=path.total/list.length,z=(side==='left'?1:-1)*.253+.016;
   for(const r of list){r.o.matrix.copy(linkFrame((r.k+.5)*pitch-s[side],pitch,z,path)).multiply(r.inverse).multiply(r.base);r.o.matrixWorldNeedsUpdate=true;}
  }
  root.updateMatrixWorld(true);const barrel=joints.get('barrel_recoil');
  flash.visible=mode.active&&s.flash>0;flash.position.copy(barrel.localToWorld(new Vector3(.883,-.0025,.010)));flash.quaternion.copy(barrel.getWorldQuaternion(new E.Quaternion()));flash.scale.setScalar(.5+s.flash*.8);flash.updateMatrix();flash.matrixWorldNeedsUpdate=true;
  const direction=new Vector3(1,0,0).applyQuaternion(barrel.getWorldQuaternion(new E.Quaternion()));
  for(let i=0;i<smoke.length;i++){const p=smoke[i],age=(s.shot_age??100)-i*.027;p.visible=mode.active&&age>=0&&age<1.7&&s.shots>0;if(p.visible){const radius=.011+age*.025;p.position.copy(flash.position).addScaledVector(direction,.025+i*.007+age*.15);p.position.y+=age*.075+Math.sin(i*2.3)*age*.016;p.position.z+=Math.cos(i*1.7)*age*.019;p.scale.set(radius*1.45,radius,radius);p.material.opacity=.13*(1-age/1.7);p.updateMatrix();p.matrixWorldNeedsUpdate=true;}}
  const center=new Vector3(-.18,.06,0);vehicle.localToWorld(center);v.shadowFocus={center:center.toArray(),radius:1.3};
  if(mode.active){
   const theta=s.look??s.heading+s.turret,pitch=.24+.35*(s.tilt??s.pitch);let eye,target;
   if(s.view===1){eye=center.clone().add(new Vector3(Math.cos(theta)*.22,.22,-Math.sin(theta)*.22));target=eye.clone().add(new Vector3(Math.cos(theta)*2,Math.sin(s.pitch)*2,-Math.sin(theta)*2));}
   else if(s.view===2){eye=center.clone().add(new Vector3(0,s.zoom,.001));target=center;}
   else{target=center.clone().add(new Vector3(Math.cos(theta)*.068,.19,-Math.sin(theta)*.068));eye=target.clone().add(new Vector3(-Math.cos(theta)*s.zoom*Math.cos(pitch),s.zoom*Math.sin(pitch),Math.sin(theta)*s.zoom*Math.cos(pitch)));}
   v.camera.position.copy(eye);v.controls.target.copy(target);v.camera.lookAt(target);v.controls.changed();
  }
  output.textContent=`${s.speed.toFixed(2)} units/s · Turret ${(s.turret*180/Math.PI).toFixed(0)}° · Elevation ${(s.pitch*180/Math.PI).toFixed(1)}° · Shots ${s.shots} · Hatches ${Math.round(s.hatch*100)}% · Game-ready`;
  v.canvas.dataset.t10State=JSON.stringify(s);v.canvas.dataset.pythonReady='true';
 }
 const logic=new PythonLogic({module:new URL('gallery_motion.py',base).href,dependencies:{'tank_motion.py':new URL('tank_motion.py',base).href,'terrain_contact.py':new URL('terrain_contact.py',base).href},config:{terrain:{kind:'course'}}},pose,error=>{output.textContent=error;v.canvas.dataset.t10Error=String(error);console.error(error);});
 input=inputs(mode,v.canvas,{codes:['KeyW','KeyA','KeyS','KeyD','Space','KeyH','KeyV','KeyR'],
  send(){for(const key of previousKeys)if(!input.keys.has(key))event({type:'key',code:key,down:false});for(const key of input.keys)if(!previousKeys.has(key))event({type:'key',code:key,down:true});previousKeys=new Set(input.keys);},
  mouse:e=>event({type:'aim',dx:e.movementX,dy:e.movementY}),wheel:e=>event({type:'zoom',delta:e.deltaY}),down:e=>{if(e.button===0)event({type:'fire'});},release:()=>event({type:'release'})
 });
 v.setCamera({position:[1.65,.85,1.6],target:[-.18,-.03,.016],fov:36,near:.002,far:300,minDistance:.2,maxDistance:20});v.invalidateScene();await v.compile();
 return{input,update:()=>logic.update(),focus:()=>({center:v.shadowFocus?.center,radius:1.3}),
  setMode(on){if(on&&wireOn)setWire(false).catch(console.error);event({type:'mode',enabled:on});},
  reset(){event({type:'key',code:'KeyR',down:true});event({type:'key',code:'KeyR',down:false});},
  dispose(){disposed=true;input.dispose();logic.dispose();wireButton.remove();for(const[o,m]of originalMaterials)o.material=m;for(const o of wireNodes)o.removeFromParent();for(const g of wireGeometry)g.dispose();dark.dispose();cyan.dispose();for(const p of smoke){p.removeFromParent();p.material.dispose();}smokeGeometry.dispose();}
 };
}

