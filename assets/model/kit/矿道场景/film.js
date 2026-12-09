const T=THREE, V=(x,y,z)=>new T.Vector3(x,y,z);
const R=new T.WebGLRenderer({antialias:true,alpha:true,preserveDrawingBuffer:true});R.setSize(840,568); R.setClearColor(0x152623,1);
document.body.appendChild(R.domElement);const S=new T.Scene(),C=new T.OrthographicCamera(-3.0,3.0,2.03,-2.03,.01,100);
function mesh(g,c,x,y,z){let o=new T.Mesh(g,new T.MeshStandardMaterial({color:c,roughness:.72}));o.position.set(x,y,z);S.add(o);return o}
function box(x,y,z,a,b,c,color){return mesh(new T.BoxGeometry(a,b,c),color,x,y,z)}
function lines(arr,c){let o=new T.Line(new T.BufferGeometry().setFromPoints(arr),new T.LineBasicMaterial({color:c}));S.add(o);return o}
S.add(new T.HemisphereLight(0xf7f7ed,0x626579,0.49));let L=new T.DirectionalLight(0xffe3bd,0.62);L.position.set(2,5,4);S.add(L);let L2=new T.DirectionalLight(0xb1cafc,0.28);L2.position.set(-4,3,-4);S.add(L2);
const rv=GimbalModel.create(T), car=rv.machine;car.scale.setScalar(.0077);S.add(car);const names=['wheel-fl','wheel-fr','wheel-rl','wheel-rr'];
box(0,-.17,0,4.6,.33,3.45,0x56645a);box(0,-.014,0,4.61,.04,3.46,0x3f5149);
for(let i=-2;i<=2;i+=.25)lines([V(i,.009,-1.72),V(i,.009,1.72)],0x50665f);
for(let i=-1.5;i<=1.5;i+=.25)lines([V(-2.3,.009,i),V(2.3,.009,i)],0x50665f);
box(0,.51,-1.70,4.6,1.04,.15,0x364742);for(let x=-2.2;x<2.3;x+=.67){box(x,.54,-1.60,.09,1.09,.13,0x354a43);box(x,.99,-1.51,.18,.06,.13,0xfecf79);}
let seed=178;function rand(){seed=(seed*16807)%2147483647;return seed/2147483647}
for(let i=0;i<53;i++){let o=mesh(new T.DodecahedronGeometry(.04+.14*rand(),0),[0x636a62,0x909180,0x47534a][i%3],rand()*4.46-2.23,.05,-1.3-.18*rand());o.scale.set(1.7,.9,1);o.rotation.set(rand(),rand()*3,rand())}
const travel=new T.CatmullRomCurve3([V(-1.7,0,.98),V(-.85,0,.98),V(-.23,0,.79),V(.06,0,.29),V(.46,0,-.17),V(1.18,0,-.25),V(1.65,0,-.25)]);
const track=mesh(new T.TubeGeometry(travel,80,.016,6,false),0xffae60,0,.016,0);const samples=[];
for(let i=0;i<12;i++){let p=travel.getPointAt(i/11);samples.push(mesh(new T.SphereGeometry(.045,12,6),i===7?0xff7146:0xb7a3e3,p.x,.054,p.z))}
const cloud=[];for(let j=0;j<4;j++)for(let i=0;i<16;i++)cloud.push(mesh(new T.SphereGeometry(.025,8,5),0x8bf0cb,-.98+i*.122,.33+j*.15,-1.59));
const ray=lines([V(0,0,0),V(1,1,1)],0xa6ffd6);
function view(pos,target,zoom){C.position.copy(pos);C.lookAt(target);C.zoom=zoom;C.updateProjectionMatrix()}
function paint(mode,t){
 car.scale.setScalar(mode==='scan'?.0077:.0065);let scan=mode==='scan', r=mode==='return'?1-t:t;
 track.visible=!scan;samples.forEach((o,i)=>o.visible=!scan&&(mode==='return'||i/11<=t));cloud.forEach((o,i)=>o.visible=scan&&i<=Math.floor(t*63));ray.visible=scan;
 if(scan){car.position.set(0,0,.52);car.rotation.y=Math.PI;let n=Math.min(t*64,63),row=Math.floor(n/16),col=n-row*16;let target=V(-.98+col*.122,.33+row*.15,-1.59);
 let origin=V(0,1.1,.61);let dv=target.clone().sub(origin);rv.yawAssembly.rotation.y=Math.atan2(-dv.x,-dv.z);rv.pitchAssembly.rotation.x=-Math.atan2(dv.y,Math.hypot(dv.x,dv.z));
 S.updateMatrixWorld(true);origin=rv.pitchAssembly.localToWorld(V(0,.028*400,.036*400));ray.geometry.setFromPoints([origin,target]);view(V(4.9-.6*t,3.25,4.15),V(0,.45,-.28),1.18);
 }else{let p=travel.getPointAt(r),v=travel.getTangentAt(r);car.position.copy(p);car.scale.setScalar(.0065);car.rotation.y=Math.atan2(v.x,v.z);rv.yawAssembly.rotation.y=0;rv.pitchAssembly.rotation.x=0;
 names.forEach((n,i)=>car.getObjectByName(n).rotation.x=r*44+(i%2===0?1:-1)*(car.rotation.y-Math.PI/2)*2.6);view(V(3.3,5.8,5.6),V(0,.12,-.08),1.03);}
 R.render(S,C)
}
