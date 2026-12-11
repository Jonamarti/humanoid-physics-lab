/** First WBC integration probe: actual compiled MuJoCo model, not locomotion.
 * Audit independent analytic M/J against native bias and unconstrained
 * acceleration. Solve one static contact-consistent inverse dynamics task.
 * Only if the solution meets the numerical constraints, apply its internal
 * torques for 40 ms and observe the actual solver's response. No contact
 * force from the optimizer is injected; no state reset during the trial.
 */
import { getMujoco } from "../../scenario/mujocoModule";
import { planarModel,referenceDt,referenceJoints } from "./planarReferenceModel";
import { coronalJointNames } from "./coronalControl";
import { headingJointNames } from "./headingControl";
import { articulatedMass,pointJacobian,type ArticulatedGeometry,type V3 } from "./articulatedDynamics";
import { solveContactDynamics,type ContactDynamicsProblem,type ContactDynamicsSolution,type LinearRow } from "./contactDynamics";
import { decodeSolvedContactForce,hasCompleteSolvedContactRows } from "../../physics/contactForces";
import { clamp } from "./simbiconCore";
import { materialPointTravel } from "./contactQuality";
const vec=(a:ArrayLike<number>,i:number):V3=>[a[i]!,a[i+1]!,a[i+2]!];
const slice9=(a:ArrayLike<number>,i:number):number[]=>Array.from({length:9},(_,j)=>a[i+j]!);
const maxAbs=(a:readonly number[]):number=>a.reduce((s,v)=>Math.max(s,Math.abs(v)),0);
const dot=(a:readonly number[],b:readonly number[]):number=>a.reduce((s,v,i)=>s+v*b[i]!,0);
export type WbcMode="standing"|"shift-left"|"shift-right"|"lift-left"|"lift-right";
type WbcPhase="prepare"|"shift"|"hold"|"unload"|"lift"|"single"|"lower"|"settle"|"return"|"center";
type MotionReference={offsetM:number;velocityMps:number;accelerationMps2:number};
function smoothMove(t:number,start:number,duration:number,from:number,to:number):MotionReference {
  const u=clamp((t-start)/duration,0,1),p=u**3*(10+u*(-15+6*u)),dp=30*u*u*(1-u)**2/duration;
  const ddp=60*u*(1-u)*(1-2*u)/(duration*duration);
  return {offsetM:from+(to-from)*p,velocityMps:(to-from)*dp,accelerationMps2:(to-from)*ddp};
}
/** Positive swing clearance reference; the physical contact is not removed
 * until a separate measured-load gate has passed. A small rearward motion
 * accompanies vertical lift to avoid the straight-leg singularity. */
export function swingReference(t:number):MotionReference {
  if(t<6.5)return {offsetM:0,velocityMps:0,accelerationMps2:0};
  if(t<7.5)return smoothMove(t,6.5,1,0,.04);
  if(t<10)return {offsetM:.04,velocityMps:0,accelerationMps2:0};
  return smoothMove(t,10,1,.04,0);
}
/** Quintic references keep position, velocity and acceleration continuous
 * at each transition. This changes only the desired lateral COM task, not
 * the state, contacts, torque bounds or the standing controller. */
export function lateralReference(mode:WbcMode,t:number):{offsetM:number;velocityMps:number;accelerationMps2:number;phase:WbcPhase} {
  if(!Number.isFinite(t)||t<0)throw new RangeError("Invalid reference time");
  if(mode==="standing"||t<.5)return {offsetM:0,velocityMps:0,accelerationMps2:0,phase:"prepare"};
  const sign=mode.endsWith("left")?1:-1,a=sign*.085;
  // Continue the unchanged bilateral shift toward the stance-foot center.
  // .115 m accounts for the observed ~.011 m steady tracking shortfall;
  // this is a geometric unloading hypothesis, not a new feedback gain.
  if(mode.startsWith("lift")&&t>=4){
    const target=sign*.115;
    if(t<6.5)return {...smoothMove(t,4,1.5,a,target),phase:"unload"};
    if(t<7.5)return {...smoothMove(t,4,1.5,a,target),phase:"lift"};
    if(t<10)return {offsetM:target,velocityMps:0,accelerationMps2:0,phase:"single"};
    if(t<11)return {offsetM:target,velocityMps:0,accelerationMps2:0,phase:"lower"};
    if(t<11.5)return {offsetM:target,velocityMps:0,accelerationMps2:0,phase:"settle"};
    if(t<13.5)return {...smoothMove(t,11.5,2,target,0),phase:"return"};
    return {offsetM:0,velocityMps:0,accelerationMps2:0,phase:"center"};
  }
  if(t>=5.5)return {offsetM:0,velocityMps:0,accelerationMps2:0,phase:"center"};
  if(t>=2.5&&t<4)return {offsetM:a,velocityMps:0,accelerationMps2:0,phase:"hold"};
  const returning=t>=4,start=returning?4:.5,duration=returning?1.5:2;
  const u=clamp((t-start)/duration,0,1),p=u**3*(10+u*(-15+6*u)),dp=30*u*u*(1-u)**2/duration;
  const ddp=60*u*(1-u)*(1-2*u)/(duration*duration);
  return {offsetM:a*(returning?1-p:p),velocityMps:a*(returning?-dp:dp),accelerationMps2:a*(returning?-ddp:ddp),phase:returning?"return":"shift"};
}
export interface WbcFeedbackFrame {t:number;com:V3;pelvis:V3;tiltDeg:number;loadsN:number[];predictedNormalN:number;predictedLoadsN:number[];clearanceM:number[];swingTargetM:number;rootResidual:number;contactResidual:number;solverMethod:string;iterations:number;accepted:boolean;referenceY:number;velocityY:number;phase:ReturnType<typeof lateralReference>["phase"]}
export interface WbcFeedback {
  requestedS:number;executedS:number;updates:number;acceptedUpdates:number;stopReason:string;
  mode:WbcMode;maxExternalForce:number;finalComSpeedMps:number;maxGroundPenetrationM:number;maxSampledMaterialTravelM:number;
  minFootLoadN:number[];maxSolverIterations:number;admmUpdates:number;recordHz:number;
  maxSupportWeightRatio:number;maxSignedComShiftM:number;longestQualifiedShiftS:number;longestRecenterS:number;
  longestUnloadS:number;longestUnilateralS:number;maxSwingClearanceM:number;liftAttempted:boolean;touchdownObserved:boolean;
  maxComDisplacementM:number;maxTiltDeg:number;minPelvisM:number;maxTorqueRatio:number;
  maxRootForce:number;maxContactResidual:number;maxRootResidual:number;
  maxNormalPredictionErrorN:number;maxBilateralLoadLossS:number;
  trace:WbcFeedbackFrame[];
  frames:Array<{t:number;pose:number[][]}>;
  partNames:string[];
}
export interface WbcProbe {
  nv:number;massKg:number;gravityError:number;massEquationError:number;comError:number;
  excitedMassEquationError:number;rotatedMassEquationError:number;rotatedGravityError:number;
  supportPoints:number;solution:ContactDynamicsSolution;applied:boolean;
  finalPelvisDisplacementM:number|null;finalComDisplacementM:number|null;maxRootForce:number;
  feedback?:WbcFeedback;
}
export async function runWbcStaticProbe(feedbackS=0,mode:WbcMode="standing"):Promise<WbcProbe> {
  if(!Number.isFinite(feedbackS)||feedbackS<0||feedbackS>60||Math.abs(feedbackS*100-Math.round(feedbackS*100))>1e-8||
    !["standing","shift-left","shift-right","lift-left","lift-right"].includes(mode)||
    mode.startsWith("shift")&&feedbackS!==6||mode.startsWith("lift")&&feedbackS!==14)throw new RangeError("Invalid feedback duration or mode");
  const mj=await getMujoco(),model=mj.MjModel.from_xml_string(planarModel(referenceDt,"free3d-wbc")),data=new mj.MjData(model);
  try{
    const n=model.nv,root=model.body("pelvis").id;
    if(n!==28||model.nq!==29||model.nbody!==18)throw new Error("Unexpected whole-body topology");
    const names=[...referenceJoints.map(x=>x.name),...coronalJointNames,...headingJointNames];
    const hinges=names.map(name=>{
      const id=model.jnt(name).id;
      return {id,name,body:model.jnt_bodyid[id]!,dof:model.jnt_dofadr[id]!};
    });
    if(new Set(hinges.map(h=>h.dof)).size!==22||hinges.some(h=>h.dof<6))throw new Error("Invalid WBC dofs");
    // All generalized velocities initially zero. No initial teleport,
    // free-root force, equality constraint or added ground adhesion.
    mj.mj_forward(model,data);
    function geometryOf(d:typeof data):ArticulatedGeometry{
      const positions=d.xpos as Float64Array,rotations=d.xmat as Float64Array;
      const ipos=d.xipos as Float64Array,irot=d.ximat as Float64Array;
      const anchors=d.xanchor as Float64Array,axes=d.xaxis as Float64Array;
      return {nv:n,rootBody:root,rootPosition:vec(positions,3*root),rootRotation:slice9(rotations,9*root),
        bodies:Array.from({length:model.nbody},(_,b)=>({parent:model.body_parentid[b]!,mass:model.body_mass[b]!,
          inertia:vec(model.body_inertia as Float64Array,3*b),center:vec(ipos,3*b),inertialRotation:slice9(irot,9*b)})),
        hinges:hinges.map(h=>({body:h.body,dof:h.dof,axis:vec(axes,3*h.id),anchor:vec(anchors,3*h.id)})),
        armature:Array.from(model.dof_armature as Float64Array)};
    }
    const geometry=geometryOf(data);
    const dyn=articulatedMass(geometry);
    const bias=Array.from(data.qfrc_bias as Float64Array);
    const passive=Array.from(data.qfrc_passive as Float64Array);
    const smooth=Array.from(data.qfrc_smooth as Float64Array),accSmooth=Array.from(data.qacc_smooth as Float64Array);
    const gravityError=maxAbs(dyn.gravity.map((v,i)=>v-bias[i]!));
    const massEquationError=maxAbs(dyn.mass.map((row,i)=>row.reduce((s,v,j)=>s+v*accSmooth[j]!,0)-smooth[i]!));
    const com0=vec(data.subtree_com as Float64Array,3*root);
    const comError=Math.hypot(...dyn.com.map((v,i)=>v-com0[i]!));
    if(![gravityError,massEquationError,comError].every(Number.isFinite)||gravityError>1e-5||massEquationError>1e-5||comError>1e-8)
      throw new Error("WBC native dynamics audit failed: "+JSON.stringify({gravityError,massEquationError,comError}));
    // The gravity-only equation is insufficient to validate off-diagonal
    // inertia. Use a separate data instance to excite every internal DoF;
    // no mj_step, no root effort, no edits to the real standing state.
    const scratch=new mj.MjData(model);
    let excitedMassEquationError=0,rotatedMassEquationError=0,rotatedGravityError=0;
    try{
      const q=scratch.qpos as Float64Array,tau=scratch.qfrc_applied as Float64Array;
      q.set(data.qpos as Float64Array);
      for(const rotated of [false,true]){
        if(rotated){
          q[3]=Math.cos(.13);q[4]=Math.sin(.13);q[5]=0;q[6]=0;
          for(const h of hinges){
            const adr=model.jnt_qposadr[h.id]!;
            if(h.name.endsWith("Knee"))q[adr]=.2;
            if(h.name.endsWith("HipRoll"))q[adr]=h.name.startsWith("l")?.09:-.07;
            if(h.name.endsWith("HipYaw"))q[adr]=.08;
            if(h.name.endsWith("Hip"))q[adr]=-.12;
          }
        }
        tau.fill(0);mj.mj_forward(model,scratch);
        const d=articulatedMass(geometryOf(scratch));
        if(rotated)rotatedGravityError=maxAbs(d.gravity.map((v,i)=>v-(scratch.qfrc_bias as Float64Array)[i]!));
        for(let j=6;j<n;j++){
          tau.fill(0);tau[j]=3;
          mj.mj_forward(model,scratch);
          const a=scratch.qacc_smooth as Float64Array,s=scratch.qfrc_smooth as Float64Array;
          const error=maxAbs(d.mass.map((row,i)=>row.reduce((v,m,k)=>v+m*a[k]!,0)-s[i]!));
          if(rotated)rotatedMassEquationError=Math.max(rotatedMassEquationError,error);
          else excitedMassEquationError=Math.max(excitedMassEquationError,error);
        }
      }
    }finally{scratch.delete();}
    if(![excitedMassEquationError,rotatedMassEquationError,rotatedGravityError].every(Number.isFinite)||
      Math.max(excitedMassEquationError,rotatedMassEquationError,rotatedGravityError)>1e-5)
      throw new Error("WBC excited native dynamics audit failed: "+JSON.stringify({excitedMassEquationError,rotatedMassEquationError,rotatedGravityError}));
    const contacts:ContactDynamicsProblem["contacts"][number][]=[];
    const gx=data.geom_xpos as Float64Array,gm=data.geom_xmat as Float64Array,sizes=model.geom_size as Float64Array;
    for(const side of ["l","r"]){
      const g=model.geom(side+"Foot_geom").id,b=model.body(side+"Foot").id;
      for(const sx of [-1,1])for(const sy of [-1,1]){
        const local=[sx*sizes[3*g]!,sy*sizes[3*g+1]!,-sizes[3*g+2]!];
        const p:V3=[0,1,2].map(i=>gx[3*g+i]!+local.reduce((s,v,j)=>s+v*gm[9*g+3*i+j]!,0)) as unknown as V3;
        // These are candidate points on the actual sole at the ground
        // surface. Do not invent a contact above or below the floor.
        if(Math.abs(p[2])>.002)throw new Error("Static candidate is not on floor");
        contacts.push({jacobian:pointJacobian(geometry,b,p).linear,mu:.25,maxNormalN:dyn.totalMass*9.81});
      }
    }
    const limits=Array<number>(n-6).fill(0);
    for(const h of hinges)limits[h.dof-6]=h.name.endsWith("Yaw")?40:h.name.endsWith("HipRoll")?100:h.name.endsWith("AnkleRoll")?45:370;
    const tasks:LinearRow[]=Array.from({length:n},(_,i)=>({a:Array.from({length:n},(_,j)=>i===j?1:0),b:0,weight:1}));
    for(const row of dyn.comJacobian)tasks.push({a:row,b:0,weight:10});
    const solution=solveContactDynamics({mass:dyn.mass,bias:bias.map((v,i)=>v-passive[i]!),rootDofs:6,torqueLimits:limits,contacts,tasks});
    const applied=data.qfrc_applied as Float64Array;
    let maxRootForce=0,finalPelvisDisplacementM:number|null=null,finalComDisplacementM:number|null=null;
    // WASM heap growth during scratch allocation can invalidate old views.
    // Use the immutable audited position and fresh native arrays.
    const pelvis0=geometry.rootPosition;
    const initialSoles=["l","r"].map(side=>{
      const g=model.geom(side+"Foot_geom").id;
      return {p:vec(gx,3*g),r:slice9(gm,9*g)};
    });
    // Numerical feasibility is necessary but not sufficient. Refuse even
    // a feasible solve if the static acceleration/contact tasks are poor.
    const use=solution.feasible&&maxAbs(solution.acceleration)<.25&&solution.contactAccelerationResidual<.05;
    let feedback:WbcFeedback|undefined;
    if(use){
      const initialQ=Array.from(data.qpos as Float64Array);
      for(let d=6;d<n;d++)applied[d]=solution.torques[d-6]!;
      for(let k=0;k<160;k++){
        for(let d=0;d<6;d++)maxRootForce=Math.max(maxRootForce,Math.abs(applied[d]!));
        mj.mj_step(model,data);
        if(!(data.qpos as Float64Array).every(Number.isFinite))throw new Error("Nonfinite native WBC probe");
      }
      mj.mj_forward(model,data);
      finalPelvisDisplacementM=Math.hypot(...vec(data.xpos as Float64Array,3*root).map((v,i)=>v-pelvis0[i]!));
      finalComDisplacementM=Math.hypot(...vec(data.subtree_com as Float64Array,3*root).map((v,i)=>v-com0[i]!));
      if(![finalPelvisDisplacementM,finalComDisplacementM].every(Number.isFinite))throw new Error("Nonfinite static displacement");
      if(feedbackS>0)feedback=runFeedback(initialQ);
    }
    function runFeedback(initialQ:number[]):WbcFeedback {
      // Begins after the same 40ms static open-loop probe. Feedback at
      // 100 Hz, physical dt remains .00025 s. No state rewrites, no support
      // welds, no externally applied force. Stop before using a bad solve.
      const period=.01,substeps=Math.round(period/referenceDt),recordHz=mode==="standing"&&feedbackS>10?5:25;
      const frameEvery=Math.round(1/(period*recordHz));
      const partNames=Array<string>(17).fill("");
      for(const name of ["pelvis",...referenceJoints.map(j=>j.child)])partNames[model.body(name).id-1]=name;
      const floor=model.geom("floor").id,feet=["l","r"].map(side=>({geom:model.geom(side+"Foot_geom").id,body:model.body(side+"Foot").id}));
      const rootQuat=()=>Array.from((data.qpos as Float64Array).slice(3,7));
      const tilt=()=>Math.acos(clamp((data.xmat as Float64Array)[9*root+8]!,-1,1))*180/Math.PI;
      const pyramid=Boolean(mj.mj_isPyramidal(model));
      const trace:WbcFeedbackFrame[]=[],frames:WbcFeedback["frames"]=[];
      let previous=geometry,previousComJ=dyn.comJacobian,previousInterval=.04;
      let previousSoles=initialSoles;
      let previousLoads=[0,0];
      const materialTravel=[0,0],minFootLoadN=[Infinity,Infinity];
      const support=mode.endsWith("left")?0:1,signSide=support===0?1:-1,swing=1-support;
      const lifting=mode.startsWith("lift");
      const halfSizes=feet.map(f=>vec(model.geom_size as Float64Array,3*f.geom));
      const soleClearance=(sole:{p:V3;r:number[]},half:V3)=>sole.p[2]-half.reduce((sum,h,j)=>sum+h*Math.abs(sole.r[6+j]!),0);
      const snapshot=()=>feet.map(f=>({p:vec(data.geom_xpos as Float64Array,3*f.geom),r:slice9(data.geom_xmat as Float64Array,9*f.geom)}));
      let updates=0,acceptedUpdates=0,executedS=0,stopReason="duration",maxComDisplacementM=0,maxTiltDeg=0,minPelvisM=Infinity;
      let maxTorqueRatio=0,maxContactResidual=0,maxResidual=0,maxNormalPredictionErrorN=0,loadLossS=0,maxBilateralLoadLossS=0,rootForce=0;
      let maxExternalForce=0,maxGroundPenetrationM=0,maxSampledMaterialTravelM=0,maxSolverIterations=0,admmUpdates=0;
      let maxSupportWeightRatio=0,maxSignedComShiftM=0,qualifiedS=0,longestQualifiedShiftS=0,recenterS=0,longestRecenterS=0;
      let unloadS=0,longestUnloadS=0,unilateralS=0,longestUnilateralS=0,maxSwingClearanceM=0;
      let liftAttempted=false,touchdownObserved=false;
      function frame(t:number){
        const x=data.xpos as Float64Array,q=data.xquat as Float64Array;
        frames.push({t,pose:Array.from({length:17},(_,i)=>[...vec(x,3*(i+1)),...Array.from(q.slice(4*(i+1),4*(i+2)))])});
      }
      frame(0);
      for(let step=0;step<Math.round(feedbackS/period);step++){
        const t=step*period;
        mj.mj_forward(model,data);
        const current=geometryOf(data),d=articulatedMass(current),v=Array.from(data.qvel as Float64Array),q=Array.from(data.qpos as Float64Array);
        if(![...q,...v].every(Number.isFinite)){stopReason="nonfinite";break;}
        const currentSoles=snapshot();
        const reference=lateralReference(mode,t),referenceY=com0[1]+reference.offsetM;
        const clearanceM=currentSoles.map((sole,i)=>soleClearance(sole,halfSizes[i]!));
        const swingRef=lifting?swingReference(t):{offsetM:0,velocityMps:0,accelerationMps2:0};
        const releasing=lifting&&(reference.phase==="lift"||reference.phase==="single");
        const contactFeet:number[]=[];
        const b=Array.from(data.qfrc_bias as Float64Array).map((x,i)=>x-(data.qfrc_passive as Float64Array)[i]!);
        const contacts:ContactDynamicsProblem["contacts"][number][]=[],loads=[0,0],travelWeighted=[0,0];
        const list=data.contact;
        try{
          for(let k=0;k<list.size();k++){
            const ct=list.get(k);if(!ct)throw new Error("Missing WBC contact");
            try{
              const other=ct.geom1===floor?ct.geom2:ct.geom2===floor?ct.geom1:-1;
              if(other>=0)maxGroundPenetrationM=Math.max(maxGroundPenetrationM,-ct.dist);
              const fi=feet.findIndex(f=>f.geom===other);
              if(fi<0||ct.dist>.002)continue;
              const point=vec(ct.pos as Float64Array,0);
              const now=currentSoles[fi]!,old=previousSoles[fi]!;
              const local=[0,1,2].map(j=>[0,1,2].reduce((s,i)=>s+(point[i]!-now.p[i]!)*now.r[3*i+j]!,0));
              const oldPoint:V3=[0,1,2].map(i=>old.p[i]!+local.reduce((s,x,j)=>s+x*old.r[3*i+j]!,0)) as unknown as V3;
              const J=pointJacobian(current,feet[fi]!.body,point).linear;
              const oldJ=pointJacobian(previous,feet[fi]!.body,oldPoint).linear;
              const jdot=J.map((row,i)=>dot(row.map((a,j)=>(a-oldJ[i]![j]!)/previousInterval),v));
              const target=J.map((row,i)=>clamp(-12*dot(row,v)+(i===2?-100*(point[2]+.001):0),-10,10));
              // During lift/single, exclude the unloaded swing foot from
              // the inverse-dynamics contact set only. Native collisions
              // and their measured forces remain fully active.
              if(!(releasing&&fi===swing)){
                contacts.push({jacobian:J,mu:.25,maxNormalN:d.totalMass*9.81,accelerationBias:jdot,targetAcceleration:target});
                contactFeet.push(fi);
              }
              const efc=data.efc_force as Float64Array;
              if(hasCompleteSolvedContactRows(ct.efc_address,ct.dim,pyramid,data.nefc,efc.length)){
                const force=decodeSolvedContactForce({solverRows:efc,efcAddress:ct.efc_address,dim:ct.dim,pyramidal:pyramid,friction:ct.friction as Float64Array,adhesionN:ct.adhesion});
                const a=ct.frame as Float64Array;
                const fz=force.normalN*a[2]!+force.tangentN[0]*a[5]!+force.tangentN[1]*a[8]!;
                const load=Math.max(0,ct.geom1===floor?fz:-fz);
                loads[fi]!+=load;
                if(previousLoads[fi]!>=40&&load>0)travelWeighted[fi]!+=load*materialPointTravel(
                  {position:old.p,rotation:old.r},{position:now.p,rotation:now.r},point);
              }
            }finally{ct.delete();}
          }
        }finally{list.delete();}
        for(let i=0;i<2;i++){
          minFootLoadN[i]=Math.min(minFootLoadN[i]!,loads[i]!);
          if(loads[i]!>=40&&previousLoads[i]!>=40){
            materialTravel[i]!+=travelWeighted[i]!/loads[i]!;
            maxSampledMaterialTravelM=Math.max(maxSampledMaterialTravelM,materialTravel[i]!);
          }else materialTravel[i]=0;
        }
        previousLoads=loads.slice();
        const velocityY=dot(d.comJacobian[1]!,v),bw=d.totalMass*9.81;
        maxSupportWeightRatio=Math.max(maxSupportWeightRatio,loads[support]!/bw);
        maxSignedComShiftM=Math.max(maxSignedComShiftM,signSide*(d.com[1]-com0[1]));
        const qualifies=mode!=="standing"&&reference.phase==="hold"&&loads[support]!>=.75*bw&&
          Math.abs(d.com[1]-referenceY)<=.03&&Math.abs(velocityY)<=.06;
        qualifiedS=qualifies?qualifiedS+period:0;
        longestQualifiedShiftS=Math.max(longestQualifiedShiftS,qualifiedS);
        const recentered=mode!=="standing"&&reference.phase==="center"&&loads.every(x=>x>=.2*bw)&&
          Math.abs(d.com[1]-com0[1])<=.015&&Math.abs(velocityY)<=.06;
        recenterS=recentered?recenterS+period:0;
        longestRecenterS=Math.max(longestRecenterS,recenterS);
        if(lifting){
          // Preserve the original transfer gate before any unloading.
          if(reference.phase==="unload"&&longestQualifiedShiftS<.25){stopReason="bilateral shift not qualified";break;}
          if(reference.phase==="unload"){
            const unloaded=loads[support]!>=.9*bw&&loads[swing]!<=.05*bw&&Math.abs(velocityY)<=.06&&
              Math.abs(d.com[1]-currentSoles[support]!.p[1])<=.025;
            unloadS=unloaded?unloadS+period:0;
            longestUnloadS=Math.max(longestUnloadS,unloadS);
          }
          if(releasing&&!liftAttempted){
            // Last consecutive quarter second, not a transient force peak.
            if(unloadS<.25||loads[swing]!>.05*bw||loads[support]!<.9*bw){
              stopReason="measured swing unload not qualified";break;
            }
            liftAttempted=true;
          }
          if(liftAttempted)maxSwingClearanceM=Math.max(maxSwingClearanceM,clearanceM[swing]!);
          const unilateral=reference.phase==="single"&&clearanceM[swing]!>=.02&&loads[swing]!<=.01*bw&&
            loads[support]!>=.9*bw&&Math.abs(velocityY)<=.06&&tilt()<5;
          unilateralS=unilateral?unilateralS+period:0;
          longestUnilateralS=Math.max(longestUnilateralS,unilateralS);
          if((reference.phase==="lower"||reference.phase==="settle"||reference.phase==="return"||reference.phase==="center")&&
            maxSwingClearanceM>=.02&&loads[swing]!>=.05*bw)touchdownObserved=true;
        }
        if(!contacts.length){stopReason="no foot-ground contact";break;}
        const task:LinearRow[]=[];
        const unit=(i:number)=>Array.from({length:n},(_,j)=>i===j?1:0);
        // Sagittal two-link IK for the swing leg: segment angles phi are
        // measured from straight-down, positive toward -X (the +Y hinge
        // sense). The flat-foot ankle target keeps the sole level while
        // the Cartesian foot task (below) corrects residual error. This
        // replaces only the swing hip-pitch/knee/ankle posture targets;
        // roll/yaw and every stance-side task are unchanged.
        const swingActive=lifting&&liftAttempted&&(releasing||reference.phase==="lower");
        const swingPrefix=(swing===0?"l":"r");
        let swingHipTarget:number|null=null,swingKneeTarget=0,swingAnkleTarget=0;
        if(swingActive){
          const anchorOf=(g:ArticulatedGeometry,nm:string)=>g.hinges.find((_,k)=>hinges[k]!.name===nm)?.anchor;
          const hipA=anchorOf(current,swingPrefix+"Hip"),kneeA=anchorOf(current,swingPrefix+"Knee");
          // Link lengths from the audited initial geometry.
          const hip0=anchorOf(geometry,swingPrefix+"Hip"),knee0=anchorOf(geometry,swingPrefix+"Knee"),ankle0=anchorOf(geometry,swingPrefix+"Ankle");
          if(hipA&&kneeA&&hip0&&knee0&&ankle0){
            const L1=Math.hypot(knee0[0]-hip0[0],knee0[2]-hip0[2]);
            const L2=Math.hypot(ankle0[0]-knee0[0],ankle0[2]-knee0[2]);
            const start=initialSoles[swing]!.p;
            const off=swingRef.offsetM;
            const ax=start[0]-.75*off-.065,az=start[2]+off+.017;
            const dx=ax-hipA[0],dz=az-hipA[2];
            const d=clamp(Math.hypot(dx,dz),.05,L1+L2-.005);
            const alpha=Math.atan2(-dx,-dz);
            const beta=Math.acos(clamp((L1*L1+d*d-L2*L2)/(2*L1*d),-1,1));
            const phi1=alpha-beta;
            const kx=hipA[0]-L1*Math.sin(phi1),kz=hipA[2]-L1*Math.cos(phi1);
            const phi2=Math.atan2(-(ax-kx),-(az-kz));
            const quat=rootQuat(),pitch=Math.atan2(2*(quat[1]!*quat[3]!+quat[0]!*quat[2]!),1-2*(quat[2]!*quat[2]!+quat[3]!*quat[3]!));
            swingHipTarget=phi1-pitch;
            swingKneeTarget=phi2-phi1;
            swingAnkleTarget=-pitch-swingHipTarget-swingKneeTarget;
          }
        }
        for(const h of hinges){
          const adr=model.jnt_qposadr[h.id]!,rate=v[h.dof]!;
          let targetQ=initialQ[adr]!;
          if(swingHipTarget!==null){
            if(h.name===swingPrefix+"Hip")targetQ=swingHipTarget;
            else if(h.name===swingPrefix+"Knee")targetQ=initialQ[adr]!+swingKneeTarget;
            else if(h.name===swingPrefix+"Ankle")targetQ=initialQ[adr]!+swingAnkleTarget;
          }
          task.push({a:unit(h.dof),b:clamp(50*(targetQ-q[adr]!)-10*rate,-80,80),weight:1});
        }
        // Root orientation target is identity, expressed in root-local
        // angular coordinates. The quaternion's imaginary part provides
        // a shortest-arc small-angle error, with no root actuator.
        // Weight 40 with angular-rate gain 40: measured on 2026-12-11,
        // weight 8/Kd 10 left a growing ~1 Hz pitch oscillation in
        // single support (peak 12 deg); weight alone did not damp it
        // and Kd alone failed the return, the combination settles it.
        const quat=rootQuat(),sign=quat[0]!>=0?1:-1;
        for(let i=0;i<3;i++)task.push({a:unit(3+i),b:clamp(-60*sign*quat[i+1]!-40*v[3+i]!,-40,40),weight:40});
        for(let i=0;i<3;i++){
          const row=d.comJacobian[i]!;
          const convective=dot(row.map((a,j)=>(a-previousComJ[i]![j]!)/previousInterval),v);
          const targetPosition=i===1?referenceY:com0[i]!;
          const targetVelocity=i===1?reference.velocityMps:0;
          const feedforward=i===1?reference.accelerationMps2:0;
          // Lateral COM task weight 250 (X/Z stay 25): at weight 25 the
          // least-squares tradeoff against the 22 posture tasks left a
          // measured 14 mm steady-state shortfall (COM 0.101 vs 0.115 m
          // reference), which kept 35 N on the swing foot and failed the
          // measured unload gate. No threshold was relaxed.
          task.push({a:row,b:clamp(feedforward+30*(targetPosition-d.com[i]!)+10*(targetVelocity-dot(row,v)),-5,5)-convective,weight:i===1?250:25});
        }
        if(swingActive){
          const now=currentSoles[swing]!,old=previousSoles[swing]!,body=feet[swing]!.body;
          const j=pointJacobian(current,body,now.p).linear,oldJ=pointJacobian(previous,body,old.p).linear;
          const start=initialSoles[swing]!.p;
          for(let i=0;i<3;i++){
            // A 3 cm rearward excursion with 4 cm vertical lift; lateral
            // position stays at the original foot location. Existing COM
            // task gains reused; no root or Cartesian force is injected.
            const factor=i===0?-.75:i===2?1:0,row=j[i]!;
            const convective=dot(row.map((a,k)=>(a-oldJ[i]![k]!)/previousInterval),v);
            const target=start[i]!+factor*swingRef.offsetM;
            task.push({a:row,b:clamp(factor*swingRef.accelerationMps2+30*(target-now.p[i]!)+
              10*(factor*swingRef.velocityMps-dot(row,v)),-5,5)-convective,weight:25});
          }
        }
        const s=solveContactDynamics({mass:d.mass,bias:b,rootDofs:6,torqueLimits:limits,contacts,tasks:task});
        updates++;
        maxSolverIterations=Math.max(maxSolverIterations,s.solver.iterations);
        if(s.solver.method==="admm")admmUpdates++;
        const predictedLoadsN=[0,0];
        for(let i=0;i<s.forces.length;i++)predictedLoadsN[contactFeet[i]!]!+=s.forces[i]![2]!;
        const predicted=predictedLoadsN.reduce((a,f)=>a+f,0);
        const accepted=s.feasible&&s.maxTorqueViolation<1e-8&&s.contactAccelerationResidual<=2&&maxAbs(s.acceleration)<=100;
        maxContactResidual=Math.max(maxContactResidual,s.contactAccelerationResidual);
        maxResidual=Math.max(maxResidual,s.maxRootResidual);
        // Current measured load vs next predicted load is a diagnostic,
        // not an exact same-time force error or a hard acceptance gate.
        maxNormalPredictionErrorN=Math.max(maxNormalPredictionErrorN,Math.abs(predicted-loads[0]!-loads[1]!));
        loadLossS=loads.some(l=>l<40)?loadLossS+period:0;
        maxBilateralLoadLossS=Math.max(maxBilateralLoadLossS,loadLossS);
        trace.push({t,com:d.com,pelvis:current.rootPosition,tiltDeg:tilt(),loadsN:loads,predictedNormalN:predicted,predictedLoadsN,clearanceM,swingTargetM:swingRef.offsetM,
          rootResidual:s.maxRootResidual,contactResidual:s.contactAccelerationResidual,solverMethod:s.solver.method,iterations:s.solver.iterations,accepted,
          referenceY,velocityY,phase:reference.phase});
        if(!accepted){stopReason=!s.feasible?"solver infeasible/unconverged":s.maxTorqueViolation>=1e-8?"torque bound":s.contactAccelerationResidual>2?"contact acceleration task":"acceleration bound";break;}
        const effort=data.qfrc_applied as Float64Array;
        effort.fill(0);
        for(let j=6;j<n;j++){
          effort[j]=s.torques[j-6]!;
          maxTorqueRatio=Math.max(maxTorqueRatio,Math.abs(effort[j]!)/limits[j-6]!);
        }
        for(let j=0;j<6;j++)rootForce=Math.max(rootForce,Math.abs(effort[j]!));
        maxExternalForce=Math.max(maxExternalForce,maxAbs(Array.from(data.xfrc_applied as Float64Array)));
        acceptedUpdates++;
        previous=current;previousComJ=d.comJacobian;previousSoles=currentSoles;previousInterval=period;
        for(let sub=0;sub<substeps;sub++){
          mj.mj_step(model,data);
          executedS+=referenceDt;
          if(!(data.qpos as Float64Array).every(Number.isFinite)){stopReason="nonfinite";break;}
        }
        mj.mj_forward(model,data);
        const com=vec(data.subtree_com as Float64Array,3*root);
        maxComDisplacementM=Math.max(maxComDisplacementM,Math.hypot(...com.map((x,i)=>x-com0[i]!)));
        maxTiltDeg=Math.max(maxTiltDeg,tilt());
        minPelvisM=Math.min(minPelvisM,(data.xpos as Float64Array)[3*root+2]!);
        if((step+1)%frameEvery===0)frame((step+1)*period);
        if(stopReason!=="duration")break;
        if(minPelvisM<.45||maxTiltDeg>60){stopReason="fall";break;}
      }
      if(frames.at(-1)!.t<executedS-1e-8)frame(executedS);
      const last=articulatedMass(geometryOf(data)),lastV=Array.from(data.qvel as Float64Array);
      const finalComSpeedMps=Math.hypot(...last.comJacobian.map(row=>dot(row,lastV)));
      return {requestedS:feedbackS,executedS,updates,acceptedUpdates,stopReason,mode,maxExternalForce,finalComSpeedMps,
        maxGroundPenetrationM,maxSampledMaterialTravelM,minFootLoadN:minFootLoadN.map(v=>Number.isFinite(v)?v:0),
        maxSolverIterations,admmUpdates,recordHz,maxSupportWeightRatio,maxSignedComShiftM,longestQualifiedShiftS,longestRecenterS,
        longestUnloadS,longestUnilateralS,maxSwingClearanceM,liftAttempted,touchdownObserved,
        maxComDisplacementM,maxTiltDeg,
        minPelvisM:Number.isFinite(minPelvisM)?minPelvisM:pelvis0[2],maxTorqueRatio,maxRootForce:rootForce,
        maxContactResidual,maxRootResidual:maxResidual,maxNormalPredictionErrorN,maxBilateralLoadLossS,trace,frames,partNames};
    }
    return {nv:n,massKg:dyn.totalMass,gravityError,massEquationError,comError,excitedMassEquationError,rotatedMassEquationError,rotatedGravityError,
      supportPoints:contacts.length,solution,applied:use,
      finalPelvisDisplacementM,finalComDisplacementM,maxRootForce,...(feedback?{feedback}:{})};
  }finally{data.delete();model.delete();}
}
