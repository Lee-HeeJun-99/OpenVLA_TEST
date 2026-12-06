#include <mujoco/mujoco.h>
#include <iostream>
#include <fstream>
#include <iomanip>
#include <cmath>
#include <vector>
#include <string>
#include <algorithm>
#include <stdexcept>
using namespace std;
void vec(ostream& f,const mjtNum* p,int n){for(int i=0;i<n;i++)f<<','<<p[i];}
int main(int argc,char**argv){try{
 if(argc!=3) return 2; string out=argv[2]; cout<<mj_versionString()<<endl; if(string(mj_versionString())!="3.15.0") return 3;
 ofstream summary(out+"/summary.csv"); summary<<"case,arm_max_deg,finger_max_mm,camera_max_from_initial_mm,first_crossing_tick,warning_count\n";
 vector<double> baseline;
 for(string c:{"baseline","baseline_repeat","gravity_off","contact_off","actuation_off"}){
 char err[2048]={}; auto m=mj_loadXML(argv[1],nullptr,err,sizeof(err)); if(!m)throw runtime_error(err); auto d=mj_makeData(m);
 int key=mj_name2id(m,mjOBJ_KEY,"home"),cam=mj_name2id(m,mjOBJ_CAMERA,"left_Camera"); if(key<0||cam<0||abs(m->opt.timestep-1./60)>1e-10)throw runtime_error("model contract mismatch");
 if(c=="gravity_off")mju_zero(m->opt.gravity,3); if(c=="contact_off")m->opt.disableflags|=mjDSBL_CONTACT; if(c=="actuation_off")m->opt.disableflags|=mjDSBL_ACTUATION;
 mj_resetDataKeyframe(m,d,key); mj_forward(m,d); vector<int> qa; for(int i=0;i<8;i++){string n=i<6?"joint_"+to_string(i+1):"gripper_joint_"+to_string(i-5); int j=mj_name2id(m,mjOBJ_JOINT,n.c_str()); if(j<0)throw runtime_error(n); qa.push_back(m->jnt_qposadr[j]);}
 vector<double> initial(d->qpos,d->qpos+m->nq), target(d->ctrl,d->ctrl+m->nu), camera(d->cam_xpos+3*cam,d->cam_xpos+3*cam+3);
 ofstream f(out+"/"+c+".csv"), contacts(out+"/"+c+"_contacts.csv"); f<<setprecision(17); contacts<<setprecision(17); f<<"tick,time"; for(auto [n,k]:vector<pair<string,int>>{{"qpos",m->nq},{"qvel",m->nv},{"qacc",m->nv},{"ctrl",m->nu},{"actuator_force",m->nu},{"qfrc_actuator",m->nv},{"qfrc_bias",m->nv},{"qfrc_passive",m->nv},{"qfrc_constraint",m->nv},{"qfrc_applied",m->nv},{"camera_pos",3},{"camera_rot",9}})for(int i=0;i<k;i++)f<<','<<n<<'_'<<i; f<<'\n'; contacts<<"tick,geom1,geom2,distance,force0,force1,force2,torque0,torque1,torque2\n";
 auto s=mj_makeData(m); double arm=0,finger=0,cd=0,diff=0; int first=-1,warn=0; for(int t=0;t<=3600;t++){
 if(t){copy(target.begin(),target.end(),d->ctrl); mj_step(m,d);} // preserve native integration sequence; use separate data for force snapshot
 mj_copyData(s,m,d); mj_forward(m,s);
 double a=0,b=0,z=0;for(int i=0;i<8;i++){double e=abs(d->qpos[qa[i]]-initial[qa[i]])*(i<6?180/acos(-1.):1000);if(i<6)a=max(a,e);else b=max(b,e);}for(int i=0;i<3;i++)z+=pow(s->cam_xpos[3*cam+i]-camera[i],2);z=sqrt(z)*1000; arm=max(arm,a);finger=max(finger,b);cd=max(cd,z);if(first<0&&(a>.1||b>.5||z>2))first=t;
 for(int i=0;i<m->nq;i++){if(!isfinite(d->qpos[i]))throw runtime_error("nonfinite state"); if(c=="baseline")baseline.push_back(d->qpos[i]);else diff=max(diff,abs(d->qpos[i]-baseline[t*m->nq+i]));} warn=0;for(int i=0;i<mjNWARNING;i++)warn+=d->warning[i].number;
 f<<t<<','<<d->time;vec(f,d->qpos,m->nq);vec(f,d->qvel,m->nv);vec(f,s->qacc,m->nv);vec(f,d->ctrl,m->nu);vec(f,s->actuator_force,m->nu);vec(f,s->qfrc_actuator,m->nv);vec(f,s->qfrc_bias,m->nv);vec(f,s->qfrc_passive,m->nv);vec(f,s->qfrc_constraint,m->nv);vec(f,s->qfrc_applied,m->nv);vec(f,s->cam_xpos+3*cam,3);vec(f,s->cam_xmat+9*cam,9);f<<'\n';
 for(int j=0;j<s->ncon;j++){auto &ct=s->contact[j];mjtNum force[6];mj_contactForce(m,s,j,force);contacts<<t<<','<<ct.geom1<<','<<ct.geom2<<','<<ct.dist;vec(contacts,force,6);contacts<<'\n';}
 } summary<<c<<','<<arm<<','<<finger<<','<<cd<<','<<first<<','<<warn<<'\n'; cout<<c<<" arm="<<arm<<" finger="<<finger<<" camera="<<cd<<" first="<<first<<" qpos_diff="<<diff<<endl; mj_deleteData(s);mj_deleteData(d);mj_deleteModel(m);
 }return 0;}catch(const exception& e){cerr<<e.what()<<endl;return 4;}}
