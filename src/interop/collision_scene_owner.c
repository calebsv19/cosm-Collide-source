#include "interop/collision_json_build.h"
#include "interop/collision_scene_owner.h"
#include "physics/collision3d/collision_representation_installed_3d.h"
#include "physics/rigid3d/rigid_generated_scene_generator_3d.h"
#include "physics/rigid3d/rigid_coordinate_frame_3d.h"
#include "physics/rigid3d/rigid_z_up_migration_3d.h"
#include "core_scene_compile.h"
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

static char error_text[160];
const char* ball_collision_scene_owner_error(void){return error_text;}
static bool refusal(const char* text){snprintf(error_text,sizeof(error_text),"%s",text);return false;}
char* ball_scene_read_file(const char* path,size_t limit){
 if(!path)return NULL;int fd=open(path,O_RDONLY|O_NOFOLLOW);if(fd<0)return NULL;
 struct stat st;bool ok=!fstat(fd,&st)&&S_ISREG(st.st_mode)&&st.st_size>0&&(uint64_t)st.st_size<=limit;
 char* b=ok?calloc((size_t)st.st_size+1,1):NULL;size_t done=0;
 while(b&&done<(size_t)st.st_size){ssize_t n=read(fd,b+done,(size_t)st.st_size-done);if(n<0&&errno==EINTR)continue;if(n<=0){ok=false;break;}done+=(size_t)n;}
 char extra;struct stat after;if(!b||!ok||read(fd,&extra,1)!=0||fstat(fd,&after)||after.st_size!=st.st_size||memchr(b,0,done))ok=false;
 if(close(fd))ok=false;if(!ok){free(b);return NULL;}return b;
}
static bool unique_keys(const cJSON* value,unsigned depth){
 if(depth>32)return false;
 for(const cJSON* a=value->child;a;a=a->next){
  if(cJSON_IsNumber(a)&&!isfinite(a->valuedouble))return false;
  if(cJSON_IsObject(value)){if(!a->string)return false;for(const cJSON* b=a->next;b;b=b->next)if(b->string&&!strcmp(a->string,b->string))return false;}
  if(!unique_keys(a,depth+1))return false;
 }return true;
}
cJSON* ball_scene_json_parse(const char* bytes){
 if(!bytes)return NULL;
 /* Reject escaped keys before the shared slice parser can interpret them differently. */
 for(const char* p=bytes;*p;++p)if(*p=='"'){
  bool escaped=false;const char* q=p+1;
  for(;*q&&*q!='"';++q)if(*q=='\\'){escaped=true;if(q[1]=='u'&&!strncmp(q+2,"0000",4))return NULL;if(q[1])++q;else return NULL;}
  if(!*q)return NULL;const char* after=q+1;while(isspace((unsigned char)*after))++after;
  if(*after==':'&&escaped)return NULL;p=q;
 }
 const char* end=NULL;cJSON* j=cJSON_ParseWithOpts(bytes,&end,1);
 if(!j||!unique_keys(j,0)){cJSON_Delete(j);return NULL;}return j;
}
void ball_scene_json_u64(cJSON* j,const char* key,uint64_t n){char b[32];snprintf(b,sizeof(b),"%llu",(unsigned long long)n);cJSON_AddStringToObject(j,key,b);}
cJSON* ball_scene_vec_json(BallCollisionVec3 v){double n[3]={v.x,v.y,v.z};return cJSON_CreateDoubleArray(n,3);}
static cJSON* quat_json(BallCollisionQuat3D q){double n[4]={q.w,q.x,q.y,q.z};return cJSON_CreateDoubleArray(n,4);}
static const cJSON* get(const cJSON* j,const char* key){return cJSON_GetObjectItemCaseSensitive(j,key);}
static bool str(const cJSON* j,const char* key,const char* v){const cJSON* a=get(j,key);return cJSON_IsString(a)&&!strcmp(a->valuestring,v);}
static bool number(const cJSON* j,const char* key,double* out){const cJSON* a=get(j,key);if(!cJSON_IsNumber(a)||!isfinite(a->valuedouble))return false;*out=a->valuedouble;return true;}
static bool vec(const cJSON* j,BallCollisionVec3* out){double x,y,z;if(!j||!number(j,"x",&x)||!number(j,"y",&y)||!number(j,"z",&z))return false;*out=(BallCollisionVec3){x,y,z};return true;}
static bool array(const cJSON* j,unsigned n,double* out){if(!cJSON_IsArray(j)||cJSON_GetArraySize(j)!=(int)n)return false;for(unsigned i=0;i<n;++i){const cJSON* a=cJSON_GetArrayItem(j,i);if(!cJSON_IsNumber(a)||!isfinite(a->valuedouble))return false;out[i]=a->valuedouble;}return true;}
static bool hash_field(const cJSON* j,const char* key,uint64_t n){char b[32];snprintf(b,sizeof(b),"%llu",(unsigned long long)n);return str(j,key,b);}
static const char* mesh_sha[2]={"6d2514ea9aff75713b45c39624bad707b678909f7a406db1b052235c3a1a597b","3aa06ec7c212a93e9c7ec3da92804e07f44187a50317b9055a0f031a03bfce91"};
static bool visible_asset(const BallCollisionSceneOwner* s,const cJSON* scene,const cJSON* binding,unsigned index);
static bool identifier(const char* s){if(!s||!*s||strlen(s)>63)return false;for(;*s;++s)if(!isalnum((unsigned char)*s)&&*s!='_'&&*s!='-')return false;return true;}
struct BallCollisionSceneOwner{
 char root[1024],path[1024],scene_id[64],object_ids[2][64],mesh_ids[2][64],input_sha256[65];
 BallCollisionRepresentationArtifact3D legacy[5],assets[5];
 const BallCollisionRepresentationArtifact3D* legacy_ptrs[5];
 const BallCollisionRepresentationArtifact3D* asset_ptrs[5];
 BallRigidGeneratedSceneDescriptor3D descriptor;
 BallRigidCompoundSceneRequest3D request;
 BallRigidCompoundScenePairRoomSpec3D spec;
 BallRigidCompoundScenePairRoomOwner3D* domain;
 BallRigidCompoundScenePairRoomResult3D committed_result;
 BallRigidCompoundScenePairRoomFrame3D committed[BALL_SCENE_LIMIT+1];
 cJSON* events;bool active[28];uint64_t contact_age[28];
 CoreSimLoopState loop;uint64_t revision;unsigned tick,event_count;
 bool faulted;unsigned fault_tick;
#ifdef BALL_SCENE_TESTING
 bool reset_fault;
#endif
};
static bool visible_asset(const BallCollisionSceneOwner* s,const cJSON* scene,const cJSON* binding,unsigned index){
 (void)scene;
 /* core_scene_compile carries meshes in its dependency manifest, while this
  * consumer's ordinary loader resolves the verified local asset layout. */
 const char* expected=index?"mesh_c1_l_bracket":"mesh_c2_u_channel";
 if(strcmp(s->mesh_ids[index],expected)||!str(binding,"mesh_sha256",mesh_sha[index]))return false;
 char parent[1024],full[2048],hash[65];strcpy(parent,s->path);char* slash=strrchr(parent,'/');if(slash)*slash=0;else strcpy(parent,".");
 if(snprintf(full,sizeof(full),"%s/assets/mesh_assets/%s.runtime.json",parent,expected)>=(int)sizeof(full))return false;
 char* bytes=ball_scene_read_file(full,262144);if(!bytes)return false;
 bool ok=core_scene_compile_sha256(bytes,strlen(bytes),hash).code==CORE_OK&&!strcmp(hash,mesh_sha[index]);free(bytes);return ok;
}

static bool prepare_assets(BallCollisionSceneOwner* s){
 for(unsigned i=0;i<5;++i){
  const BallCollisionRepresentationFixture3D* f=ball_collision_representation_fixture_3d_get((BallCollisionRepresentationFixtureId3D)i);
  BallCollisionRepresentationInstalledFailure3D e;
  s->legacy_ptrs[i]=&s->legacy[i];s->asset_ptrs[i]=&s->assets[i];
  if(!f||!ball_collision_representation_installed_3d_load(s->root,f->calibration_id,"authored_reference",&s->legacy[i],&e)||
   !ball_collision_representation_installed_3d_load(s->root,f->calibration_id,"authored_reference",&s->assets[i],&e)||
   !ball_rigid_coordinate_y_up_to_z_up_artifact_3d_in_place(&s->assets[i]))return refusal("collision_asset_admission");
 }
 BallRigidGeneratedSceneCatalog3D legacy,zup;BallRigidGeneratedSceneDescriptor3D d;
 BallRigidGeneratedSceneFailure3D e;BallRigidGeneratedSceneGeneratorConfig3D cfg=ball_rigid_generated_scene_generator_default_config_3d(UINT64_C(0x2026072700410001),BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE);
 if(!ball_rigid_generated_scene_catalog_3d_build(cfg.representation_role,s->legacy_ptrs,&legacy)||
 !ball_rigid_generated_scene_catalog_3d_build(cfg.representation_role,s->asset_ptrs,&zup)||
 !ball_rigid_generated_scene_generate_3d(&cfg,&legacy,&d,&e)||
 !ball_rigid_generated_scene_descriptor_z_up_3d_from_legacy(&d,s->legacy_ptrs,&zup,s->asset_ptrs,&s->descriptor))return refusal("collision_descriptor_admission");
 BallRigidCompoundScenePairRoomSpec3D room;
 return ball_rigid_compound_scene_pair_room_default_spec_3d(&room)&&ball_rigid_compound_scene_pair_room_spec_z_up_3d_from_legacy(&room,&s->spec);
}
static bool fixed_room(const cJSON* objects){
 const double origins[6][3]={{0,0,0},{0,0,10},{-8,0,5},{8,0,5},{0,-6,5},{0,6,5}};
 const double normals[6][3]={{0,0,1},{0,0,-1},{1,0,0},{-1,0,0},{0,1,0},{0,-1,0}};
 const double axes_u[6][3]={{1,0,0},{1,0,0},{0,1,0},{0,1,0},{1,0,0},{1,0,0}};
 const double axes_v[6][3]={{0,1,0},{0,-1,0},{0,0,1},{0,0,-1},{0,0,-1},{0,0,1}};
 if(cJSON_GetArraySize(objects)!=8)return false;
 for(unsigned i=0;i<6;++i){char id[32];snprintf(id,sizeof(id),"sim_room_%u",i);const cJSON* o=NULL;for(const cJSON* a=objects->child;a;a=a->next)if(str(a,"object_id",id))o=a;
  if(!o||!str(o,"object_type","plane_primitive")||get(o,"parent_id")||get(o,"transform"))return false;
  const cJSON* p=get(o,"primitive"),*f=get(p,"frame");double width,height;BallCollisionVec3 v;
  if(!str(p,"kind","plane_primitive")||!number(p,"width",&width)||width!=(i==2||i==3?12:16)||!number(p,"height",&height)||height!=(i<2?12:10))return false;
  const char* names[4]={"origin","normal","axis_u","axis_v"};const double* values[4]={origins[i],normals[i],axes_u[i],axes_v[i]};for(unsigned k=0;k<4;++k)if(!vec(get(f,names[k]),&v)||v.x!=values[k][0]||v.y!=values[k][1]||v.z!=values[k][2])return false;
  const cJSON* visible=get(get(o,"flags"),"visible");if(i==4?!cJSON_IsFalse(visible):visible&&!cJSON_IsTrue(visible))return false;
 }return true;
}
/* Every simulation-affecting field is admitted here again; Python is transport only. */
static bool admit(BallCollisionSceneOwner* s,const char* bytes){
 cJSON* j=ball_scene_json_parse(bytes);bool ok=false;
 if(!j)return refusal("ambiguous_or_invalid_json");
 if(get(get(j,"extensions"),"rigid_scene")){
  cJSON_Delete(j);return refusal("rigid_scene_execution_unsupported_use_contract_inspection");
 }
 double n=0;const cJSON* ids=get(j,"scene_id");const cJSON* ext=get(get(j,"extensions"),"ball_bounce_sim");
 const cJSON* bindings=get(ext,"bodies");const cJSON* objects=get(j,"objects");
 if(!str(j,"schema_variant","scene_runtime_v1")||!str(j,"schema_family","codework_scene")||!number(j,"schema_version",&n)||n!=1||
 !str(j,"unit_system","meters")||!number(j,"world_scale",&n)||n!=1||!str(j,"space_mode_default","3d")||
 !cJSON_IsString(ids)||!identifier(ids->valuestring)||!str(ext,"schema",BALL_SCENE_SCHEMA)||!str(ext,"coordinate_system",BALL_RIGID_COORDINATE_SYSTEM_3D)||
 !str(ext,"solver_policy","pair_room_no_gravity_v1")||!number(ext,"rate_numerator",&n)||n!=240||!number(ext,"rate_denominator",&n)||n!=1||
 !cJSON_IsArray(bindings)||cJSON_GetArraySize(bindings)!=2||!cJSON_IsArray(objects))goto done;
 if(!fixed_room(objects))goto done;
 if(cJSON_GetArraySize(get(j,"hierarchy"))||cJSON_GetArraySize(get(j,"constraints")))goto done;
 strcpy(s->scene_id,ids->valuestring);
 for(const cJSON* a=objects->child;a;a=a->next){const cJSON* id=get(a,"object_id");if(!cJSON_IsString(id)||!identifier(id->valuestring))goto done;for(const cJSON* b=a->next;b;b=b->next)if(str(b,"object_id",id->valuestring))goto done;}
 for(unsigned i=0;i<2;++i){
  const cJSON* b=cJSON_GetArrayItem(bindings,i);const cJSON* object_id=get(b,"object_id");const cJSON* mesh_id=get(b,"mesh_asset_id");
  BallRigidGeneratedSceneBodyDescriptor3D* d=&s->descriptor.bodies[i];
  if(!cJSON_IsString(object_id)||strcmp(object_id->valuestring,i?"sim_body_c1":"sim_body_c2")||!identifier(object_id->valuestring)||!cJSON_IsString(mesh_id)||!identifier(mesh_id->valuestring)||!number(b,"body_id",&n)||n!=4101+i)goto done;
  if(i&&(!strcmp(s->object_ids[0],object_id->valuestring)||!strcmp(s->mesh_ids[0],mesh_id->valuestring)))goto done;
  strcpy(s->object_ids[i],object_id->valuestring);strcpy(s->mesh_ids[i],mesh_id->valuestring);
  if(!str(b,"source_asset_id",d->shape.source_asset_id)||!str(b,"source_sha256",d->shape.source_sha256)||!str(b,"representation_role","authored_reference")||!hash_field(b,"geometry_hash",d->shape.geometry_hash)||!hash_field(b,"body_hash",d->shape.body_hash)||!visible_asset(s,j,b,i))goto done;
  const cJSON* object=NULL;for(const cJSON* o=objects->child;o;o=o->next)if(str(o,"object_id",s->object_ids[i]))object=o;
  if(!object||!str(object,"object_type","mesh_asset_instance")||!str(get(object,"geometry_ref"),"kind","mesh_asset")||!str(get(object,"geometry_ref"),"id",s->mesh_ids[i])||get(object,"parent_id"))goto done;
  const cJSON* transform=get(object,"transform");BallCollisionVec3 scale,position,rotation;
  if(!vec(get(transform,"scale"),&scale)||scale.x!=1||scale.y!=1||scale.z!=1||!vec(get(transform,"position"),&position)||!vec(get(transform,"rotation"),&rotation)||rotation.x||rotation.y||rotation.z)goto done;
  /* Principal quaternion is explicit in the physics namespace; source geometry
     remains separate. Legacy rotation is zero to prevent dual authored meaning. */
  double q[4],v[3],w[3];if(!array(get(b,"orientation_wxyz"),4,q)||!array(get(b,"linear_velocity_mps"),3,v)||!array(get(b,"angular_velocity_radps"),3,w)||!number(b,"mass_kg",&d->mass_kg)||!number(b,"restitution",&d->restitution)||!number(b,"friction",&d->friction))goto done;
  if(d->mass_kg<.75||d->mass_kg>2||d->restitution<0||d->restitution>.25||d->friction<.05||d->friction>.30)goto done;
  d->position_m=(BallCollisionVec3){position.x,position.y,position.z-5};d->orientation=(BallCollisionQuat3D){q[0],q[1],q[2],q[3]};
  d->linear_velocity_mps=(BallCollisionVec3){v[0],v[1],v[2]};d->angular_velocity_radps=(BallCollisionVec3){w[0],w[1],w[2]};
  if(fabs(position.x)>7||fabs(position.y)>5||position.z<1||position.z>9)goto done;
  for(unsigned k=0;k<3;++k)if(fabs(v[k])>3||fabs(w[k])>3)goto done;
 }
 s->descriptor.descriptor_digest=ball_rigid_generated_scene_descriptor_3d_digest(&s->descriptor);
 if(!ball_rigid_compound_scene_request_3d_from_generated(&s->descriptor,&s->request))goto done;
 if(core_scene_compile_sha256(bytes,strlen(bytes),s->input_sha256).code!=CORE_OK)goto done;
 ok=true;
done:cJSON_Delete(j);return ok||refusal("unsupported_scene_or_body_binding");
}
static bool rebuild(BallCollisionSceneOwner* s){
 BallRigidCompoundScenePairRoomOwner3D* replacement=NULL;BallRigidCompoundScenePairRoomFailure3D failure;
 if(!ball_rigid_compound_scene_pair_room_owner_create_3d(&s->request,&s->spec,s->asset_ptrs,false,&replacement,&failure))return refusal(ball_rigid_compound_scene_pair_room_failure_3d_name(failure));
 cJSON* candidate_events=cJSON_CreateArray();BallRigidCompoundScenePairRoomFrame3D candidate_frame;
 bool ready=candidate_events&&ball_rigid_compound_scene_pair_room_owner_copy_frame_3d(replacement,&candidate_frame);
#ifdef BALL_SCENE_TESTING
 if(s->reset_fault)ready=false;
#endif
 if(!ready){cJSON_Delete(candidate_events);ball_rigid_compound_scene_pair_room_owner_destroy_3d(replacement);return refusal("reset_candidate_allocation_or_copy");}
 ball_rigid_compound_scene_pair_room_owner_destroy_3d(s->domain);s->domain=replacement;
 ball_rigid_compound_scene_pair_room_result_3d_free(&s->committed_result);
 cJSON_Delete(s->events);s->events=candidate_events;memset(s->active,0,sizeof(s->active));memset(s->contact_age,0,sizeof(s->contact_age));
 s->tick=s->event_count=0;s->faulted=false;
#ifdef BALL_SCENE_TESTING
 s->fault_tick=0;
#endif
 CoreSimStepPolicy policy={1.0/240.0,8,true};core_sim_loop_init(&s->loop,&policy);core_sim_loop_set_paused(&s->loop,true);
 s->committed[0]=candidate_frame;return true;
}
BallCollisionSceneOwner* ball_collision_scene_owner_create(const char* root,const char* path){
 error_text[0]=0;if(!root||strlen(root)>1023||!path||strlen(path)>1023){refusal("path_limit");return NULL;}
 BallCollisionSceneOwner* s=calloc(1,sizeof(*s));if(!s)return NULL;strcpy(s->root,root);strcpy(s->path,path);
 char* bytes=ball_scene_read_file(path,262144);
 char parent[1024],diagnostics[512]={0};strcpy(parent,path);char* slash=strrchr(parent,'/');if(slash)*slash=0;else strcpy(parent,".");
 CoreSceneCompileVerification verified;
 if(core_scene_compile_verify_bundle(parent,NULL,&verified,diagnostics,sizeof(diagnostics)).code!=CORE_OK){refusal("compiled_bundle_identity_or_dependencies");free(bytes);ball_collision_scene_owner_destroy(s);return NULL;}
 if(!bytes||!prepare_assets(s)||!admit(s,bytes)||!rebuild(s)){free(bytes);ball_collision_scene_owner_destroy(s);return NULL;}free(bytes);return s;
}
void ball_collision_scene_owner_destroy(BallCollisionSceneOwner* s){if(!s)return;ball_rigid_compound_scene_pair_room_owner_destroy_3d(s->domain);ball_rigid_compound_scene_pair_room_result_3d_free(&s->committed_result);cJSON_Delete(s->events);for(unsigned i=0;i<5;++i){ball_collision_representation_artifact_3d_free(&s->assets[i]);ball_collision_representation_artifact_3d_free(&s->legacy[i]);}free(s);}
static int pair_index(int a,int b){if(a>b){int t=a;a=b;b=t;}int ids[8]={4101,4102,4300,4301,4302,4303,4304,4305},n=0;for(int i=0;i<8;++i)for(int k=i+1;k<8;++k,++n)if(ids[i]==a&&ids[k]==b)return n;return -1;}
static bool events_for_tick(BallCollisionSceneOwner* s,const BallRigid3DCompoundWorldStepResult* step,cJSON* staged,bool next_active[28],uint64_t next_age[28]){
 const BallRigid3DCompoundWorldConstraintResult* found[28]={0};
 if(step)for(size_t i=0;i<step->constraints_solved;++i){const BallRigid3DCompoundWorldConstraintResult* c=&step->constraints[i];int index=pair_index(c->body_a_id,c->body_b_id);if(index<0||found[index])return false;if(c->contacts.contact_count)found[index]=c;}
 int ids[8]={4101,4102,4300,4301,4302,4303,4304,4305},index=0;
 for(int a=0;a<8;++a){for(int b=a+1;b<8;++b,++index){
  bool now=found[index]!=NULL;next_active[index]=now;next_age[index]=now?(s->active[index]?s->contact_age[index]+1:1):0;
  if(!now&&!s->active[index])continue;
  cJSON* event=cJSON_CreateObject();if(!ball_json_build_item(staged,NULL,event))return false;BALL_JSON_REQUIRE(cJSON_AddStringToObject(event,"phase",now?(s->active[index]?"persist":"begin"):"end"));
  BALL_JSON_REQUIRE(cJSON_AddNumberToObject(event,"body_a_id",ids[a]));BALL_JSON_REQUIRE(cJSON_AddNumberToObject(event,"body_b_id",ids[b]));BALL_JSON_REQUIRE(ball_json_build_u64(event,"tick",s->tick+1));BALL_JSON_REQUIRE(cJSON_AddNumberToObject(event,"time_s",(s->tick+1)/240.0));BALL_JSON_REQUIRE(ball_json_build_u64(event,"age_ticks",now?next_age[index]:s->contact_age[index]));
  cJSON* contacts=cJSON_AddArrayToObject(event,"contacts");BALL_JSON_REQUIRE(contacts);
  if(now){const BallRigid3DCompoundWorldConstraintResult* c=found[index];
   for(size_t k=0;k<c->contacts.contact_count;++k){const BallRigidCompoundContactPoint3D* p=&c->contacts.contacts[k];cJSON* point=cJSON_CreateObject();if(!ball_json_build_item(contacts,NULL,point))return false;BALL_JSON_REQUIRE(ball_json_build_u64(point,"feature_key",p->feature_key));BALL_JSON_REQUIRE(cJSON_AddNumberToObject(point,"child_a",c->body_a_id==ids[a]?p->child_a:p->child_b));BALL_JSON_REQUIRE(cJSON_AddNumberToObject(point,"child_b",c->body_a_id==ids[a]?p->child_b:p->child_a));BALL_JSON_REQUIRE(ball_json_build_item(point,"point_m",ball_scene_vec_json(p->point_m)));BallCollisionVec3 n=p->normal_from_a_to_b;if(c->body_a_id!=ids[a])n=(BallCollisionVec3){-n.x,-n.y,-n.z};BALL_JSON_REQUIRE(ball_json_build_item(point,"normal_from_a_to_b",ball_scene_vec_json(n)));BALL_JSON_REQUIRE(cJSON_AddNumberToObject(point,"penetration_m",p->penetration_depth_m));}
  }

 }}
 return true;
json_failed:return false;
}
static bool solve(void* context,const CoreSimTickContext* tick,CoreSimPassOutcome* out){
 BallCollisionSceneOwner* s=context;(void)tick;
 if(!ball_rigid_compound_scene_pair_room_owner_step_3d(s->domain)){s->faulted=true;out->status=CORE_SIM_STATUS_PASS_FAILED;return false;}return true;
}
static bool publish(void* context,const CoreSimTickContext* tick,CoreSimPassOutcome* out){
 BallCollisionSceneOwner* s=context;BallRigidCompoundScenePairRoomFrame3D frame;BallRigidCompoundScenePairRoomResult3D result={0};
 cJSON* events=cJSON_CreateArray();bool active[28];uint64_t age[28];
 bool ok=events&&ball_rigid_compound_scene_pair_room_owner_copy_frame_3d(s->domain,&frame)&&frame.tick==tick->tick_index+1&&
 ball_rigid_compound_scene_pair_room_owner_copy_result_3d(s->domain,&result)&&events_for_tick(s,ball_rigid_compound_scene_pair_room_owner_contacts_3d(s->domain),events,active,age)&&s->event_count+(unsigned)cJSON_GetArraySize(events)<=BALL_SCENE_EVENT_LIMIT;
#ifdef BALL_SCENE_TESTING
 if(s->fault_tick==s->tick+1)ok=false;
#endif
 if(!ok){cJSON_Delete(events);ball_rigid_compound_scene_pair_room_result_3d_free(&result);s->faulted=true;out->status=CORE_SIM_STATUS_PASS_FAILED;return false;}
 s->committed[++s->tick]=frame;++s->revision;ball_rigid_compound_scene_pair_room_result_3d_free(&s->committed_result);s->committed_result=result;
 while(events->child){cJSON* event=cJSON_DetachItemViaPointer(events,events->child);cJSON_AddItemToArray(s->events,event);++s->event_count;}cJSON_Delete(events);memcpy(s->active,active,sizeof(active));memcpy(s->contact_age,age,sizeof(age));return true;
}
bool ball_collision_scene_owner_step(BallCollisionSceneOwner* s,unsigned ticks){
 if(!s||s->faulted||!s->loop.paused||!ticks||ticks>32||ticks>BALL_SCENE_LIMIT-s->tick)return refusal("owner_state_or_tick_budget");
 const CoreSimPassDescriptor passes[2]={{1,"pair_room_solve",solve},{2,"validated_copy_publication",publish}};const CoreSimPassOrder order={passes,2};
 for(unsigned i=0;i<ticks;++i){core_sim_loop_request_single_step(&s->loop);const CoreSimFrameRequest request={0,s,&order};CoreSimFrameOutcome outcome=core_sim_loop_advance(&s->loop,&request);if(outcome.status!=CORE_SIM_STATUS_OK||outcome.ticks_executed!=1)return refusal("sticky_scene_owner_fault");}
 return true;
}
bool ball_collision_scene_owner_advance(BallCollisionSceneOwner* s,double dt){
 if(!s||s->faulted||!isfinite(dt)||dt<0)return false;
 if(s->tick==BALL_SCENE_LIMIT){core_sim_loop_set_paused(&s->loop,true);return true;}
 const CoreSimPassDescriptor passes[2]={{1,"pair_room_solve",solve},{2,"validated_copy_publication",publish}};const CoreSimPassOrder order={passes,2};
 /* Every host shares this clamp/cadence; output remains every committed tick. */
 if(dt>.125)dt=.125;
 uint32_t available=BALL_SCENE_LIMIT-s->tick,old=s->loop.policy.max_ticks_per_frame;
 if(available<old)s->loop.policy.max_ticks_per_frame=available;
 const CoreSimFrameRequest request={dt,s,&order};CoreSimFrameOutcome outcome=core_sim_loop_advance(&s->loop,&request);
 s->loop.policy.max_ticks_per_frame=old;
 if(s->tick==BALL_SCENE_LIMIT)core_sim_loop_set_paused(&s->loop,true);
 return outcome.status==CORE_SIM_STATUS_OK;
}
bool ball_collision_scene_owner_source_frame(const BallCollisionSceneOwner* s,unsigned body,BallCollisionPrincipalFrame3D* out){
 if(!s||body>=2||!out)return false;for(unsigned i=0;i<5;++i)if(!strcmp(s->descriptor.bodies[body].shape.source_asset_id,s->assets[i].metadata.source_asset_id)){*out=s->assets[i].source_frame;return true;}return false;
}
bool ball_collision_scene_owner_reset(BallCollisionSceneOwner* s){if(!s||s->revision==UINT64_MAX)return false;if(!rebuild(s))return false;++s->revision;return true;}
bool ball_collision_scene_owner_pause(BallCollisionSceneOwner* s,bool paused){if(!s||s->faulted||s->revision==UINT64_MAX)return false;if(s->loop.paused!=paused){core_sim_loop_set_paused(&s->loop,paused);++s->revision;}return true;}
unsigned ball_collision_scene_owner_tick(const BallCollisionSceneOwner* s){return s?s->tick:0;}
uint64_t ball_collision_scene_owner_revision(const BallCollisionSceneOwner* s){return s?s->revision:0;}
bool ball_collision_scene_owner_faulted(const BallCollisionSceneOwner* s){return !s||s->faulted;}
#ifdef BALL_SCENE_TESTING
void ball_collision_scene_owner_inject_reset_fault(BallCollisionSceneOwner* s,bool fail){if(s)s->reset_fault=fail;}
void ball_collision_scene_owner_inject_publication_fault(BallCollisionSceneOwner* s,unsigned tick){if(s)s->fault_tick=tick;}
#endif
cJSON* ball_collision_scene_owner_snapshot(const BallCollisionSceneOwner* s,unsigned tick){
 if(!s||tick>s->tick)return NULL;const BallRigidCompoundScenePairRoomFrame3D* f=&s->committed[tick];cJSON* j=cJSON_CreateObject();BALL_JSON_REQUIRE(ball_json_build_u64(j,"tick",tick));BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"time_s",tick/240.0));BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"dynamic_pair_contact",f->dynamic_pair_contact));BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"static_wall_contact_mask",f->static_wall_contact_mask));
 cJSON* bodies=cJSON_AddArrayToObject(j,"bodies");BALL_JSON_REQUIRE(bodies);for(unsigned i=0;i<2;++i){cJSON* b=cJSON_CreateObject();BALL_JSON_REQUIRE(ball_json_build_item(bodies,NULL,b));BALL_JSON_REQUIRE(cJSON_AddStringToObject(b,"object_id",s->object_ids[i]));BALL_JSON_REQUIRE(cJSON_AddStringToObject(b,"mesh_asset_id",s->mesh_ids[i]));BALL_JSON_REQUIRE(cJSON_AddNumberToObject(b,"body_id",f->bodies[i].body_id));BALL_JSON_REQUIRE(ball_json_build_item(b,"position_m",ball_scene_vec_json(f->bodies[i].position_m)));BALL_JSON_REQUIRE(ball_json_build_item(b,"orientation_wxyz",quat_json(f->bodies[i].orientation)));BALL_JSON_REQUIRE(ball_json_build_item(b,"linear_velocity_mps",ball_scene_vec_json(f->bodies[i].linear_velocity_mps)));BALL_JSON_REQUIRE(ball_json_build_item(b,"angular_velocity_radps",ball_scene_vec_json(f->bodies[i].angular_velocity_radps)));}return j;
json_failed:cJSON_Delete(j);return NULL;
}
cJSON* ball_collision_scene_owner_status(const BallCollisionSceneOwner* s){if(!s)return NULL;cJSON* j=cJSON_CreateObject();BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"ok",true));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"schema",BALL_SCENE_SCHEMA));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"scene_id",s->scene_id));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"input_sha256",s->input_sha256));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"engine_sha256",BALL_SCENE_ENGINE_SHA256));BALL_JSON_REQUIRE(ball_json_build_u64(j,"tick",s->tick));BALL_JSON_REQUIRE(ball_json_build_u64(j,"revision",s->revision));BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"paused",s->loop.paused));BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"faulted",s->faulted));BALL_JSON_REQUIRE(ball_json_build_u64(j,"descriptor_digest",s->descriptor.descriptor_digest));return j;
json_failed:cJSON_Delete(j);return NULL;}
cJSON* ball_collision_scene_owner_cache(const BallCollisionSceneOwner* s){if(!s)return NULL;cJSON* j=ball_collision_scene_owner_status(s);BALL_JSON_REQUIRE(ball_json_build_replace(j,"schema",cJSON_CreateString(BALL_SCENE_CACHE_SCHEMA)));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"coordinate_system",BALL_RIGID_COORDINATE_SYSTEM_3D));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"quaternion_order","wxyz"));BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"rate_numerator",240));BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"rate_denominator",1));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"origin_tick","0"));cJSON* frames=cJSON_AddArrayToObject(j,"frames");BALL_JSON_REQUIRE(frames);for(unsigned i=0;i<=s->tick;++i)BALL_JSON_REQUIRE(ball_json_build_item(frames,NULL,ball_collision_scene_owner_snapshot(s,i)));BALL_JSON_REQUIRE(ball_json_build_item(j,"events",cJSON_Duplicate(s->events,1)));return j;
json_failed:cJSON_Delete(j);return NULL;}
bool ball_collision_scene_owner_producer(const BallCollisionSceneOwner* s,BallCompoundSceneZUpProducerV2_3D* out){if(!s||!s->tick)return false;const BallCollisionRepresentationArtifact3D* assets[2]={NULL,NULL};for(unsigned i=0;i<2;++i)for(unsigned k=0;k<5;++k)if(!strcmp(s->descriptor.bodies[i].shape.source_asset_id,s->assets[k].metadata.source_asset_id))assets[i]=&s->assets[k];return ball_compound_scene_z_up_producer_v2_3d_build(&s->descriptor,&s->request,&s->spec,&s->committed_result,assets,out);}
/* Deterministic authoring seed emitted by the native geometry/descriptor path;
 * fixture assets and foreign fields are packaged by the outer project tool. */
cJSON* ball_collision_scene_fixture(const char* root){
 BallCollisionSceneOwner* s=calloc(1,sizeof(*s));if(!s||!root||strlen(root)>1023){free(s);return NULL;}strcpy(s->root,root);
 if(!prepare_assets(s)){ball_collision_scene_owner_destroy(s);return NULL;}
 cJSON* j=cJSON_CreateObject();cJSON_AddStringToObject(j,"schema_family","codework_scene");cJSON_AddStringToObject(j,"schema_variant","scene_authoring_v1");cJSON_AddNumberToObject(j,"schema_version",1);cJSON_AddStringToObject(j,"scene_id","bbf6_pair_room_c1_c2_v1");cJSON_AddStringToObject(j,"unit_system","meters");cJSON_AddNumberToObject(j,"world_scale",1);cJSON_AddStringToObject(j,"space_mode_default","3d");
 cJSON* objects=cJSON_AddArrayToObject(j,"objects");cJSON_AddArrayToObject(j,"hierarchy");cJSON_AddArrayToObject(j,"constraints");cJSON_AddArrayToObject(j,"lights");cJSON_AddArrayToObject(j,"cameras");cJSON* materials=cJSON_AddArrayToObject(j,"materials");
 cJSON* assets=cJSON_AddObjectToObject(j,"assets");cJSON* meshes=cJSON_AddArrayToObject(assets,"mesh_assets");cJSON* ext=cJSON_AddObjectToObject(j,"extensions");cJSON* physics=cJSON_AddObjectToObject(ext,"ball_bounce_sim");cJSON_AddStringToObject(physics,"schema",BALL_SCENE_SCHEMA);cJSON_AddStringToObject(physics,"coordinate_system",BALL_RIGID_COORDINATE_SYSTEM_3D);cJSON_AddStringToObject(physics,"solver_policy","pair_room_no_gravity_v1");cJSON_AddNumberToObject(physics,"rate_numerator",240);cJSON_AddNumberToObject(physics,"rate_denominator",1);cJSON* bindings=cJSON_AddArrayToObject(physics,"bodies");
 for(unsigned i=0;i<2;++i){const BallRigidGeneratedSceneBodyDescriptor3D* d=&s->descriptor.bodies[i];char id[64],mesh[64],mat[64],path[128];snprintf(id,sizeof(id),"sim_body_%s",i?"c1":"c2");snprintf(mesh,sizeof(mesh),"mesh_%s",i?"c1_l_bracket":"c2_u_channel");snprintf(mat,sizeof(mat),"mat_c%u",i?1:2);snprintf(path,sizeof(path),"assets/mesh_assets/%s.runtime.json",mesh);
  cJSON* o=cJSON_CreateObject();cJSON_AddStringToObject(o,"object_id",id);cJSON_AddStringToObject(o,"object_type","mesh_asset_instance");cJSON* t=cJSON_AddObjectToObject(o,"transform");cJSON* p=cJSON_AddObjectToObject(t,"position");cJSON_AddNumberToObject(p,"x",d->position_m.x);cJSON_AddNumberToObject(p,"y",d->position_m.y);cJSON_AddNumberToObject(p,"z",d->position_m.z+5);cJSON* r=cJSON_AddObjectToObject(t,"rotation");cJSON_AddNumberToObject(r,"x",0);cJSON_AddNumberToObject(r,"y",0);cJSON_AddNumberToObject(r,"z",0);cJSON* scale=cJSON_AddObjectToObject(t,"scale");cJSON_AddNumberToObject(scale,"x",1);cJSON_AddNumberToObject(scale,"y",1);cJSON_AddNumberToObject(scale,"z",1);cJSON* g=cJSON_AddObjectToObject(o,"geometry_ref");cJSON_AddStringToObject(g,"kind","mesh_asset");cJSON_AddStringToObject(g,"id",mesh);cJSON* m=cJSON_AddObjectToObject(o,"material_ref");cJSON_AddStringToObject(m,"id",mat);cJSON_AddItemToArray(objects,o);
  cJSON* material=cJSON_CreateObject();cJSON_AddStringToObject(material,"material_id",mat);cJSON_AddStringToObject(material,"kind","lambert");cJSON_AddItemToArray(materials,material);
  cJSON* asset=cJSON_CreateObject();cJSON_AddStringToObject(asset,"asset_id",mesh);cJSON_AddStringToObject(asset,"path",path);cJSON_AddItemToArray(meshes,asset);
  cJSON* b=cJSON_CreateObject();cJSON_AddStringToObject(b,"object_id",id);cJSON_AddStringToObject(b,"mesh_asset_id",mesh);cJSON_AddNumberToObject(b,"body_id",d->body_id);cJSON_AddStringToObject(b,"source_asset_id",d->shape.source_asset_id);cJSON_AddStringToObject(b,"source_sha256",d->shape.source_sha256);cJSON_AddStringToObject(b,"representation_role","authored_reference");cJSON_AddStringToObject(b,"mesh_sha256",mesh_sha[i]);cJSON_AddItemToObject(b,"orientation_wxyz",quat_json(d->orientation));cJSON_AddItemToObject(b,"linear_velocity_mps",ball_scene_vec_json(d->linear_velocity_mps));cJSON_AddItemToObject(b,"angular_velocity_radps",ball_scene_vec_json(d->angular_velocity_radps));cJSON_AddNumberToObject(b,"mass_kg",d->mass_kg);cJSON_AddNumberToObject(b,"restitution",d->restitution);cJSON_AddNumberToObject(b,"friction",d->friction);ball_scene_json_u64(b,"geometry_hash",d->shape.geometry_hash);ball_scene_json_u64(b,"body_hash",d->shape.body_hash);cJSON_AddItemToArray(bindings,b);
 }
 ball_collision_scene_owner_destroy(s);return j;
}
