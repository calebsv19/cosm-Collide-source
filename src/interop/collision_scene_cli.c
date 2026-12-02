#include "interop/collision_json_build.h"
#include "catalog/simulation_capabilities.h"
#include "interop/collision_family_owner.h"
#include "interop/collision_scene_owner.h"
#include "interop/collision_scene_host.h"
#include "core_scene_compile.h"
#include "core_time.h"
#include <ctype.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <unistd.h>
#include <errno.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/un.h>
#ifdef __linux__
#include <sys/syscall.h>
#endif

static const cJSON* get(const cJSON* j,const char* key){return cJSON_GetObjectItemCaseSensitive(j,key);}
static const char* string(const cJSON* j,const char* key){const cJSON* a=get(j,key);return cJSON_IsString(a)?a->valuestring:NULL;}
static bool u64(const cJSON* j,const char* key,uint64_t* out){const char* s=string(j,key);if(!s||!*s||strlen(s)>20||(s[0]=='0'&&s[1]))return false;uint64_t n=0;for(;*s;++s){if(!isdigit((unsigned char)*s)||n>(UINT64_MAX-(unsigned)(*s-'0'))/10)return false;n=n*10+(unsigned)(*s-'0');}*out=n;return true;}
static bool ident(const char* s,size_t limit){if(!s||!*s||strlen(s)>limit)return false;for(;*s;++s)if(!isalnum((unsigned char)*s)&&*s!='_'&&*s!='-')return false;return true;}
static cJSON* error(const char* e){cJSON* j=cJSON_CreateObject();if(!j||!cJSON_AddBoolToObject(j,"ok",false)||!cJSON_AddStringToObject(j,"error",e?e:"native_scene_failure")){cJSON_Delete(j);return NULL;}return j;}
static void print(cJSON* j){char* b=cJSON_PrintUnformatted(j);puts(b?b:"{\"ok\":false,\"error\":\"allocation\"}");fflush(stdout);free(b);cJSON_Delete(j);}
static bool write_new(const char* root,const char* name,const char* bytes){char p[2048];if(!bytes||snprintf(p,sizeof(p),"%s/%s",root,name)>=(int)sizeof(p))return false;int fd=open(p,O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0600);if(fd<0)return false;size_t len=strlen(bytes),done=0;while(done<len){ssize_t n=write(fd,bytes+done,len-done);if(n<=0){close(fd);unlink(p);return false;}done+=(size_t)n;}bool ok=!fsync(fd);if(close(fd))ok=false;if(!ok)unlink(p);return ok;}
static cJSON* compile(const char* input,const char* output){
 char* bytes=ball_scene_read_file(input,262144);cJSON* j=ball_scene_json_parse(bytes);if(!j){free(bytes);return error("strict_compile_admission");}
 CoreSceneCompileOptions options={0};CoreSceneCompileDependency deps[2]={0};char sha[2][65];char paths[2][2048];char* payload[2]={0};char* manifest=NULL;char dependency_sha[65],diag[512]={0};cJSON* result=NULL;
 const cJSON* meshes=get(get(j,"assets"),"mesh_assets");if(!cJSON_IsArray(meshes)||cJSON_GetArraySize(meshes)!=2)goto done;
 char parent[1024];if(strlen(input)>=sizeof(parent))goto done;strcpy(parent,input);char* slash=strrchr(parent,'/');if(slash)*slash=0;else strcpy(parent,".");
 for(unsigned i=0;i<2;++i){const cJSON* a=cJSON_GetArrayItem(meshes,i);const char* path=string(a,"path");const char* id=string(a,"asset_id");if(!path||!ident(id,63)||path[0]=='/'||strstr(path,"..")||strchr(path,'\\')||snprintf(paths[i],sizeof(paths[i]),"%s/%s",parent,path)>=(int)sizeof(paths[i]))goto done;
  payload[i]=ball_scene_read_file(paths[i],262144);if(!payload[i]||core_scene_compile_sha256(payload[i],strlen(payload[i]),sha[i]).code!=CORE_OK)goto done;
  deps[i]=(CoreSceneCompileDependency){"mesh",id,sha[i],strlen(payload[i]),payload[i]};
 }
 if(core_scene_compile_dependency_manifest_build(deps,2,&manifest,dependency_sha,diag,sizeof(diag)).code!=CORE_OK)goto done;
 options=(CoreSceneCompileOptions){.dependency_digest_sha256=dependency_sha,.dependency_count=2,.dependency_manifest_json=manifest,.dependency_payloads=deps,.dependency_payload_count=2};
 CoreSceneCompileBundlePaths published;CoreSceneCompileVerification verified;
 if(core_scene_compile_publish_bundle(bytes,&options,output,&published,diag,sizeof(diag)).code!=CORE_OK||core_scene_compile_verify_bundle(output,published.bundle_sha256,&verified,diag,sizeof(diag)).code!=CORE_OK)goto done;
 result=cJSON_CreateObject();cJSON_AddBoolToObject(result,"ok",true);cJSON_AddStringToObject(result,"bundle_sha256",published.bundle_sha256);cJSON_AddStringToObject(result,"authoring_sha256",verified.authoring_sha256);cJSON_AddStringToObject(result,"runtime_sha256",verified.runtime_sha256);cJSON_AddStringToObject(result,"dependency_sha256",verified.dependency_sha256);cJSON_AddStringToObject(result,"compiler_version",verified.compiler_version);
done:if(!result)result=error(diag[0]?diag:"compile_dependency_admission");free(manifest);for(unsigned i=0;i<2;++i)free(payload[i]);cJSON_Delete(j);free(bytes);return result;
}
static cJSON* export_owner(BallCollisionSceneOwner* s,const char* root,uint64_t budget){
 struct stat st;if(!root||lstat(root,&st)||!S_ISDIR(st.st_mode))return error("result_root_admission");
 BallCompoundSceneZUpProducerV2_3D producer;ball_compound_scene_z_up_producer_v2_3d_init(&producer);
 if(!ball_collision_scene_owner_producer(s,&producer))return error("no_committed_pose_result");
 cJSON* cache=ball_collision_scene_owner_cache(s);char* texts[4]={cJSON_PrintUnformatted(cache),calloc(BALL_COMPOUND_SCENE_HANDOFF_Z_UP_TEXT_CAPACITY_V2_3D,1),calloc(BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_TEXT_CAPACITY_V2_3D,1),calloc(BALL_RIGID_GENERATED_SCENE_Z_UP_TEXT_CAPACITY_V2_3D,1)};cJSON_Delete(cache);cJSON* result=NULL; cJSON* prepared=NULL;
 if(!texts[0]||!texts[1]||!texts[2]||!texts[3]||!ball_compound_scene_handoff_z_up_v2_3d_format(&producer.handoff,texts[1],BALL_COMPOUND_SCENE_HANDOFF_Z_UP_TEXT_CAPACITY_V2_3D)||!ball_compound_scene_static_room_z_up_v2_3d_format(&producer.room,texts[2],BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_TEXT_CAPACITY_V2_3D)||!ball_rigid_generated_scene_z_up_v2_3d_format(&producer.descriptor,texts[3],BALL_RIGID_GENERATED_SCENE_Z_UP_TEXT_CAPACITY_V2_3D))goto done;
 size_t bytes=0;for(unsigned i=0;i<4;++i)bytes+=strlen(texts[i]);if(bytes>budget)goto done;
 /* The renderer has a tighter text reader than the producer's format buffer. */
 if(strlen(texts[1])>262143)goto done;
 prepared=cJSON_CreateObject();
 if(!prepared||!cJSON_AddBoolToObject(prepared,"ok",true)||!ball_json_build_u64(prepared,"bytes",bytes)||
    !ball_json_build_u64(prepared,"result_digest",producer.handoff.result_digest)||
    !ball_json_build_u64(prepared,"handoff_digest",producer.handoff.digest)||
    !ball_json_build_u64(prepared,"room_digest",producer.room.digest))goto done;
 const char* names[4]={"pose_contacts.json","handoff_z_up_v2.txt","room_z_up_v2.txt","descriptor_z_up_v2.txt"};
 char stage[2048];if(snprintf(stage,sizeof(stage),"%s/.scene-export-XXXXXX",root)>=(int)sizeof(stage)||!mkdtemp(stage))goto done;
 bool ok=true;for(unsigned i=0;i<4&&ok;++i)ok=write_new(stage,names[i],texts[i]);
 char final[2048];snprintf(final,sizeof(final),"%s/native",root);
 /* Root is task-owned; create-only rename refuses an occupied final directory. */
 #ifdef __APPLE__
 if(ok)ok=!renamex_np(stage,final,RENAME_EXCL);
#elif defined(__linux__)
 if(ok)ok=!syscall(SYS_renameat2,AT_FDCWD,stage,AT_FDCWD,final,1);
#else
 ok=false;
#endif
 if(!ok){for(unsigned i=0;i<4;++i){char p[2304];snprintf(p,sizeof(p),"%s/%s",stage,names[i]);unlink(p);}rmdir(stage);goto done;}
 result=prepared;prepared=NULL;
done:cJSON_Delete(prepared);for(unsigned i=0;i<4;++i)free(texts[i]);ball_compound_scene_z_up_producer_v2_3d_free(&producer);return result?result:error("export_budget_or_publication");
}
/* Typed family adapters retain solver ownership outside the control transport. */
static cJSON* family_status(const void* p){return ball_collision_family_status(p);}
static cJSON* family_snapshot(const void* p,unsigned t){return ball_collision_family_snapshot(p,t);}
static unsigned family_tick(const void* p){return ball_collision_family_tick(p);}
static uint64_t family_revision(const void* p){return ball_collision_family_revision(p);}
static bool family_step(void* p,unsigned t){return ball_collision_family_step(p,t);}
static bool family_pause(void* p,bool paused){return ball_collision_family_pause(p,paused);}
static bool family_reset(void* p){return ball_collision_family_replay(p);}
static const char* family_error(const void* p){return ball_collision_family_error(p);}
static cJSON* family_export(const void* p,const char* root,uint64_t budget){
 struct stat st;if(!root||lstat(root,&st)||!S_ISDIR(st.st_mode)||(st.st_mode&077))return error("private_result_root_required");
 cJSON* cache=ball_collision_family_status(p);cJSON* result=NULL;char* text=NULL;
 if(!cache||!ball_json_build_replace(cache,"schema",cJSON_CreateString("ball_collision_family_pose_contacts_v1"))||
    !cJSON_AddStringToObject(cache,"quaternion_order","wxyz"))goto allocation_failed;
 cJSON* frames=cJSON_AddArrayToObject(cache,"frames");if(!frames)goto allocation_failed;
 unsigned tick=family_tick(p);
 for(unsigned i=0;i<=tick;++i)if(!ball_json_build_item(frames,NULL,family_snapshot(p,i)))goto allocation_failed;
 text=cJSON_PrintUnformatted(cache);cJSON_Delete(cache);cache=NULL;
 if(!text)goto allocation_failed;size_t bytes=strlen(text);
 if(bytes>budget){free(text);return error("output_budget");}
 /* Build the success outcome before the visible commit. */
 result=cJSON_CreateObject();
 if(!result||!cJSON_AddBoolToObject(result,"ok",true)||!ball_json_build_u64(result,"bytes",bytes)||
    !cJSON_AddBoolToObject(result,"scene_renderer_bridge",false))goto allocation_failed;
 char stage[2048],final[2048];
 if(snprintf(stage,sizeof(stage),"%s/.family-export-XXXXXX",root)>=(int)sizeof(stage)||snprintf(final,sizeof(final),"%s/native",root)>=(int)sizeof(final)||!mkdtemp(stage)){free(text);cJSON_Delete(result);return error("export_staging");}
 bool ok=write_new(stage,"pose_contacts.json",text);free(text);
#ifdef __APPLE__
 if(ok)ok=!renamex_np(stage,final,RENAME_EXCL);
#elif defined(__linux__)
 if(ok)ok=!syscall(SYS_renameat2,AT_FDCWD,stage,AT_FDCWD,final,1);
#else
 ok=false;
#endif
 if(!ok){char path[2304];snprintf(path,sizeof(path),"%s/pose_contacts.json",stage);unlink(path);rmdir(stage);cJSON_Delete(result);return error("export_budget_or_publication");}
 return result;
allocation_failed:cJSON_Delete(cache);cJSON_Delete(result);free(text);return error("allocation");
}
BallSceneControlHost* ball_family_host_create(void* family,const char* root,bool ui,bool control){
 const BallControlDomain domain={BALL_FAMILY_SCHEMA,"native preset family; exact 60 Hz; right-handed Z-up meters; four spheres or two angular-response boxes; no authored edits, checkpoint resume or renderer bridge",BALL_FAMILY_LIMIT,family_status,family_snapshot,family_tick,family_revision,family_step,family_pause,family_reset,family_error,family_export};
 return ball_scene_host_create_domain(family,&domain,root,ui,control);
}
typedef struct Receipt {char id[65],request_sha[65];cJSON* reply;} Receipt;
typedef struct BallSceneControlHost{
 BallCollisionSceneOwner* owner;void* context;BallControlDomain domain;char instance[33];Receipt receipts[64];unsigned receipt_count;
 bool control,job_running,job_terminal,cancelled,closing;char job_id[33],token[33],reason[32];uint64_t baseline,terminal_tick,requested,wall_ms,deadline,output_bytes;
 const char* output_root;
 bool ui;unsigned ui_sequence;int server;char endpoint[2048];
 struct {int fd;size_t used,sent,reply_size;char input[8194];const char* refusal;char* reply;} clients[8];
}Host;
static unsigned host_limit(const Host* h){return h->domain.schema?h->domain.maximum_ticks:720;}
static unsigned host_tick(const Host* h){return h->domain.tick?h->domain.tick(h->context):ball_collision_scene_owner_tick(h->owner);}
static uint64_t host_revision(const Host* h){return h->domain.revision?h->domain.revision(h->context):ball_collision_scene_owner_revision(h->owner);}
static cJSON* host_status(const Host* h){return h->domain.status?h->domain.status(h->context):ball_collision_scene_owner_status(h->owner);}
static cJSON* host_snapshot(const Host* h,unsigned tick){return h->domain.snapshot?h->domain.snapshot(h->context,tick):ball_collision_scene_owner_snapshot(h->owner,tick);}
static bool host_step(Host* h,unsigned ticks){return h->domain.step?h->domain.step(h->context,ticks):ball_collision_scene_owner_step(h->owner,ticks);}
static bool host_pause(Host* h,bool paused){return h->domain.pause?h->domain.pause(h->context,paused):ball_collision_scene_owner_pause(h->owner,paused);}
static bool host_reset(Host* h){return h->domain.reset?h->domain.reset(h->context):ball_collision_scene_owner_reset(h->owner);}
static const char* host_error(const Host* h){return h->domain.error?h->domain.error(h->context):ball_collision_scene_owner_error();}
static cJSON* host_export(const Host* h,uint64_t budget){return h->domain.schema?(h->domain.export_result?h->domain.export_result(h->context,h->output_root,budget):error("export_unsupported")):export_owner(h->owner,h->output_root,budget);}
static cJSON* session(Host* h){cJSON* j=host_status(h);BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"instance_id",h->instance));if(h->ui)BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"ownership","desktop_runtime"));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"session_id","1"));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"experiment_id","1"));return j;json_failed:cJSON_Delete(j);return NULL;}
static cJSON* job_status(Host* h){cJSON* j=session(h);BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"job_id",h->job_id));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"state",h->job_running?"running":h->job_terminal?"terminal":"absent"));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"reason",h->reason));BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"cancel_token",h->token));BALL_JSON_REQUIRE(ball_json_build_u64(j,"baseline_tick",h->baseline));BALL_JSON_REQUIRE(ball_json_build_u64(j,"requested_ticks",h->requested));uint64_t tick=h->job_terminal?h->terminal_tick:host_tick(h);BALL_JSON_REQUIRE(ball_json_build_u64(j,"completed_ticks",tick-h->baseline));if(h->job_terminal){cJSON_DeleteItemFromObjectCaseSensitive(j,"tick");BALL_JSON_REQUIRE(ball_json_build_u64(j,"tick",tick));}return j;json_failed:cJSON_Delete(j);return NULL;}
static bool keys(const cJSON* j,const char* const* allowed,unsigned count){if(!cJSON_IsObject(j))return false;for(const cJSON* a=j->child;a;a=a->next){bool found=false;for(unsigned i=0;i<count;++i)if(!strcmp(a->string,allowed[i]))found=true;if(!found)return false;}return true;}
/* The final receipt slot stays available for guarded cancellation while a job
 * runs. Admission needs two free slots: one for start and one for cancel. */
static bool owner_identity_matches(const Host* h,const cJSON* q){
 const char* instance=string(q,"instance_id"),*sid=string(q,"session_id"),*eid=string(q,"experiment_id");
 return instance&&!strcmp(instance,h->instance)&&sid&&!strcmp(sid,"1")&&eid&&!strcmp(eid,"1");
}
static bool cancellation_identity_matches(const Host* h,const cJSON* args){
 const char* jid=string(args,"job_id"),*token=string(args,"cancel_token");
 return h->job_running&&jid&&!strcmp(jid,h->job_id)&&token&&!strcmp(token,h->token);
}
static cJSON* dispatch(Host* h,const cJSON* q){
 const char* op=string(q,"op");const cJSON* args=get(q,"args");if(!op||!cJSON_IsObject(args))return error("invalid_request");
 const char* envelope[]={"op","args","instance_id","session_id","experiment_id","expected_revision","request_id"};if(!keys(q,envelope,7))return error("unknown_request_field");
 const char* allowed[4];unsigned count=0;
 if(!strcmp(op,"pose"))allowed[count++]="tick";
 else if(!strcmp(op,"job_status"))allowed[count++]="job_id";
 else if(!strcmp(op,"receipt")){allowed[count++]="instance_id";allowed[count++]="request_id";}
 else if(!strcmp(op,"step"))allowed[count++]="ticks";
 else if(!strcmp(op,"set_running"))allowed[count++]="running";
 else if(!strcmp(op,"export"))allowed[count++]="output_bytes";
 else if(!strcmp(op,"job_cancel")){allowed[count++]="job_id";allowed[count++]="cancel_token";}
 else if(!strcmp(op,"job_start")){allowed[count++]="job_id";allowed[count++]="ticks";allowed[count++]="wall_ms";allowed[count++]="output_bytes";}
 if(!keys(args,allowed,count))return error("unknown_operation_argument");
 if(!strcmp(op,"session"))return session(h);
 if(!strcmp(op,"capabilities")){cJSON* j=cJSON_CreateObject();if(h->domain.schema)cJSON_AddItemToObject(j,"catalog_routes",ball_simulation_capability_matrix());cJSON_AddBoolToObject(j,"ok",true);cJSON_AddStringToObject(j,"variant",h->domain.schema?h->domain.schema:BALL_SCENE_SCHEMA);cJSON_AddBoolToObject(j,"control_enabled",h->control);cJSON_AddBoolToObject(j,"arbitrary_scene",false);cJSON_AddBoolToObject(j,"checkpoint_resume",false);cJSON_AddBoolToObject(j,"inspect_advances",false);cJSON_AddBoolToObject(j,"attached_ui",h->ui);cJSON_AddBoolToObject(j,"running_intent_advances",h->ui);cJSON_AddNumberToObject(j,"maximum_ticks",host_limit(h));cJSON_AddNumberToObject(j,"maximum_step_ticks",32);cJSON_AddNumberToObject(j,"maximum_output_bytes",8388608);cJSON_AddNumberToObject(j,"maximum_receipts",64);cJSON_AddNumberToObject(j,"active_job_cancellation_receipt_reserve",1);cJSON_AddNumberToObject(j,"minimum_free_receipts_for_job_start",2);return j;}
 if(!strcmp(op,"summary")){cJSON* j=host_snapshot(h,host_tick(h));cJSON_AddBoolToObject(j,"ok",true);return j;}
 if(!strcmp(op,"descriptors")){cJSON* j=cJSON_CreateObject();cJSON_AddBoolToObject(j,"ok",true);cJSON_AddStringToObject(j,"scope",h->domain.description?h->domain.description:"two dynamic C2/C1 authored-reference meshes; fixed six-wall Z-up room; no gravity; exact 240/1; app principal quaternion and COM position");return j;}
 if(!strcmp(op,"pose")){uint64_t tick;if(!u64(args,"tick",&tick)||tick>host_limit(h))return error("exact_tick_unavailable");cJSON* j=host_snapshot(h,(unsigned)tick);if(!j)return error("exact_tick_unavailable");cJSON_AddBoolToObject(j,"ok",true);return j;}
 if(!strcmp(op,"job_status")){if(!h->job_id[0]||!string(args,"job_id")||strcmp(string(args,"job_id"),h->job_id))return error("job_unknown");return job_status(h);}
 if(!strcmp(op,"receipt")){const char* instance=string(args,"instance_id"),*id=string(args,"request_id");if(!instance||strcmp(instance,h->instance)||!id)return error("receipt_identity");for(unsigned i=0;i<h->receipt_count;++i)if(!strcmp(id,h->receipts[i].id))return cJSON_Duplicate(h->receipts[i].reply,1);return error("receipt_unknown");}
 const char* id=string(q,"request_id");if(!ident(id,64))return error("request_identity");char* encoded=cJSON_PrintUnformatted(q);char sha[65];if(!encoded||core_scene_compile_sha256(encoded,strlen(encoded),sha).code!=CORE_OK){free(encoded);return error("request_digest");}free(encoded);
 for(unsigned i=0;i<h->receipt_count;++i)if(!strcmp(id,h->receipts[i].id))return strcmp(sha,h->receipts[i].request_sha)?error("request_id_conflict"):cJSON_Duplicate(h->receipts[i].reply,1);
 if(h->closing)return error("owner_shutdown");
 if(!h->control)return error("inspection_only");
 bool guarded_cancel=!strcmp(op,"job_cancel")&&owner_identity_matches(h,q)&&cancellation_identity_matches(h,args);
 if(h->receipt_count>=64||(h->receipt_count==63&&((h->job_running&&!guarded_cancel)||(!strcmp(op,"job_start")&&!h->job_id[0]))))return error("receipt_capacity");
 /* Reserve a complete fallback before effects. The receipt owns the original
  * result; allocating a caller copy must never destroy recovery. */
 cJSON* fallback=cJSON_CreateObject();
 if(!fallback||!cJSON_AddBoolToObject(fallback,"ok",false)||
    !cJSON_AddStringToObject(fallback,"error","reply_allocation_failure; effect may have occurred; reconcile required")||
    !cJSON_AddStringToObject(fallback,"request_id",id)||
    !cJSON_AddStringToObject(fallback,"instance_id",h->instance)){
  cJSON_Delete(fallback);return NULL;
 }
 uint64_t revision;
 cJSON* result=NULL;
 if(!owner_identity_matches(h,q))result=error("stale_identity");
 else if(strcmp(op,"job_cancel")&&(!u64(q,"expected_revision",&revision)||revision!=host_revision(h)))result=error("stale_revision");
 else if(!strcmp(op,"job_cancel")){if(!cancellation_identity_matches(h,args))result=error("job_cancel_identity");else{h->cancelled=true;result=job_status(h);}}
 else if(h->job_running)result=error("job_owner_busy");
 else if(!strcmp(op,"step")){uint64_t ticks;if(!u64(args,"ticks",&ticks))result=error("invalid_step_ticks");else if(ticks>32)result=error("tick_budget");else if(!host_step(h,(unsigned)ticks))result=error(host_error(h));else result=session(h);}
 else if(!strcmp(op,"replay")){result=host_reset(h)?session(h):error(host_error(h));}
 else if(!strcmp(op,"set_running")){const cJSON* running=get(args,"running");result=cJSON_IsBool(running)&&host_pause(h,!cJSON_IsTrue(running))?session(h):error("running_intent");}
 else if(!strcmp(op,"export")){uint64_t budget;if(!u64(args,"output_bytes",&budget)||budget<4096||budget>8388608)result=error("output_budget");else result=host_export(h,budget);}
 else if(!strcmp(op,"job_start")){uint64_t ticks,wall,bytes;const char* jid=string(args,"job_id");cJSON* state=host_status(h);bool paused=cJSON_IsTrue(get(state,"paused"));cJSON_Delete(state);
  if(h->job_id[0]||!paused||!ident(jid,32)||!u64(args,"ticks",&ticks)||!ticks||ticks>host_limit(h)-host_tick(h)||!u64(args,"wall_ms",&wall)||!wall||wall>60000||!u64(args,"output_bytes",&bytes)||bytes<4096||bytes>8388608)result=error("scene_job_budget_or_state");
  else{strcpy(h->job_id,jid);snprintf(h->token,sizeof(h->token),"%.24s_cancel",h->instance);h->baseline=host_tick(h);h->requested=ticks;h->wall_ms=wall;h->output_bytes=bytes;h->deadline=core_time_now_ns()+wall*1000000;h->job_running=true;strcpy(h->reason,"running");result=job_status(h);}
 }else result=error("unsupported_scene_operation");
 Receipt* receipt=&h->receipts[h->receipt_count++];strcpy(receipt->id,id);strcpy(receipt->request_sha,sha);receipt->reply=result?result:fallback;
 if(result)cJSON_Delete(fallback);
 return cJSON_Duplicate(receipt->reply,1);
}
static void pump(Host* h){if(!h->job_running)return;
 const char* reason=NULL;
 if(host_tick(h)-h->baseline>=h->requested)reason="completed";else if(h->cancelled)reason="cancelled";else if(core_time_now_ns()>=h->deadline)reason="deadline";
 else if(!host_step(h,1))reason="fault";
 if(reason){h->job_running=false;h->job_terminal=true;h->terminal_tick=host_tick(h);snprintf(h->reason,sizeof(h->reason),"%s",reason);}
}
BallSceneControlHost* ball_scene_host_create_domain(void* context,const BallControlDomain* domain,const char* root,bool ui,bool control){
 if(!context||!root)return NULL;if(domain&&(!domain->schema||!domain->maximum_ticks||!domain->status||!domain->snapshot||!domain->tick||!domain->revision||!domain->step||!domain->pause||!domain->reset||!domain->error))return NULL;Host* h=calloc(1,sizeof(*h));if(!h)return NULL;h->context=context;if(domain)h->domain=*domain;else h->owner=context;h->output_root=root;h->control=control;h->ui=ui;h->server=-1;for(unsigned i=0;i<8;++i)h->clients[i].fd=-1;
 unsigned char random[16];int fd=open("/dev/urandom",O_RDONLY);if(fd<0||read(fd,random,16)!=16){if(fd>=0)close(fd);free(h);return NULL;}close(fd);for(unsigned i=0;i<16;++i)snprintf(h->instance+i*2,3,"%02x",random[i]);return h;
}
BallSceneControlHost* ball_scene_host_create(BallCollisionSceneOwner* owner,const char* root,bool ui){return ball_scene_host_create_domain(owner,NULL,root,ui,true);}
void ball_scene_host_shutdown(BallSceneControlHost* h){
 if(!h||h->closing)return;h->closing=true;
 if(h->job_running){h->job_running=false;h->job_terminal=true;h->terminal_tick=host_tick(h);snprintf(h->reason,sizeof(h->reason),"owner_shutdown");}
}
void ball_scene_host_destroy(BallSceneControlHost* h){if(!h)return;ball_scene_host_shutdown(h);for(unsigned i=0;i<8;++i){if(h->clients[i].fd>=0)close(h->clients[i].fd);free(h->clients[i].reply);}if(h->server>=0){close(h->server);unlink(h->endpoint);char p[2304];snprintf(p,sizeof(p),"%s/endpoint.json",h->output_root);unlink(p);}for(unsigned i=0;i<h->receipt_count;++i)cJSON_Delete(h->receipts[i].reply);free(h);}
bool ball_scene_host_job_running(const BallSceneControlHost* h){return h&&h->job_running;}
cJSON* ball_scene_host_ui_command(BallSceneControlHost* h,const char* op,cJSON* args){
 if(!h){cJSON_Delete(args);return error("ui_host_unavailable");}cJSON* q=cJSON_CreateObject();cJSON_AddStringToObject(q,"instance_id",h->instance);cJSON_AddStringToObject(q,"session_id","1");cJSON_AddStringToObject(q,"experiment_id","1");ball_scene_json_u64(q,"expected_revision",host_revision(h));
 cJSON_AddStringToObject(q,"op",op);char id[40];snprintf(id,sizeof(id),"ui_%u",++h->ui_sequence);cJSON_AddStringToObject(q,"request_id",id);cJSON_AddItemToObject(q,"args",args?args:cJSON_CreateObject());cJSON* reply=dispatch(h,q);cJSON_Delete(q);return reply;
}
bool ball_scene_host_start_endpoint(BallSceneControlHost* h){
 struct stat st;if(!h||lstat(h->output_root,&st)||!S_ISDIR(st.st_mode)||(st.st_mode&077)||snprintf(h->endpoint,sizeof(h->endpoint),"%s/scene-control.sock",h->output_root)>=(int)sizeof(h->endpoint))return false;
 struct sockaddr_un address={0};address.sun_family=AF_UNIX;if(strlen(h->endpoint)>=sizeof(address.sun_path))return false;strcpy(address.sun_path,h->endpoint);h->server=socket(AF_UNIX,SOCK_STREAM,0);if(h->server<0)return false;
 if(bind(h->server,(struct sockaddr*)&address,sizeof(address))){close(h->server);h->server=-1;return false;}
 if(listen(h->server,8)||fcntl(h->server,F_SETFL,O_NONBLOCK)){close(h->server);h->server=-1;unlink(h->endpoint);return false;}
 signal(SIGPIPE,SIG_IGN);chmod(h->endpoint,0600);
 cJSON* descriptor=cJSON_CreateObject();cJSON_AddStringToObject(descriptor,"schema","ball_collision_endpoint_v1");cJSON_AddStringToObject(descriptor,"ownership","desktop_runtime");cJSON_AddStringToObject(descriptor,"instance_id",h->instance);cJSON_AddNumberToObject(descriptor,"uid",getuid());cJSON_AddNumberToObject(descriptor,"pid",getpid());cJSON_AddStringToObject(descriptor,"socket_path",h->endpoint);char* text=cJSON_PrintUnformatted(descriptor);cJSON_Delete(descriptor);bool ok=write_new(h->output_root,"endpoint.json",text);free(text);if(!ok){close(h->server);h->server=-1;unlink(h->endpoint);}return ok;
}
void ball_scene_host_poll(BallSceneControlHost* h){if(!h||h->closing)return;
 if(h->server>=0){for(unsigned i=0;i<8;++i)if(h->clients[i].fd<0){int fd=accept(h->server,NULL,NULL);if(fd<0)break;if(fcntl(fd,F_SETFL,O_NONBLOCK)){close(fd);continue;}h->clients[i].fd=fd;h->clients[i].used=h->clients[i].sent=h->clients[i].reply_size=0;h->clients[i].refusal=NULL;}}
 for(unsigned i=0;i<8;++i){if(h->clients[i].fd<0)continue;bool close_client=false;
  if(!h->clients[i].reply){ssize_t n=read(h->clients[i].fd,h->clients[i].input+h->clients[i].used,8193-h->clients[i].used);
   if(n==0||(n<0&&(errno!=EAGAIN&&errno!=EWOULDBLOCK)))close_client=true;
   if(n>0)h->clients[i].used+=(size_t)n;
   {h->clients[i].input[h->clients[i].used]=0;char* newline=memchr(h->clients[i].input,'\n',h->clients[i].used);
    if(newline){size_t count=(size_t)(newline-h->clients[i].input)+1;const char* refusal=h->clients[i].refusal;if(!refusal&&memchr(h->clients[i].input,0,count-1))refusal="strict_request_json";*newline=0;cJSON* q=refusal?NULL:ball_scene_json_parse(h->clients[i].input);cJSON* reply=refusal?error(refusal):q?dispatch(h,q):error("strict_request_json");h->clients[i].refusal=NULL;cJSON_Delete(q);char* encoded=cJSON_PrintUnformatted(reply);cJSON_Delete(reply);
     if(encoded){size_t size=strlen(encoded);h->clients[i].reply=malloc(size+2);if(h->clients[i].reply){memcpy(h->clients[i].reply,encoded,size);h->clients[i].reply[size]='\n';h->clients[i].reply[size+1]=0;h->clients[i].reply_size=size+1;}free(encoded);}if(!h->clients[i].reply)close_client=true;
     memmove(h->clients[i].input,h->clients[i].input+count,h->clients[i].used-count);h->clients[i].used-=count;
    }else if(h->clients[i].used>=8193){h->clients[i].refusal="request_byte_limit";h->clients[i].used=0;}
   }
  }
  if(!close_client&&h->clients[i].reply){ssize_t n=write(h->clients[i].fd,h->clients[i].reply+h->clients[i].sent,h->clients[i].reply_size-h->clients[i].sent);if(n<0&&errno!=EAGAIN&&errno!=EWOULDBLOCK)close_client=true;else if(n>0){h->clients[i].sent+=(size_t)n;if(h->clients[i].sent==h->clients[i].reply_size){free(h->clients[i].reply);h->clients[i].reply=NULL;h->clients[i].sent=h->clients[i].reply_size=0;}}}
  if(close_client){close(h->clients[i].fd);h->clients[i].fd=-1;free(h->clients[i].reply);h->clients[i].reply=NULL;h->clients[i].used=0;h->clients[i].refusal=NULL;}
 }
 pump(h);
}

/* Byte lengths, rather than C-string prefixes, own native stdin framing.
 * Invalid/oversized frames drain incrementally; a fragment never blocks pump. */
typedef struct SceneInputFrame {char bytes[8193];size_t used;const char* refusal;} SceneInputFrame;
static void input_frame_dispatch(Host* h,SceneInputFrame* frame){
 cJSON* q=NULL;
 if(!frame->refusal){frame->bytes[frame->used]=0;q=ball_scene_json_parse(frame->bytes);}
 cJSON* reply=frame->refusal?error(frame->refusal):q?dispatch(h,q):error("strict_request_json");
 cJSON_Delete(q);print(reply);frame->used=0;frame->refusal=NULL;
}
static void input_frame_bytes(Host* h,SceneInputFrame* frame,const unsigned char* bytes,size_t count){
 for(size_t i=0;i<count;++i){
  if(bytes[i]=='\n'){input_frame_dispatch(h,frame);pump(h);continue;}
  if(frame->refusal)continue;
  if(!bytes[i]){frame->refusal="strict_request_json";continue;}
  if(frame->used==sizeof(frame->bytes)-1){frame->refusal="request_byte_limit";continue;}
  frame->bytes[frame->used++]=(char)bytes[i];
 }
}

int ball_scene_host_stdio(BallSceneControlHost* h){
 if(!h)return 1;
 int stdin_flags=fcntl(STDIN_FILENO,F_GETFL);
 if(stdin_flags<0||fcntl(STDIN_FILENO,F_SETFL,stdin_flags|O_NONBLOCK)){
  print(error("stdin_nonblocking_admission"));return 1;
 }
 SceneInputFrame frame={0};unsigned char bytes[4096];
 for(;;){
  pump(h);
  fd_set readset;FD_ZERO(&readset);FD_SET(STDIN_FILENO,&readset);
  struct timeval wait={h->job_running?0:1,0};int ready=select(STDIN_FILENO+1,&readset,NULL,NULL,&wait);
  if(ready<0){if(errno==EINTR)continue;break;}
  if(!ready)continue;
  ssize_t count=read(STDIN_FILENO,bytes,sizeof(bytes));
  if(count<0){if(errno==EINTR||errno==EAGAIN||errno==EWOULDBLOCK)continue;break;}
  if(!count){if(frame.used||frame.refusal)input_frame_dispatch(h,&frame);break;}
  input_frame_bytes(h,&frame,bytes,(size_t)count);
 }
 (void)fcntl(STDIN_FILENO,F_SETFL,stdin_flags);
 ball_scene_host_shutdown(h);
 return 0;
}
int ball_collision_scene_dispatch(int argc,char** argv){
 if(argc==2&&!strcmp(argv[1],"--family-capabilities")){cJSON* j=cJSON_CreateObject();cJSON_AddBoolToObject(j,"ok",true);cJSON_AddItemToObject(j,"catalog_routes",ball_simulation_capability_matrix());print(j);return 0;}
 if(argc>=2&&!strcmp(argv[1],"--collision-family-owner")){
  if(argc!=5){print(error("usage_family_owner_profile_private_output_inspect_or_control"));return 2;}
  bool control=!strcmp(argv[4],"control");if(!control&&strcmp(argv[4],"inspect")){print(error("control_policy"));return 2;}
  BallCollisionFamilyOwner* owner=ball_collision_family_create(argv[2]);if(!owner){print(error("family_admission"));return 1;}
  BallSceneControlHost* host=ball_family_host_create(owner,argv[3],false,control);
  if(!host){ball_collision_family_destroy(owner);print(error("host_admission"));return 1;}
  int result=ball_scene_host_stdio(host);ball_scene_host_destroy(host);ball_collision_family_destroy(owner);return result;
 }
 if(argc==3&&!strcmp(argv[1],"--scene-fixture")){cJSON* j=ball_collision_scene_fixture(argv[2]);if(!j){print(error(ball_collision_scene_owner_error()));return 1;}print(j);return 0;}
 if(argc==4&&!strcmp(argv[1],"--scene-compile")){cJSON* j=compile(argv[2],argv[3]);bool ok=cJSON_IsTrue(get(j,"ok"));print(j);return ok?0:1;}
 if(argc<2||strcmp(argv[1],"--collision-scene-owner"))return -1;
 if(argc!=6){print(error("usage_scene_owner_resource_runtime_output_inspect_or_control"));return 2;}
 Host h={0};h.output_root=argv[4];h.control=!strcmp(argv[5],"control");if(!h.control&&strcmp(argv[5],"inspect")){print(error("control_policy"));return 2;}
 h.owner=ball_collision_scene_owner_create(argv[2],argv[3]);if(!h.owner){print(error(ball_collision_scene_owner_error()));return 1;}
 unsigned char random[16];int fd=open("/dev/urandom",O_RDONLY);if(fd<0||read(fd,random,16)!=16){if(fd>=0)close(fd);ball_collision_scene_owner_destroy(h.owner);return 1;}close(fd);for(unsigned i=0;i<16;++i)snprintf(h.instance+i*2,3,"%02x",random[i]);
 int result=ball_scene_host_stdio(&h);
 for(unsigned i=0;i<h.receipt_count;++i)cJSON_Delete(h.receipts[i].reply);
 ball_collision_scene_owner_destroy(h.owner);return result;
}
