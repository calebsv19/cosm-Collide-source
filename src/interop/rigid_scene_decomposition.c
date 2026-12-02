#define _DARWIN_C_SOURCE
#define _GNU_SOURCE
#include "interop/rigid_scene_decomposition.h"
#include "interop/rigid_scene_decomposition_gate.h"
#include "core_scene_compile.h"
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#ifdef __linux__
#include <sys/syscall.h>
#endif
static bool fail(char *e,size_t n,const char *s){if(e&&n)snprintf(e,n,"%s",s);return false;}
static bool token(const char *s){size_t n=strlen(s);return n&&n<=48&&strspn(s,"abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-")==n;}
static bool digest(const char *s){return strlen(s)==64&&strspn(s,"0123456789abcdef")==64;}
static const char *str(const cJSON *j,const char *k){const cJSON *v=cJSON_GetObjectItemCaseSensitive(j,k);return cJSON_IsString(v)?v->valuestring:"";}
static void path(char p[2048],const char *root,const char *name){snprintf(p,2048,"%s/%s",root,name);}
static char *read_bytes(const char *p,size_t *n){
 int fd=open(p,O_RDONLY|O_NOFOLLOW);struct stat st;if(fd<0)return NULL;
 if(fstat(fd,&st)||!S_ISREG(st.st_mode)||st.st_size<1||st.st_size>BALL_RIGID_SCENE_ASSET_BYTES){close(fd);return NULL;}
 char *b=malloc((size_t)st.st_size+1);size_t done=0;
 while(b&&done<(size_t)st.st_size){ssize_t got=read(fd,b+done,(size_t)st.st_size-done);if(got<=0)break;done+=(size_t)got;}
 char extra;bool ok=b&&done==(size_t)st.st_size&&read(fd,&extra,1)==0;close(fd);if(!ok){free(b);return NULL;}b[done]=0;*n=done;return b;
}
static bool write_bytes(const char *p,const char *b,size_t n){int fd=open(p,O_WRONLY|O_CREAT|O_EXCL,0600);if(fd<0)return false;size_t done=0;while(done<n){ssize_t got=write(fd,b+done,n-done);if(got<=0)break;done+=(size_t)got;}bool ok=done==n&&!fsync(fd);if(close(fd))ok=false;return ok;}
static void clean(const char *root){const char *names[]={"source.stl","visible.json","collision.bcr3d","collision.bcr3d.tmp","input.bcr3d","inspection.json"};char p[2048];for(size_t i=0;i<6;i++){path(p,root,names[i]);unlink(p);}rmdir(root);}
/* Bound allocation declarations before entering the existing offline reader. */
static bool bounded(const char *raw,size_t n){
 if(memchr(raw,0,n))return false;size_t parts=0;bool count=false;
 const char *p=raw;while(*p){const char *end=strchr(p,'\n');size_t z=end?(size_t)(end-p):strlen(p);if(z>1023)return false;char line[1024];memcpy(line,p,z);line[z]=0;
 if(!strncmp(line,"compound ",9)){char id[64];size_t c;if(count||sscanf(line,"compound %63s %zu",id,&c)!=2||c<2||c>BALL_RIGID_SCENE_MAX_CHILDREN)return false;count=true;}
 if(!strncmp(line,"part ",5)){char id[64],child[64];size_t v,f;if(sscanf(line,"part %63s %63s %zu %zu",child,id,&v,&f)!=4||v<4||v>64||f<4||f>128||++parts>BALL_RIGID_SCENE_MAX_CHILDREN)return false;}
 p+=z+(end?1:0);
 }return count&&parts>=2;
}
static bool near(double a,double b){return isfinite(a)&&isfinite(b)&&fabs(a-b)<=1e-9*(1+fabs(b));}
/* Independent source-solid check: overlapping hull volumes never set inertia. */
static bool source_body(BallRigidSceneAsset *s,BallCollisionRepresentationArtifact3D *a){
 BallCollisionMeshSource3D mesh;BallCollisionMeshSource3DFailure mf;BallCollisionPolyhedronMass3D mass;
 if(!ball_collision_mesh_source_3d_from_runtime_document_for_decomposition(&s->visible,&mesh,&mf)||mesh.connected_component_count!=1||!ball_collision_polyhedron_mass_3d_compute(&mesh,1,&mass)||!ball_collision_principal_frame_3d_validate(&a->source_frame))return false;
 if(!near(mass.volume_m3,a->source_unit_mass.volume_m3)||!near(mass.signed_volume_m3,a->source_unit_mass.signed_volume_m3)||!near(a->source_unit_mass.mass_kg,1)||!near(mass.density_kg_m3,a->source_unit_mass.density_kg_m3))return false;
 double *center=&mass.center_of_mass_m.x,*ac=&a->source_unit_mass.center_of_mass_m.x,*fc=&a->source_frame.source_center_m.x,*mom=&a->source_frame.unit_mass_moments_m2.x;
 for(int i=0;i<3;i++){
  if(!near(center[i],ac[i])||!near(center[i],fc[i]))return false;
  for(int j=0;j<3;j++){double expected=0;for(int k=0;k<3;k++)expected+=a->source_frame.principal_to_source.m[i][k]*mom[k]*a->source_frame.principal_to_source.m[j][k];
   if(!near(mass.inertia_center_kg_m2.m[i][j],a->source_unit_mass.inertia_center_kg_m2.m[i][j])||!near(expected,mass.inertia_center_kg_m2.m[i][j]))return false;}
 }return true;
}
static void y_up_to_source(BallCollisionRepresentationArtifact3D *a){
 /* Native source Z-up -> legacy Y-up is (x,z,-y); inverse is (x,-z,y).
  * Child geometry stays in the unchanged principal frame. */
 BallCollisionMat3D q={.m={{1,0,0},{0,0,-1},{0,1,0}}},old=a->source_unit_mass.inertia_center_kg_m2,b=a->source_frame.principal_to_source;BallCollisionMat3D t={0},basis={0};
 BallCollisionVec3 c=a->source_frame.source_center_m;a->source_frame.source_center_m=(BallCollisionVec3){c.x,-c.z,c.y};
 c=a->source_unit_mass.center_of_mass_m;a->source_unit_mass.center_of_mass_m=(BallCollisionVec3){c.x,-c.z,c.y};
 for(int i=0;i<3;i++)for(int j=0;j<3;j++){for(int k=0;k<3;k++)basis.m[i][j]+=q.m[i][k]*b.m[k][j];for(int k=0;k<3;k++)for(int l=0;l<3;l++)t.m[i][j]+=q.m[i][k]*old.m[k][l]*q.m[j][l];}
 a->source_unit_mass.inertia_center_kg_m2=t;a->source_frame.principal_to_source=basis;
}
static bool visible_matches(const char *root,const BallRigidSceneAsset *a){
 char p[2048];path(p,root,"visible.json");CoreMeshAssetRuntimeDocument v;core_mesh_asset_runtime_document_init(&v);
 bool ok=core_mesh_asset_runtime_document_load_file(p,&v).code==CORE_OK&&!strcmp(v.contract.asset_id,a->metadata.mesh_id)&&!strcmp(v.contract.source_asset_id,a->metadata.source_id)&&v.vertex_count==a->visible.vertex_count&&v.triangle_count==a->visible.triangle_count;
 ok=ok&&v.contract.asset_type==a->visible.contract.asset_type&&v.contract.topology_closed_volume==a->visible.contract.topology_closed_volume&&v.contract.topology_manifold_expected==a->visible.contract.topology_manifold_expected&&!memcmp(&v.contract.pivot,&a->visible.contract.pivot,sizeof(CoreMeshAssetFrame3))&&!memcmp(&v.contract.local_bounds,&a->visible.contract.local_bounds,sizeof(CoreMeshAssetBounds3));
 for(size_t i=0;ok&&i<v.vertex_count;i++)ok=!memcmp(&v.vertices[i].position,&a->visible.vertices[i].position,sizeof(CoreObjectVec3));
 for(size_t i=0;ok&&i<v.triangle_count;i++)ok=v.triangles[i].a==a->visible.triangles[i].a&&v.triangles[i].b==a->visible.triangles[i].b&&v.triangles[i].c==a->visible.triangles[i].c;
 core_mesh_asset_runtime_document_free(&v);return ok;
}
bool ball_rigid_scene_decomposition_load(const char *root,const char *id,BallRigidSceneAsset *out,char *e,size_t n){
 char p[2048];path(p,root,"collision.bcr3d");size_t z=0;char *raw=read_bytes(p,&z);bool ok=raw&&bounded(raw,z);free(raw);
 if(!ok)return fail(e,n,"decomposition_capacity_or_framing");
 if(!ball_rigid_scene_asset_import_source(root,id,out,e,n))return false;
 out->exact=calloc(1,sizeof(*out->exact));BallCollisionRepresentationArtifact3D *a=out->exact;
 ok=a&&ball_collision_representation_artifact_3d_read(p,a)&&!strcmp(a->metadata.calibration_id,"native_decomposition_v1")&&!strcmp(a->metadata.source_sha256,out->metadata.source_sha256)&&!strcmp(a->metadata.source_asset_id,out->metadata.source_id)&&!strcmp(a->metadata.status,"accepted")&&!strcmp(a->metadata.role_id,"compiler_output")&&(a->metadata.capabilities&17)==17&&digest(a->metadata.manifest_sha256)&&a->metadata.compiler_source_hash&&a->metadata.compiler_settings_hash&&a->metadata.compiler_output_hash&&source_body(out,a)&&visible_matches(root,out);
 if(!ok)return fail(e,n,"decomposition_source_visible_mass_or_provenance_mismatch");
 out->compound=a->owned.compound;memset(&a->owned.compound,0,sizeof(a->owned.compound));out->frame=a->source_frame;
 out->metadata.shape=CORE_SCENE_RIGID_CONVEX_COMPOUND;out->metadata.child_count=(uint32_t)out->compound.child_count;
 memcpy(out->metadata.source_center_m,&out->frame.source_center_m,3*sizeof(double));memcpy(out->metadata.principal_to_source,out->frame.principal_to_source.m,9*sizeof(double));memcpy(out->metadata.inertia_per_kg,&out->frame.unit_mass_moments_m2,3*sizeof(double));
 const char *files[]={"visible.json","collision.bcr3d"};char *hashes[]={out->metadata.mesh_sha256,out->metadata.collision_sha256};
 for(int i=0;i<2;i++){path(p,root,files[i]);raw=read_bytes(p,&z);if(!raw)return fail(e,n,"decomposition_payload");core_scene_compile_sha256(raw,z,hashes[i]);free(raw);}return ball_rigid_scene_source_regions(out,e,n);
}
bool ball_rigid_scene_decomposition_prepare(const char *request,const char *dest,char *e,size_t n){
 fail(e,n,"decomposition_preparation_or_publication");
 size_t z=0;char *raw=read_bytes(request,&z);cJSON *j=raw?cJSON_ParseWithLengthOpts(raw,z+1,NULL,1):NULL;free(raw);
 const char *keys[]={"schema","asset_id","source_path","artifact_path","source_sha256","artifact_sha256","artifact_basis","units","scale"};size_t fields=0;bool ok=cJSON_IsObject(j);
 for(const cJSON *v=cJSON_IsObject(j)?j->child:NULL;v;v=v->next){size_t k=0;while(k<9&&strcmp(v->string,keys[k]))k++;if(k==9)ok=false;for(const cJSON *p=j->child;p!=v;p=p->next)if(!strcmp(p->string,v->string))ok=false;fields++;}
 const cJSON *scale=cJSON_GetObjectItemCaseSensitive(j,"scale");const char *id=str(j,"asset_id"),*basis=str(j,"artifact_basis");
 ok=ok&&fields==9&&!strcmp(str(j,"schema"),"ball_rigid_decomposition_request_v1")&&token(id)&&digest(str(j,"source_sha256"))&&digest(str(j,"artifact_sha256"))&&!strcmp(str(j,"units"),"meter")&&cJSON_IsNumber(scale)&&scale->valuedouble==1&&(!strcmp(basis,"right_handed_y_up")||!strcmp(basis,"right_handed_z_up"))&&strlen(dest)<900&&strlen(request)<900;
 if(!ok){cJSON_Delete(j);return fail(e,n,"decomposition_request:explicit_digest_basis_meter_scale1_required");}
 struct stat st;if(!lstat(dest,&st)){cJSON_Delete(j);return fail(e,n,"occupied_asset_output");}
 char stage[1100];snprintf(stage,sizeof(stage),"%s.decomposition-XXXXXX",dest);if(!mkdtemp(stage)){cJSON_Delete(j);return fail(e,n,"decomposition_stage");}
 BallRigidSceneAsset *s=calloc(1,sizeof(*s));BallCollisionRepresentationArtifact3D *a=calloc(1,sizeof(*a));char p[2048],input[2048],parent[1024];snprintf(parent,sizeof(parent),"%s",request);char *slash=strrchr(parent,'/');if(slash)*slash=0;else strcpy(parent,".");
 const char *keys_in[]={"source_path","artifact_path"},*files[]={"source.stl","input.bcr3d"},*pins[]={"source_sha256","artifact_sha256"};
 ok=s&&a;
 for(int i=0;ok&&i<2;i++){const char *src=str(j,keys_in[i]);ok=*src&&strlen(src)<900;if(!ok)break;if(*src=='/')snprintf(input,sizeof(input),"%s",src);else snprintf(input,sizeof(input),"%s/%s",parent,src);raw=read_bytes(input,&z);char hash[65]={0};if(raw)core_scene_compile_sha256(raw,z,hash);path(p,stage,files[i]);ok=raw&&!strcmp(hash,str(j,pins[i]))&&(i==0||bounded(raw,z))&&write_bytes(p,raw,z);free(raw);}
 if(!ok)fail(e,n,"decomposition_input_digest_file_or_capacity");
 if(ok){path(p,stage,"input.bcr3d");ok=ball_rigid_scene_asset_import_source(stage,id,s,e,n)&&ball_collision_representation_artifact_3d_read(p,a);if(!ok)fail(e,n,"decomposition_artifact_or_source");}
 if(ok){ok=!strcmp(a->metadata.source_sha256,s->metadata.source_sha256)&&!strcmp(a->metadata.status,"accepted")&&!strcmp(a->metadata.role_id,"compiler_output")&&(a->metadata.capabilities&17)==17&&digest(a->metadata.manifest_sha256)&&a->metadata.compiler_source_hash&&a->metadata.compiler_settings_hash&&a->metadata.compiler_output_hash;
  if(!strcmp(basis,"right_handed_y_up"))y_up_to_source(a);ok=ok&&source_body(s,a);if(!ok)fail(e,n,"decomposition_source_body_basis_or_provenance");}
 if(ok){/* Preserve producer identities; manifest pin now binds the exact input artifact. */
  strcpy(a->metadata.manifest_sha256,str(j,"artifact_sha256"));strcpy(a->metadata.calibration_id,"native_decomposition_v1");strcpy(a->metadata.source_asset_id,s->metadata.source_id);a->metadata.body_hash=ball_collision_representation_body_hash_3d(&a->source_unit_mass,&a->source_frame);
  path(p,stage,"collision.bcr3d");ok=ball_collision_representation_artifact_3d_write(p,&a->metadata,&a->source_unit_mass,&a->source_frame,&a->owned.compound);path(p,stage,"visible.json");ok=ok&&core_mesh_asset_runtime_document_save_file(&s->visible,p).code==CORE_OK;
  cJSON *report=cJSON_Duplicate(j,1);cJSON_AddNumberToObject(report,"child_count",a->owned.part_count);cJSON_AddStringToObject(report,"native_basis","right_handed_z_up");char *text=cJSON_PrintUnformatted(report);path(p,stage,"inspection.json");ok=ok&&text&&write_bytes(p,text,strlen(text));free(text);cJSON_Delete(report);
  BallRigidSceneAsset *check=calloc(1,sizeof(*check));ok=ok&&check&&ball_rigid_scene_decomposition_load(stage,id,check,e,n);if(check){ball_rigid_scene_asset_free(check);free(check);}
 }
 if(ok){path(p,stage,"input.bcr3d");unlink(p);
#ifdef __APPLE__
  ok=renamex_np(stage,dest,RENAME_EXCL)==0;
#elif defined(__linux__)
  ok=syscall(SYS_renameat2,AT_FDCWD,stage,AT_FDCWD,dest,1)==0;
#else
  ok=false;
#endif
  if(!ok)fail(e,n,"decomposition_publication_refused");
 }
 if(!ok)clean(stage);if(s){ball_rigid_scene_asset_free(s);free(s);}if(a){ball_collision_representation_artifact_3d_free(a);free(a);}cJSON_Delete(j);return ok;
}
