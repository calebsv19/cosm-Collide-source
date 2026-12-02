#include "physics/collision3d/collision_source_capacity_3d.h"
#define _DARWIN_C_SOURCE
#define _GNU_SOURCE
#include "interop/rigid_scene_accepted_asset.h"
#include "core_mesh_compile.h"
#include "core_scene_compile.h"
#include "physics/collision3d/collision_vhacd_sidecar_3d.h"
#include "physics/collision3d/collision_polytope_closest_point_3d.h"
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
static bool fail(char *e,size_t n,const char *why){if(e&&n)snprintf(e,n,"%s",why);return false;}
static const char *text(const cJSON *j,const char *k){const cJSON *v=cJSON_GetObjectItemCaseSensitive(j,k);return cJSON_IsString(v)?v->valuestring:"";}
static bool token(const char *s){size_t n=strlen(s);return n&&n<=48&&strspn(s,"abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-")==n;}
static bool digest(const char *s){return strlen(s)==64&&strspn(s,"0123456789abcdef")==64;}
static bool fields(const cJSON *j,const char **keys,size_t count){
 if(!cJSON_IsObject(j))return false;size_t actual=0;
 for(const cJSON *v=j->child;v;v=v->next){size_t k=0;while(k<count&&strcmp(v->string,keys[k]))k++;if(k==count)return false;for(const cJSON *p=j->child;p!=v;p=p->next)if(!strcmp(p->string,v->string))return false;actual++;}
 return actual==count;
}
static void path(char out[2048],const char *root,const char *name){snprintf(out,2048,"%s/%s",root,name);}
static char *read_bytes(const char *p,size_t *n){
 int fd=open(p,O_RDONLY|O_NOFOLLOW);struct stat st;if(fd<0)return NULL;
 if(fstat(fd,&st)||!S_ISREG(st.st_mode)||st.st_size<1||st.st_size>BALL_RIGID_SCENE_ACCEPTED_BYTES){close(fd);return NULL;}
 char *b=malloc((size_t)st.st_size+1);size_t done=0;
 while(b&&done<(size_t)st.st_size){ssize_t got=read(fd,b+done,(size_t)st.st_size-done);if(got<=0)break;done+=(size_t)got;}
 char extra;bool ok=b&&done==(size_t)st.st_size&&read(fd,&extra,1)==0;close(fd);if(!ok){free(b);return NULL;}b[done]=0;*n=done;return b;
}
static bool write_new(const char *p,const char *b,size_t n){int fd=open(p,O_WRONLY|O_CREAT|O_EXCL,0600);if(fd<0)return false;size_t done=0;while(done<n){ssize_t got=write(fd,b+done,n-done);if(got<=0)break;done+=(size_t)got;}bool ok=done==n&&!fsync(fd);if(close(fd))ok=false;return ok;}
static void clean(const char *root){const char *names[]={"source.stl","authoring.json","collision.bcd3","visible.json","accepted-vhacd.json"};char p[2048];for(size_t i=0;i<5;i++){path(p,root,names[i]);unlink(p);}rmdir(root);}
static bool copy_pin(const char *input,const char *output,const char *expected){size_t n=0;char *raw=read_bytes(input,&n),hash[65]={0};if(raw)core_scene_compile_sha256(raw,n,hash);bool ok=raw&&!strcmp(hash,expected)&&write_new(output,raw,n);free(raw);return ok;}
/* Bound offline sidecar allocation declarations before its strict reader. */
static bool collision_capacity(const char *file){
 size_t n=0;char *raw=read_bytes(file,&n);if(!raw)return false;
 bool ok=!memchr(raw,0,n)&&(!strncmp(raw,"ball_collision_vhacd_v4\n",24)||!strncmp(raw,"ball_collision_vhacd_v5\n",24));size_t parts=0,declared=0;bool meta=false;
 for(char *p=raw;ok&&*p;){char *end=strchr(p,'\n');size_t z=end?(size_t)(end-p):strlen(p);if(z>4095){ok=false;break;}char line[4096];memcpy(line,p,z);line[z]=0;
  if(!strncmp(line,"meta ",5)){
   if(meta){ok=false;break;}meta=true;char *save=NULL,*word=strtok_r(line," ",&save);size_t index=0;
   while(word){
    if(index==11||index==18){char *tail=NULL;unsigned long long value=strtoull(word,&tail,10);if(!*word||*tail||*word=='-'||!value||(index==11&&(value<2||value>BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN))||(index==18&&value>BALL_COLLISION_SOURCE_PROFILE_MAX_TRIANGLES)){ok=false;break;}if(index==11)declared=(size_t)value;}
    word=strtok_r(NULL," ",&save);index++;
   }
   if(index!=24)ok=false;
  }else if(!strncmp(line,"part ",5)){
   char child[64],id[64];size_t vertices=0,faces=0;
   if(sscanf(line,"part %63s %63s %zu %zu",child,id,&vertices,&faces)!=4||vertices<4||vertices>128||faces<4||faces>256||++parts>BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN)ok=false;
  }
  p+=z+(end?1:0);
 }
 free(raw);return ok&&meta&&parts==declared;
}
static bool near(double a,double b){return isfinite(a)&&isfinite(b)&&fabs(a-b)<=1e-9*(1+fabs(b));}
static CoreObjectVec3 y_up(CoreObjectVec3 v){return (CoreObjectVec3){v.x,v.z,-v.y};}
static bool source_identity(const BallCollisionMeshSource3D *s,const BallCollisionVhacdAsset3D *a){
 double *p=malloc(3*s->vertex_count*sizeof(double));uint32_t *t=malloc(3*s->triangle_count*sizeof(uint32_t));if(!p||!t){free(p);free(t);return false;}
 for(size_t i=0;i<s->vertex_count;i++){p[3*i]=s->vertices[i].position.x;p[3*i+1]=s->vertices[i].position.y;p[3*i+2]=s->vertices[i].position.z;}
 for(size_t i=0;i<s->triangle_count;i++){t[3*i]=(uint32_t)s->triangles[i].a;t[3*i+1]=(uint32_t)s->triangles[i].b;t[3*i+2]=(uint32_t)s->triangles[i].c;}
 BallCollisionVhacdInput3D input={p,s->vertex_count,t,s->triangle_count};uint64_t hash=0,settings=0;BallCollisionVhacdFailure3D f;
 bool ok=ball_collision_vhacd_identity_3d(&input,&a->config.backend,&hash,&settings,&f)&&hash==a->source_hash;free(p);free(t);return ok;
}
static bool source_vertices(const BallCollisionMeshSource3D *s,const BallCollisionVhacdAsset3D *a){
 if(!a->config.source_patch_candidate)return true;
 for(size_t i=0;i<s->vertex_count;i++){CoreObjectVec3 v=s->vertices[i].position;BallCollisionVec3 p={v.x,v.y,v.z};double best=INFINITY;
  for(size_t j=0;j<a->part_count;j++){
   const BallCollisionConvexAsset3D *part=&a->parts[j];double maximum=-INFINITY;
   for(size_t k=0;k<part->face_count;k++){
    const BallCollisionConvexAssetFace3D *face=&part->faces[k];
    maximum=fmax(maximum,ball_collision_geometry_vec3_dot(face->outward_normal,ball_collision_geometry_vec3_sub(p,part->local_vertices[face->vertex_indices[0]])));
   }
   if(maximum<=1e-9){best=0;break;}
   BallGjkShape3D shape=ball_gjk_shape_3d_convex_asset(part,(BallCollisionVec3){0,0,0},(BallCollisionQuat3D){1,0,0,0});BallPolytopeClosestPointResult3D q;
   if(ball_polytope_closest_point_3d(&shape,p,&q))best=fmin(best,q.distance_m);
  }
  if(best+1e-8>.001)return false;
 }return true;
}
static bool same_visible(const char *root,const CoreMeshAssetRuntimeDocument *a){
 char p[2048];path(p,root,"visible.json");CoreMeshAssetRuntimeDocument v;core_mesh_asset_runtime_document_init(&v);bool ok=core_mesh_asset_runtime_document_load_file(p,&v).code==CORE_OK&&v.vertex_count==a->vertex_count&&v.triangle_count==a->triangle_count&&!strcmp(v.contract.asset_id,a->contract.asset_id)&&!strcmp(v.contract.source_asset_id,a->contract.source_asset_id);
 ok=ok&&!memcmp(&v.contract.pivot,&a->contract.pivot,sizeof(v.contract.pivot))&&!memcmp(&v.contract.local_bounds,&a->contract.local_bounds,sizeof(v.contract.local_bounds))&&v.contract.topology_closed_volume==a->contract.topology_closed_volume&&v.contract.topology_manifold_expected==a->contract.topology_manifold_expected;
 for(size_t i=0;ok&&i<v.vertex_count;i++)ok=!memcmp(&v.vertices[i].position,&a->vertices[i].position,sizeof(CoreObjectVec3));
 for(size_t i=0;ok&&i<v.triangle_count;i++)ok=v.triangles[i].a==a->triangles[i].a&&v.triangles[i].b==a->triangles[i].b&&v.triangles[i].c==a->triangles[i].c;
 core_mesh_asset_runtime_document_free(&v);return ok;
}
static bool source_capacity(const char *root){
 char p[2048];path(p,root,"source.stl");size_t n=0;char *raw=read_bytes(p,&n);if(!raw)return false;
 uint32_t facets=0;bool binary=false;
 if(n>=84){const unsigned char *u=(const unsigned char*)raw;facets=(uint32_t)u[80]|(uint32_t)u[81]<<8|(uint32_t)u[82]<<16|(uint32_t)u[83]<<24;binary=n==84u+(uint64_t)facets*50u;}
 if(!binary){facets=0;if(memchr(raw,0,n)){free(raw);return false;}for(size_t i=0;i+6<n;i++)if(!memcmp(raw+i,"facet ",6))facets++;}
 free(raw);return facets>0&&facets<=BALL_COLLISION_SOURCE_PROFILE_MAX_TRIANGLES;
}
/* Private staged inputs only. Recompute original intake, source identity, mass,
 * original vertex fitting and all four continuous bounds before exposing a body. */
static bool derive(const char *root,const char *id,BallRigidSceneAsset *out,char *e,size_t n){
 if(!source_capacity(root))return fail(e,n,"accepted_source_framing_or_capacity");
 char p[2048];CoreMeshAssetAuthoringDocument author;core_mesh_asset_authoring_document_init(&author);path(p,root,"authoring.json");
 bool ok=core_mesh_asset_authoring_document_load_file(p,&author).code==CORE_OK&&author.has_imported_mesh_source&&!strcmp(author.imported_mesh_source.source_uri,"source.stl")&&author.imported_mesh_source.source_format==CORE_MESH_ASSET_IMPORTED_MESH_SOURCE_FORMAT_STL;
 if(ok){snprintf(out->metadata.id,64,"%s",id);snprintf(out->metadata.source_id,64,"%s_source",id);snprintf(out->metadata.mesh_id,64,"%s_mesh",id);core_mesh_asset_runtime_document_init(&out->visible);ok=core_mesh_compile_imported_mesh_to_runtime_document(&author,root,out->metadata.mesh_id,&out->visible).code==CORE_OK;}
 core_mesh_asset_authoring_document_free(&author);
 if(!ok)return fail(e,n,"accepted_source_authoring_or_compile");
 snprintf(out->metadata.source_id,64,"%s",out->visible.contract.source_asset_id);
 if(out->visible.vertex_count>BALL_COLLISION_SOURCE_PROFILE_MAX_VERTICES||out->visible.triangle_count>BALL_COLLISION_SOURCE_PROFILE_MAX_TRIANGLES)return fail(e,n,"accepted_source_capacity");
 CoreMeshAssetRuntimeDocument normalized=out->visible;normalized.vertices=malloc(normalized.vertex_count*sizeof(*normalized.vertices));if(!normalized.vertices)return fail(e,n,"accepted_source_allocation");
 memcpy(normalized.vertices,out->visible.vertices,normalized.vertex_count*sizeof(*normalized.vertices));for(size_t i=0;i<normalized.vertex_count;i++)normalized.vertices[i].position=y_up(normalized.vertices[i].position);
 normalized.contract.pivot.origin=y_up(normalized.contract.pivot.origin);
 normalized.contract.pivot.axis_u=y_up(normalized.contract.pivot.axis_u);
 normalized.contract.pivot.axis_v=y_up(normalized.contract.pivot.axis_v);
 normalized.contract.pivot.normal=y_up(normalized.contract.pivot.normal);
 CoreMeshAssetBounds3 bounds={.min={INFINITY,INFINITY,INFINITY},.max={-INFINITY,-INFINITY,-INFINITY}};
 for(size_t i=0;i<normalized.vertex_count;i++){
  CoreObjectVec3 v=normalized.vertices[i].position;normalized.vertices[i].normal=y_up(normalized.vertices[i].normal);
  bounds.min.x=fmin(bounds.min.x,v.x);bounds.min.y=fmin(bounds.min.y,v.y);bounds.min.z=fmin(bounds.min.z,v.z);
  bounds.max.x=fmax(bounds.max.x,v.x);bounds.max.y=fmax(bounds.max.y,v.y);bounds.max.z=fmax(bounds.max.z,v.z);
 }
 normalized.contract.local_bounds=bounds;
 BallCollisionMeshSource3D source;BallCollisionMeshSource3DFailure f;BallCollisionPolyhedronMass3D mass;
 ok=ball_collision_mesh_source_3d_from_runtime_document_for_decomposition(&normalized,&source,&f);
 if(!ok){free(normalized.vertices);return fail(e,n,ball_collision_mesh_source_3d_failure_name(f));}
 if(source.connected_component_count!=1){free(normalized.vertices);return fail(e,n,"accepted_source_components");}
 out->accepted=calloc(1,sizeof(*out->accepted));path(p,root,"collision.bcd3");
 ok=out->accepted&&collision_capacity(p)&&ball_collision_vhacd_sidecar_3d_read(p,out->accepted);
 const char *reason="accepted_sidecar_read";
 if(ok){reason="accepted_sidecar_physical_gate";ok=ball_collision_vhacd_asset_3d_owned_geometry_passes(out->accepted)&&out->accepted->provenance.source_triangle_count==source.triangle_count;}
 if(ok){reason="accepted_source_identity";ok=source_identity(&source,out->accepted);}
 if(ok){reason="accepted_source_mass";ok=ball_collision_polyhedron_mass_3d_compute(&source,1,&mass);}
 BallCollisionVhacdAsset3D *a=out->accepted;
 if(ok){reason="accepted_source_mass_match";ok=near(mass.volume_m3,a->source_volume_m3);double *c=&mass.center_of_mass_m.x,*b=&a->source_center_of_mass_m.x;for(size_t i=0;i<3;i++){ok=ok&&near(c[i],b[i]);for(size_t j=0;j<3;j++)ok=ok&&near(mass.inertia_center_kg_m2.m[i][j],a->source_unit_mass_inertia_center_m2.m[i][j]);}}
 if(ok){reason="accepted_original_vertices";ok=source_vertices(&source,a);}
 BallOwnedQuality3D measured={0};
 if(ok){reason="accepted_continuous_geometry";ok=ball_collision_owned_quality_3d_measure(&source,a->parts,a->part_count,.05,&measured)&&ball_collision_owned_quality_3d_passes(&measured,mass.volume_m3);}
 free(normalized.vertices);
 if(!ok)return fail(e,n,reason);
 /* The sidecar's principal child coordinates remain unchanged. Convert the
  * source frame from producer Y-up back to native scene Z-up exactly once. */
 out->frame=a->principal_frame;BallCollisionVec3 c=out->frame.source_center_m;out->frame.source_center_m=(BallCollisionVec3){c.x,-c.z,c.y};BallCollisionMat3D b=out->frame.principal_to_source;
 for(int j=0;j<3;j++){out->frame.principal_to_source.m[0][j]=b.m[0][j];out->frame.principal_to_source.m[1][j]=-b.m[2][j];out->frame.principal_to_source.m[2][j]=b.m[1][j];}
 if(!ball_collision_principal_frame_3d_validate(&out->frame))return fail(e,n,"accepted_source_frame");
 out->compound=a->compound;memset(&a->compound,0,sizeof(a->compound));out->metadata.shape=CORE_SCENE_RIGID_CONVEX_COMPOUND;out->metadata.child_count=(uint32_t)out->compound.child_count;
 memcpy(out->metadata.source_center_m,&out->frame.source_center_m,3*sizeof(double));memcpy(out->metadata.principal_to_source,out->frame.principal_to_source.m,9*sizeof(double));memcpy(out->metadata.inertia_per_kg,&out->frame.unit_mass_moments_m2,3*sizeof(double));return true;
}
static bool publish(const char *stage,const char *dest){
#ifdef __APPLE__
 return renamex_np(stage,dest,RENAME_EXCL)==0;
#elif defined(__linux__)
 return syscall(SYS_renameat2,AT_FDCWD,stage,AT_FDCWD,dest,1)==0;
#else
 (void)stage;(void)dest;return false;
#endif
}
bool ball_rigid_scene_accepted_load(const char *root,const char *id,BallRigidSceneAsset *out,char *e,size_t n){
 const char *keys[]={"schema","asset_id","source_sha256","authoring_sha256","collision_sha256","visible_sha256"};char p[2048];size_t z=0;path(p,root,"accepted-vhacd.json");char *raw=read_bytes(p,&z);cJSON *j=raw?cJSON_ParseWithLengthOpts(raw,z+1,NULL,1):NULL;free(raw);
 bool ok=token(id)&&fields(j,keys,6)&&!strcmp(text(j,"schema"),"ball_accepted_vhacd_scene_v1")&&!strcmp(text(j,"asset_id"),id);for(size_t i=2;ok&&i<6;i++)ok=digest(text(j,keys[i]));
 if(!ok){cJSON_Delete(j);return fail(e,n,"accepted_manifest");}
 char stage[]="/private/tmp/ball-accepted-scene-XXXXXX";if(!mkdtemp(stage)){cJSON_Delete(j);return fail(e,n,"accepted_stage");}
 const char *names[]={"source.stl","authoring.json","collision.bcd3","visible.json"};char dst[2048];for(size_t i=0;ok&&i<4;i++){path(p,root,names[i]);path(dst,stage,names[i]);ok=copy_pin(p,dst,text(j,keys[i+2]));}
 if(!ok)fail(e,n,"accepted_input_digest_or_bytes");
 if(ok){ok=derive(stage,id,out,e,n);if(ok&&!same_visible(stage,&out->visible))ok=fail(e,n,"accepted_visible_mismatch");}
 if(ok){strcpy(out->metadata.source_sha256,text(j,"source_sha256"));strcpy(out->metadata.mesh_sha256,text(j,"visible_sha256"));strcpy(out->metadata.collision_sha256,text(j,"collision_sha256"));}
 else if(e&&n&&!e[0])fail(e,n,"accepted_visible");
 clean(stage);cJSON_Delete(j);return ok;
}
bool ball_rigid_scene_accepted_prepare(const char *request,const char *dest,char *e,size_t n){
 const char *keys[]={"schema","asset_id","source_path","authoring_path","collision_path","source_sha256","authoring_sha256","collision_sha256"};size_t z=0;char *raw=read_bytes(request,&z);cJSON *j=raw?cJSON_ParseWithLengthOpts(raw,z+1,NULL,1):NULL;free(raw);
 bool ok=fields(j,keys,8)&&!strcmp(text(j,"schema"),"ball_accepted_vhacd_request_v1")&&token(text(j,"asset_id"))&&strlen(dest)<900&&strlen(request)<900;
 for(size_t i=5;ok&&i<8;i++)ok=digest(text(j,keys[i]));
 if(!ok){cJSON_Delete(j);return fail(e,n,"accepted_request");}
 struct stat st;if(!lstat(dest,&st)){cJSON_Delete(j);return fail(e,n,"occupied_asset_output");}
 char stage[1100];snprintf(stage,sizeof(stage),"%s.accepted-XXXXXX",dest);if(!mkdtemp(stage)){cJSON_Delete(j);return fail(e,n,"accepted_stage");}
 const char *names[]={"source.stl","authoring.json","collision.bcd3"};char p[2048],input[2048],parent[1024];snprintf(parent,sizeof(parent),"%s",request);char *slash=strrchr(parent,'/');if(slash)*slash=0;else strcpy(parent,".");
 for(size_t i=0;ok&&i<3;i++){const char *src=text(j,keys[i+2]);ok=*src&&strlen(src)<900;if(!ok)break;if(*src=='/')snprintf(input,sizeof(input),"%s",src);else snprintf(input,sizeof(input),"%s/%s",parent,src);path(p,stage,names[i]);ok=copy_pin(input,p,text(j,keys[i+5]));}
 if(!ok)fail(e,n,"accepted_input_digest_or_bytes");BallRigidSceneAsset *a=calloc(1,sizeof(*a));
 if(ok)ok=a&&derive(stage,text(j,"asset_id"),a,e,n);
 if(ok){path(p,stage,"visible.json");ok=core_mesh_asset_runtime_document_save_file(&a->visible,p).code==CORE_OK;
  char hash[65]={0};raw=ok?read_bytes(p,&z):NULL;if(raw)core_scene_compile_sha256(raw,z,hash);free(raw);ok=ok&&*hash;
  cJSON *manifest=cJSON_CreateObject();cJSON_AddStringToObject(manifest,"schema","ball_accepted_vhacd_scene_v1");cJSON_AddStringToObject(manifest,"asset_id",text(j,"asset_id"));for(size_t i=5;i<8;i++)cJSON_AddStringToObject(manifest,keys[i],text(j,keys[i]));cJSON_AddStringToObject(manifest,"visible_sha256",hash);char *encoded=cJSON_PrintUnformatted(manifest);path(p,stage,"accepted-vhacd.json");ok=ok&&encoded&&write_new(p,encoded,strlen(encoded));free(encoded);cJSON_Delete(manifest);
 }
 if(ok&&!publish(stage,dest))ok=fail(e,n,"accepted_publication_refused");if(!ok)clean(stage);if(a){ball_rigid_scene_asset_free(a);free(a);}cJSON_Delete(j);return ok;
}
