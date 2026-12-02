#define _DARWIN_C_SOURCE
#define _GNU_SOURCE
#include "interop/rigid_scene_uniform_asset.h"
#include "interop/rigid_scene_exact_asset.h"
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
#include "interop/rigid_scene_uniform_reference.h"
typedef struct Profile { const char *parent, *calibration; double scale; } Profile;
static const Profile profiles[] = {
  {"l_bracket_v1", "uniform_bracket_055_v1", .55},
  {"channel", "uniform_channel_085_v1", .85},
  {"channel", "uniform_channel_052_v1", .52}
};
/* The IEEE scale bits are explicit in the calibration token, not inferred from
 * geometry. V2 always starts from the immutable unit reference, never a derived
 * asset. Existing V1 profiles retain their original reconstruction. */
static bool dynamic_profile(const char *parent,double scale,Profile *out,char token[32]) {
 if(!isfinite(scale)||scale<.001||scale>16)return false;
 char kind=!strcmp(parent,"l_bracket_v1")?'b':!strcmp(parent,"channel")?'c':!strcmp(parent,"wrench")?'w':0;
 if(!kind)return false;uint64_t bits;memcpy(&bits,&scale,sizeof(bits));
 snprintf(token,32,"u2%c_%016llx",kind,(unsigned long long)bits);
 *out=(Profile){kind=='b'?"l_bracket_v1":kind=='c'?"channel":"wrench",token,scale};return true;
}
static bool calibration_profile(const char *token,Profile *out,char canonical[32]) {
 unsigned long long bits;char kind,tail;
 if(strlen(token)!=20||sscanf(token,"u2%c_%16llx%c",&kind,&bits,&tail)!=2)return false;
 double scale;uint64_t raw=(uint64_t)bits;memcpy(&scale,&raw,sizeof(scale));
 const char *parent=kind=='b'?"l_bracket_v1":kind=='c'?"channel":kind=='w'?"wrench":"";
 return dynamic_profile(parent,scale,out,canonical)&&!strcmp(token,canonical);
}
static bool fail(char *e,size_t n,const char *s){if(e&&n)snprintf(e,n,"%s",s);return false;}
static bool token(const char *s){size_t n=strlen(s);return n&&n<=48&&strspn(s,"abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-")==n;}
static const char *str(const cJSON *j,const char *k){const cJSON *v=cJSON_GetObjectItemCaseSensitive(j,k);return cJSON_IsString(v)?v->valuestring:"";}
static void path(char p[2048],const char *root,const char *name){snprintf(p,2048,"%s/%s",root,name);}
static char *read_file(const char *p,size_t *n){
 int fd=open(p,O_RDONLY|O_NOFOLLOW);struct stat st;if(fd<0)return NULL;
 if(fstat(fd,&st)||!S_ISREG(st.st_mode)||st.st_size<1||st.st_size>BALL_RIGID_SCENE_ASSET_BYTES){close(fd);return NULL;}
 char *b=malloc((size_t)st.st_size+1);size_t z=0;while(b&&z<(size_t)st.st_size){ssize_t k=read(fd,b+z,(size_t)st.st_size-z);if(k<=0)break;z+=(size_t)k;}
 char extra;bool ok=b&&z==(size_t)st.st_size&&read(fd,&extra,1)==0;close(fd);if(!ok){free(b);return NULL;}b[z]=0;*n=z;return b;
}
static bool write_file(const char *p,const char *s,size_t n){
 int fd=open(p,O_WRONLY|O_CREAT|O_EXCL,0600);if(fd<0)return false;size_t z=0;
 while(z<n){ssize_t k=write(fd,s+z,n-z);if(k<=0)break;z+=(size_t)k;}bool ok=z==n&&!fsync(fd);if(close(fd))ok=false;return ok;
}
static bool write_json(const char *p,cJSON *j){char *s=cJSON_PrintUnformatted(j);bool ok=s&&write_file(p,s,strlen(s));free(s);return ok;}
static void clean(const char *root){
 const char *names[]={"source.stl","visible.json","collision.bcr3d","collision.bcr3d.tmp","inspection.json","hull_control.bcr3d","proxy.obj","hull_control.obj","parent.stl","parent.bcr3d","request.json"};char p[2048];
 for(size_t i=0;i<sizeof(names)/sizeof(*names);i++){path(p,root,names[i]);unlink(p);}rmdir(root);
}
static bool near(double a,double b){return isfinite(a)&&isfinite(b)&&fabs(a-b)<=1e-10*(1+fabs(b));}
static BallCollisionVec3 mul(BallCollisionVec3 v,double s){return (BallCollisionVec3){v.x*s,v.y*s,v.z*s};}
static void scale_part(BallCollisionConvexAsset3D *p,double s){
 for(size_t i=0;i<p->vertex_count;i++)p->local_vertices[i]=mul(p->local_vertices[i],s);
 p->local_centroid_m=mul(p->local_centroid_m,s);p->local_aabb.min_m=mul(p->local_aabb.min_m,s);p->local_aabb.max_m=mul(p->local_aabb.max_m,s);p->volume_m3*=s*s*s;
 for(int i=0;i<3;i++)for(int j=0;j<3;j++)p->unit_mass_inertia_center_m2.m[i][j]*=s*s;
}
/* Reconstruct from embedded pinned parent bytes, never a mutable filesystem parent.
 * Every reader repeats this derivation and compares source/visible/collision bytes. */
static bool derive(const char *root,const char *id,const Profile *profile,char *e,size_t n){
 char ref[]="/private/tmp/ball-uniform-parent-XXXXXX",p[2048],parent_root[2048],request_path[2048];
 if(!mkdtemp(ref))return fail(e,n,"uniform_parent_stage");
 BallRigidSceneAsset *parent=calloc(1,sizeof(*parent)),*derived=calloc(1,sizeof(*derived));bool bracket=!strcmp(profile->parent,"l_bracket_v1");
 bool wrench=!strcmp(profile->parent,"wrench"),v2=!strncmp(profile->calibration,"u2",2);
 const char *parent_artifact=wrench?uniform_wrench_artifact:v2?uniform_channel_exact_artifact:uniform_channel_artifact;
 const char *source=bracket?uniform_bracket_stl:wrench?uniform_wrench_stl:uniform_channel_stl;char source_hash[65],artifact_hash[65];core_scene_compile_sha256(source,strlen(source),source_hash);
 path(p,ref,"parent.stl");bool ok=parent&&derived&&write_file(p,source,strlen(source));cJSON *request=cJSON_CreateObject();
 cJSON_AddStringToObject(request,"schema",bracket?"ball_rigid_exact_asset_request_v1":"ball_rigid_decomposition_request_v1");cJSON_AddStringToObject(request,"asset_id",profile->parent);cJSON_AddStringToObject(request,"source_path",p);cJSON_AddStringToObject(request,"units","meter");cJSON_AddNumberToObject(request,"scale",1);
 if(bracket){cJSON_AddStringToObject(request,"method","exact_reference");cJSON_AddStringToObject(request,"reference","l_bracket_v1");cJSON_AddStringToObject(request,"basis","right_handed_z_up");}
 else{path(p,ref,"parent.bcr3d");ok=ok&&write_file(p,parent_artifact,strlen(parent_artifact));core_scene_compile_sha256(parent_artifact,strlen(parent_artifact),artifact_hash);cJSON_AddStringToObject(request,"artifact_path",p);cJSON_AddStringToObject(request,"artifact_sha256",artifact_hash);cJSON_AddStringToObject(request,"source_sha256",source_hash);cJSON_AddStringToObject(request,"artifact_basis","right_handed_z_up");}
 path(request_path,ref,"request.json");path(parent_root,ref,"asset");ok=ok&&write_json(request_path,request);cJSON_Delete(request);
 if(ok)ok=bracket?ball_rigid_scene_exact_prepare(request_path,parent_root,e,n):ball_rigid_scene_decomposition_prepare(request_path,parent_root,e,n);
 if(ok)ok=ball_rigid_scene_asset_load(parent_root,profile->parent,parent,e,n);
 const double s=profile->scale;
 path(p,root,"source.stl");FILE *f=ok?fopen(p,"wx"):NULL;ok=ok&&f;
 if(f){ok=fprintf(f,"solid uniform_source\n")>0;
  for(size_t i=0;ok&&i<parent->visible.triangle_count;i++){
   const CoreMeshAssetRuntimeTriangle *t=&parent->visible.triangles[i];size_t indices[]={t->a,t->b,t->c};
   ok=fprintf(f,"facet normal 0 0 0\nouter loop\n")>0;
   for(int k=0;ok&&k<3;k++){const CoreObjectVec3 v=parent->visible.vertices[indices[k]].position;ok=fprintf(f,"vertex %.17g %.17g %.17g\n",v.x*s,v.y*s,v.z*s)>0;}
   ok=ok&&fprintf(f,"endloop\nendfacet\n")>0;
  }ok=ok&&fprintf(f,"endsolid uniform_source\n")>0;if(fclose(f))ok=false;
 }
 if(ok)ok=ball_rigid_scene_asset_import_source(root,id,derived,e,n);
 BallCollisionMeshSource3D mesh;BallCollisionMeshSource3DFailure failure;BallCollisionPolyhedronMass3D mass={0};
 if(ok)ok=ball_collision_mesh_source_3d_from_runtime_document_for_decomposition(&derived->visible,&mesh,&failure)&&mesh.connected_component_count==1&&ball_collision_polyhedron_mass_3d_compute(&mesh,1,&mass);
 BallCollisionPrincipalFrame3D frame={0};
 if(ok){frame=parent->frame;frame.source_center_m=mul(frame.source_center_m,s);frame.unit_mass_moments_m2=mul(frame.unit_mass_moments_m2,s*s);
  const BallCollisionPolyhedronMass3D *old=&parent->exact->source_unit_mass;
  ok=near(mass.volume_m3,old->volume_m3*s*s*s)&&near(mass.signed_volume_m3,old->signed_volume_m3*s*s*s)&&near(mass.density_kg_m3,old->density_kg_m3/(s*s*s));
  for(int i=0;i<3;i++){ok=ok&&near((&mass.center_of_mass_m.x)[i],(&frame.source_center_m.x)[i]);for(int j=0;j<3;j++)ok=ok&&near(mass.inertia_center_kg_m2.m[i][j],old->inertia_center_kg_m2.m[i][j]*s*s);}
 }
 if(ok){
  for(size_t i=0;i<parent->compound.child_count;i++){BallCollisionCompoundChild3D *c=&parent->compound.children[i];scale_part((BallCollisionConvexAsset3D*)c->asset,s);c->local_position_m=mul(c->local_position_m,s);}
  BallCollisionCompoundAsset3D compound={0};BallCollisionCompoundAsset3DFailure cf;
  ok=ball_collision_compound_asset_3d_build(id,parent->compound.children,parent->compound.child_count,true,&compound,&cf);
  if(ok){compound.volumes_non_overlapping=false;compound.mass_properties_from_source_solid=true;compound.total_volume_m3=mass.volume_m3;compound.local_center_of_mass_m=(BallCollisionVec3){0};compound.unit_mass_inertia_center_m2=(BallCollisionMat3D){.m={{frame.unit_mass_moments_m2.x,0,0},{0,frame.unit_mass_moments_m2.y,0},{0,0,frame.unit_mass_moments_m2.z}}};
   BallCollisionRepresentationArtifactMetadata3D m=parent->exact->metadata;strcpy(m.calibration_id,profile->calibration);strcpy(m.source_asset_id,derived->metadata.source_id);strcpy(m.source_sha256,derived->metadata.source_sha256);
   /* Original parent source identity stays in the artifact; the profile fixes
    * parent artifact and scale as part of this compiler's immutable source. */
   strcpy(m.manifest_sha256,source_hash);char engine_prefix[17];memcpy(engine_prefix,BALL_RIGID_SCENE_ENGINE_SHA256,16);engine_prefix[16]=0;m.compiler_source_hash=strtoull(engine_prefix,NULL,16);uint64_t scale_bits;memcpy(&scale_bits,&s,sizeof(scale_bits));m.compiler_settings_hash=parent->exact->metadata.geometry_hash^(v2?scale_bits:(uint64_t)llround(s*100));m.geometry_hash=ball_collision_representation_geometry_hash_3d(&compound);m.compiler_output_hash=m.geometry_hash;m.body_hash=ball_collision_representation_body_hash_3d(&mass,&frame);
   path(p,root,"collision.bcr3d");ok=ball_collision_representation_artifact_3d_write(p,&m,&mass,&frame,&compound);path(p,root,"visible.json");ok=ok&&core_mesh_asset_runtime_document_save_file(&derived->visible,p).code==CORE_OK;
   cJSON *report=cJSON_CreateObject();cJSON_AddStringToObject(report,"schema","ball_rigid_uniform_asset_v1");cJSON_AddStringToObject(report,"parent",profile->parent);cJSON_AddStringToObject(report,"parent_source_sha256",source_hash);cJSON_AddStringToObject(report,"parent_collision_sha256",parent->metadata.collision_sha256);cJSON_AddStringToObject(report,"source_sha256",derived->metadata.source_sha256);cJSON_AddNumberToObject(report,"uniform_scale",s);cJSON_AddNumberToObject(report,"child_count",compound.child_count);cJSON_AddNumberToObject(report,"volume_m3",mass.volume_m3);cJSON_AddBoolToObject(report,"source_mass_recomputed",true);path(p,root,"inspection.json");ok=ok&&write_json(p,report);cJSON_Delete(report);
  }ball_collision_compound_asset_3d_free(&compound);
 }
 if(parent){ball_rigid_scene_asset_free(parent);free(parent);}if(derived){ball_rigid_scene_asset_free(derived);free(derived);}clean(parent_root);clean(ref);
 return ok||fail(e,n,"uniform_source_geometry_mass_or_write");
}
bool ball_rigid_scene_uniform_load(const char *root,const char *id,BallRigidSceneAsset *out,char *e,size_t n){
 char p[2048];path(p,root,"collision.bcr3d");size_t z=0;char *raw=read_file(p,&z);const Profile *profile=NULL;Profile dynamic;char canonical[32];
 /* Select only a fixed profile before calling the bounded artifact reader. The
  * comparison below rejects even self-consistently rehashed altered payloads. */
 for(size_t i=0;raw&&i<3;i++){char tag[100];snprintf(tag,sizeof(tag),"\ncalibration %s\n",profiles[i].calibration);if(strstr(raw,tag))profile=&profiles[i];}if(!profile&&raw){const char *tag=strstr(raw,"\ncalibration ");char name[32];if(tag&&sscanf(tag,"\ncalibration %31s",name)==1&&calibration_profile(name,&dynamic,canonical))profile=&dynamic;}free(raw);
 if(!profile||!token(id))return fail(e,n,"uniform_profile_or_id");
 char expected[]="/private/tmp/ball-uniform-verify-XXXXXX";if(!mkdtemp(expected))return fail(e,n,"uniform_verify_stage");
 bool ok=derive(expected,id,profile,e,n);const char *names[]={"source.stl","visible.json","collision.bcr3d"};
 for(int i=0;ok&&i<3;i++){size_t a=0,b=0;path(p,root,names[i]);char *x=read_file(p,&a);path(p,expected,names[i]);char *y=read_file(p,&b);ok=x&&y&&a==b&&!memcmp(x,y,a);free(x);free(y);}
 if(ok)ok=ball_rigid_scene_asset_import_source(expected,id,out,e,n);
 if(ok){out->exact=calloc(1,sizeof(*out->exact));path(p,expected,"collision.bcr3d");ok=out->exact&&ball_collision_representation_artifact_3d_read(p,out->exact);}
 if(ok){out->compound=out->exact->owned.compound;memset(&out->exact->owned.compound,0,sizeof(out->exact->owned.compound));out->frame=out->exact->source_frame;out->metadata.shape=CORE_SCENE_RIGID_CONVEX_COMPOUND;out->metadata.child_count=(uint32_t)out->compound.child_count;memcpy(out->metadata.source_center_m,&out->frame.source_center_m,3*sizeof(double));memcpy(out->metadata.principal_to_source,out->frame.principal_to_source.m,9*sizeof(double));memcpy(out->metadata.inertia_per_kg,&out->frame.unit_mass_moments_m2,3*sizeof(double));
  for(int i=1;i<3;i++){path(p,root,names[i]);raw=read_file(p,&z);if(!raw){ok=false;break;}core_scene_compile_sha256(raw,z,i==1?out->metadata.mesh_sha256:out->metadata.collision_sha256);free(raw);}
  if(ok&&strcmp(profile->parent,"l_bracket_v1"))ok=ball_rigid_scene_source_regions_scaled(out,profile->scale,out->exact->metadata.manifest_sha256,e,n);
 }
 clean(expected);return ok||fail(e,n,"uniform_source_visible_collision_mismatch");
}
bool ball_rigid_scene_uniform_prepare(const char *request,const char *dest,char *e,size_t n){
 size_t z=0;char *raw=read_file(request,&z);cJSON *j=raw?cJSON_ParseWithLengthOpts(raw,z+1,NULL,1):NULL;free(raw);
 const char *keys[]={"schema","parent","scale","asset_id"};size_t count=0;bool ok=cJSON_IsObject(j);
 for(const cJSON *v=ok?j->child:NULL;v;v=v->next){size_t k=0;while(k<4&&strcmp(v->string,keys[k]))k++;if(k==4)ok=false;for(const cJSON *u=j->child;u!=v;u=u->next)if(!strcmp(u->string,v->string))ok=false;count++;}
 const cJSON *s=cJSON_GetObjectItemCaseSensitive(j,"scale");const Profile *profile=NULL;Profile dynamic;char canonical[32];
 for(size_t i=0;cJSON_IsNumber(s)&&i<3;i++)if(!strcmp(str(j,"parent"),profiles[i].parent)&&s->valuedouble==profiles[i].scale)profile=&profiles[i];
 bool v2=!strcmp(str(j,"schema"),"ball_rigid_uniform_request_v2");
 if(v2&&cJSON_IsNumber(s)&&dynamic_profile(str(j,"parent"),s->valuedouble,&dynamic,canonical))profile=&dynamic;
 ok=ok&&count==4&&(v2||!strcmp(str(j,"schema"),"ball_rigid_uniform_request_v1"))&&token(str(j,"asset_id"))&&profile&&strlen(dest)<900;
 if(!ok){cJSON_Delete(j);return fail(e,n,"uniform_request:curated_parent_and_supported_uniform_scale_required");}
 struct stat st;if(!lstat(dest,&st)){cJSON_Delete(j);return fail(e,n,"occupied_asset_output");}
 char stage[1100];snprintf(stage,sizeof(stage),"%s.uniform-XXXXXX",dest);if(!mkdtemp(stage)){cJSON_Delete(j);return fail(e,n,"uniform_stage");}
 ok=derive(stage,str(j,"asset_id"),profile,e,n);BallRigidSceneAsset *check=calloc(1,sizeof(*check));ok=ok&&check&&ball_rigid_scene_uniform_load(stage,str(j,"asset_id"),check,e,n);if(check){ball_rigid_scene_asset_free(check);free(check);}cJSON_Delete(j);
 if(ok){
#ifdef __APPLE__
 ok=renamex_np(stage,dest,RENAME_EXCL)==0;
#elif defined(__linux__)
 ok=syscall(SYS_renameat2,AT_FDCWD,stage,AT_FDCWD,dest,1)==0;
#else
 ok=false;
#endif
 }if(!ok)clean(stage);return ok||fail(e,n,"uniform_preparation_or_publication");
}
