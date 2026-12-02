#include "physics/collision3d/collision_representation_artifact_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t hu64(uint64_t h,uint64_t v){for(unsigned i=0;i<8;++i){h^=(unsigned char)(v>>(8*i));h*=UINT64_C(1099511628211);}return h;}
static uint64_t hd(uint64_t h,double v){uint64_t b;memcpy(&b,&v,sizeof(b));return hu64(h,b);}
static uint64_t hv(uint64_t h,BallCollisionVec3 v){return hd(hd(hd(h,v.x),v.y),v.z);}
static uint64_t hm(uint64_t h,BallCollisionMat3D m){for(int r=0;r<3;++r)for(int c=0;c<3;++c)h=hd(h,m.m[r][c]);return h;}

uint64_t ball_collision_representation_geometry_hash_3d(const BallCollisionCompoundAsset3D*c){
    if(!c)return 0;uint64_t h=UINT64_C(1469598103934665603);h=hu64(h,c->child_count);
    for(size_t i=0;i<c->child_count;++i){const BallCollisionCompoundChild3D*x=&c->children[i];const BallCollisionConvexAsset3D*p=x->asset;h=hu64(h,p->vertex_count);for(size_t j=0;j<p->vertex_count;++j)h=hv(h,p->local_vertices[j]);h=hv(h,x->local_position_m);h=hd(h,x->local_orientation.w);h=hd(h,x->local_orientation.x);h=hd(h,x->local_orientation.y);h=hd(h,x->local_orientation.z);}return h;
}

uint64_t ball_collision_representation_body_hash_3d(const BallCollisionPolyhedronMass3D*m,const BallCollisionPrincipalFrame3D*f){
    if(!m||!f)return 0;uint64_t h=UINT64_C(1469598103934665603);h=hd(h,m->volume_m3);h=hd(h,m->mass_kg);h=hv(h,m->center_of_mass_m);h=hm(h,m->inertia_center_kg_m2);h=hv(h,f->source_center_m);h=hm(h,f->principal_to_source);return hv(h,f->unit_mass_moments_m2);
}

static void owned_init(BallCollisionRepresentationArtifactOwnedCompound3D*o){memset(o,0,sizeof(*o));ball_collision_compound_asset_3d_init(&o->compound);for(size_t i=0;i<BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN;++i)ball_collision_convex_asset_3d_init(&o->parts[i]);}
void ball_collision_representation_artifact_3d_init(BallCollisionRepresentationArtifact3D*a){if(!a)return;memset(a,0,sizeof(*a));owned_init(&a->owned);}
void ball_collision_representation_artifact_3d_free(BallCollisionRepresentationArtifact3D*a){if(!a)return;ball_collision_compound_asset_3d_free(&a->owned.compound);for(size_t i=0;i<a->owned.part_count;++i)ball_collision_convex_asset_3d_free(&a->owned.parts[i]);ball_collision_representation_artifact_3d_init(a);}

static bool wm(FILE*f,const char*n,BallCollisionMat3D m){return fprintf(f,"%s %a %a %a %a %a %a %a %a %a\n",n,m.m[0][0],m.m[0][1],m.m[0][2],m.m[1][0],m.m[1][1],m.m[1][2],m.m[2][0],m.m[2][1],m.m[2][2])>0;}
static bool wv(FILE*f,const char*n,BallCollisionVec3 v){return fprintf(f,"%s %a %a %a\n",n,v.x,v.y,v.z)>0;}

bool ball_collision_representation_artifact_3d_write(const char*path,const BallCollisionRepresentationArtifactMetadata3D*m,const BallCollisionPolyhedronMass3D*mass,const BallCollisionPrincipalFrame3D*frame,const BallCollisionCompoundAsset3D*c){
    if(!path||!m||!mass||!frame||!c||!ball_collision_compound_asset_3d_validate(c)||m->geometry_hash!=ball_collision_representation_geometry_hash_3d(c)||m->body_hash!=ball_collision_representation_body_hash_3d(mass,frame))return false;
    char tmp[1200];if(snprintf(tmp,sizeof(tmp),"%s.tmp",path)>=(int)sizeof(tmp))return false;FILE*f=fopen(tmp,"wb");if(!f)return false;
    bool ok=fprintf(f,"%s\nmanifest_sha256 %s\ncalibration %s\nsource %s %s\nrole %s\nstatus %s\ncapabilities %u\nidentity %016llx %016llx %016llx\nhashes %016llx %016llx\ncompound %s %zu\n",BALL_COLLISION_REPRESENTATION_ARTIFACT_3D_SCHEMA,m->manifest_sha256,m->calibration_id,m->source_asset_id,m->source_sha256,m->role_id,m->status,m->capabilities,(unsigned long long)m->compiler_source_hash,(unsigned long long)m->compiler_settings_hash,(unsigned long long)m->compiler_output_hash,(unsigned long long)m->geometry_hash,(unsigned long long)m->body_hash,c->asset_id,c->child_count)>0;
    ok=ok&&fprintf(f,"source_mass %a %a %a %a\n",mass->volume_m3,mass->mass_kg,mass->density_kg_m3,mass->signed_volume_m3)>0&&wv(f,"source_com",mass->center_of_mass_m)&&wm(f,"source_inertia",mass->inertia_center_kg_m2)&&wv(f,"frame_center",frame->source_center_m)&&wm(f,"frame_matrix",frame->principal_to_source)&&wv(f,"frame_moments",frame->unit_mass_moments_m2);
    for(size_t i=0;ok&&i<c->child_count;++i){const BallCollisionCompoundChild3D*x=&c->children[i];const BallCollisionConvexAsset3D*p=x->asset;ok=fprintf(f,"part %s %s %zu %zu %a %a %a %a %a %a %a\n",x->child_id,p->asset_id,p->vertex_count,p->face_count,x->local_position_m.x,x->local_position_m.y,x->local_position_m.z,x->local_orientation.w,x->local_orientation.x,x->local_orientation.y,x->local_orientation.z)>0;for(size_t j=0;ok&&j<p->vertex_count;++j)ok=fprintf(f,"v %a %a %a\n",p->local_vertices[j].x,p->local_vertices[j].y,p->local_vertices[j].z)>0;for(size_t j=0;ok&&j<p->face_count;++j)ok=fprintf(f,"f %zu %zu %zu\n",p->faces[j].vertex_indices[0],p->faces[j].vertex_indices[1],p->faces[j].vertex_indices[2])>0;}
    ok=ok&&fprintf(f,"end\n")>0;if(fclose(f)!=0)ok=false;if(!ok||rename(tmp,path)!=0){remove(tmp);return false;}return true;
}

static bool rm(FILE*f,const char*n,BallCollisionMat3D*m){char t[32];return fscanf(f," %31s %la %la %la %la %la %la %la %la %la",t,&m->m[0][0],&m->m[0][1],&m->m[0][2],&m->m[1][0],&m->m[1][1],&m->m[1][2],&m->m[2][0],&m->m[2][1],&m->m[2][2])==10&&!strcmp(t,n);}
static bool rv(FILE*f,const char*n,BallCollisionVec3*v){char t[32];return fscanf(f," %31s %la %la %la",t,&v->x,&v->y,&v->z)==4&&!strcmp(t,n);}

static bool read_part(FILE*f,BallCollisionConvexAsset3D*p,BallCollisionCompoundChild3D*x){
    char t[16],part_id[64];size_t nv,nf;if(fscanf(f," %15s %63s %63s %zu %zu %la %la %la %la %la %la %la",t,x->child_id,part_id,&nv,&nf,&x->local_position_m.x,&x->local_position_m.y,&x->local_position_m.z,&x->local_orientation.w,&x->local_orientation.x,&x->local_orientation.y,&x->local_orientation.z)!=12||strcmp(t,"part")||nv<4||nf<4)return false;
    CoreMeshAssetRuntimeVertex*vs=calloc(nv,sizeof(*vs));CoreMeshAssetRuntimeTriangle*fs=calloc(nf,sizeof(*fs));if(!vs||!fs){free(vs);free(fs);return false;}BallCollisionVec3 lo={INFINITY,INFINITY,INFINITY},hi={-INFINITY,-INFINITY,-INFINITY};bool ok=true;
    for(size_t i=0;ok&&i<nv;++i){ok=fscanf(f," %15s %la %la %la",t,&vs[i].position.x,&vs[i].position.y,&vs[i].position.z)==4&&!strcmp(t,"v");lo.x=fmin(lo.x,vs[i].position.x);lo.y=fmin(lo.y,vs[i].position.y);lo.z=fmin(lo.z,vs[i].position.z);hi.x=fmax(hi.x,vs[i].position.x);hi.y=fmax(hi.y,vs[i].position.y);hi.z=fmax(hi.z,vs[i].position.z);}
    for(size_t i=0;ok&&i<nf;++i){ok=fscanf(f," %15s %zu %zu %zu",t,&fs[i].a,&fs[i].b,&fs[i].c)==4&&!strcmp(t,"f");strcpy(fs[i].surface_group_id,"installed");}
    CoreMeshAssetRuntimeDocument d={0};strncpy(d.contract.asset_id,part_id,sizeof(d.contract.asset_id)-1);d.contract.asset_type=CORE_MESH_ASSET_TYPE_SOLID_MESH;d.contract.vertex_count=d.vertex_count=nv;d.contract.triangle_count=d.triangle_count=nf;d.contract.local_bounds=(CoreMeshAssetBounds3){.min={lo.x,lo.y,lo.z},.max={hi.x,hi.y,hi.z}};d.vertices=vs;d.triangles=fs;BallCollisionMeshSource3D s;BallCollisionMeshSource3DFailure sf;BallCollisionConvexAsset3DFailure pf;ok=ok&&ball_collision_mesh_source_3d_from_runtime_document(&d,&s,&sf)&&ball_collision_convex_asset_3d_from_mesh_source(&s,p,&pf);free(vs);free(fs);if(ok)x->asset=p;return ok;
}

bool ball_collision_representation_artifact_3d_read(const char*path,BallCollisionRepresentationArtifact3D*out){
    if(!path||!out)return false;FILE*f=fopen(path,"rb");if(!f)return false;BallCollisionRepresentationArtifact3D a;ball_collision_representation_artifact_3d_init(&a);char magic[64],t[32],compound_id[64];unsigned long long sh=0,th=0,oh=0,gh=0,bh=0;size_t count=0;
    bool ok=fscanf(f," %63s",magic)==1&&!strcmp(magic,BALL_COLLISION_REPRESENTATION_ARTIFACT_3D_SCHEMA)&&fscanf(f," %31s %64s",t,a.metadata.manifest_sha256)==2&&!strcmp(t,"manifest_sha256")&&fscanf(f," %31s %31s",t,a.metadata.calibration_id)==2&&!strcmp(t,"calibration")&&fscanf(f," %31s %63s %64s",t,a.metadata.source_asset_id,a.metadata.source_sha256)==3&&!strcmp(t,"source")&&fscanf(f," %31s %31s",t,a.metadata.role_id)==2&&!strcmp(t,"role")&&fscanf(f," %31s %15s",t,a.metadata.status)==2&&!strcmp(t,"status")&&fscanf(f," %31s %u",t,&a.metadata.capabilities)==2&&!strcmp(t,"capabilities")&&fscanf(f," %31s %llx %llx %llx",t,&sh,&th,&oh)==4&&!strcmp(t,"identity")&&fscanf(f," %31s %llx %llx",t,&gh,&bh)==3&&!strcmp(t,"hashes")&&fscanf(f," %31s %63s %zu",t,compound_id,&count)==3&&!strcmp(t,"compound")&&count>0&&count<=BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN;
    a.metadata.compiler_source_hash=sh;a.metadata.compiler_settings_hash=th;a.metadata.compiler_output_hash=oh;a.metadata.geometry_hash=gh;a.metadata.body_hash=bh;
    ok=ok&&fscanf(f," %31s %la %la %la %la",t,&a.source_unit_mass.volume_m3,&a.source_unit_mass.mass_kg,&a.source_unit_mass.density_kg_m3,&a.source_unit_mass.signed_volume_m3)==5&&!strcmp(t,"source_mass")&&rv(f,"source_com",&a.source_unit_mass.center_of_mass_m)&&rm(f,"source_inertia",&a.source_unit_mass.inertia_center_kg_m2)&&rv(f,"frame_center",&a.source_frame.source_center_m)&&rm(f,"frame_matrix",&a.source_frame.principal_to_source)&&rv(f,"frame_moments",&a.source_frame.unit_mass_moments_m2);
    BallCollisionCompoundChild3D children[BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN]={0};a.owned.part_count=count;for(size_t i=0;ok&&i<count;++i)ok=read_part(f,&a.owned.parts[i],&children[i]);ok=ok&&fscanf(f," %31s",t)==1&&!strcmp(t,"end")&&fscanf(f," %31s",t)==EOF;
    BallCollisionCompoundAsset3DFailure failure;if(ok)ok=ball_collision_compound_asset_3d_build(compound_id,children,count,true,&a.owned.compound,&failure);if(ok){a.owned.compound.volumes_non_overlapping=false;a.owned.compound.mass_properties_from_source_solid=true;a.owned.compound.total_volume_m3=a.source_unit_mass.volume_m3;a.owned.compound.local_center_of_mass_m=(BallCollisionVec3){0,0,0};a.owned.compound.unit_mass_inertia_center_m2=(BallCollisionMat3D){.m={{a.source_frame.unit_mass_moments_m2.x,0,0},{0,a.source_frame.unit_mass_moments_m2.y,0},{0,0,a.source_frame.unit_mass_moments_m2.z}}};a.owned.principal_frame=a.source_frame;ok=ball_collision_compound_asset_3d_validate(&a.owned.compound)&&a.metadata.geometry_hash==ball_collision_representation_geometry_hash_3d(&a.owned.compound)&&a.metadata.body_hash==ball_collision_representation_body_hash_3d(&a.source_unit_mass,&a.source_frame);}
    fclose(f);if(!ok){ball_collision_representation_artifact_3d_free(&a);return false;}ball_collision_representation_artifact_3d_free(out);*out=a;for(size_t i=0;i<count;++i)out->owned.compound.children[i].asset=&out->owned.parts[i];return true;
}
