#include "physics/collision3d/collision_representation_installed_3d.h"

#include "physics/collision3d/collision_representation_digest_3d.h"
#include "physics/collision3d/collision_representation_manifest_3d.h"

#include <stdio.h>
#include <string.h>

typedef struct InstalledRecord3D {
    BallCollisionRepresentationArtifactMetadata3D metadata;
    char artifact_path[256];
    char artifact_sha256[65];
    size_t child_count;
    char child_ids[BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN][64];
} InstalledRecord3D;

static bool join(char*out,size_t n,const char*root,const char*relative){if(!out||!root||!relative)return false;int w=snprintf(out,n,"%s/%s",root,relative);return w>0&&(size_t)w<n;}
static bool fail(BallCollisionRepresentationInstalledFailure3D*f,BallCollisionRepresentationInstalledFailure3D v){if(f)*f=v;return false;}

static bool same_metadata(const InstalledRecord3D*r,const BallCollisionRepresentationArtifact3D*a){const BallCollisionRepresentationArtifactMetadata3D*m=&r->metadata,*x=&a->metadata;return !strcmp(m->manifest_sha256,x->manifest_sha256)&&!strcmp(m->calibration_id,x->calibration_id)&&!strcmp(m->source_asset_id,x->source_asset_id)&&!strcmp(m->source_sha256,x->source_sha256)&&!strcmp(m->role_id,x->role_id)&&!strcmp(m->status,x->status)&&m->capabilities==x->capabilities&&m->compiler_source_hash==x->compiler_source_hash&&m->compiler_settings_hash==x->compiler_settings_hash&&m->compiler_output_hash==x->compiler_output_hash&&m->geometry_hash==x->geometry_hash&&m->body_hash==x->body_hash;}

static bool read_record(FILE*f,InstalledRecord3D*r){
    char t[32];unsigned long long sh,th,oh,gh,bh;if(fscanf(f," %31s %31s %31s %63s %64s %15s %u %zu %llx %llx %llx %llx %llx %64s %255s",t,r->metadata.calibration_id,r->metadata.role_id,r->metadata.source_asset_id,r->metadata.source_sha256,r->metadata.status,&r->metadata.capabilities,&r->child_count,&sh,&th,&oh,&gh,&bh,r->artifact_sha256,r->artifact_path)!=15||strcmp(t,"record")||r->child_count==0||r->child_count>BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN)return false;
    strcpy(r->metadata.manifest_sha256,BALL_COLLISION_REPRESENTATION_ACCEPTED_MANIFEST_SHA256);r->metadata.compiler_source_hash=sh;r->metadata.compiler_settings_hash=th;r->metadata.compiler_output_hash=oh;r->metadata.geometry_hash=gh;r->metadata.body_hash=bh;
    for(size_t i=0;i<r->child_count;++i)if(fscanf(f," %31s %63s",t,r->child_ids[i])!=2||strcmp(t,"child"))return false;return true;
}

bool ball_collision_representation_installed_3d_load(const char*root,const char*calibration,const char*role,BallCollisionRepresentationArtifact3D*out,BallCollisionRepresentationInstalledFailure3D*failure){
    if(failure)*failure=BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_NONE;if(!root||!calibration||!role||!out||(!strcmp(role,"authored_reference")?0:strcmp(role,"compiler_output")))return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_INPUT);
    char path[1024],digest[65];if(!join(path,sizeof(path),root,BALL_COLLISION_REPRESENTATION_MANIFEST_ASSET_PATH)||!ball_collision_representation_sha256_file_3d(path,digest))return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_MISSING);if(strcmp(digest,BALL_COLLISION_REPRESENTATION_ACCEPTED_MANIFEST_SHA256))return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_MANIFEST_DIGEST);
    if(!join(path,sizeof(path),root,BALL_COLLISION_REPRESENTATION_INSTALLED_INDEX_ASSET_PATH))return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_INPUT);if(!ball_collision_representation_sha256_file_3d(path,digest))return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_MISSING);if(strcmp(digest,BALL_COLLISION_REPRESENTATION_ACCEPTED_INDEX_SHA256))return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_INDEX_DIGEST);FILE*f=fopen(path,"rb");if(!f)return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_MISSING);char magic[64],t[32],schema[64],manifest_path[256],manifest_sha[65];size_t count;bool ok=fscanf(f," %63s",magic)==1&&!strcmp(magic,BALL_COLLISION_REPRESENTATION_INSTALLED_3D_SCHEMA)&&fscanf(f," %31s %63s",t,schema)==2&&!strcmp(t,"manifest_schema")&&!strcmp(schema,BALL_COLLISION_REPRESENTATION_MANIFEST_3D_SCHEMA)&&fscanf(f," %31s %255s %64s",t,manifest_path,manifest_sha)==3&&!strcmp(t,"manifest")&&!strcmp(manifest_path,BALL_COLLISION_REPRESENTATION_MANIFEST_ASSET_PATH)&&!strcmp(manifest_sha,BALL_COLLISION_REPRESENTATION_ACCEPTED_MANIFEST_SHA256)&&fscanf(f," %31s %zu",t,&count)==2&&!strcmp(t,"record_count")&&count==12;
    InstalledRecord3D selected={0};bool found=false;for(size_t i=0;ok&&i<count;++i){InstalledRecord3D r={0};ok=read_record(f,&r);if(ok&&!strcmp(r.metadata.calibration_id,calibration)&&!strcmp(r.metadata.role_id,role)){selected=r;found=true;}}ok=ok&&fscanf(f," %31s",t)==1&&!strcmp(t,"end")&&fscanf(f," %31s",t)==EOF;fclose(f);if(!ok||!found)return fail(failure,ok?BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_RECORD:BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_INDEX_SCHEMA);
    if(strcmp(selected.metadata.status,"accepted"))return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_STATUS);unsigned required=BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY|BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND;if((selected.metadata.capabilities&required)!=required)return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_CAPABILITY);
    if(!join(path,sizeof(path),root,selected.artifact_path)||!ball_collision_representation_sha256_file_3d(path,digest))return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_MISSING);if(strcmp(digest,selected.artifact_sha256))return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_ARTIFACT_DIGEST);
    BallCollisionRepresentationArtifact3D a;ball_collision_representation_artifact_3d_init(&a);if(!ball_collision_representation_artifact_3d_read(path,&a)||!same_metadata(&selected,&a)||a.owned.compound.child_count!=selected.child_count){ball_collision_representation_artifact_3d_free(&a);return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_ARTIFACT_BODY);}for(size_t i=0;i<selected.child_count;++i)if(strcmp(a.owned.compound.children[i].child_id,selected.child_ids[i])){ball_collision_representation_artifact_3d_free(&a);return fail(failure,BALL_COLLISION_REPRESENTATION_INSTALLED_FAILURE_3D_ARTIFACT_BODY);}
    ball_collision_representation_artifact_3d_free(out);*out=a;for(size_t i=0;i<a.owned.part_count;++i)out->owned.compound.children[i].asset=&out->owned.parts[i];return true;
}

const char*ball_collision_representation_installed_failure_3d_name(BallCollisionRepresentationInstalledFailure3D f){static const char*n[]={"none","input","missing","manifest_digest","index_digest","index_schema","record","status","capability","artifact_digest","artifact_body"};return (unsigned)f<sizeof(n)/sizeof(n[0])?n[f]:"unknown";}
