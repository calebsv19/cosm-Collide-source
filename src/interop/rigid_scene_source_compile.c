#define _DARWIN_C_SOURCE
#define _GNU_SOURCE
#include "interop/rigid_scene_source_compile.h"
#include "core_scene_compile.h"
#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
static cJSON *failed(char *e,size_t n,const char *why){if(e&&n)snprintf(e,n,"%s",why);return NULL;}
static bool hull(const BallCollisionConvexAsset3D *a,
                 const BallCollisionConvexAsset3D *b,const char *id,
                 BallCollisionConvexAsset3D *out) {
    BallCollisionVec3 points[128];size_t count=a->vertex_count+(b?b->vertex_count:0);
    if(count>128)return false;
    memcpy(points,a->local_vertices,a->vertex_count*sizeof(*points));
    if(b)memcpy(points+a->vertex_count,b->local_vertices,b->vertex_count*sizeof(*points));
    BallCollisionConvexHullBuild3DFailure why;
    return ball_collision_convex_hull_build_3d_from_points(id,points,count,out,&why);
}
cJSON *ball_rigid_scene_compile_source_regions(const char *directory,
    const char *id,const char *output,char *e,size_t n) {
    if(!directory||!id||!output||strlen(output)>900)return failed(e,n,"source_compile_path");
    struct stat st;if(!lstat(output,&st))return failed(e,n,"occupied_source_compile_output");
    BallRigidSceneAsset *a=calloc(1,sizeof(*a));
    if(!a)return failed(e,n,"allocation");
    if(!ball_rigid_scene_asset_load(directory,id,a,e,n)){ball_rigid_scene_asset_free(a);free(a);return NULL;}
    size_t count=a->source_region_count,initial=count;
    if(!a->exact||!count||count>18){ball_rigid_scene_asset_free(a);free(a);return failed(e,n,"source_compile_requires_audited_exact_regions");}
    double volume=a->exact->source_unit_mass.volume_m3;
    BallCollisionConvexAsset3D *parts=calloc(count,sizeof(*parts));
    BallCollisionCompoundAsset3D compound={0};cJSON *report=NULL;bool ok=parts!=NULL;
    for(size_t i=0;ok&&i<count;i++) {
        char name[64];snprintf(name,sizeof(name),"source_merge_%02zu",i);
        ok=hull(&a->source_regions[i],NULL,name,&parts[i]);
    }
    /* Each region is an existing exact, non-overlapping source partition.
     * The hull contains both inputs. Equal volume certifies no added solid;
     * it cannot bridge a finite cavity. Every successful merge reduces count. */
    bool changed=true;
    while(ok&&changed) {
        changed=false;
        for(size_t i=0;i<count&&!changed&&ok;i++)for(size_t j=i+1;j<count;j++) {
            BallCollisionConvexAsset3D candidate={0};char name[64];snprintf(name,sizeof(name),"source_merge_%02zu",i);
            if(!hull(&parts[i],&parts[j],name,&candidate)){ok=false;break;}
            double expected=parts[i].volume_m3+parts[j].volume_m3;
            if(fabs(candidate.volume_m3-expected)<=volume*1e-12) {
                ball_collision_convex_asset_3d_free(&parts[i]);ball_collision_convex_asset_3d_free(&parts[j]);
                parts[i]=candidate;
                for(size_t k=j;k+1<count;k++)parts[k]=parts[k+1];
                memset(&parts[--count],0,sizeof(*parts));changed=true;break;
            }
            ball_collision_convex_asset_3d_free(&candidate);
        }
    }
    double total=0;for(size_t i=0;parts&&i<count;i++)total+=parts[i].volume_m3;
    ok=ok&&count>=2&&count<=BALL_RIGID_SCENE_MAX_CHILDREN&&fabs(total-volume)<=volume*1e-12;
    BallCollisionCompoundChild3D children[18]={0};
    for(size_t i=0;ok&&i<count;i++) {
        ok=parts[i].vertex_count<=64&&parts[i].face_count<=128;
        snprintf(children[i].child_id,sizeof(children[i].child_id),"source_exact_%02zu",i);
        children[i].asset=&parts[i];children[i].local_orientation.w=1;
    }
    BallCollisionCompoundAsset3DFailure failure;
    char compound_id[64];snprintf(compound_id,sizeof(compound_id),"%.48s_source_merge",id);
    if(ok)ok=ball_collision_compound_asset_3d_build(compound_id,children,count,true,&compound,&failure);
    if(ok) {
        compound.mass_properties_from_source_solid=true;
        compound.total_volume_m3=volume;compound.local_center_of_mass_m=(BallCollisionVec3){0};
        double *I=&a->frame.unit_mass_moments_m2.x;
        compound.unit_mass_inertia_center_m2=(BallCollisionMat3D){.m={{I[0],0,0},{0,I[1],0},{0,0,I[2]}}};
        ok=ball_collision_compound_asset_3d_validate(&compound);
    }
    char stage[1100]={0},file[1200]={0};bool staged=false;
    if(ok) {
        snprintf(stage,sizeof(stage),"%s.source-merge-XXXXXX",output);staged=mkdtemp(stage)!=NULL;ok=staged;
        snprintf(file,sizeof(file),"%s/artifact.bcr3d",stage);
    }
    if(ok) {
        BallCollisionRepresentationArtifactMetadata3D meta={0};
        strcpy(meta.manifest_sha256,a->metadata.source_sha256);
        strcpy(meta.calibration_id,"source_region_merge_v1");
        strcpy(meta.source_sha256,a->metadata.source_sha256);strcpy(meta.source_asset_id,a->metadata.source_id);
        strcpy(meta.role_id,"compiler_output");strcpy(meta.status,"accepted");meta.capabilities=17;
        meta.compiler_source_hash=core_hash64_fnv1a(BALL_RIGID_SCENE_ENGINE_SHA256,64);
        const char *settings="source_region_convex_merge_v1_relative_volume_1e-12";
        meta.compiler_settings_hash=core_hash64_fnv1a(settings,strlen(settings));
        meta.geometry_hash=ball_collision_representation_geometry_hash_3d(&compound);
        meta.compiler_output_hash=meta.geometry_hash;
        meta.body_hash=ball_collision_representation_body_hash_3d(&a->exact->source_unit_mass,&a->frame);
        ok=ball_collision_representation_artifact_3d_write(file,&meta,&a->exact->source_unit_mass,&a->frame,&compound);
        BallCollisionRepresentationArtifact3D *check=calloc(1,sizeof(*check));
        ok=ok&&check&&ball_collision_representation_artifact_3d_read(file,check)&&check->owned.part_count==count&&check->metadata.geometry_hash==meta.geometry_hash;
        if(check){ball_collision_representation_artifact_3d_free(check);free(check);}
        /* A link publishes without replacement. All writer scratch is private. */
        if(ok) {
            report=cJSON_CreateObject();cJSON_AddBoolToObject(report,"compiled",true);
            cJSON_AddStringToObject(report,"method","source_region_convex_merge_v1");
            cJSON_AddStringToObject(report,"source_sha256",a->metadata.source_sha256);
            cJSON_AddStringToObject(report,"basis","right_handed_z_up");
            cJSON_AddNumberToObject(report,"input_regions",initial);cJSON_AddNumberToObject(report,"output_children",count);
            cJSON_AddNumberToObject(report,"source_volume_m3",volume);cJSON_AddNumberToObject(report,"partition_volume_m3",total);
            cJSON_AddNumberToObject(report,"relative_volume_error",fabs(total-volume)/volume);
        }
    }
    if(ok&&report)ok=link(file,output)==0;
    if(!ok){cJSON_Delete(report);report=NULL;}
    if(staged){unlink(file);char temporary[1300];snprintf(temporary,sizeof(temporary),"%s.tmp",file);unlink(temporary);rmdir(stage);}
    ball_collision_compound_asset_3d_free(&compound);
    if(parts){for(size_t i=0;i<count;i++)ball_collision_convex_asset_3d_free(&parts[i]);free(parts);}
    ball_rigid_scene_asset_free(a);free(a);
    return report?report:failed(e,n,"source_compile_geometry_budget_or_publication");
}
