#include "scene/scene_project.h"
#include "data/bounded_json.h"
#include "core_io.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int bounded_string(const char *s, size_t cap) {
    return memchr(s,0,cap)!=NULL && ball_json_utf8(s);
}
static int valid_id(const char *s) {
    if (!s[0]) return 0;
    for (; *s; ++s) if (!((*s>='a' && *s<='z') || (*s>='A' && *s<='Z') ||
                          (*s>='0' && *s<='9') || *s=='.' || *s=='-' || *s=='_')) return 0;
    return 1;
}
static int copy_string(char *out, size_t cap, const char *s) {
    if (!s || strlen(s)>=cap || !ball_json_utf8(s)) return 0;
    memcpy(out,s,strlen(s)+1); return 1;
}
int ball_scene_project_init(BallSceneProject *project, const SimulationPresetDescriptor *preset,
                            const char *id, const char *title, long long timestamp) {
    BallSceneProject next={0};
    if (!project || !preset || !copy_string(next.id,sizeof(next.id),id) ||
        !copy_string(next.title,sizeof(next.title),title) ||
        !copy_string(next.source_preset_id,sizeof(next.source_preset_id),preset->id) ||
        !copy_string(next.pass_schedule_id,sizeof(next.pass_schedule_id),preset->pass_schedule_id)) return 0;
    next.dimension=preset->dimension; next.created_at=next.updated_at=timestamp;
    if (!ball_scene_project_validate(&next)) return 0;
    *project=next; return 1;
}
int ball_scene_project_validate(const BallSceneProject *p) {
    const SimulationPresetDescriptor *preset;
    if (!p || !bounded_string(p->id,sizeof(p->id)) || !bounded_string(p->title,sizeof(p->title)) ||
        !bounded_string(p->source_preset_id,sizeof(p->source_preset_id)) ||
        !bounded_string(p->pass_schedule_id,sizeof(p->pass_schedule_id)) ||
        !bounded_string(p->portable_scene_ref,sizeof(p->portable_scene_ref)) ||
        !bounded_string(p->project_root,sizeof(p->project_root)) || !valid_id(p->id) ||
        !p->title[0] || !valid_id(p->source_preset_id) || !valid_id(p->pass_schedule_id) ||
        p->favorite<0 || p->favorite>1 || p->created_at<0 || p->updated_at<0 || p->last_opened_at<0) return 0;
    preset=simulation_catalog_find(p->source_preset_id);
    return preset && preset->dimension==p->dimension &&
           strcmp(p->pass_schedule_id,preset->pass_schedule_id)==0 &&
           simulation_pass_schedule_find(p->pass_schedule_id) &&
           (p->dimension==SIMULATION_DIMENSION_2D || p->dimension==SIMULATION_DIMENSION_3D);
}
static int project_path(const char *root, char *path, char *error, size_t cap) {
    if (!root || !root[0] || strlen(root)>=BALL_SCENE_PATH_CAP ||
        snprintf(path,BALL_SCENE_PATH_CAP,"%s/%s",root,BALL_SCENE_PROJECT_FILE)>=BALL_SCENE_PATH_CAP) {
        ball_json_error(error,cap,"project root is empty or path exceeds limit"); return 0;
    }
    return 1;
}
int ball_scene_project_write_ex(const BallSceneProject *p, char *error, size_t error_cap) {
    char path[BALL_SCENE_PATH_CAP], json[BALL_SCENE_JSON_LIMIT+1];
    char *q[6]={0};
    const char *values[6];
    size_t i;
    int length, success=0;
    CoreResult result;
    if (!ball_scene_project_validate(p)) { ball_json_error(error,error_cap,"invalid scene project fields"); return 0; }
    if (!project_path(p->project_root,path,error,error_cap)) return 0;
    values[0]=p->id; values[1]=p->title; values[2]=p->source_preset_id;
    values[3]=p->pass_schedule_id; values[4]=p->portable_scene_ref; values[5]=BALL_SCENE_PROJECT_SCHEMA;
    for (i=0; i<6; ++i) if (!(q[i]=ball_json_quote(values[i]))) {
        ball_json_error(error,error_cap,"failed to encode scene JSON string"); goto cleanup;
    }
    length=snprintf(json,sizeof(json),
        "{\n  \"schema\": %s,\n  \"application\": \"ball_bounce_sim\",\n  \"id\": %s,\n"
        "  \"title\": %s,\n  \"source_preset_id\": %s,\n  \"pass_schedule_id\": %s,\n"
        "  \"dimension\": %d,\n  \"favorite\": %d,\n  \"created_at\": %lld,\n"
        "  \"updated_at\": %lld,\n  \"last_opened_at\": %lld,\n  \"portable_scene_ref\": %s\n}\n",
        q[5],q[0],q[1],q[2],q[3],(int)p->dimension,p->favorite,p->created_at,p->updated_at,p->last_opened_at,q[4]);
    if (length<0 || (size_t)length>=sizeof(json)) { ball_json_error(error,error_cap,"encoded scene JSON exceeds limit"); goto cleanup; }
    result=core_io_write_all_atomic(path,json,(size_t)length);
    if (result.code!=CORE_OK) { ball_json_error(error,error_cap,result.message); goto cleanup; }
    ball_json_error(error,error_cap,""); success=1;
cleanup:
    for (i=0; i<6; ++i) free(q[i]);
    return success;
}
int ball_scene_project_read_ex(const char *root, BallSceneProject *out, char *error, size_t error_cap) {
    static const char *const keys[]={"schema","application","id","title","source_preset_id","pass_schedule_id",
        "dimension","favorite","created_at","updated_at","last_opened_at","portable_scene_ref"};
    char path[BALL_SCENE_PATH_CAP],schema[64],application[64];
    BallJsonObject json={0};
    BallSceneProject next={0};
    long long dimension,favorite;
    int success=0;
    const SimulationPresetDescriptor *preset;
    if (!out) { ball_json_error(error,error_cap,"missing scene destination"); return 0; }
    if (!project_path(root,path,error,error_cap)) return 0;
    if (!ball_json_load(path,BALL_SCENE_JSON_LIMIT,&json,error,error_cap)) return 0;
    if (!ball_json_keys(&json,keys,sizeof(keys)/sizeof(keys[0]),error,error_cap)) goto cleanup;
#define STRING(key,dest,required) ball_json_string(&json,key,dest,sizeof(dest),required,error,error_cap)
#define INTEGER(key,dest) ball_json_integer(&json,key,&dest,error,error_cap)
    if (!STRING("schema",schema,1) || !STRING("application",application,0) ||
        !STRING("id",next.id,1) || !STRING("title",next.title,1) || !STRING("source_preset_id",next.source_preset_id,1) ||
        !STRING("pass_schedule_id",next.pass_schedule_id,0) || !STRING("portable_scene_ref",next.portable_scene_ref,0) ||
        !INTEGER("dimension",dimension) || !INTEGER("favorite",favorite) || !INTEGER("created_at",next.created_at) ||
        !INTEGER("updated_at",next.updated_at) || !INTEGER("last_opened_at",next.last_opened_at)) goto cleanup;
#undef STRING
#undef INTEGER
    if (strcmp(schema,BALL_SCENE_PROJECT_SCHEMA) || (application[0] && strcmp(application,"ball_bounce_sim"))) {
        ball_json_error(error,error_cap,"unsupported scene schema or application"); goto cleanup;
    }
    if ((dimension!=2 && dimension!=3) || (favorite!=0 && favorite!=1)) {
        ball_json_error(error,error_cap,"dimension must be 2 or 3; favorite must be 0 or 1"); goto cleanup;
    }
    /* Pre-schedule v1 projects omitted these fields. Present invalid fields fail. */
    if (!ball_json_field(&json,"pass_schedule_id")) {
        preset=simulation_catalog_find(next.source_preset_id);
        if (!preset || !copy_string(next.pass_schedule_id,sizeof(next.pass_schedule_id),preset->pass_schedule_id)) { ball_json_error(error,error_cap,"unknown source preset for legacy schedule"); goto cleanup; }
    }
    next.dimension=(SimulationDimension)dimension; next.favorite=(int)favorite;
    if (!copy_string(next.project_root,sizeof(next.project_root),root) || !ball_scene_project_validate(&next)) {
        ball_json_error(error,error_cap,"invalid scene identity, schedule, timestamp or dimension"); goto cleanup;
    }
    *out=next; ball_json_error(error,error_cap,""); success=1;
cleanup:
    ball_json_dispose(&json); return success;
}
int ball_scene_project_write(const BallSceneProject *p) {
    char error[256];
    int success=ball_scene_project_write_ex(p,error,sizeof(error));
    if (!success) fprintf(stderr,"scene project save failed: %s\n",error);
    return success;
}
int ball_scene_project_read(const char *root, BallSceneProject *out) {
    char error[256];
    int success=ball_scene_project_read_ex(root,out,error,sizeof(error));
    if (!success) fprintf(stderr,"scene project load failed root=%s: %s\n",root ? root : "(null)",error);
    return success;
}
