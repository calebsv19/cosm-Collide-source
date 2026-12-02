#ifndef BALL_COLLISION_JSON_BUILD_H
#define BALL_COLLISION_JSON_BUILD_H
#include "cJSON.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
/* Local JSON ownership helpers: a failed transfer still consumes its child. */
static inline bool ball_json_build_item(cJSON *parent,const char *key,cJSON *child){
 bool ok=child&&(key?cJSON_AddItemToObject(parent,key,child):cJSON_AddItemToArray(parent,child));
 if(!ok)cJSON_Delete(child);return ok;
}
static inline bool ball_json_build_replace(cJSON *parent,const char *key,cJSON *child){
 bool ok=child&&cJSON_ReplaceItemInObjectCaseSensitive(parent,key,child);
 if(!ok)cJSON_Delete(child);return ok;
}
static inline bool ball_json_build_u64(cJSON *parent,const char *key,uint64_t value){
 char text[32];snprintf(text,sizeof(text),"%llu",(unsigned long long)value);
 return cJSON_AddStringToObject(parent,key,text)!=NULL;
}
#define BALL_JSON_REQUIRE(value) do {if(!(value))goto json_failed;} while(0)
#endif
