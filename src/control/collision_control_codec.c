#include "control/collision_control_internal.h"
#include "data/bounded_json.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
bool ball_control_keys(const cJSON *o,const char *const *keys,size_t count) {
    if (!cJSON_IsObject(o) || (size_t)cJSON_GetArraySize(o)!=count) return false;
    for (const cJSON *p=o->child;p;p=p->next) {
        bool found=false;
        for(size_t i=0;i<count;++i) if(!strcmp(p->string,keys[i])) found=true;
        if(!found)return false;
    }
    return true;
}
bool ball_control_uint(const cJSON *n,uint64_t *out) {
    if(!cJSON_IsString(n)||!n->valuestring||!n->valuestring[0])return false;
    const char *p=n->valuestring;uint64_t v=0;
    if(p[0]=='0'&&p[1])return false;
    for(;*p;++p){if(*p<'0'||*p>'9'||v>(UINT64_MAX-(unsigned)(*p-'0'))/10)return false;v=v*10+(unsigned)(*p-'0');}
    *out=v;return true;
}
bool ball_control_id(const char *s) {
    if(!s||!s[0]||strlen(s)>64)return false;
    for(;*s;++s)if(!((*s>='a'&&*s<='z')||(*s>='A'&&*s<='Z')||(*s>='0'&&*s<='9')||*s=='_'||*s=='-'))return false;
    return true;
}
const char *ball_control_text(const cJSON *o,const char *key) {
    const cJSON *v=cJSON_GetObjectItemCaseSensitive(o,key);
    return cJSON_IsString(v)?v->valuestring:NULL;
}
bool ball_control_u64(cJSON *o,const char *key,uint64_t value) {
    char b[32];snprintf(b,sizeof(b),"%" PRIu64,value);return cJSON_AddStringToObject(o,key,b)!=NULL;
}
cJSON *ball_control_error(const char *reason) {
    cJSON *o=cJSON_CreateObject();if(!o||!cJSON_AddBoolToObject(o,"ok",false)||!cJSON_AddStringToObject(o,"error",reason)){cJSON_Delete(o);return NULL;}return o;
}
char *ball_control_encode(cJSON *o) {
    if(!o)return NULL;
    /* Reuse the BBF-3 qualified compact printer; the default one-element
     * struct-array printer is not qualified under the selected FisiCs. */
    char *s=cJSON_PrintBuffered(o,256,false);cJSON_Delete(o);
    if(s&&strlen(s)>=BALL_CONTROL_REPLY_BYTES){free(s);return NULL;}
    return s;
}
static int order(const void *a,const void *b){return strcmp((*(cJSON *const *)a)->string,(*(cJSON *const *)b)->string);}
/* Canonical member order makes the complete request identity independent of
 * JSON object spelling/order. Arrays retain order; duplicates are rejected. */
bool ball_control_valid_json(cJSON *o,unsigned depth) {
    if(!o||depth>24)return false;
    if(cJSON_IsNumber(o)&&!isfinite(o->valuedouble))return false;
    if(cJSON_IsString(o)&&(!o->valuestring||!ball_json_utf8(o->valuestring)))return false;
    if(cJSON_IsObject(o)||cJSON_IsArray(o)) {
        cJSON *fields[128];size_t n=0;
        for(cJSON *p=o->child;p;p=p->next) {
            if(n==128||!ball_control_valid_json(p,depth+1))return false;
            if(cJSON_IsObject(o)&&(!p->string||!ball_json_utf8(p->string)))return false;
            fields[n++]=p;
        }
        if(cJSON_IsObject(o)&&n) {
            qsort(fields,n,sizeof(fields[0]),order);
            for(size_t i=1;i<n;++i)if(!strcmp(fields[i-1]->string,fields[i]->string))return false;
            for(size_t i=0;i<n;++i){fields[i]->prev=i?fields[i-1]:fields[n-1];fields[i]->next=i+1<n?fields[i+1]:NULL;}
            o->child=fields[0];
        }
    }
    return true;
}

/* Bound parser recursion before cJSON allocates or recursively parses input. */
bool ball_control_json_depth(const char *s) {
    unsigned depth=0;bool string=false,escape=false;
    for(;*s;++s){if(string){if(escape)escape=false;else if(*s=='\\')escape=true;else if(*s=='"')string=false;}
        else if(*s=='"')string=true;else if(*s=='{'||*s=='['){if(++depth>24)return false;}
        else if(*s=='}'||*s==']'){if(!depth)return false;--depth;}}
    return !depth&&!string;
}
