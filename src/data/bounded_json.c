#include "data/bounded_json.h"
#include "cJSON.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void ball_json_error(char *error, size_t cap, const char *message) {
    if (error && cap) snprintf(error, cap, "%s", message);
}
int ball_json_utf8(const char *string) {
    const unsigned char *p = (const unsigned char *)string;
    if (!p) return 0;
    while (*p) {
        unsigned n, value, minimum, i;
        if (*p < 128) { ++p; continue; }
        if (*p >= 0xc2 && *p <= 0xdf) { n=1; value=*p & 31; minimum=0x80; }
        else if (*p >= 0xe0 && *p <= 0xef) { n=2; value=*p & 15; minimum=0x800; }
        else if (*p >= 0xf0 && *p <= 0xf4) { n=3; value=*p & 7; minimum=0x10000; }
        else return 0;
        ++p;
        for (i=0; i<n; ++i, ++p) {
            if ((*p & 0xc0) != 0x80) return 0;
            value=(value<<6) | (*p & 63);
        }
        if (value<minimum || value>0x10ffff || (value>=0xd800 && value<=0xdfff)) return 0;
    }
    return 1;
}
static void whitespace(const char **p) {
    while (**p==' ' || **p=='\t' || **p=='\r' || **p=='\n') ++*p;
}
static int hex_digit(char c) {
    return (c>='0' && c<='9') || (c>='a' && c<='f') || (c>='A' && c<='F');
}
static char *decode_string(const char **cursor) {
    const char *start=*cursor, *p=start;
    char *token, *decoded;
    cJSON *node;
    size_t n;
    if (*p++!='"') return NULL;
    while (*p && *p!='"') {
        if ((unsigned char)*p < 32) return NULL;
        if (*p++=='\\') {
            if (*p=='u') {
                unsigned i;
                ++p;
                for (i=0; i<4; ++i) if (!p[i] || !hex_digit(p[i])) return NULL;
                /* C strings cannot represent embedded NUL without truncation. */
                if (memcmp(p,"0000",4)==0) return NULL;
                p+=4;
            } else {
                if (!*p || !strchr("\"\\/bfnrt",*p)) return NULL;
                ++p;
            }
        }
    }
    if (*p++!='"') return NULL;
    n=(size_t)(p-start);
    token=malloc(n+1);
    if (!token) return NULL;
    memcpy(token,start,n); token[n]=0;
    node=cJSON_ParseWithOpts(token,NULL,1);
    free(token);
    if (!node || !cJSON_IsString(node) || !ball_json_utf8(node->valuestring)) {
        cJSON_Delete(node); return NULL;
    }
    n=strlen(node->valuestring);
    decoded=malloc(n+1);
    if (decoded) memcpy(decoded,node->valuestring,n+1);
    cJSON_Delete(node);
    *cursor=p;
    return decoded;
}
void ball_json_dispose(BallJsonObject *object) {
    size_t i;
    if (!object) return;
    for (i=0; i<object->count; ++i) {
        free(object->fields[i].key); free(object->fields[i].string);
    }
    memset(object,0,sizeof(*object));
}
const BallJsonField *ball_json_field(const BallJsonObject *object, const char *key) {
    size_t i;
    for (i=0; object && i<object->count; ++i)
        if (!strcmp(object->fields[i].key,key)) return &object->fields[i];
    return NULL;
}
int ball_json_load(const char *path, size_t limit, BallJsonObject *out,
                   char *error, size_t error_cap) {
    BallJsonObject object={0};
    FILE *file;
    char *text, *end;
    const char *p;
    size_t n;
    const char *failure="malformed JSON: expected a flat object of strings and integers";
    if (!path || !out || limit==0) { ball_json_error(error,error_cap,"invalid JSON load argument"); return 0; }
    file=fopen(path,"rb");
    if (!file) { ball_json_error(error,error_cap,strerror(errno)); return 0; }
    text=malloc(limit+2);
    if (!text) { fclose(file); ball_json_error(error,error_cap,"out of memory"); return 0; }
    n=fread(text,1,limit+1,file);
    if (ferror(file)) { fclose(file); free(text); ball_json_error(error,error_cap,"failed to read JSON file"); return 0; }
    fclose(file);
    if (n>limit || memchr(text,0,n)) {
        free(text); ball_json_error(error,error_cap,"JSON input exceeds byte limit or contains NUL"); return 0;
    }
    text[n]=0; p=text; whitespace(&p);
    if (*p++!='{') goto invalid;
    whitespace(&p);
    if (*p!='}') for (;;) {
        BallJsonField *f;
        char *key=decode_string(&p);
        if (!key) goto invalid;
        if (ball_json_field(&object,key)) { free(key); failure="duplicate JSON key"; goto invalid; }
        if (object.count==BALL_JSON_FIELD_LIMIT) { free(key); failure="too many JSON fields"; goto invalid; }
        f=&object.fields[object.count++]; f->key=key;
        whitespace(&p);
        if (*p++!=':') goto invalid;
        whitespace(&p);
        if (*p=='"') { f->string=decode_string(&p); if (!f->string) goto invalid; }
        else {
            const char *start=p;
            if (*p=='-') ++p;
            if (*p=='0') ++p;
            else { if (*p<'1' || *p>'9') goto invalid; do { ++p; } while (*p>='0' && *p<='9'); }
            errno=0; f->integer=strtoll(start,&end,10);
            if (errno==ERANGE || end!=p) { failure="integer out of range"; goto invalid; }
            f->is_integer=1;
        }
        whitespace(&p);
        if (*p=='}') break;
        if (*p++!=',') goto invalid;
        whitespace(&p);
    }
    if (*p++!='}') goto invalid;
    whitespace(&p);
    if (*p) goto invalid;
    free(text); *out=object; ball_json_error(error,error_cap,""); return 1;
invalid:
    ball_json_dispose(&object); free(text); ball_json_error(error,error_cap,failure); return 0;
}
int ball_json_string(const BallJsonObject *object, const char *key, char *out,
                     size_t cap, int required, char *error, size_t error_cap) {
    const BallJsonField *f=ball_json_field(object,key);
    if (!f && !required) { out[0]=0; return 1; }
    if (!f || f->is_integer || !f->string || strlen(f->string)>=cap) {
        if (error && error_cap) snprintf(error,error_cap,"field %s must be a string shorter than %zu bytes",key,cap);
        return 0;
    }
    memcpy(out,f->string,strlen(f->string)+1); return 1;
}
int ball_json_integer(const BallJsonObject *object, const char *key, long long *out,
                      char *error, size_t error_cap) {
    const BallJsonField *f=ball_json_field(object,key);
    if (!f || !f->is_integer) {
        if (error && error_cap) snprintf(error,error_cap,"field %s must be an integer",key);
        return 0;
    }
    *out=f->integer; return 1;
}
int ball_json_keys(const BallJsonObject *object, const char *const *keys, size_t count,
                   char *error, size_t error_cap) {
    size_t i,j;
    for (i=0; i<object->count; ++i) {
        for (j=0; j<count; ++j) if (!strcmp(object->fields[i].key,keys[j])) break;
        if (j==count) {
            if (error && error_cap) snprintf(error,error_cap,"unknown JSON field: %s",object->fields[i].key);
            return 0;
        }
    }
    return 1;
}
char *ball_json_quote(const char *string) {
    cJSON *node=cJSON_CreateString(string);
    /* Buffered compact output preserves bytes under both selected compilers. */
    char *quoted=node ? cJSON_PrintBuffered(node, 256, 0) : NULL;
    cJSON_Delete(node); return quoted;
}
