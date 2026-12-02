#ifndef BALL_COLLISION_CHILD_MASK_3D_H
#define BALL_COLLISION_CHILD_MASK_3D_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/* Four explicitly bounded words; never shift by an unchecked child index. */
typedef struct BallCollisionChildMask3D { uint64_t words[4]; } BallCollisionChildMask3D;
static inline void ball_child_mask_set(BallCollisionChildMask3D *m,size_t child) {
    if(child<256)m->words[child/64]|=UINT64_C(1)<<(child%64);
}
static inline bool ball_child_mask_has(BallCollisionChildMask3D m,size_t child) {
    return child<256 && (m.words[child/64] & (UINT64_C(1)<<(child%64)))!=0;
}
static inline size_t ball_child_mask_count(BallCollisionChildMask3D m) {
    size_t n=0;
    for(size_t w=0;w<4;w++){uint64_t bits=m.words[w];while(bits){bits&=bits-1;n++;}}
    return n;
}
static inline size_t ball_child_mask_first(BallCollisionChildMask3D m) {
    for(size_t w=0;w<4;w++)if(m.words[w]){
        uint64_t bits=m.words[w];size_t first=0;
        while(!(bits&UINT64_C(1))){bits>>=1;first++;}
        return 64*w+first;
    }
    return SIZE_MAX;
}
static inline bool ball_child_mask_valid(BallCollisionChildMask3D m,size_t count) {
    if(count>256)return false;
    for(size_t w=0;w<4;w++){
        size_t n=count>64*w?count-64*w:0;
        uint64_t valid=n>=64?UINT64_MAX:n?(UINT64_C(1)<<n)-1:0;
        if(m.words[w]&~valid)return false;
    }return true;
}
#endif
