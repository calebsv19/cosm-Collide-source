#include "physics/collision3d/collision_representation_digest_3d.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct Sha256State3D {
    uint32_t h[8];
    uint64_t total;
    unsigned char block[64];
    size_t used;
} Sha256State3D;

static uint32_t rotr(uint32_t x, unsigned n) { return (x >> n) | (x << (32 - n)); }

static void transform(Sha256State3D* s, const unsigned char b[64]) {
    static const uint32_t k[64] = {
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
        0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
        0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
        0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
        0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
        0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
        0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
    uint32_t w[64];
    for (unsigned i=0;i<16;++i) w[i]=((uint32_t)b[4*i]<<24)|((uint32_t)b[4*i+1]<<16)|((uint32_t)b[4*i+2]<<8)|b[4*i+3];
    for (unsigned i=16;i<64;++i) { uint32_t x=w[i-15],y=w[i-2]; w[i]=(rotr(y,17)^rotr(y,19)^(y>>10))+w[i-7]+(rotr(x,7)^rotr(x,18)^(x>>3))+w[i-16]; }
    uint32_t a=s->h[0],b0=s->h[1],c=s->h[2],d=s->h[3],e=s->h[4],f=s->h[5],g=s->h[6],h=s->h[7];
    for (unsigned i=0;i<64;++i) { uint32_t t1=h+(rotr(e,6)^rotr(e,11)^rotr(e,25))+((e&f)^((~e)&g))+k[i]+w[i]; uint32_t t2=(rotr(a,2)^rotr(a,13)^rotr(a,22))+((a&b0)^(a&c)^(b0&c)); h=g;g=f;f=e;e=d+t1;d=c;c=b0;b0=a;a=t1+t2; }
    s->h[0]+=a;s->h[1]+=b0;s->h[2]+=c;s->h[3]+=d;s->h[4]+=e;s->h[5]+=f;s->h[6]+=g;s->h[7]+=h;
}

static void init(Sha256State3D* s) {
    *s=(Sha256State3D){.h={0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19}};
}

static void update(Sha256State3D* s, const unsigned char* p, size_t n) {
    s->total += n;
    while (n) { size_t take=64-s->used;if(take>n)take=n;memcpy(s->block+s->used,p,take);s->used+=take;p+=take;n-=take;if(s->used==64){transform(s,s->block);s->used=0;} }
}

static void finish(Sha256State3D* s, char out[65]) {
    uint64_t bits=s->total*8;unsigned char pad[128]={0x80};size_t n=s->used<56?56-s->used:120-s->used;update(s,pad,n);unsigned char len[8];for(unsigned i=0;i<8;++i)len[7-i]=(unsigned char)(bits>>(8*i));update(s,len,8);
    static const char hex[]="0123456789abcdef";for(unsigned i=0;i<8;++i)for(unsigned j=0;j<4;++j){unsigned char v=(unsigned char)(s->h[i]>>(24-8*j));out[8*i+2*j]=hex[v>>4];out[8*i+2*j+1]=hex[v&15];}out[64]='\0';
}

bool ball_collision_representation_sha256_bytes_3d(const void* bytes,size_t size,char out[65]) {
    if ((!bytes && size) || !out) return false;Sha256State3D s;init(&s);update(&s,bytes,size);finish(&s,out);return true;
}

bool ball_collision_representation_sha256_file_3d(const char* path,char out[65]) {
    if(!path||!out)return false;FILE*f=fopen(path,"rb");if(!f)return false;Sha256State3D s;init(&s);unsigned char b[16384];size_t n;while((n=fread(b,1,sizeof(b),f))>0)update(&s,b,n);bool ok=!ferror(f)&&fclose(f)==0;if(ok)finish(&s,out);return ok;
}
