#include "control/collision_control_endpoint.h"
#include "cJSON.h"
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>
struct BallControlEndpoint {
    BallControl *control;
    int listener,client;bool socket_owned;
    char descriptor[512],socket_path[104];
    char input[BALL_CONTROL_REQUEST_BYTES];size_t used;
    char *output;size_t sent,total;
};
static void disconnect(BallControlEndpoint *e){if(e->client>=0)close(e->client);e->client=-1;e->used=0;free(e->output);e->output=NULL;e->sent=e->total=0;}
BallControlEndpoint *ball_control_endpoint_open(BallControl *c,const char *path) {
    if(!c||!path||path[0]!='/'||strlen(path)>=512)return NULL;
    char parent[512],resolved[512];snprintf(parent,sizeof(parent),"%s",path);char *slash=strrchr(parent,'/');if(!slash||!slash[1])return NULL;*slash='\0';
    struct stat st;if(!realpath(parent,resolved)||strcmp(parent,resolved)||lstat(parent,&st)||!S_ISDIR(st.st_mode)||st.st_uid!=getuid()||(st.st_mode&077))return NULL;
    BallControlEndpoint *e=calloc(1,sizeof(*e));if(!e)return NULL;e->control=c;e->listener=e->client=-1;
    if(snprintf(e->socket_path,sizeof(e->socket_path),"%s/%s.sock",parent,ball_control_instance(c))>=(int)sizeof(e->socket_path)){free(e);return NULL;}
    /* Publish complete bytes with link's exclusive destination admission.
     * An existing descriptor is never replaced or removed on a refusal. */
    char pending[512];if(snprintf(pending,sizeof(pending),"%s/%s.endpoint.tmp",parent,ball_control_instance(c))>=(int)sizeof(pending)){free(e);return NULL;}
    int fd=open(pending,O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0600);if(fd<0){free(e);return NULL;}
    e->listener=socket(AF_UNIX,SOCK_STREAM,0);struct sockaddr_un address={0};address.sun_family=AF_UNIX;snprintf(address.sun_path,sizeof(address.sun_path),"%s",e->socket_path);
    mode_t mask=umask(077);int bound=e->listener>=0?bind(e->listener,(struct sockaddr *)&address,sizeof(address)):-1;umask(mask);e->socket_owned=bound==0;
    if(bound||listen(e->listener,1)||fcntl(e->listener,F_SETFL,O_NONBLOCK)<0){close(fd);unlink(pending);ball_control_endpoint_close(e);return NULL;}
    cJSON *record=cJSON_CreateObject();
    cJSON_AddStringToObject(record,"schema","ball_collision_endpoint_v1");cJSON_AddStringToObject(record,"ownership","desktop_runtime");
    cJSON_AddStringToObject(record,"instance_id",ball_control_instance(c));cJSON_AddNumberToObject(record,"uid",getuid());cJSON_AddNumberToObject(record,"pid",getpid());cJSON_AddStringToObject(record,"socket_path",e->socket_path);
    char *text=cJSON_PrintBuffered(record,256,false);cJSON_Delete(record);bool written=text!=NULL;
    size_t size=text?strlen(text):0,offset=0;
    while(written&&offset<size){ssize_t n=write(fd,text+offset,size-offset);if(n<0&&errno==EINTR)continue;if(n<=0){written=false;break;}offset+=(size_t)n;}
    free(text);if(close(fd))written=false;
    if(written&&link(pending,path)==0)snprintf(e->descriptor,sizeof(e->descriptor),"%s",path);else written=false;
    if(unlink(pending))written=false;
    if(!written){ball_control_endpoint_close(e);return NULL;}return e;
}
void ball_control_endpoint_poll(BallControlEndpoint *e) {
    if(!e)return;
    if(e->client<0){e->client=accept(e->listener,NULL,NULL);if(e->client<0)return;
        if(fcntl(e->client,F_SETFL,O_NONBLOCK)<0){disconnect(e);return;}
#ifdef SO_NOSIGPIPE
        int yes=1;if(setsockopt(e->client,SOL_SOCKET,SO_NOSIGPIPE,&yes,sizeof(yes))<0){disconnect(e);return;}
#endif
    }
    if(e->output){ssize_t n=send(e->client,e->output+e->sent,e->total-e->sent,
#ifdef MSG_NOSIGNAL
        MSG_NOSIGNAL
#else
        0
#endif
        );if(n>0)e->sent+=(size_t)n;else if(n==0||(errno!=EAGAIN&&errno!=EWOULDBLOCK&&errno!=EINTR)){disconnect(e);return;}
        if(e->sent==e->total){free(e->output);e->output=NULL;e->sent=e->total=0;}return;}
    /* One byte at a time avoids consuming a subsequent complete request before
     * its predecessor reply. At most 8192 bytes are serviced per frame. */
    for(size_t budget=0;budget<BALL_CONTROL_REQUEST_BYTES;++budget){char ch;ssize_t n=recv(e->client,&ch,1,0);if(n<=0){if(n==0||(errno!=EAGAIN&&errno!=EWOULDBLOCK&&errno!=EINTR))disconnect(e);return;}
        if(ch=='\0'||e->used+1>=sizeof(e->input)){disconnect(e);return;}
        if(ch=='\n'){e->input[e->used]='\0';char *reply=ball_control_exchange(e->control,e->input);e->used=0;if(!reply){disconnect(e);return;}
            size_t length=strlen(reply);e->output=malloc(length+2);if(!e->output){free(reply);disconnect(e);return;}memcpy(e->output,reply,length);e->output[length]='\n';e->output[length+1]='\0';e->total=length+1;free(reply);return;}
        e->input[e->used++]=ch;
    }
}
void ball_control_endpoint_close(BallControlEndpoint *e){if(!e)return;disconnect(e);if(e->listener>=0)close(e->listener);if(e->descriptor[0])unlink(e->descriptor);if(e->socket_owned&&e->socket_path[0])unlink(e->socket_path);free(e);}
