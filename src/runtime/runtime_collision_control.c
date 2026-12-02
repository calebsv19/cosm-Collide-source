#include "runtime/runtime_collision_control.h"
#include "control/collision_control.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <unistd.h>
int ball_runtime_collision_control_dispatch(int argc,char **argv) {
    if(argc<2||strcmp(argv[1],"--collision-control"))return -1;
    if((argc!=4&&argc!=5)||(strcmp(argv[2],"inspect")&&strcmp(argv[2],"control")))return 2;
    uint64_t seed=0;if(!argv[3][0])return 2;
    for(const char *p=argv[3];*p;++p){if(*p<'0'||*p>'9'||seed>(UINT64_MAX-(unsigned)(*p-'0'))/10)return 2;seed=seed*10+(unsigned)(*p-'0');}
    const char *root=getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");if(!root||!root[0])root="assets";
    BallCollisionSession *session=NULL;BallSessionError error;
    if(argc==5)error=ball_collision_document_load(root,argv[4],&session);
    else {BallSessionConfig config={root,BALL_COLLISION_SESSION_PROFILE,seed};error=ball_collision_session_create(&config,&session);}
    if(error){fprintf(stderr,"collision_control startup=%s\n",ball_collision_session_error_name(error));return 1;}
    BallControl *control=ball_control_create(session,false,!strcmp(argv[2],"control"));
    if(!control){ball_collision_session_destroy(session);return 1;}
    char line[BALL_CONTROL_REQUEST_BYTES];size_t used=0;bool oversize=false;int result=0;
    for(;;) {
        fd_set fds;FD_ZERO(&fds);FD_SET(STDIN_FILENO,&fds);struct timeval wait={0,5000};
        int ready=select(STDIN_FILENO+1,&fds,NULL,NULL,&wait);
        if(ready<0){if(errno==EINTR)continue;result=1;break;}
        if(ready){char chunk[256];ssize_t count=read(STDIN_FILENO,chunk,sizeof(chunk));if(count<=0){if(count<0&&errno==EINTR)continue;break;}
            for(ssize_t i=0;i<count;++i){char ch=chunk[i];if(ch=='\n'){
                line[used]='\0';char *reply=ball_control_exchange(control,oversize?"":line);
                if(oversize){free(reply);reply=NULL;fputs("{\"ok\":false,\"error\":\"request_limit\"}\n",stdout);}
                else {fputs(reply?reply:"{\"ok\":false,\"error\":\"allocation_failed\"}",stdout);fputc('\n',stdout);}
                free(reply);if(fflush(stdout)!=0){result=1;goto done;}used=0;oversize=false;
            }else if(ch=='\0')oversize=true;else if(!oversize){if(used+1<sizeof(line))line[used++]=ch;else oversize=true;}}
        }
        ball_control_service(control);
    }
done:
    ball_control_destroy(control);ball_collision_session_destroy(session);return result;
}
