/* SDL presentation consumes copied poses; the native owner owns every solve. */
#include "app/app_collision_scene.h"
#include "app/app_presentation.h"
#include "app/ball_control_strip.h"
#include "render/ball_ui_painter.h"
#include "interop/collision_scene_host.h"
#include <SDL.h>
#include <SDL_ttf.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static const cJSON* get(const cJSON* j,const char* k){return cJSON_GetObjectItemCaseSensitive(j,k);}
static double number(const cJSON* j,int i){return cJSON_GetArrayItem(j,i)->valuedouble;}
static SDL_Point project(double x,double y,double z,int w,int h){double scale=fmin((w-60)/22.0,(h-240)/14.0);return (SDL_Point){(int)(w*.5+scale*(x+.45*y)),(int)(190+(h-210)*.5-scale*((z-5)+.25*y))};}
static void line(SDL_Renderer* r,double a[3],double b[3],int w,int h){SDL_Point p=project(a[0],a[1],a[2],w,h),q=project(b[0],b[1],b[2],w,h);ball_ui_painter_line(r,p.x,p.y,q.x,q.y);}
static void mesh(SDL_Renderer* r,const cJSON* m,const cJSON* pose,BallCollisionPrincipalFrame3D frame,int w,int h){
 const cJSON* vertices=get(m,"vertices"),*triangles=get(m,"triangles"),*pos=get(pose,"position_m"),*quat=get(pose,"orientation_wxyz");int count=cJSON_GetArraySize(vertices);double (*world)[3]=calloc((size_t)count,sizeof(*world));if(!world)return;
 double qw=number(quat,0),qx=number(quat,1),qy=number(quat,2),qz=number(quat,3);double rot[3][3]={{1-2*(qy*qy+qz*qz),2*(qx*qy-qz*qw),2*(qx*qz+qy*qw)},{2*(qx*qy+qz*qw),1-2*(qx*qx+qz*qz),2*(qy*qz-qx*qw)},{2*(qx*qz-qy*qw),2*(qy*qz+qx*qw),1-2*(qx*qx+qy*qy)}};
 for(int i=0;i<count;++i){const cJSON* v=cJSON_GetArrayItem(vertices,i);double d[3]={get(v,"x")->valuedouble-frame.source_center_m.x,get(v,"y")->valuedouble-frame.source_center_m.y,get(v,"z")->valuedouble-frame.source_center_m.z},p[3]={0};for(int a=0;a<3;++a)for(int b=0;b<3;++b)p[a]+=frame.principal_to_source.m[b][a]*d[b];for(int a=0;a<3;++a){world[i][a]=number(pos,a);for(int b=0;b<3;++b)world[i][a]+=rot[a][b]*p[b];}}
 for(const cJSON* t=triangles->child;t;t=t->next){int ids[3]={get(t,"a")->valueint,get(t,"b")->valueint,get(t,"c")->valueint};for(int a=0;a<3;++a)if(ids[a]>=0&&ids[a]<count&&ids[(a+1)%3]>=0&&ids[(a+1)%3]<count)line(r,world[ids[a]],world[ids[(a+1)%3]],w,h);}free(world);
}
int ball_collision_scene_app_dispatch(int argc,char** argv){
 if(argc<2||strcmp(argv[1],"--collision-scene-ui"))return -1;if(argc!=5){fprintf(stderr,"usage: --collision-scene-ui RESOURCE_ROOT COMPILED_RUNTIME PRIVATE_OUTPUT_ROOT\n");return 2;}
 BallCollisionSceneOwner* owner=ball_collision_scene_owner_create(argv[2],argv[3]);BallSceneControlHost* host=NULL;SDL_Window* window=NULL;SDL_Renderer* renderer=NULL;BallControlStrip strip={0};BallBounceSimAppPresentation presentation={0};cJSON* assets[2]={0};int result=1;bool sdl=false,ttf=false;
 if(!owner){fprintf(stderr,"%s\n",ball_collision_scene_owner_error());goto done;}host=ball_scene_host_create(owner,argv[4],true);if(!host||!ball_scene_host_start_endpoint(host)){fprintf(stderr,"private scene endpoint admission failed\n");goto done;}
 char parent[2048];if(strlen(argv[3])>=sizeof(parent))goto done;strcpy(parent,argv[3]);char* slash=strrchr(parent,'/');if(!slash)goto done;*slash=0;
 const char* ids[2]={"mesh_c2_u_channel","mesh_c1_l_bracket"};BallCollisionPrincipalFrame3D frames[2];for(unsigned i=0;i<2;++i){char path[2304];snprintf(path,sizeof(path),"%s/assets/mesh_assets/%s.runtime.json",parent,ids[i]);char* bytes=ball_scene_read_file(path,262144);assets[i]=ball_scene_json_parse(bytes);free(bytes);if(!assets[i]||!ball_collision_scene_owner_source_frame(owner,i,&frames[i]))goto done;}
 if(SDL_Init(SDL_INIT_VIDEO))goto done;sdl=true;if(TTF_Init())goto done;ttf=true;
 if(!ball_control_strip_init(&strip))goto done;
 window=SDL_CreateWindow("Ball Bounce - Central Scene",SDL_WINDOWPOS_CENTERED,SDL_WINDOWPOS_CENTERED,1160,780,SDL_WINDOW_SHOWN|ball_bounce_sim_app_presentation_window_flags());if(!window)goto done;SDL_SetWindowMinimumSize(window,800,600);
 if(!ball_bounce_sim_app_presentation_init(&presentation,window,BALL_BOUNCE_SIM_PRESENTATION_LOGICAL_COORDINATES))goto done;renderer=ball_bounce_sim_app_presentation_canvas(&presentation);
 const char* labels[5]={"Play / Pause","Step 1","Step 32","Replay","Export"};const char* ops[5]={"set_running","step","step","replay","export"};char message[256]="Ready. Exact 240 Hz; C2 orange / C1 green; no gravity.";bool quit=false;unsigned proof_stage=0;uint64_t previous=SDL_GetPerformanceCounter();
 while(!quit){cJSON* status=ball_collision_scene_owner_status(owner);bool paused=cJSON_IsTrue(get(status,"paused"));bool busy=ball_scene_host_job_running(host);if(!ball_bounce_sim_app_presentation_sync(&presentation)||!ball_control_strip_sync(&strip,ball_bounce_sim_app_presentation_backing_scale(&presentation),!busy))goto done;renderer=ball_bounce_sim_app_presentation_canvas(&presentation);SDL_Event event;
  while(SDL_PollEvent(&event)){if(event.type==SDL_QUIT)quit=true;int claimed=0;int action=ball_control_strip_event(&strip,&event,&claimed);int button=action?action-1:-1;if(event.type==SDL_KEYDOWN&&event.key.keysym.sym==SDLK_ESCAPE)quit=true;if(!claimed&&event.type==SDL_KEYDOWN&&!event.key.repeat){if(event.key.keysym.sym==SDLK_ESCAPE)quit=true;else if(event.key.keysym.sym==SDLK_SPACE)button=0;else if(event.key.keysym.sym==SDLK_RIGHT)button=1;else if(event.key.keysym.sym==SDLK_r)button=3;}
   if(button>=0&&!ball_scene_host_job_running(host)){cJSON* args=cJSON_CreateObject();if(button==0)cJSON_AddBoolToObject(args,"running",paused);if(button==1||button==2)cJSON_AddStringToObject(args,"ticks",button==1?"1":"32");if(button==4)cJSON_AddStringToObject(args,"output_bytes","8388608");cJSON* reply=ball_scene_host_ui_command(host,ops[button],args);const cJSON* err=get(reply,"error");snprintf(message,sizeof(message),"%s: %s",labels[button],cJSON_IsTrue(get(reply,"ok"))?"accepted":cJSON_IsString(err)?err->valuestring:"refused");cJSON_Delete(reply);}
  }cJSON_Delete(status);ball_scene_host_poll(host);uint64_t now=SDL_GetPerformanceCounter();double dt=(double)(now-previous)/SDL_GetPerformanceFrequency();previous=now;if(!ball_scene_host_job_running(host))ball_collision_scene_owner_advance(owner,dt);
  status=ball_collision_scene_owner_status(owner);cJSON* pose=ball_collision_scene_owner_snapshot(owner,ball_collision_scene_owner_tick(owner));int w,h;SDL_GetWindowSize(window,&w,&h);SDL_SetRenderDrawColor(renderer,19,25,35,255);ball_ui_painter_begin_canvas(renderer);ball_ui_painter_clear_current(renderer);ball_control_strip_text(&strip,renderer,20,18,"Central scene collision - copied native poses");
  if(!ball_control_strip_draw(&strip,renderer,labels)){cJSON_Delete(pose);cJSON_Delete(status);goto done;}
  char clock[256];snprintf(clock,sizeof(clock),"Tick %u / 720 | %s | %s | revision %s",ball_collision_scene_owner_tick(owner),cJSON_IsTrue(get(status,"paused"))?"Paused":"Playing",ball_scene_host_job_running(host)?"MCP job owns stepping":"UI / MCP same owner",get(status,"revision")->valuestring);ball_control_strip_text(&strip,renderer,20,110,clock);ball_control_strip_text(&strip,renderer,20,140,message);ball_control_strip_text(&strip,renderer,20,h-35,"Space: play/pause   Right: exact step   R: replay   Esc: close. Export is create-only.");
  double corners[8][3];for(int i=0;i<8;++i){corners[i][0]=(i&1)?8:-8;corners[i][1]=(i&2)?6:-6;corners[i][2]=(i&4)?10:0;}SDL_SetRenderDrawColor(renderer,80,98,120,255);for(int i=0;i<8;++i)for(int bit=1;bit<=4;bit*=2)if(!(i&bit))line(renderer,corners[i],corners[i|bit],w,h);
  for(unsigned i=0;i<2;++i){SDL_SetRenderDrawColor(renderer,i?74:245,i?202:144,i?151:65,255);mesh(renderer,get(assets[i],"mesh"),cJSON_GetArrayItem(get(pose,"bodies"),i),frames[i],w,h);}BallBounceSimPresentationProofResult proof=ball_bounce_sim_app_presentation_present_profile_proof(&presentation,"central_scene","native_c1_c2",&proof_stage);cJSON_Delete(pose);cJSON_Delete(status);if(proof==BALL_BOUNCE_SIM_PRESENTATION_PROOF_FAILED)goto done;if(proof==BALL_BOUNCE_SIM_PRESENTATION_PROOF_COMPLETE)quit=true;SDL_Delay(8);
 }result=0;
done:for(unsigned i=0;i<2;++i)cJSON_Delete(assets[i]);ball_control_strip_destroy(&strip);ball_bounce_sim_app_presentation_destroy(&presentation);if(window)SDL_DestroyWindow(window);if(ttf)TTF_Quit();if(sdl)SDL_Quit();ball_scene_host_destroy(host);ball_collision_scene_owner_destroy(owner);return result;
}
