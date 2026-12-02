#define _DARWIN_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#include "app/app_collision_family.h"
#include "app/app_collision_family_controls.h"
#include "app/ball_control_strip.h"
#include "render/ball_ui_painter.h"
#include "app/app_presentation.h"
#include "app/app_session_control.h"
#include "interop/collision_family_owner.h"
#include "interop/collision_scene_host.h"
#include "render/ball_bounce_sim_render3d.h"
#include <SDL2/SDL_ttf.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
static const cJSON* field(const cJSON* j,const char* key){return cJSON_GetObjectItemCaseSensitive(j,key);}
int ball_collision_family_app(const char* profile){
    BallCollisionFamilyOwner* owner=ball_collision_family_create(profile);
    BallSceneControlHost* host=NULL;SDL_Window* window=NULL;
    BallControlStrip strip={0};
    BallBounceSimAppPresentation presentation={0};BallRender3DViewSummary summary;
    bool sdl=false,ttf=false,temporary=false;int result=1;
    char root[2048]="/tmp/bbf7-ui-XXXXXX";
    const char* configured=getenv("BALL_FAMILY_OUTPUT_ROOT");
    if(configured){if(strlen(configured)>=sizeof(root))goto done;strcpy(root,configured);}
    else{if(!mkdtemp(root))goto done;temporary=true;}
    if(!owner)goto done;
    host=ball_family_host_create(owner,root,true,true);
    if(!host||!ball_scene_host_start_endpoint(host)){fprintf(stderr,"Family private endpoint admission failed: %s\n",root);goto done;}
    fprintf(stderr,"ball_family_endpoint=%s/endpoint.json\n",root);
    if(SDL_Init(SDL_INIT_VIDEO))goto done;sdl=true;
    if(TTF_Init())goto done;ttf=true;
    if(!ball_control_strip_init(&strip)||!ball_control_strip_sync(&strip,1,1))goto done;
    window=SDL_CreateWindow("Ball Bounce - Native Family Controls",SDL_WINDOWPOS_CENTERED,SDL_WINDOWPOS_CENTERED,1160,780,ball_bounce_sim_app_presentation_window_flags());
    if(!window)goto done;SDL_SetWindowMinimumSize(window,800,600);
    if(!ball_bounce_sim_app_presentation_init(&presentation,window,BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES))goto done;
    BallRigid3DMultiSphereRuntimeState initial_spheres;
    BallRigid3DBoxBoxDynamicRuntimeState initial_boxes;
    if(ball_collision_family_spheres_copy(owner,&initial_spheres)){
        if(!ball_render3d_view_summary_native_z_up_init(initial_spheres.bounds_min_m,initial_spheres.bounds_max_m,&summary))goto done;
    }else if(ball_collision_family_boxes_copy(owner,&initial_boxes)){
        if(!ball_render3d_view_summary_native_z_up_init(initial_boxes.bounds_min_m,initial_boxes.bounds_max_m,&summary))goto done;
    }else goto done;
    const char* names[5]={"Play / Pause","Step 1","Step 32","Replay","Export cache"};
    char message[256]="Ready, paused. Exact 60 Hz; copied native poses; no editing or checkpoint resume.";
    bool quit=false;Uint64 previous=SDL_GetPerformanceCounter();unsigned proof_stage=0;
    while(!quit){
        if(!ball_control_strip_sync(&strip,ball_bounce_sim_app_presentation_backing_scale(&presentation),!ball_scene_host_job_running(host)))goto done;
        SDL_Event event;
        while(SDL_PollEvent(&event)){
            if(event.type==SDL_QUIT)quit=true;
            else if(event.type==SDL_KEYDOWN && (event.key.keysym.sym==SDLK_ESCAPE||event.key.keysym.sym==SDLK_q)){
                quit=true;if(event.key.keysym.sym==SDLK_ESCAPE)ball_bounce_sim_app_session_record_escape();
            }
            int button=-1;
            cJSON* reply=ball_collision_family_control_event(owner,host,&strip,&event,&button);
            if(reply){
                const cJSON* err=field(reply,"error");
                snprintf(message,sizeof(message),"%s: %s",names[button],cJSON_IsTrue(field(reply,"ok"))?"accepted":cJSON_IsString(err)?err->valuestring:"refused");cJSON_Delete(reply);
            }
        }
        ball_scene_host_poll(host);
        Uint64 now=SDL_GetPerformanceCounter();double dt=(double)(now-previous)/SDL_GetPerformanceFrequency();previous=now;
        if(!ball_scene_host_job_running(host)&&!ball_collision_family_advance(owner,dt))snprintf(message,sizeof(message),"Runtime: %s; accepted poses preserved. Replay to recover.",ball_collision_family_error(owner));
        /* SDL resizes its renderer in place; refresh metrics on both backends. */
        if(!ball_bounce_sim_app_presentation_sync(&presentation))goto done;
        SDL_Renderer* renderer=ball_bounce_sim_app_presentation_canvas(&presentation);if(!renderer)goto done;
        float scale=ball_bounce_sim_app_presentation_backing_scale(&presentation);
        ball_ui_painter_begin(renderer,presentation.logical_width,presentation.logical_height);
        SDL_Rect viewport={0,(int)(202*scale),presentation.drawable_width,presentation.drawable_height-(int)(247*scale)};
        if(viewport.h<=0||!ball_render3d_view_summary_resize(&summary,viewport.w,viewport.h))goto done;
        if(SDL_RenderSetViewport(renderer,&viewport))goto done;
        BallRigid3DMultiSphereRuntimeState spheres;BallRigid3DBoxBoxDynamicRuntimeState boxes;
        if(ball_collision_family_spheres_copy(owner,&spheres))ball_bounce_sim_render3d_draw_multi_sphere_runtime(renderer,&summary,&spheres);
        else if(ball_collision_family_boxes_copy(owner,&boxes))ball_bounce_sim_render3d_draw_box_box_dynamic_runtime(renderer,&summary,&boxes);
        SDL_RenderSetViewport(renderer,NULL);SDL_RenderSetScale(renderer,scale,scale);
        ball_ui_painter_clip(renderer,NULL);
        SDL_Rect panel={0,0,presentation.logical_width,202};SDL_SetRenderDrawColor(renderer,19,25,35,255);ball_ui_painter_fill_current(renderer,&panel);
        ball_control_strip_text(&strip,renderer,20,18,!strcmp(profile,"multi_sphere_gravity_box_z_up_v2")?"Multi-Sphere Gravity Box":"Dynamic Box Pair");
        if(!ball_control_strip_draw(&strip,renderer,names))goto done;
        cJSON* status=ball_collision_family_status(owner);char clock[256];
        snprintf(clock,sizeof(clock),"Tick %u / %u | %s | revision %s | %s",ball_collision_family_tick(owner),BALL_FAMILY_LIMIT,cJSON_IsTrue(field(status,"paused"))?"Paused":"Playing",field(status,"revision")->valuestring,ball_scene_host_job_running(host)?"MCP job owns stepping":"UI / MCP same owner");
        ball_control_strip_text(&strip,renderer,20,110,clock);
        BallCollisionFamilyFrame frame;char diagnostic[256];
        if(ball_collision_family_frame(owner,ball_collision_family_tick(owner),&frame)){
            snprintf(diagnostic,sizeof(diagnostic),"Bodies %u | pair contacts %d | wall contacts %d | containment violations %d | cap %.0f/frame",frame.body_count,frame.pair_contacts,frame.wall_contacts,frame.containment_violations,field(status,"maximum_ticks_per_frame")->valuedouble);
            ball_control_strip_text(&strip,renderer,20,140,diagnostic);
        }
        ball_control_strip_text(&strip,renderer,20,168,message);cJSON_Delete(status);
        ball_control_strip_text(&strip,renderer,20,presentation.logical_height-35,"Space: play/pause   Right: exact step   R: replay   Esc: close. Cache export has no renderer bridge.");
        SDL_RenderSetScale(renderer,1,1);
        BallBounceSimPresentationProofResult proof=ball_bounce_sim_app_presentation_present_profile_proof(&presentation,"native_family",profile,&proof_stage);
        if(proof==BALL_BOUNCE_SIM_PRESENTATION_PROOF_FAILED)goto done;
        if(proof==BALL_BOUNCE_SIM_PRESENTATION_PROOF_COMPLETE)quit=true;
        SDL_Delay(8);
    }
    result=0;
done:
    ball_control_strip_destroy(&strip);ball_bounce_sim_app_presentation_destroy(&presentation);
    if(window)SDL_DestroyWindow(window);if(ttf)TTF_Quit();if(sdl)SDL_Quit();
    ball_scene_host_destroy(host);ball_collision_family_destroy(owner);
    if(temporary)rmdir(root);return result;
}
