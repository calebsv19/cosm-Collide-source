#include "runtime/runtime_collision_session.h"
#include "session/collision_session.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool decimal_u64(const char* text, uint64_t* value) {
    if (!text || !text[0]) return false;
    uint64_t result=0;
    for (const char* p=text; *p; ++p) {
        if (*p<'0' || *p>'9') return false;
        const unsigned digit=(unsigned)(*p-'0');
        if (result>(UINT64_MAX-digit)/10) return false;
        result=result*10+digit;
    }
    *value=result; return true;
}
int ball_runtime_collision_session_dispatch(int argc, char** argv) {
    const char* flag="--collision-session-summary";
    bool selected=false;
    for (int i=1; i<argc; ++i)
        if (!strncmp(argv[i],flag,strlen(flag))) selected=true;
    if (!selected) return -1;
    uint64_t seed=0,ticks=0;
    if (argc!=5 || strcmp(argv[1],flag) || !decimal_u64(argv[3],&seed) ||
        !decimal_u64(argv[4],&ticks) || ticks>14400) {
        fprintf(stderr,"usage: %s --collision-session-summary PROFILE SEED TICKS (decimal, TICKS <= 14400)\n",argv[0]);
        return 2;
    }
    const char* root=getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
    const BallSessionConfig c={root && root[0] ? root : "assets",argv[2],seed};
    BallCollisionSession* s=NULL;
    BallSessionError e=ball_collision_session_create(&c,&s);
    for (uint64_t i=0; !e && i<ticks; ++i) e=ball_collision_session_step(s);
    BallSessionSnapshot* snapshot=calloc(1,sizeof(*snapshot));
    BallSessionStatus status={0};
    if (!snapshot) e=BALL_SESSION_ALLOCATION;
    if (s && snapshot) {
        ball_collision_session_readback(s,snapshot);
        ball_collision_session_status(s,&status);
    }
    if (e) fprintf(stderr,"collision_session error=%s tick=%" PRIu64 " failed_pass=%u solver_failure=%d\n",
        ball_collision_session_error_name(e),snapshot ? snapshot->tick : 0,status.failed_pass_id,status.solver_failure);
    else {
        const BallRigidBody3D* b=&snapshot->bodies[0];
        printf("{\"schema\":\"ball_collision_session_summary_v1\",\"profile\":\"%s\","
            "\"mode\":\"live_execution\",\"seed\":\"%" PRIu64 "\",\"tick\":%" PRIu64 ","
            "\"revision\":%" PRIu64 ",\"time_s\":%.17g,\"fixed_dt_s\":%.17g,"
            "\"coordinate_system\":\"%s\",\"body_count\":%zu,\"state_digest\":\"%016" PRIx64 "\","
            "\"position_m\":[%.17g,%.17g,%.17g],\"orientation_wxyz\":[%.17g,%.17g,%.17g,%.17g],"
            "\"velocity_mps\":[%.17g,%.17g,%.17g],\"angular_velocity_radps\":[%.17g,%.17g,%.17g],"
            "\"contact_ticks\":%lu,\"sleeping\":%s,\"max_penetration_m\":%.17g}\n",
            snapshot->profile,snapshot->seed,snapshot->tick,snapshot->revision,snapshot->simulation_time_s,
            snapshot->fixed_dt_s,snapshot->coordinate_system,snapshot->body_count,snapshot->state_digest,
            b->position_m.x,b->position_m.y,b->position_m.z,b->orientation.w,b->orientation.x,b->orientation.y,b->orientation.z,
            b->velocity_mps.x,b->velocity_mps.y,b->velocity_mps.z,
            b->angular_velocity_radps.x,b->angular_velocity_radps.y,b->angular_velocity_radps.z,
            snapshot->contact_ticks,snapshot->sleeping ? "true" : "false",snapshot->maximum_penetration_m);
    }
    free(snapshot); ball_collision_session_destroy(s); return e ? 1 : 0;
}
