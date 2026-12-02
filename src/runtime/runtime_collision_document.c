#include "runtime/runtime_collision_document.h"
#include "app/app_collision_session.h"
#include "app/app_session_controller.h"
#include "runtime/runtime_cli_dispatch.h"
#include "session/collision_experiment.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool decimal(const char *text, uint64_t *value) {
    if (!text || !text[0])
        return false;
    uint64_t result = 0;
    for (const char *p = text; *p; ++p) {
        if (*p < '0' || *p > '9' ||
            result > (UINT64_MAX - (unsigned)(*p - '0')) / 10)
            return false;
        result = result * 10 + (unsigned)(*p - '0');
    }
    *value = result;
    return true;
}
static const char *resource_root(void) {
    const char *root = getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
    return root && root[0] ? root : "assets";
}
static int usage(const char *program) {
    fprintf(
        stderr,
        "usage: %s --collision-experiment-save SEED FILE\n"
        "       %s --collision-experiment-export DOCUMENT FILE\n"
        "       %s --collision-document-run DOCUMENT TICKS RESULT CHECKPOINT\n"
        "       %s --collision-document-summary DOCUMENT TICKS\n"
        "       %s --collision-document-open DOCUMENT\n"
        "       %s --collision-project-migrate PROJECT_ROOT SEED FILE\n"
        "TICKS are additional completed ticks, with total <= 14400; unsigned "
        "decimal.\n",
        program, program, program, program, program, program);
    return 2;
}
int ball_runtime_collision_document_dispatch(int argc, char **argv) {
    static const char *const flags[] = {
        "--collision-experiment-save", "--collision-experiment-export",
        "--collision-document-run",    "--collision-document-summary",
        "--collision-document-open",   "--collision-project-migrate"};
    bool selected = false;
    /* Indexed sizeof preserves pointer sizing in the qualified fisiCs
     * candidate. */
    for (int i = 1; i < argc; ++i)
        for (size_t f = 0; f < sizeof(flags) / sizeof(flags[0]); ++f)
            if (!strncmp(argv[i], flags[f], strlen(flags[f])))
                selected = true;
    if (!selected)
        return -1;
    BallSessionError error = BALL_SESSION_OK;
    BallCollisionSession *session = NULL;
    BallCollisionExperiment experiment;
    BallSessionSnapshot *snapshot = NULL;
    uint64_t seed = 0, ticks = 0;
    if (!strcmp(argv[1], flags[0])) {
        if (argc != 4 || !decimal(argv[2], &seed))
            return usage(argv[0]);
        error = ball_collision_experiment_default(resource_root(), seed,
                                                  &experiment);
        if (!error)
            error = ball_collision_experiment_write(argv[3], &experiment);
    } else if (!strcmp(argv[1], flags[5])) {
        if (argc != 5 || !decimal(argv[3], &seed))
            return usage(argv[0]);
        error = ball_collision_experiment_migrate(argv[2], resource_root(),
                                                  seed, &experiment);
        if (!error)
            error = ball_collision_experiment_write(argv[4], &experiment);
    } else if (!strcmp(argv[1], flags[4])) {
        if (argc != 3)
            return usage(argv[0]);
        int result =
            ball_bounce_sim_run_document_session(resource_root(), argv[2]);
        if (result == BALL_BOUNCE_SIM_DOCUMENT_RETURN_TO_MENU) {
            char *menu_argv[] = {argv[0], "--simulation-menu"};
            return ball_bounce_sim_dispatch_modes(2, menu_argv);
        }
        return result;
    } else {
        const bool run = !strcmp(argv[1], flags[2]),
                   summary = !strcmp(argv[1], flags[3]),
                   export_input = !strcmp(argv[1], flags[1]);
        if ((!run && !summary && !export_input) || (run && argc != 6) ||
            (summary && argc != 4) || (export_input && argc != 4))
            return usage(argv[0]);
        if (!export_input &&
            (!decimal(argv[3], &ticks) || ticks > BALL_CHECKPOINT_MAX_TICKS))
            return usage(argv[0]);
        /* Result and checkpoint are independent atomic documents. Refuse exact
         * path aliases that could replace the run input or overwrite each
         * other. */
        if (run && (!strcmp(argv[2], argv[4]) || !strcmp(argv[2], argv[5]) ||
                    !strcmp(argv[4], argv[5])))
            return usage(argv[0]);
        error =
            ball_collision_document_load(resource_root(), argv[2], &session);
        if (!error && export_input)
            error = ball_collision_session_save_experiment(session, argv[3]);
        if (!error && !export_input) {
            snapshot = calloc(1, sizeof(*snapshot));
            if (!snapshot)
                error = BALL_SESSION_ALLOCATION;
            if (!error)
                error = ball_collision_session_readback(session, snapshot);
            if (!error && ticks > BALL_CHECKPOINT_MAX_TICKS - snapshot->tick)
                error = BALL_SESSION_LIMIT;
            for (uint64_t i = 0; !error && i < ticks; ++i)
                error = ball_collision_session_step(session);
            if (!error && run)
                error = ball_collision_session_write_result(session, argv[4]);
            if (!error && run)
                error =
                    ball_collision_session_save_checkpoint(session, argv[5]);
            if (!error) {
                error = ball_collision_session_readback(session, snapshot);
                if (!error)
                    printf("{\"schema\":\"ball_collision_document_summary_v1\","
                           "\"tick\":%" PRIu64 ",\"revision\":%" PRIu64
                           ",\"input_sha256\":\"%s\",\"engine_sha256\":\"%s\","
                           "\"state_digest\":\"%016" PRIx64
                           "\",\"dirty\":%s,\"sleeping\":%s}\n",
                           snapshot->tick, snapshot->revision,
                           snapshot->input_sha256, snapshot->engine_sha256,
                           snapshot->state_digest,
                           snapshot->document_dirty ? "true" : "false",
                           snapshot->sleeping ? "true" : "false");
            }
        }
    }
    if (error)
        fprintf(stderr, "collision_document error=%s\n",
                ball_collision_session_error_name(error));
    free(snapshot);
    ball_collision_session_destroy(session);
    return error ? 1 : 0;
}
