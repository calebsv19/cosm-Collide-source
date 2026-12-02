#ifndef BALL_BOUNCE_SIM_APP_SESSION_CONTROLLER_H
#define BALL_BOUNCE_SIM_APP_SESSION_CONTROLLER_H

typedef int (*BallBounceSimLaunchPresetFn)(const char *preset_id,
                                           void *user_context);

/* App-local navigation result; distinct from failure/normal close. */
enum { BALL_BOUNCE_SIM_DOCUMENT_RETURN_TO_MENU = 3 };
int ball_bounce_sim_run_document_session(const char *asset_root,
                                         const char *path);

int ball_bounce_sim_run_app_session(BallBounceSimLaunchPresetFn launch,
                                    void *user_context);

#endif
