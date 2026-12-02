#ifndef BALL_BOUNCE_APP_IMPORTED_COMPOUND_PAIR_CAPTURE_H
#define BALL_BOUNCE_APP_IMPORTED_COMPOUND_PAIR_CAPTURE_H

#include "app/app_presentation.h"
#include "physics/rigid3d/rigid_imported_compound_pair_lab_3d.h"

#include <SDL2/SDL.h>
#include <stdbool.h>

typedef struct {
    const char* directory;
    bool enabled;
    bool spawn_written;
    bool first_contact_written;
    bool floor_transition_written;
    bool floor_overlap_onset_written;
    bool postcondition_written;
    bool settled_written;
    const char* pending_milestone;
    int pending_kind;
    bool pending_native;
    char pending_path[1024];
} BallImportedCompoundPairCapture;

void ball_imported_compound_pair_capture_init(
    BallImportedCompoundPairCapture* capture);
bool ball_imported_compound_pair_capture_prepare_spawn(
    BallImportedCompoundPairCapture* capture,
    BallBounceSimAppPresentation* presentation,
    const BallRigid3DImportedCompoundPairLabState* state);
bool ball_imported_compound_pair_capture_prepare_update(
    BallImportedCompoundPairCapture* capture,
    BallBounceSimAppPresentation* presentation,
    const BallRigid3DImportedCompoundPairLabState* state);
bool ball_imported_compound_pair_capture_finish(
    BallImportedCompoundPairCapture* capture,
    SDL_Surface* legacy_surface,
    const BallRigid3DImportedCompoundPairLabState* state);
bool ball_imported_compound_pair_capture_complete(
    const BallImportedCompoundPairCapture* capture);

#endif
