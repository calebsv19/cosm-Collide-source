#include "app/app_imported_compound_pair_capture.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
    BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_NONE = 0,
    BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_SPAWN = 1,
    BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_FIRST_CONTACT = 2,
    BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_FLOOR_TRANSITION = 3,
    BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_FLOOR_OVERLAP_ONSET = 4,
    BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_POSTCONDITION = 5,
    BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_SETTLED = 6
};

static bool* written_flag(
    BallImportedCompoundPairCapture* capture, int kind) {
    if (capture == NULL) return NULL;
    switch (kind) {
        case BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_SPAWN:
            return &capture->spawn_written;
        case BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_FIRST_CONTACT:
            return &capture->first_contact_written;
        case BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_FLOOR_TRANSITION:
            return &capture->floor_transition_written;
        case BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_FLOOR_OVERLAP_ONSET:
            return &capture->floor_overlap_onset_written;
        case BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_POSTCONDITION:
            return &capture->postcondition_written;
        case BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_SETTLED:
            return &capture->settled_written;
        default:
            return NULL;
    }
}

static bool prepare_milestone(
    BallImportedCompoundPairCapture* capture,
    BallBounceSimAppPresentation* presentation,
    const BallRigid3DImportedCompoundPairLabState* state,
    const char* milestone, int kind) {
    bool* written = written_flag(capture, kind);
    if (capture == NULL || !capture->enabled || (written && *written)) return true;
    if (state == NULL || milestone == NULL || written == NULL ||
        capture->pending_kind != BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_NONE)
        return false;
    const int count = snprintf(
        capture->pending_path, sizeof(capture->pending_path),
        "%s/phase38_r3_installed_%s.bmp",
        capture->directory, milestone);
    if (count <= 0 || (size_t)count >= sizeof(capture->pending_path))
        return false;
    capture->pending_milestone = milestone;
    capture->pending_kind = kind;
    capture->pending_native = presentation != NULL &&
        ball_bounce_sim_app_presentation_backend_kind(presentation) ==
            BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN;
    if (capture->pending_native &&
        !ball_bounce_sim_app_presentation_request_capture(
            presentation, capture->pending_path)) {
        capture->pending_milestone = NULL;
        capture->pending_kind = BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_NONE;
        capture->pending_native = false;
        capture->pending_path[0] = '\0';
        return false;
    }
    return true;
}

void ball_imported_compound_pair_capture_init(
    BallImportedCompoundPairCapture* capture) {
    if (capture == NULL) return;
    *capture = (BallImportedCompoundPairCapture){0};
    capture->directory = getenv("BALL_P38_INSTALLED_CAPTURE_DIR");
    capture->enabled = capture->directory != NULL &&
        capture->directory[0] != '\0';
}

bool ball_imported_compound_pair_capture_prepare_spawn(
    BallImportedCompoundPairCapture* capture,
    BallBounceSimAppPresentation* presentation,
    const BallRigid3DImportedCompoundPairLabState* state) {
    if (capture == NULL) return false;
    return prepare_milestone(
        capture, presentation, state, "spawn",
        BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_SPAWN);
}

bool ball_imported_compound_pair_capture_prepare_update(
    BallImportedCompoundPairCapture* capture,
    BallBounceSimAppPresentation* presentation,
    const BallRigid3DImportedCompoundPairLabState* state) {
    if (capture == NULL || state == NULL) return false;
    if (!capture->enabled) return true;
    if (state->first_contact_snapshot_valid && !capture->first_contact_written)
        return prepare_milestone(
            capture, presentation, state, "first_contact",
            BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_FIRST_CONTACT);
    if (state->first_floor_contact_frame >= 0 &&
        !capture->floor_transition_written)
        return prepare_milestone(
            capture, presentation, state, "floor_transition",
            BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_FLOOR_TRANSITION);
    if (state->floor_coincident_body_overlap_frames > 0u &&
        !capture->floor_overlap_onset_written)
        return prepare_milestone(
            capture, presentation, state, "floor_overlap_onset",
            BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_FLOOR_OVERLAP_ONSET);
    if (state->postcondition_challenge_frames >= 360u &&
        !capture->postcondition_written)
        return prepare_milestone(
            capture, presentation, state, "postcondition",
            BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_POSTCONDITION);
    if (state->frame >= 3000u && state->both_sleeping &&
        state->sleeping_hold_frames >= 600u && !capture->settled_written)
        return prepare_milestone(
            capture, presentation, state, "settled",
            BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_SETTLED);
    return true;
}

bool ball_imported_compound_pair_capture_finish(
    BallImportedCompoundPairCapture* capture,
    SDL_Surface* legacy_surface,
    const BallRigid3DImportedCompoundPairLabState* state) {
    bool* written;
    if (capture == NULL || !capture->enabled ||
        capture->pending_kind == BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_NONE)
        return true;
    written = written_flag(capture, capture->pending_kind);
    if (written == NULL || state == NULL ||
        (!capture->pending_native &&
         (legacy_surface == NULL ||
          SDL_SaveBMP(legacy_surface, capture->pending_path) != 0)))
        return false;
    *written = true;
    printf("installed_capture milestone=%s frame=%lu backend=%s path=%s\n",
           capture->pending_milestone, state->frame,
           capture->pending_native ? "vulkan" : "sdl_oracle",
           capture->pending_path);
    capture->pending_milestone = NULL;
    capture->pending_kind = BALL_IMPORTED_COMPOUND_PAIR_CAPTURE_NONE;
    capture->pending_native = false;
    capture->pending_path[0] = '\0';
    return true;
}

bool ball_imported_compound_pair_capture_complete(
    const BallImportedCompoundPairCapture* capture) {
    return capture != NULL && capture->enabled && capture->spawn_written &&
        capture->first_contact_written && capture->floor_transition_written &&
        capture->floor_overlap_onset_written && capture->postcondition_written &&
        capture->settled_written;
}
