// SPDX-License-Identifier: Apache-2.0

#include "worker/worker_job_contract.h"
#include "worker/worker_request.h"

#include "app/ball_bounce_sim_types.h"
#include "artifacts/headless_artifacts.h"
#include "artifacts/rigid_collision_timeline_artifacts.h"
#include "physics/rigid2d/rigid_collision_timeline_2d.h"
#include "physics/rigid2d/rigid_runtime_2d.h"
#include "scenario/scenario_catalog.h"
#include "sim/simulation_core.h"

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char* kWorkerReplySchemaVersion = "ball_bounce_sim.worker_reply.v1";
static const char* kWorkerDurationProfile = "fixed_10s";
static const char* kWorkerFidelityProfile = "scenario_default_solver_substeps";
static const char* kWorkerArtifactProfileSummaryPreview = "summary_preview_v1";
static const char* kWorkerReplyFileName = "job_result.json";

static void print_errno_failure(const char* stage, const char* path) {
    fprintf(stderr,
            "worker job %s failed path=%s error=%s\n",
            stage ? stage : "operation",
            path ? path : "(null)",
            strerror(errno));
}

static int parse_worker_job_request(const char* path, WorkerJobRequest* request) {
    char error[256];
    if (ball_worker_request_read(path,request,error,sizeof(error)) == 0) return 0;
    fprintf(stderr,"worker job %s\n",error);
    return 1;
}

static int write_worker_job_reply(const WorkerJobRequest* request,
                                  const WorldState* world,
                                  const char* output_dir) {
    char output_path[PATH_MAX];
    FILE* stream;

    if ((size_t)snprintf(output_path, sizeof(output_path), "%s/%s", output_dir, kWorkerReplyFileName) >=
        sizeof(output_path)) {
        fprintf(stderr, "worker job reply path too long output_dir=%s file=%s\n", output_dir, kWorkerReplyFileName);
        return 1;
    }

    stream = fopen(output_path, "w");
    if (!stream) {
        print_errno_failure("reply_open", output_path);
        return 1;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"schema_version\": \"%s\",\n", kWorkerReplySchemaVersion);
    fprintf(stream, "  \"status\": \"succeeded\",\n");
    fprintf(stream, "  \"run_id\": \"%s\",\n", request->run_id);
    fprintf(stream, "  \"scenario\": \"%s\",\n", request->scenario_name);
    fprintf(stream, "  \"duration_profile\": \"%s\",\n", kWorkerDurationProfile);
    fprintf(stream, "  \"fidelity_profile\": \"%s\",\n", kWorkerFidelityProfile);
    fprintf(stream, "  \"artifact_profile\": \"%s\",\n", kWorkerArtifactProfileSummaryPreview);
    fprintf(stream, "  \"fixed_tick_hz\": %d,\n", FIXED_TICK_HZ);
    fprintf(stream, "  \"ticks\": %d,\n", HEADLESS_CONTRACT_TICKS);
    fprintf(stream, "  \"simulation_time_s\": %.6f,\n", world->simulation_time_s);
    fprintf(stream, "  \"total_kinetic_energy_j\": %.6f,\n", world_total_kinetic_energy(world));
    fprintf(stream, "  \"artifacts\": {\n");
    fprintf(stream, "    \"summary_json\": \"summary.json\",\n");
    fprintf(stream, "    \"preview_bmp\": \"preview.bmp\"\n");
    fprintf(stream, "  }\n");
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        print_errno_failure("reply_close", output_path);
        return 1;
    }

    return 0;
}

static int write_worker_timeline_reply(const WorkerJobRequest* request,
                                       const BallRigidCollisionTimelineSummary2D* summary,
                                       const char* output_dir) {
    char output_path[PATH_MAX];
    FILE* stream;

    if ((size_t)snprintf(output_path, sizeof(output_path), "%s/%s", output_dir, kWorkerReplyFileName) >=
        sizeof(output_path)) {
        fprintf(stderr, "worker job reply path too long output_dir=%s file=%s\n", output_dir, kWorkerReplyFileName);
        return 1;
    }

    stream = fopen(output_path, "w");
    if (!stream) {
        print_errno_failure("reply_open", output_path);
        return 1;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"schema_version\": \"%s\",\n", kWorkerReplySchemaVersion);
    fprintf(stream, "  \"status\": \"succeeded\",\n");
    fprintf(stream, "  \"run_id\": \"%s\",\n", request->run_id);
    fprintf(stream, "  \"artifact_profile\": \"%s\",\n", request->artifact_profile);
    fprintf(stream, "  \"timeline_profile\": \"%s\",\n", request->timeline_profile);
    fprintf(stream, "  \"scene\": \"%s\",\n", summary->scene_name);
    fprintf(stream, "  \"fixed_tick_hz\": %d,\n", summary->fixed_tick_hz);
    fprintf(stream, "  \"frames\": %d,\n", summary->frame_count);
    fprintf(stream, "  \"first_contact_frame\": %d,\n", summary->first_contact_frame);
    fprintf(stream, "  \"first_contact_time_s\": %.6f,\n", summary->first_contact_time_s);
    fprintf(stream, "  \"final_separation_m\": %.6f,\n", summary->final_separation_m);
    fprintf(stream, "  \"artifacts\": {\n");
    fprintf(stream, "    \"timeline_summary_json\": \"timeline_summary.json\",\n");
    fprintf(stream, "    \"artifact_manifest_json\": \"artifact_manifest.json\",\n");
    fprintf(stream, "    \"frames_dir\": \"frames\",\n");
    fprintf(stream, "    \"first_frame_bmp\": \"frames/frame_0000.bmp\",\n");
    fprintf(stream, "    \"first_contact_frame_bmp\": \"frames/frame_%04d.bmp\",\n", summary->first_contact_frame);
    fprintf(stream, "    \"final_frame_bmp\": \"frames/frame_%04d.bmp\"\n", summary->frame_count);
    fprintf(stream, "  }\n");
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        print_errno_failure("reply_close", output_path);
        return 1;
    }

    return 0;
}

int run_worker_job_contract(const char* request_path, const char* output_dir) {
    WorkerJobRequest request;
    const ScenarioSeed* scenario;
    WorldState world;
    BallRigidCollisionTimelineSummary2D timeline_summary;

    if (!request_path || request_path[0] == '\0') {
        fprintf(stderr, "worker job mode requires --worker-job=request.json\n");
        return 2;
    }
    if (!output_dir || output_dir[0] == '\0') {
        fprintf(stderr, "worker job mode requires --output-dir=dir\n");
        return 2;
    }
    if (parse_worker_job_request(request_path, &request) != 0) {
        return 2;
    }

    if (request.kind == WORKER_JOB_KIND_RIGID_COLLISION_TIMELINE) {
        if (!ball_rigid_collision_timeline_summary_init(request.timeline_profile, &timeline_summary)) {
            fprintf(stderr, "worker job failed to build timeline_profile=%s\n", request.timeline_profile);
            return 1;
        }
        if (write_rigid_collision_timeline_artifacts(&timeline_summary, output_dir) != 0) {
            return 1;
        }
        if (write_worker_timeline_reply(&request, &timeline_summary, output_dir) != 0) {
            return 1;
        }

        return 0;
    }

    scenario = scenario_seed_at(request.scenario_index);
    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", request.scenario_index);
        return 1;
    }

    world_reset(&world, request.scenario_index);
    world_run_fixed_ticks(&world, HEADLESS_CONTRACT_TICKS);

    if (write_headless_artifacts(&world, HEADLESS_CONTRACT_TICKS, output_dir, BALL_RIGID_RUNTIME_RENDER_OFF) != 0) {
        return 1;
    }
    if (write_worker_job_reply(&request, &world, output_dir) != 0) {
        return 1;
    }

    return 0;
}
