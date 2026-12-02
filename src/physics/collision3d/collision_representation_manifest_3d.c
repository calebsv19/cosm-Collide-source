#include "physics/collision3d/collision_representation_manifest_3d.h"

#include <stdio.h>
#include <string.h>

static unsigned capabilities(const BallCollisionRepresentationFixture3D* fixture) {
    unsigned value = BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
        BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SEMANTIC_REGIONS |
        BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SILHOUETTES |
        BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND;
    if (fixture->cavity_required)
        value |= BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_CAVITY_PROBES;
    return value;
}

bool ball_collision_representation_manifest_3d_build(BallCollisionRepresentationManifest3D* output) {
    if (output == NULL) return false;
    memset(output, 0, sizeof(*output));
    output->schema = BALL_COLLISION_REPRESENTATION_MANIFEST_3D_SCHEMA;
    for (size_t i = 0; i < BALL_COLLISION_REPRESENTATION_FIXTURE_3D_COUNT; ++i) {
        BallCollisionRepresentationSet3D set;
        ball_collision_representation_set_3d_init(&set);
        if (!ball_collision_representation_set_3d_build(
                (BallCollisionRepresentationFixtureId3D)i, &set)) {
            fprintf(stderr, "phase39a manifest: representation build failed fixture=%zu\n", i);
            ball_collision_representation_set_3d_free(&set);
            return false;
        }
        BallCollisionRepresentationManifestRecord3D* record =
            &output->records[output->record_count];
        if (!ball_collision_representation_metrics_3d_measure(
                &set, &record->metrics)) {
            fprintf(stderr, "phase39a manifest: metrics failed fixture=%zu\n", i);
            ball_collision_representation_set_3d_free(&set);
            return false;
        }
        record->fixture_id = (BallCollisionRepresentationFixtureId3D)i;
        record->calibration_id = set.fixture->calibration_id;
        record->source_asset_id = set.fixture->asset_id;
        record->capabilities = capabilities(set.fixture);
        record->reference_child_count = set.reference.part_count;
        record->compiler_child_count = set.views[1].child_count;
        record->control_child_count = 1;
        record->compiler_output_hash = set.views[1].output_hash;
        record->reference_geometry_hash = set.views[0].output_hash;
        record->control_geometry_hash = set.views[2].output_hash;
        record->compiler_source_hash = set.compiler_source_hash;
        record->compiler_settings_hash = set.compiler_settings_hash;
        record->source_volume_m3 = set.source_unit_mass.volume_m3;
        record->source_frame = set.source_principal_frame;
        record->status = record->metrics.reference_exact &&
                         record->metrics.compiler_within_fixture_thresholds &&
                         record->metrics.common_source_body &&
                         record->metrics.capacity_within_runtime_limit
            ? "accepted" : "deferred";
        ++output->record_count;
        ball_collision_representation_set_3d_free(&set);
    }
    return true;
}

const BallCollisionRepresentationManifestRecord3D* ball_collision_representation_manifest_3d_find(const BallCollisionRepresentationManifest3D*manifest,const char*id){if(!manifest||!id)return NULL;for(size_t i=0;i<manifest->record_count;++i)if(strcmp(manifest->records[i].calibration_id,id)==0)return &manifest->records[i];return NULL;}

static void write_vec(FILE* file, BallCollisionVec3 value) {
    fprintf(file, "[%.17g,%.17g,%.17g]", value.x, value.y, value.z);
}

bool ball_collision_representation_manifest_3d_write_json(const BallCollisionRepresentationManifest3D*manifest,const char*path){
    if(!manifest||!path)return false;FILE*f=fopen(path,"wb");if(!f)return false;fprintf(f,"{\n  \"schema\": \"%s\",\n  \"fixture_order\": [\"C0\",\"C1\",\"C2\",\"C3\",\"C4\",\"C5\"],\n  \"representations\": [\n",manifest->schema);
    for(size_t i=0;i<manifest->record_count;++i){const BallCollisionRepresentationManifestRecord3D*r=&manifest->records[i];const BallCollisionRepresentationRoleMetrics3D*ref=&r->metrics.roles[0],*compiler=&r->metrics.roles[1],*control=&r->metrics.roles[2];
        const BallCollisionRepresentationFixture3D* fixture =
            ball_collision_representation_fixture_3d_get(r->fixture_id);
        fprintf(f,"    {\n      \"calibration_id\": \"%s\", \"source_asset_id\": \"%s\", \"source_stl\": \"%s\", \"source_sha256\": \"%s\", \"status\": \"%s\",\n",r->calibration_id,r->source_asset_id,fixture->source_stl_path,fixture->source_sha256,r->status);
        fprintf(f,"      \"capabilities\": {\"common_source_body\": true, \"semantic_regions\": true, \"cavity_probes\": %s, \"silhouettes\": true, \"dynamic_compound\": true},\n",(r->capabilities&BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_CAVITY_PROBES)?"true":"false");
        fprintf(f,"      \"source_body\": {\"volume_m3\": %.17g, \"center_m\": ",r->source_volume_m3);write_vec(f,r->source_frame.source_center_m);fprintf(f,", \"principal_moments_m2\": ");write_vec(f,r->source_frame.unit_mass_moments_m2);fprintf(f,", \"principal_to_source\": [[%.17g,%.17g,%.17g],[%.17g,%.17g,%.17g],[%.17g,%.17g,%.17g]]},\n",r->source_frame.principal_to_source.m[0][0],r->source_frame.principal_to_source.m[0][1],r->source_frame.principal_to_source.m[0][2],r->source_frame.principal_to_source.m[1][0],r->source_frame.principal_to_source.m[1][1],r->source_frame.principal_to_source.m[1][2],r->source_frame.principal_to_source.m[2][0],r->source_frame.principal_to_source.m[2][1],r->source_frame.principal_to_source.m[2][2]);
        fprintf(f,"      \"thresholds\": {\"gap_ratio_max\": %.17g, \"fill_ratio_max\": %.17g, \"overlap_ratio_max\": %.17g, \"silhouette_mismatch_max\": %.17g, \"surface_tolerance_relative\": %.17g, \"triangle_coverage_min\": %.17g, \"triangle_ambiguous_max\": %.17g},\n",fixture->compiler_gap_ratio_max,fixture->compiler_fill_ratio_max,fixture->compiler_overlap_ratio_max,fixture->compiler_silhouette_mismatch_max,fixture->compiler_surface_tolerance_relative,fixture->compiler_triangle_coverage_min,fixture->compiler_triangle_ambiguous_max);
        fprintf(f,"      \"semantic_regions\": [");for(size_t region=0;region<r->reference_child_count;++region)fprintf(f,"%s\"%s_reference_region_%02zu\"",region?", ":"",r->source_asset_id,region);fprintf(f,"],\n      \"compiler_children_provenance\": [");for(size_t child=0;child<r->compiler_child_count;++child)fprintf(f,"%s\"%s_compiler_child_%02zu\"",child?", ":"",r->source_asset_id,child);fprintf(f,"],\n");
        fprintf(f,"      \"roles\": {\n        \"authored_reference\": {\"children\": %zu, \"geometry_hash\": \"%016llx\", \"gap_ratio\": %.17g, \"fill_ratio\": %.17g, \"overlap_ratio\": %.17g, \"silhouette_hash\": \"%016llx\"},\n",r->reference_child_count,(unsigned long long)r->reference_geometry_hash,ref->gap_ratio,ref->fill_ratio,ref->overlap_ratio,(unsigned long long)ref->silhouette_hash);
        fprintf(f,"        \"compiler_output\": {\"children\": %zu, \"source_hash\": \"%016llx\", \"settings_hash\": \"%016llx\", \"output_hash\": \"%016llx\", \"gap_ratio\": %.17g, \"fill_ratio\": %.17g, \"overlap_ratio\": %.17g, \"silhouette_mismatch_ratio\": %.17g, \"cavity_probe_clear\": %s, \"triangle_coverage_ratio\": %.17g, \"triangle_ambiguous_ratio\": %.17g, \"surface_plane_error_m\": %.17g, \"silhouette_hash\": \"%016llx\"},\n",r->compiler_child_count,(unsigned long long)r->compiler_source_hash,(unsigned long long)r->compiler_settings_hash,(unsigned long long)r->compiler_output_hash,compiler->gap_ratio,compiler->fill_ratio,compiler->overlap_ratio,compiler->silhouette_mismatch_ratio,compiler->cavity_probe_clear?"true":"false",r->metrics.compiler_triangle_coverage_ratio,r->metrics.compiler_triangle_ambiguous_ratio,r->metrics.compiler_surface_plane_error_m,(unsigned long long)compiler->silhouette_hash);
        fprintf(f,"        \"single_hull_control\": {\"children\": 1, \"geometry_hash\": \"%016llx\", \"gap_ratio\": %.17g, \"fill_ratio\": %.17g, \"overlap_ratio\": %.17g, \"silhouette_mismatch_ratio\": %.17g, \"cavity_probe_clear\": %s, \"silhouette_hash\": \"%016llx\"}\n      }\n    }%s\n",(unsigned long long)r->control_geometry_hash,control->gap_ratio,control->fill_ratio,control->overlap_ratio,control->silhouette_mismatch_ratio,control->cavity_probe_clear?"true":"false",(unsigned long long)control->silhouette_hash,i+1<manifest->record_count?",":"");
    }fprintf(f,"  ]\n}\n");return fclose(f)==0;
}

bool ball_collision_representation_manifest_3d_write_report(const BallCollisionRepresentationManifest3D*manifest,const char*path){if(!manifest||!path)return false;FILE*f=fopen(path,"wb");if(!f)return false;fprintf(f,"# Phase 39A Compound Representation Calibration\n\nSchema: `%s`\n\n| Fixture | Status | Reference | Compiler | Gap | Fill | Overlap | Cavity clear | Control fill |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|\n",manifest->schema);for(size_t i=0;i<manifest->record_count;++i){const BallCollisionRepresentationManifestRecord3D*r=&manifest->records[i];fprintf(f,"| %s | %s | %zu | %zu | %.5f | %.5f | %.5f | %s | %.5f |\n",r->calibration_id,r->status,r->reference_child_count,r->compiler_child_count,r->metrics.roles[1].gap_ratio,r->metrics.roles[1].fill_ratio,r->metrics.roles[1].overlap_ratio,r->metrics.roles[1].cavity_probe_clear?"yes":"no",r->metrics.roles[2].fill_ratio);}fprintf(f,"\nAll roles use the same source-derived volume, center of mass, inertia, and principal frame. Child counts are representation-specific; semantic reference regions are stable and compiler child IDs remain provenance, not semantic identity.\n");return fclose(f)==0;}
