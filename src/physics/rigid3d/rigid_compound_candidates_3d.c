#include "physics/rigid3d/rigid_compound_candidates_3d.h"
#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include "physics/rigid3d/rigid_compound_body_validated_3d.h"
#include "physics/rigid3d/rigid_compound_queries_validated_3d.h"
#include <math.h>
#include "physics/rigid3d/rigid_static_surface_pair_3d.h"
#include <string.h>
#include <stdlib.h>
#include "physics/rigid3d/rigid_capacity_3d.h"
bool ball_rigid3d_compound_candidates_3d(const BallRigid3DCompoundBody *a,
    const BallRigid3DCompoundBody *b,double padding,BallRigidCompoundCandidateSet3D *out) {
    if(!out)return false;
    if(!ball_rigid3d_compound_body_validate(a)||!ball_rigid3d_compound_body_validate(b)){
        memset(out,0,sizeof(*out));return false;
    }
    return ball_rigid3d_compound_candidates_3d_after_validation(a,b,padding,out);
}
bool ball_rigid3d_compound_candidates_3d_after_validation(
    const BallRigid3DCompoundBody *a, const BallRigid3DCompoundBody *b,
    double padding, BallRigidCompoundCandidateSet3D *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    if (!a || !b || !a->compound || !b->compound ||
        !isfinite(padding) || padding < 0 || padding > 1) return false;
    if (a->static_surface || b->static_surface)
        return ball_rigid3d_static_surface_candidates_after_validation(a, b, padding, out);
    size_t na = a->compound->child_count, nb = b->compound->child_count;
    out->possible_pairs = na * nb;
    BallCollisionAabb3D *bounds = calloc(na + nb, sizeof(*bounds));
    if (!bounds) return false;
    bool ok = false;
    /* Bodies and geometry are read-only throughout this query. Use exactly the
     * existing validated shape/bounds calls once per posed child, rather than
     * revalidating an entire compound for each occurrence in the pair product. */
    for (size_t side = 0; side < 2; ++side) {
        const BallRigid3DCompoundBody *body = side ? b : a;
        size_t offset = side ? na : 0;
        for (size_t i = 0; i < body->compound->child_count; ++i) {
            BallGjkShape3D shape;
            if (!ball_rigid3d_compound_body_child_shape_after_validation(body, i, &shape) ||
                !ball_collision_convex_broadphase_3d_shape_aabb(
                    &shape, padding, &bounds[offset+i])) goto done;
        }
    }
    for (size_t i = 0; i < na; ++i) for (size_t j = 0; j < nb; ++j) {
        ++out->aabb_tests;
        if (!ball_collision_convex_broadphase_3d_aabb_overlap(&bounds[i], &bounds[na+j])) {
            ++out->rejected_pairs;
            continue;
        }
        if (out->pair_count == BALL_RIGID_COMPOUND_3D_MAX_CHILD_PAIRS) goto done;
        out->pairs[out->pair_count++] = (BallRigidCompoundChildPair3D){i,j};
    }
    ok = out->pair_count + out->rejected_pairs == out->possible_pairs;
done:
    free(bounds);
    return ok;
}

/* Cache each posed child bound once. Allocation is bounded by the existing
 * body and child capacities; no potentially truncated candidate list is built. */
bool ball_rigid3d_compound_candidate_work_3d(
    BallRigid3DCompoundBody *const *bodies, size_t count,
    const double *motion_padding_m, double contact_padding_m,
    size_t limit, BallRigidCompoundCandidateWork3D *out) {
    if (!out) return false;
    *out = (BallRigidCompoundCandidateWork3D){0};
    if (!bodies || !count || count > BALL_RIGID3D_CAPACITY_BODIES ||
        !limit || !isfinite(contact_padding_m) || contact_padding_m < 0)
        return false;
    size_t offsets[BALL_RIGID3D_CAPACITY_BODIES + 1] = {0};
    for (size_t i = 0; i < count; ++i) {
        if (!ball_rigid3d_compound_body_validate(bodies[i]) ||
            (motion_padding_m && (!isfinite(motion_padding_m[i]) ||
                                 motion_padding_m[i] < 0))) return false;
        offsets[i+1] = offsets[i] + bodies[i]->compound->child_count;
    }
    BallCollisionAabb3D *bounds = calloc(offsets[count], sizeof(*bounds));
    if (!bounds) return false;
    bool ok = false;
    for (size_t i = 0; i < count; ++i) {
        double pad = contact_padding_m +
            (bodies[i]->body.is_static || !motion_padding_m ? 0 : motion_padding_m[i]);
        if (!isfinite(pad)) goto done;
        if(bodies[i]->static_surface)continue;
        for (size_t c = 0; c < bodies[i]->compound->child_count; ++c) {
            BallGjkShape3D shape;
            BallCollisionAabb3D *b = &bounds[offsets[i]+c];
            if (!ball_rigid3d_compound_body_child_shape_after_validation(bodies[i], c, &shape) ||
                !ball_collision_convex_broadphase_3d_shape_aabb(&shape, 0, b)) goto done;
            b->min_m.x -= pad; b->min_m.y -= pad; b->min_m.z -= pad;
            b->max_m.x += pad; b->max_m.y += pad; b->max_m.z += pad;
            if (!isfinite(b->min_m.x) || !isfinite(b->min_m.y) || !isfinite(b->min_m.z) ||
                !isfinite(b->max_m.x) || !isfinite(b->max_m.y) || !isfinite(b->max_m.z)) goto done;
        }
    }
    for (size_t i = 0; i < count; ++i) for (size_t j = i+1; j < count; ++j) {
        if (bodies[i]->body.is_static && bodies[j]->body.is_static) {
            ++out->static_static_skips;
            continue;
        }
        if(bodies[i]->static_surface||bodies[j]->static_surface){
            size_t dynamic=bodies[i]->static_surface?j:i,mesh=dynamic==i?j:i,n=0;
            double move=motion_padding_m&&!bodies[dynamic]->body.is_static?motion_padding_m[dynamic]:0;
            bool admitted=ball_rigid3d_static_surface_work_after_validation(bodies[i],bodies[j],move,contact_padding_m,limit-out->candidate_pairs,&n);
            out->possible_pairs+=bodies[dynamic]->compound->child_count*bodies[mesh]->static_surface->source->triangle_count;
            out->candidate_pairs+=n;
            if(!admitted){out->capacity_pressure=out->candidate_pairs>limit;goto done;}
            out->rejected_pairs=out->possible_pairs-out->candidate_pairs;continue;
        }
        out->possible_pairs += bodies[i]->compound->child_count * bodies[j]->compound->child_count;
        for (size_t a = offsets[i]; a < offsets[i+1]; ++a)
            for (size_t b = offsets[j]; b < offsets[j+1]; ++b) {
                if (!ball_collision_convex_broadphase_3d_aabb_overlap(&bounds[a], &bounds[b])) {
                    ++out->rejected_pairs;
                    continue;
                }
                if (++out->candidate_pairs > limit) {
                    out->capacity_pressure = true;
                    goto done;
                }
            }
    }
    ok = true;
done:
    free(bounds);
    return ok;
}
