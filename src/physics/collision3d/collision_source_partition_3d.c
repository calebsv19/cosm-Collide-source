#include "physics/collision3d/collision_source_partition_3d.h"
#include "physics/collision3d/collision_polytope_closest_point_3d.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
    MAX_PARTS = 64, MAX_POINTS = 65536, MAX_POLYGON = 32, MAX_HULL_CALLS = 16384,
    CUT_QUANTILES = 12, CUT_POPULAR = 6, MAX_CUTS = CUT_QUANTILES + CUT_POPULAR
};
typedef struct Plane {
    BallCollisionVec3 normal;
    double offset;
} Plane;
typedef struct SourceRegion {BallCollisionVec3 low,high; size_t plane_count; Plane planes[6]; double plane_contact_tolerance;} SourceRegion;
typedef struct Cell {
    size_t region_count;SourceRegion regions[128];
    BallCollisionVec3 low, high;
    BallCollisionConvexAsset3D part;
    double patch_error, score, intrusion;
    BallCollisionVec3 witness, nearest;
    unsigned char *band;
    bool sampled, merged, blocked;
    bool evaluated;
    struct Cell *first, *second;
    unsigned char *covered;
} Cell;
typedef struct InsideSlot {BallCollisionVec3 point;bool occupied,inside;} InsideSlot;
typedef struct InsideCache {size_t used;InsideSlot slots[8192];} InsideCache;
typedef struct Context {
    const BallCollisionMeshSource3D *source;
    const BallCollisionSourcePartitionConfig3D *config;
    BallCollisionSourcePartitionHull3D hull;
    void *user;
    BallCollisionSourcePartitionStats3D stats;
    BallCollisionSourcePartitionFailure3D failure;
    bool regularized_contacts;
    const unsigned char *triangle_subset;
    InsideCache *inside_cache;
} Context;
static bool spend(Context *c, uint64_t n) {
    if (c->failure != BALL_SOURCE_PARTITION_3D_NONE)
        return false;
    if (n > c->config->maximum_work - c->stats.work) {
        c->failure = BALL_SOURCE_PARTITION_3D_WORK;
        return false;
    }
    c->stats.work += n;
    return true;
}
static double coordinate(BallCollisionVec3 p, size_t a) {
    return a == 0 ? p.x : a == 1 ? p.y : p.z;
}
static void set_coordinate(BallCollisionVec3 *p, size_t a, double x) {
    if (a == 0)
        p->x = x;
    else if (a == 1)
        p->y = x;
    else
        p->z = x;
}
static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
static BallCollisionVec3 subtract(BallCollisionVec3 a, BallCollisionVec3 b) {
    return (BallCollisionVec3){a.x - b.x, a.y - b.y, a.z - b.z};
}
static BallCollisionVec3 interpolate(BallCollisionVec3 a, BallCollisionVec3 b, double t) {
    return (BallCollisionVec3){a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z)};
}
static int point_order(const void *aa, const void *bb) {
    const BallCollisionVec3 *a = aa, *b = bb;
    for (size_t k = 0; k < 3; k++) {
        double x = coordinate(*a, k), y = coordinate(*b, k);
        if (x != y)
            return x < y ? -1 : 1;
    }
    return 0;
}
static int scalar_order(const void *aa, const void *bb) {
    double a = *(const double *)aa, b = *(const double *)bb;
    return a < b ? -1 : a > b;
}
static BallCollisionVec3 vertex(const Context *c, size_t i) {
    CoreObjectVec3 p = c->source->vertices[i].position;
    return (BallCollisionVec3){p.x, p.y, p.z};
}
/* Order endpoints identically on both incident source triangles, retaining a
 * common intersection without changing any source vertex or triangle. */
static BallCollisionVec3 intersection(BallCollisionVec3 a, BallCollisionVec3 b, double da,
                                      double db) {
    if (point_order(&a, &b) > 0) {
        BallCollisionVec3 p = a;
        a = b;
        b = p;
        double d = da;
        da = db;
        db = d;
    }
    return interpolate(a, b, da / (da - db));
}
static size_t clip_plane(Context *c, const BallCollisionVec3 *in, size_t count, Plane plane,
                   BallCollisionVec3 *out,double contact_tolerance) {
    if (!spend(c, count * 2))
        return 0;
    size_t n = 0;
    for (size_t i = 0; i < count; i++) {
        BallCollisionVec3 a = in[i], b = in[(i + 1) % count];
        double da = dot(plane.normal, a) - plane.offset, db = dot(plane.normal, b) - plane.offset;
        if(contact_tolerance>0){if(fabs(da)<=contact_tolerance)da=0;if(fabs(db)<=contact_tolerance)db=0;}
        if (da <= 0) {
            if (n == MAX_POLYGON) {
                c->failure = BALL_SOURCE_PARTITION_3D_CAPACITY;
                return 0;
            }
            out[n++] = a;
        }
        if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
            if (n == MAX_POLYGON) {
                c->failure = BALL_SOURCE_PARTITION_3D_CAPACITY;
                return 0;
            }
            out[n++] = intersection(a, b, da, db);
        }
    }
    return n;
}
static size_t clip(Context *c,const BallCollisionVec3 *in,size_t count,Plane plane,BallCollisionVec3 *out){return clip_plane(c,in,count,plane,out,0);}
static void cell_free(Cell *c) {
    if (!c)
        return;
    cell_free(c->first);
    cell_free(c->second);
    ball_collision_convex_asset_3d_free(&c->part);
    free(c->covered);
    free(c->band);
    free(c);
}
/* Include box corners in the material, not just clipped exterior vertices.
 * This keeps a cell lying wholly inside the source from becoming a cavity.
 * Solid-angle classification is a construction aid; the independent oracle
 * and original source/physical gates still decide qualification. */
static bool inside_source_compute(Context *c, BallCollisionVec3 point) {
    double angle = 0;
    for (size_t i = 0; i < c->source->triangle_count; i++) {
        if (!spend(c, 1))
            return false;
        CoreMeshAssetRuntimeTriangle t = c->source->triangles[i];
        size_t ids[3] = {t.a, t.b, t.c};
        BallCollisionVec3 p[3];
        double length[3];
        for (size_t k = 0; k < 3; k++) {
            p[k] = subtract(vertex(c, ids[k]), point);
            length[k] = sqrt(dot(p[k], p[k]));
            if (length[k] < 1e-12)
                return true;
        }
        BallCollisionVec3 cross = ball_collision_geometry_vec3_cross(p[1], p[2]);
        double numerator = dot(p[0], cross),
               denominator = length[0] * length[1] * length[2] + dot(p[0], p[1]) * length[2] +
                             dot(p[1], p[2]) * length[0] + dot(p[2], p[0]) * length[1];
        angle += 2 * atan2(numerator, denominator);
    }
    return fabs(angle) > 6.0;
}
#include "collision_source_partition_inside_cache_3d.inc"
/* Construction-only ownership of cut-plane contacts. Probe toward the box
 * interior; retain the original point, never the probe, in the hull cloud.
 * Legacy candidate modes keep their original inclusive-contact behavior. */
static BallCollisionVec3 region_interior_probe(BallCollisionVec3 p,
                                               BallCollisionVec3 low,
                                               BallCollisionVec3 high) {
    for(size_t k=0;k<3;k++) {
        double x=coordinate(p,k),lo=coordinate(low,k),hi=coordinate(high,k);
        double step=fmin(1e-8,(hi-lo)*1e-6);
        if(fabs(x-lo)<=1e-12)x=lo+step;
        else if(fabs(x-hi)<=1e-12)x=hi-step;
        set_coordinate(&p,k,x);
    }
    return p;
}
static double plane_error(const BallCollisionConvexAsset3D *part, BallCollisionVec3 p) {
    double result = -INFINITY;
    for (size_t i = 0; i < part->face_count; i++) {
        const BallCollisionConvexAssetFace3D *f = &part->faces[i];
        result = fmax(result, dot(f->outward_normal,
                                  subtract(p, part->local_vertices[f->vertex_indices[0]])));
    }
    return result;
}
static bool patch_error(Context *c, const BallCollisionConvexAsset3D *part,
                        const BallCollisionVec3 *points, size_t count, double *out) {
    double error = 1e-8; /* Includes the existing closest-query numerical threshold. */
    BallGjkShape3D shape = {.kind = BALL_GJK_SHAPE_3D_CONVEX_ASSET,
                            .orientation = {1, 0, 0, 0},
                            .data.convex_asset = part};
    for (size_t i = 0; i < count; i++) {
        if (!spend(c, part->face_count))
            return false;
        if (plane_error(part, points[i]) <= 1e-9)
            continue;
        BallPolytopeClosestPointResult3D distance;
        if (!ball_polytope_closest_point_3d(&shape, points[i], &distance))
            return false;
        error = fmax(error, distance.distance_m + 1e-8);
    }
    *out = error;
    return true;
}
#include "collision_source_partition_feature_region_3d.inc"
static Cell *build_regions(Context *c,const SourceRegion *regions,size_t region_count) {
    if(!region_count||region_count>128)return NULL;
    if (c->failure != BALL_SOURCE_PARTITION_3D_NONE)
        return NULL;
    Cell *cell = calloc(1, sizeof(*cell));
    if (!cell) {
        c->failure = BALL_SOURCE_PARTITION_3D_ALLOCATION;
        return NULL;
    }
    cell->low=regions[0].low;cell->high=regions[0].high;cell->region_count=region_count;memcpy(cell->regions,regions,region_count*sizeof(*regions));
    cell->covered = calloc(c->source->triangle_count, 1);
    size_t capacity = region_count*(12 * c->source->triangle_count + 8);
    if (capacity > MAX_POINTS)
        capacity = MAX_POINTS;
    BallCollisionVec3 *cloud = calloc(capacity, sizeof(*cloud));
    size_t count = 0;
    if (!cell->covered || !cloud) {
        c->failure = BALL_SOURCE_PARTITION_3D_ALLOCATION;
        goto failure;
    }
    for(size_t region=0;region<region_count;region++) {
        BallCollisionVec3 low=regions[region].low,high=regions[region].high;
        BallCollisionVec3 corners[64],interior={0};size_t corners_count=0;
        if(regions[region].plane_count && !feature_region_vertices(c,&regions[region],corners,&corners_count,&interior))goto failure;
    for (size_t i = 0; i < c->source->triangle_count; i++) {
        if(c->triangle_subset){if(!spend(c,1))goto failure;if(!c->triangle_subset[i])continue;}
        CoreMeshAssetRuntimeTriangle t = c->source->triangles[i];
        size_t ids[3] = {t.a, t.b, t.c};
        BallCollisionVec3 a[MAX_POLYGON], b[MAX_POLYGON];
        size_t n = 3;
        for (size_t k = 0; k < 3; k++)
            a[k] = vertex(c, ids[k]);
        for (size_t axis = 0; axis < 3 && n; axis++)
            for (size_t side = 0; side < 2 && n; side++) {
                Plane plane = {{0, 0, 0}, 0};
                set_coordinate(&plane.normal, axis, side ? 1 : -1);
                plane.offset = side ? coordinate(high, axis) : -coordinate(low, axis);
                n = clip(c, a, n, plane, b);
                memcpy(a, b, n * sizeof(*a));
            }
        for(size_t k=0;k<regions[region].plane_count && n;k++){n=clip_plane(c,a,n,regions[region].planes[k],b,regions[region].plane_contact_tolerance);memcpy(a,b,n*sizeof(*a));}
        if (c->failure != BALL_SOURCE_PARTITION_3D_NONE)
            goto failure;
        if (n < 3)
            continue;
        if(c->regularized_contacts) {
            bool contact=false;
            for(size_t axis=0;axis<3;axis++) {
                bool on_low=true,on_high=true;
                for(size_t k=0;k<n;k++) {
                    on_low &= fabs(coordinate(a[k],axis)-coordinate(low,axis))<=1e-12;
                    on_high &= fabs(coordinate(a[k],axis)-coordinate(high,axis))<=1e-12;
                }
                contact |= on_low || on_high;
            }
            for(size_t j=0;j<regions[region].plane_count;j++){bool on=true;for(size_t k=0;k<n;k++)on &= fabs(dot(regions[region].planes[j].normal,a[k])-regions[region].planes[j].offset)<=fmax(1e-12,2*regions[region].plane_contact_tolerance);contact |= on;}
            if(contact) {
                BallCollisionVec3 center={0};
                for(size_t k=0;k<n;k++) {
                    center.x+=a[k].x/n;center.y+=a[k].y/n;center.z+=a[k].z/n;
                }
                if(!inside_source(c,regions[region].plane_count?feature_interior_probe(center,interior):region_interior_probe(center,low,high)))continue;
            }
        }
        cell->covered[i] = 1;
        if (n > capacity - count) {
            c->failure = BALL_SOURCE_PARTITION_3D_CAPACITY;
            goto failure;
        }
        memcpy(cloud + count, a, n * sizeof(*a));
        count += n;
    }
    for (size_t i = 0; i < (regions[region].plane_count?corners_count:8); i++) {
        BallCollisionVec3 p = {i & 1 ? high.x : low.x, i & 2 ? high.y : low.y,
                               i & 4 ? high.z : low.z};
        if(regions[region].plane_count)p=corners[i];
        if (inside_source(c, regions[region].plane_count?feature_interior_probe(p,interior):(c->regularized_contacts ? region_interior_probe(p,low,high) : p))) {
            if (count == capacity) {
                c->failure = BALL_SOURCE_PARTITION_3D_CAPACITY;
                goto failure;
            }
            cloud[count++] = p;
        }
    }
    if (c->failure != BALL_SOURCE_PARTITION_3D_NONE)
        goto failure;
    }
    qsort(cloud, count, sizeof(*cloud), point_order);
    size_t unique = 0;
    /* Coalesce only construction roundoff duplicates (<=1 pm). Retained-point
     * error includes 10 nm of query slack; original source intake is untouched. */
    for (size_t i = 0; i < count; i++) {
        bool duplicate = false;
        for (size_t k = unique; k > 0; k--) {
            if (cloud[i].x - cloud[k - 1].x > 1e-12)
                break;
            BallCollisionVec3 d = subtract(cloud[i], cloud[k - 1]);
            if (dot(d, d) <= 1e-24) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate)
            cloud[unique++] = cloud[i];
    }
    if (unique < 4)
        goto failure;
    if (c->stats.hull_calls == MAX_HULL_CALLS) {
        c->failure = BALL_SOURCE_PARTITION_3D_WORK;
        goto failure;
    }
    if (!spend(c, unique * c->config->maximum_vertices_per_part))
        goto failure;
    c->stats.hull_calls++;
    if (!c->hull(c->source->asset_id, cloud, unique, c->config->maximum_vertices_per_part,
                 &cell->part, c->user) ||
        !ball_collision_convex_asset_3d_validate(&cell->part) ||
        cell->part.vertex_count > c->config->maximum_vertices_per_part)
        goto failure;
    if (!patch_error(c, &cell->part, cloud, unique, &cell->patch_error))
        goto failure;
    if(regions[0].plane_contact_tolerance>0){cell->low=cell->part.local_aabb.min_m;cell->high=cell->part.local_aabb.max_m;}
    free(cloud);
    return cell;
failure:
    c->stats.rejected_candidates++;
    free(cloud);
    cell_free(cell);
    return NULL;
}
static Cell *build_cell(Context*c,BallCollisionVec3 low,BallCollisionVec3 high){SourceRegion r={.low=low,.high=high};return build_regions(c,&r,1);}
/* Preserve discovered layer planes during subsequent spatial refinement. */
static Cell *build_layer_axis_piece(Context *c,const Cell *parent,size_t axis,double cut,bool upper) {
    SourceRegion regions[128];size_t n=0;
    for(size_t i=0;i<parent->region_count;i++){
        SourceRegion r=parent->regions[i];
        if(upper)set_coordinate(&r.low,axis,fmax(coordinate(r.low,axis),cut));
        else set_coordinate(&r.high,axis,fmin(coordinate(r.high,axis),cut));
        if(coordinate(r.high,axis)-coordinate(r.low,axis)>1e-12)regions[n++]=r;
    }
    Context trial=*c;trial.regularized_contacts=true;trial.triangle_subset=parent->covered;Cell *out=build_regions(&trial,regions,n);c->stats=trial.stats;c->failure=trial.failure;return out;
}
/* Bounded deterministic candidates: midpoint, eleven source-coordinate quantiles
 * and six most frequent original source levels per axis. The coarser quartile
 * search could lock in expensive cuts before the child cap; more source levels
 * avoid that without increasing any child, vertex, hull-call or work ceiling.
 * Keep each child's existing minimum volume. This is candidate construction;
 * neither a volume target nor a split-search result certifies source intrusion. */
static void evaluate_cell(Context *c, Cell *cell, double minimum) {
    cell->evaluated = true;
    cell->score = -INFINITY;
    const bool layered=cell->region_count && cell->regions[0].plane_contact_tolerance>0;
    size_t axes[3]={0,1,2};
    if(layered)for(size_t i=0;i<3;i++)for(size_t j=i+1;j<3;j++)if(coordinate(cell->high,axes[j])-coordinate(cell->low,axes[j])>coordinate(cell->high,axes[i])-coordinate(cell->low,axes[i])){size_t swap=axes[i];axes[i]=axes[j];axes[j]=swap;}
    for (size_t order = 0; order < 3; order++) {
        size_t axis=axes[order];
        double low = coordinate(cell->low, axis), high = coordinate(cell->high, axis);
        if (high - low < 1e-8)
            continue;
        double *values = calloc(c->source->vertex_count, sizeof(*values));
        if (!values) {
            c->failure = BALL_SOURCE_PARTITION_3D_ALLOCATION;
            return;
        }
        size_t count = 0;
        for (size_t i = 0; i < c->source->vertex_count; i++) {
            double x = coordinate(vertex(c, i), axis);
            if (x > low + 1e-9 && x < high - 1e-9)
                values[count++] = x;
        }
        qsort(values, count, sizeof(*values), scalar_order);
        double cuts[MAX_CUTS];
        size_t nc = 1;
        cuts[0] = (low + high) * .5;
        if (count)
            for (size_t k = 1; k < CUT_QUANTILES; k++)
                cuts[nc++] = values[(count - 1) * k / CUT_QUANTILES];
        double popular[CUT_POPULAR] = {0};
        size_t frequency[CUT_POPULAR] = {0};
        for (size_t i = 0; i < count;) {
            size_t end = i + 1;
            while (end < count && values[end] == values[i])
                end++;
            size_t n = end - i;
            for (size_t k = 0; k < CUT_POPULAR; k++)
                if (n > frequency[k]) {
                    for (size_t q = CUT_POPULAR - 1; q > k; q--) {
                        popular[q] = popular[q - 1];
                        frequency[q] = frequency[q - 1];
                    }
                    popular[k] = values[i];
                    frequency[k] = n;
                    break;
                }
            i = end;
        }
        for (size_t k = 0; k < CUT_POPULAR; k++)
            if (frequency[k])
                cuts[nc++] = popular[k];
        free(values);
        for (size_t k = 0; k < nc; k++) {
            bool duplicate = false;
            for (size_t q = 0; q < k; q++)
                if (cuts[k] == cuts[q])
                    duplicate = true;
            if (duplicate)
                continue;
            BallCollisionVec3 first_high = cell->high, second_low = cell->low;
            set_coordinate(&first_high, axis, cuts[k]);
            set_coordinate(&second_low, axis, cuts[k]);
            Cell *first = layered?build_layer_axis_piece(c,cell,axis,cuts[k],false):build_cell(c, cell->low, first_high),
                 *second = layered?build_layer_axis_piece(c,cell,axis,cuts[k],true):build_cell(c, second_low, cell->high);
            if (c->failure != BALL_SOURCE_PARTITION_3D_NONE) {
                cell_free(first);
                cell_free(second);
                return;
            }
            if (!first || !second || first->part.volume_m3 < minimum ||
                second->part.volume_m3 < minimum) {
                cell_free(first);
                cell_free(second);
                continue;
            }
            double score = cell->part.volume_m3 - first->part.volume_m3 - second->part.volume_m3;
            if (score > cell->score) {
                cell_free(cell->first);
                cell_free(cell->second);
                cell->first = first;
                cell->second = second;
                cell->score = score;
            } else {
                cell_free(first);
                cell_free(second);
            }
            /* A useful early split avoids exhaustively ranking every source
             * quantile of a broad layer. This changes search order only; the
             * same complete geometry and physical gates decide admission. */
            if(layered && cell->first && cell->score>=cell->part.volume_m3*.25)return;
        }
    }
}
BallCollisionSourcePartitionConfig3D ball_collision_source_partition_3d_default_config(void) {
    return (BallCollisionSourcePartitionConfig3D){.maximum_parts = 64,
                                                  .maximum_vertices_per_part = 128,
                                                  .minimum_child_source_volume_ratio = .0025,
                                                  .target_relative_volume_error = .05,
                                                  .maximum_patch_distance_m = .001,
                                                  .provenance_relative_tolerance = .005,
                                                  .maximum_work = UINT64_C(1000000000)};
}
void ball_collision_source_partition_3d_free(BallCollisionSourcePartition3D *r) {
    if (!r)
        return;
    for (size_t i = 0; i < r->part_count; i++)
        ball_collision_convex_asset_3d_free(&r->parts[i]);
    free(r->parts);
    *r = (BallCollisionSourcePartition3D){0};
}
static uint64_t hash_bytes(uint64_t h, const void *data, size_t n) {
    const unsigned char *p = data;
    for (size_t i = 0; i < n; i++) {
        h ^= p[i];
        h *= UINT64_C(1099511628211);
    }
    return h;
}
static uint64_t geometry_hash(const BallCollisionSourcePartition3D *r) {
    uint64_t h = UINT64_C(1469598103934665603), n = r->part_count;
    h = hash_bytes(h, &n, sizeof(n));
    for (size_t i = 0; i < r->part_count; i++) {
        const BallCollisionConvexAsset3D *p = &r->parts[i];
        n = p->vertex_count;
        h = hash_bytes(h, &n, sizeof(n));
        for (size_t k = 0; k < p->vertex_count; k++)
            for (size_t a = 0; a < 3; a++) {
                double v = coordinate(p->local_vertices[k], a);
                if (v == 0)
                    v = 0;
                h = hash_bytes(h, &v, sizeof(v));
            }
        n = p->face_count;
        h = hash_bytes(h, &n, sizeof(n));
        for (size_t k = 0; k < p->face_count; k++)
            for (size_t a = 0; a < 3; a++) {
                n = p->faces[k].vertex_indices[a];
                h = hash_bytes(h, &n, sizeof(n));
            }
    }
    return h;
}
#include "collision_source_partition_boundary_3d.inc"
#include "collision_source_partition_joint_3d.inc"
#include "collision_source_partition_quality_3d.inc"
#include "collision_source_partition_thin_seed_3d.inc"
#include "collision_source_partition_connected_thin_3d.inc"

bool ball_collision_source_partition_3d_build(const BallCollisionMeshSource3D *source,
                                              const BallCollisionSourcePartitionConfig3D *config,
                                              BallCollisionSourcePartitionHull3D hull, void *user,
                                              BallCollisionSourcePartition3D *out,
                                              BallCollisionSourcePartitionFailure3D *failure) {
    if (failure)
        *failure = BALL_SOURCE_PARTITION_3D_NONE;
    if (!out || !hull || !ball_collision_mesh_source_3d_validate_for_decomposition(source) ||
        source->connected_component_count != 1 || source->vertex_count > 8192 ||
        source->triangle_count > 16384) {
        if (failure)
            *failure = BALL_SOURCE_PARTITION_3D_INPUT;
        return false;
    }
    if (!config || (config->outline_joint_repartition && !config->outline_refinement) || (config->outline_refinement && !config->connected_thin_grouping) || (config->connected_thin_grouping && !config->thin_feature_grouping) || (config->thin_feature_grouping && !config->feature_refinement) || (config->feature_refinement && !config->quality_refinement) || (config->quality_refinement && (config->boundary_refinement || config->joint_repartition)) || (config->joint_repartition && !config->boundary_refinement) || config->maximum_parts < 2 || config->maximum_parts > MAX_PARTS ||
        config->maximum_vertices_per_part < 4 || config->maximum_vertices_per_part > 256 ||
        !isfinite(config->minimum_child_source_volume_ratio) ||
        config->minimum_child_source_volume_ratio <= 0 ||
        config->minimum_child_source_volume_ratio > .25 ||
        !isfinite(config->target_relative_volume_error) ||
        config->target_relative_volume_error < 0 || config->target_relative_volume_error > 10 ||
        !isfinite(config->maximum_patch_distance_m) || config->maximum_patch_distance_m < 1e-8 ||
        config->maximum_patch_distance_m > .001 ||
        !isfinite(config->provenance_relative_tolerance) ||
        config->provenance_relative_tolerance < 0 || config->provenance_relative_tolerance > .05 ||
        !config->maximum_work ||
        config->maximum_work > UINT64_C(1000000000)) {
        if (failure)
            *failure = BALL_SOURCE_PARTITION_3D_CONFIG;
        return false;
    }
    Context c = {.source = source, .config = config, .hull = hull, .user = user};
    Cell *cells[MAX_PARTS] = {0};
    size_t count = 0;
    BallCollisionSourcePartition3D result = {0};
    if(config->thin_feature_grouping){c.inside_cache=calloc(1,sizeof(*c.inside_cache));if(!c.inside_cache){c.failure=BALL_SOURCE_PARTITION_3D_ALLOCATION;goto done;}}
    BallCollisionPolyhedronMass3D mass;
    if (!ball_collision_polyhedron_mass_3d_compute(source, 1, &mass)) {
        c.failure = BALL_SOURCE_PARTITION_3D_INPUT;
        goto done;
    }
    double minimum = config->minimum_child_source_volume_ratio * mass.volume_m3;
    BallCollisionVec3 low = source->local_bounds.min_m, high = source->local_bounds.max_m;
    size_t axis = 0;
    if (high.y - low.y > high.x - low.x)
        axis = 1;
    if (high.z - low.z > coordinate(high, axis) - coordinate(low, axis))
        axis = 2;
    BallCollisionVec3 first_high = high, second_low = low;
    double middle = (coordinate(low, axis) + coordinate(high, axis)) * .5;
    set_coordinate(&first_high, axis, middle);
    set_coordinate(&second_low, axis, middle);
    cells[0] = build_cell(&c, low, first_high);
    cells[1] = build_cell(&c, second_low, high);
    count = 2;
    if (!cells[0] || !cells[1]) {
        if (c.failure == BALL_SOURCE_PARTITION_3D_NONE)
            c.failure = BALL_SOURCE_PARTITION_3D_HULL;
        goto done;
    }
    if (cells[0]->part.volume_m3 < minimum || cells[1]->part.volume_m3 < minimum) {
        c.failure = BALL_SOURCE_PARTITION_3D_HULL;
        goto done;
    }
    bool connected_second_pass=false;
    if(config->connected_thin_grouping){if(!connected_thin_refine(&c,cells,&count,mass.volume_m3,minimum))goto done;}
    else if(config->thin_feature_grouping && !thin_seed(&c,cells,&count,mass.volume_m3,minimum))goto done;
    for (;;) {
        double total = 0, error = 0;
        for (size_t i = 0; i < count; i++) {
            total += cells[i]->part.volume_m3;
            error = fmax(error, cells[i]->patch_error);
        }
        double relative = fabs(total - mass.volume_m3) / mass.volume_m3;
        if(config->connected_thin_grouping&&!connected_second_pass&&(relative>config->target_relative_volume_error||error>config->maximum_patch_distance_m)&&(relative<=fmax(.25,5*config->target_relative_volume_error)||count>=16)){
            connected_second_pass=true;if(!connected_thin_refine(&c,cells,&count,mass.volume_m3,minimum))goto done;continue;
        }
        if ((relative <= config->target_relative_volume_error &&
             error <= config->maximum_patch_distance_m) ||
            count == config->maximum_parts)
            break;
#ifdef BALL_THIN_DEBUG
        if(config->thin_feature_grouping)fprintf(stderr,"thin refine parts=%zu relative=%.9g patch=%.9g work=%llu\n",count,relative,error,(unsigned long long)c.stats.work);
#endif
        size_t best = SIZE_MAX;
        double score = -INFINITY;
        for (size_t i = 0; i < count; i++) {
            if (!cells[i]->evaluated)
                evaluate_cell(&c, cells[i], minimum);
            if (c.failure != BALL_SOURCE_PARTITION_3D_NONE)
                goto done;
            double gain =
                cells[i]->score +
                (cells[i]->patch_error > config->maximum_patch_distance_m ? mass.volume_m3 : 0);
            if (cells[i]->first && gain > score) {
                best = i;
                score = gain;
            }
        }
        if (best == SIZE_MAX || score < mass.volume_m3 * 1e-10)
            break;
        Cell *old = cells[best], *first = old->first, *second = old->second;
        old->first = old->second = NULL;
        cell_free(old);
        cells[best] = first;
        cells[count++] = second;
        c.stats.split_count++;
    }
    /* Keep a failed original volume/patch candidate unqualified. Refinement
     * may only replace a passing baseline under those same bounds. */
    if(config->quality_refinement && !owned_volume_repair(&c,cells,&count,mass.volume_m3,minimum))goto done;
    double baseline_volume = 0, baseline_error = 0;
    for (size_t i = 0; i < count; ++i) {
        baseline_volume += cells[i]->part.volume_m3;
        baseline_error = fmax(baseline_error, cells[i]->patch_error);
    }
    if(config->quality_refinement && fabs(baseline_volume-mass.volume_m3)/mass.volume_m3<=config->target_relative_volume_error && baseline_error<=config->maximum_patch_distance_m && !owned_refine(&c,cells,&count,mass.volume_m3,minimum)){if(!c.failure)c.failure=BALL_SOURCE_PARTITION_3D_BOUNDARY_QUERY;goto done;}
    if (config->boundary_refinement &&
        fabs(baseline_volume-mass.volume_m3)/mass.volume_m3 <= config->target_relative_volume_error &&
        baseline_error <= config->maximum_patch_distance_m &&
        !boundary_refine(&c,cells,&count,mass.volume_m3,minimum)) {
        if (c.failure == BALL_SOURCE_PARTITION_3D_NONE)
            c.failure = BALL_SOURCE_PARTITION_3D_BOUNDARY_QUERY;
        goto done;
    }
    if(config->joint_repartition && fabs(baseline_volume-mass.volume_m3)/mass.volume_m3<=config->target_relative_volume_error && baseline_error<=config->maximum_patch_distance_m && !joint_refine(&c,cells,&count,mass.volume_m3,minimum)){if(!c.failure)c.failure=BALL_SOURCE_PARTITION_3D_BOUNDARY_QUERY;goto done;}
    result.parts = calloc(count, sizeof(*result.parts));
    if (!result.parts) {
        c.failure = BALL_SOURCE_PARTITION_3D_ALLOCATION;
        goto done;
    }
    result.part_count = count;
    unsigned char *covered = calloc(source->triangle_count, 1);
    if (!covered) {
        c.failure = BALL_SOURCE_PARTITION_3D_ALLOCATION;
        goto done;
    }
    for (size_t i = 0; i < count; i++) {
        c.stats.maximum_patch_distance_m =
            fmax(c.stats.maximum_patch_distance_m, cells[i]->patch_error);
        c.stats.aggregate_volume_m3 += cells[i]->part.volume_m3;
        for (size_t k = 0; k < source->triangle_count; k++)
            covered[k] |= cells[i]->covered[k];
        result.parts[i] = cells[i]->part;
        cells[i]->part = (BallCollisionConvexAsset3D){0};
        snprintf(result.parts[i].asset_id, sizeof(result.parts[i].asset_id), "%.48s.sp%03zu",
                 source->asset_id, i);
    }
    c.stats.source_triangle_count = source->triangle_count;
    for (size_t i = 0; i < source->triangle_count; i++)
        c.stats.covered_source_triangles += covered[i] != 0;
    free(covered);
    if (c.stats.covered_source_triangles != source->triangle_count ||
        c.stats.maximum_patch_distance_m > config->maximum_patch_distance_m) {
        c.failure = BALL_SOURCE_PARTITION_3D_PATCH_DISTANCE;
        goto done;
    }
    c.stats.relative_volume_error =
        fabs(c.stats.aggregate_volume_m3 - mass.volume_m3) / mass.volume_m3;
    c.stats.target_volume_met =
        c.stats.relative_volume_error <= config->target_relative_volume_error;
    result.stats = c.stats;
    result.stats.geometry_hash = geometry_hash(&result);
done:
    free(c.inside_cache);
    for (size_t i = 0; i < count; i++)
        cell_free(cells[i]);
    if (c.failure != BALL_SOURCE_PARTITION_3D_NONE) {
        ball_collision_source_partition_3d_free(&result);
        if (failure)
            *failure = c.failure;
        return false;
    }
    *out = result;
    return true;
}
