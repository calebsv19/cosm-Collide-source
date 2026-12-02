#include "physics/collision3d/collision_contacts_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool contact3d_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
    if (buffer == NULL || offset == NULL || line == NULL || *offset >= buffer_size) {
        return false;
    }
    const int written = snprintf(buffer + *offset, buffer_size - *offset, "%s", line);
    if (written < 0 || (size_t)written >= buffer_size - *offset) {
        return false;
    }
    *offset += (size_t)written;
    return true;
}

static bool contact3d_sphere_plane_distance(
    const BallCollisionShape3D* sphere_shape,
    BallCollisionVec3 sphere_center_m,
    const BallCollisionShape3D* plane_shape,
    double* out_signed_distance_m,
    double* out_penetration_depth_m,
    BallCollisionVec3* out_contact_point_m) {
    if (sphere_shape == NULL ||
        plane_shape == NULL ||
        out_signed_distance_m == NULL ||
        out_penetration_depth_m == NULL ||
        out_contact_point_m == NULL ||
        !ball_collision_shape_3d_validate(sphere_shape) ||
        !ball_collision_shape_3d_validate(plane_shape) ||
        sphere_shape->kind != BALL_COLLISION_SHAPE_3D_SPHERE ||
        plane_shape->kind != BALL_COLLISION_SHAPE_3D_PLANE ||
        !isfinite(sphere_center_m.x) ||
        !isfinite(sphere_center_m.y) ||
        !isfinite(sphere_center_m.z)) {
        return false;
    }

    const BallCollisionVec3 center = ball_collision_geometry_vec3_add(sphere_center_m, sphere_shape->offset_m);
    const BallCollisionVec3 normal = plane_shape->data.plane.normal;
    const double signed_distance = ball_collision_geometry_vec3_dot(center, normal) -
        plane_shape->data.plane.offset_m;
    const double penetration = sphere_shape->data.sphere.radius_m - signed_distance;
    if (!isfinite(signed_distance) || !isfinite(penetration) || penetration < 0.0) {
        return false;
    }

    *out_signed_distance_m = signed_distance;
    *out_penetration_depth_m = penetration;
    *out_contact_point_m = ball_collision_geometry_vec3_sub(
        center,
        ball_collision_geometry_vec3_scale(normal, signed_distance));
    return true;
}

static bool contact3d_sphere_sphere_distance(
    const BallCollisionShape3D* shape_a,
    BallCollisionVec3 center_a_m,
    const BallCollisionShape3D* shape_b,
    BallCollisionVec3 center_b_m,
    double* out_center_distance_m,
    double* out_combined_radius_m,
    double* out_penetration_depth_m,
    BallCollisionVec3* out_normal_for_a,
    BallCollisionVec3* out_contact_point_m) {
    if (shape_a == NULL ||
        shape_b == NULL ||
        out_center_distance_m == NULL ||
        out_combined_radius_m == NULL ||
        out_penetration_depth_m == NULL ||
        out_normal_for_a == NULL ||
        out_contact_point_m == NULL ||
        !ball_collision_shape_3d_validate(shape_a) ||
        !ball_collision_shape_3d_validate(shape_b) ||
        shape_a->kind != BALL_COLLISION_SHAPE_3D_SPHERE ||
        shape_b->kind != BALL_COLLISION_SHAPE_3D_SPHERE ||
        !isfinite(center_a_m.x) ||
        !isfinite(center_a_m.y) ||
        !isfinite(center_a_m.z) ||
        !isfinite(center_b_m.x) ||
        !isfinite(center_b_m.y) ||
        !isfinite(center_b_m.z)) {
        return false;
    }

    const BallCollisionVec3 world_a = ball_collision_geometry_vec3_add(center_a_m, shape_a->offset_m);
    const BallCollisionVec3 world_b = ball_collision_geometry_vec3_add(center_b_m, shape_b->offset_m);
    const BallCollisionVec3 from_b_to_a = ball_collision_geometry_vec3_sub(world_a, world_b);
    const double center_distance = ball_collision_geometry_vec3_length(from_b_to_a);
    const double combined_radius = shape_a->data.sphere.radius_m + shape_b->data.sphere.radius_m;
    const double penetration = combined_radius - center_distance;
    BallCollisionVec3 normal_for_a = {0};
    if (!(center_distance > 0.0) ||
        !isfinite(center_distance) ||
        !isfinite(combined_radius) ||
        !isfinite(penetration) ||
        penetration < 0.0 ||
        !ball_collision_geometry_vec3_normalize(from_b_to_a, &normal_for_a)) {
        return false;
    }

    const BallCollisionVec3 support_a = ball_collision_geometry_vec3_sub(
        world_a,
        ball_collision_geometry_vec3_scale(normal_for_a, shape_a->data.sphere.radius_m));
    const BallCollisionVec3 support_b = ball_collision_geometry_vec3_add(
        world_b,
        ball_collision_geometry_vec3_scale(normal_for_a, shape_b->data.sphere.radius_m));
    *out_center_distance_m = center_distance;
    *out_combined_radius_m = combined_radius;
    *out_penetration_depth_m = penetration;
    *out_normal_for_a = normal_for_a;
    *out_contact_point_m = ball_collision_geometry_vec3_scale(
        ball_collision_geometry_vec3_add(support_a, support_b),
        0.5);
    return true;
}

static double contact3d_clamp(double value, double min_value, double max_value) {
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static bool contact3d_sphere_box_distance(
    const BallCollisionShape3D* sphere_shape,
    BallCollisionVec3 sphere_center_m,
    const BallCollisionShape3D* box_shape,
    BallCollisionVec3 box_center_m,
    double* out_closest_distance_m,
    double* out_penetration_depth_m,
    BallCollisionVec3* out_normal_for_sphere,
    BallCollisionVec3* out_closest_point_m) {
    if (sphere_shape == NULL ||
        box_shape == NULL ||
        out_closest_distance_m == NULL ||
        out_penetration_depth_m == NULL ||
        out_normal_for_sphere == NULL ||
        out_closest_point_m == NULL ||
        !ball_collision_shape_3d_validate(sphere_shape) ||
        !ball_collision_shape_3d_validate(box_shape) ||
        sphere_shape->kind != BALL_COLLISION_SHAPE_3D_SPHERE ||
        box_shape->kind != BALL_COLLISION_SHAPE_3D_BOX ||
        !isfinite(sphere_center_m.x) ||
        !isfinite(sphere_center_m.y) ||
        !isfinite(sphere_center_m.z) ||
        !isfinite(box_center_m.x) ||
        !isfinite(box_center_m.y) ||
        !isfinite(box_center_m.z)) {
        return false;
    }

    const BallCollisionVec3 sphere_center = ball_collision_geometry_vec3_add(
        sphere_center_m,
        sphere_shape->offset_m);
    const BallCollisionVec3 box_center = ball_collision_geometry_vec3_add(
        box_center_m,
        box_shape->offset_m);
    const BallCollisionVec3 half = box_shape->data.box.half_extents_m;
    const BallCollisionVec3 box_min = ball_collision_vec3(
        box_center.x - half.x,
        box_center.y - half.y,
        box_center.z - half.z);
    const BallCollisionVec3 box_max = ball_collision_vec3(
        box_center.x + half.x,
        box_center.y + half.y,
        box_center.z + half.z);
    const BallCollisionVec3 closest = ball_collision_vec3(
        contact3d_clamp(sphere_center.x, box_min.x, box_max.x),
        contact3d_clamp(sphere_center.y, box_min.y, box_max.y),
        contact3d_clamp(sphere_center.z, box_min.z, box_max.z));
    const BallCollisionVec3 from_box_to_sphere = ball_collision_geometry_vec3_sub(sphere_center, closest);
    const double distance = ball_collision_geometry_vec3_length(from_box_to_sphere);
    const double penetration = sphere_shape->data.sphere.radius_m - distance;

    BallCollisionVec3 normal = {0};
    double resolved_penetration = penetration;
    if (distance > 0.0) {
        if (!ball_collision_geometry_vec3_normalize(from_box_to_sphere, &normal) ||
            !isfinite(distance) ||
            !isfinite(penetration) ||
            penetration < 0.0) {
            return false;
        }
    } else {
        const double dx_min = sphere_center.x - box_min.x;
        const double dx_max = box_max.x - sphere_center.x;
        const double dy_min = sphere_center.y - box_min.y;
        const double dy_max = box_max.y - sphere_center.y;
        const double dz_min = sphere_center.z - box_min.z;
        const double dz_max = box_max.z - sphere_center.z;
        double best = dx_min;
        normal = ball_collision_vec3(-1.0, 0.0, 0.0);
        if (dx_max < best) {
            best = dx_max;
            normal = ball_collision_vec3(1.0, 0.0, 0.0);
        }
        if (dy_min < best) {
            best = dy_min;
            normal = ball_collision_vec3(0.0, -1.0, 0.0);
        }
        if (dy_max < best) {
            best = dy_max;
            normal = ball_collision_vec3(0.0, 1.0, 0.0);
        }
        if (dz_min < best) {
            best = dz_min;
            normal = ball_collision_vec3(0.0, 0.0, -1.0);
        }
        if (dz_max < best) {
            best = dz_max;
            normal = ball_collision_vec3(0.0, 0.0, 1.0);
        }
        if (!isfinite(best) || best < 0.0) {
            return false;
        }
        resolved_penetration = sphere_shape->data.sphere.radius_m + best;
    }

    *out_closest_distance_m = distance;
    *out_penetration_depth_m = resolved_penetration;
    *out_normal_for_sphere = normal;
    *out_closest_point_m = closest;
    return isfinite(resolved_penetration) && resolved_penetration >= 0.0;
}

bool ball_contact_sphere_plane_3d(
    int sphere_body_id,
    const BallCollisionShape3D* sphere_shape,
    BallCollisionVec3 sphere_center_m,
    int plane_body_id,
    const BallCollisionShape3D* plane_shape,
    BallContactManifold3D* out_manifold) {
    if (out_manifold == NULL) {
        return false;
    }
    double signed_distance = 0.0;
    double penetration = 0.0;
    BallCollisionVec3 contact_point = {0};
    if (!contact3d_sphere_plane_distance(
            sphere_shape,
            sphere_center_m,
            plane_shape,
            &signed_distance,
            &penetration,
            &contact_point)) {
        return false;
    }
    (void)signed_distance;
    return ball_contact_manifold_3d_init(
        out_manifold,
        sphere_body_id,
        plane_body_id,
        BALL_COLLISION_SHAPE_3D_SPHERE,
        BALL_COLLISION_SHAPE_3D_PLANE,
        "analytic_sphere_plane",
        plane_shape->data.plane.normal,
        penetration,
        &contact_point,
        1);
}

bool ball_contact_sphere_sphere_3d(
    int body_a_id,
    const BallCollisionShape3D* shape_a,
    BallCollisionVec3 center_a_m,
    int body_b_id,
    const BallCollisionShape3D* shape_b,
    BallCollisionVec3 center_b_m,
    BallContactManifold3D* out_manifold) {
    if (out_manifold == NULL) {
        return false;
    }
    double center_distance = 0.0;
    double combined_radius = 0.0;
    double penetration = 0.0;
    BallCollisionVec3 normal_for_a = {0};
    BallCollisionVec3 contact_point = {0};
    if (!contact3d_sphere_sphere_distance(
            shape_a,
            center_a_m,
            shape_b,
            center_b_m,
            &center_distance,
            &combined_radius,
            &penetration,
            &normal_for_a,
            &contact_point)) {
        return false;
    }
    (void)center_distance;
    (void)combined_radius;
    return ball_contact_manifold_3d_init(
        out_manifold,
        body_a_id,
        body_b_id,
        BALL_COLLISION_SHAPE_3D_SPHERE,
        BALL_COLLISION_SHAPE_3D_SPHERE,
        "analytic_sphere_sphere",
        normal_for_a,
        penetration,
        &contact_point,
        1);
}

bool ball_contact_sphere_box_3d(
    int sphere_body_id,
    const BallCollisionShape3D* sphere_shape,
    BallCollisionVec3 sphere_center_m,
    int box_body_id,
    const BallCollisionShape3D* box_shape,
    BallCollisionVec3 box_center_m,
    BallContactManifold3D* out_manifold) {
    if (out_manifold == NULL) {
        return false;
    }
    double closest_distance = 0.0;
    double penetration = 0.0;
    BallCollisionVec3 normal_for_sphere = {0};
    BallCollisionVec3 closest_point = {0};
    if (!contact3d_sphere_box_distance(
            sphere_shape,
            sphere_center_m,
            box_shape,
            box_center_m,
            &closest_distance,
            &penetration,
            &normal_for_sphere,
            &closest_point)) {
        return false;
    }
    (void)closest_distance;
    return ball_contact_manifold_3d_init(
        out_manifold,
        sphere_body_id,
        box_body_id,
        BALL_COLLISION_SHAPE_3D_SPHERE,
        BALL_COLLISION_SHAPE_3D_BOX,
        "analytic_sphere_box_aabb",
        normal_for_sphere,
        penetration,
        &closest_point,
        1);
}

bool ball_collision_contact_generation_summary_3d_init(
    const char* profile_name,
    BallCollisionContactGenerationSummary3D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    const char* resolved_profile = profile_name != NULL && profile_name[0] != '\0' ? profile_name : "basic_z_up_v2";
    const bool z_up = strcmp(resolved_profile,"basic_z_up_v2")==0;
    if(!z_up && strcmp(resolved_profile,"basic_v1")!=0 &&
        strcmp(resolved_profile,"sphere_sphere_v1")!=0 &&
        strcmp(resolved_profile,"sphere_sphere_z_up_v2")!=0) return false;
    if (strcmp(resolved_profile, "sphere_sphere_v1") == 0 ||
        strcmp(resolved_profile, "sphere_sphere_z_up_v2") == 0) {
        const bool sphere_z_up =
            strcmp(resolved_profile, "sphere_sphere_z_up_v2") == 0;
        BallCollisionShape3D sphere_a = ball_collision_shape_3d_sphere(0.500);
        BallCollisionShape3D sphere_b = ball_collision_shape_3d_sphere(0.500);
        const BallCollisionVec3 center_a = sphere_z_up
            ? ball_collision_vec3(0.0, 0.0, 1.0)
            : ball_collision_vec3(0.0, 1.0, 0.0);
        const BallCollisionVec3 center_b = sphere_z_up
            ? ball_collision_vec3(0.8, 0.0, 1.0)
            : ball_collision_vec3(0.8, 1.0, 0.0);
        BallContactManifold3D manifold;
        double center_distance = 0.0;
        double combined_radius = 0.0;
        double penetration = 0.0;
        BallCollisionVec3 normal_for_a = {0};
        BallCollisionVec3 contact_point = {0};

        if (!contact3d_sphere_sphere_distance(
                &sphere_a,
                center_a,
                &sphere_b,
                center_b,
                &center_distance,
                &combined_radius,
                &penetration,
                &normal_for_a,
                &contact_point) ||
            !ball_contact_sphere_sphere_3d(8601, &sphere_a, center_a, 8602, &sphere_b, center_b, &manifold)) {
            return false;
        }
        (void)normal_for_a;
        (void)contact_point;

        *out_summary = (BallCollisionContactGenerationSummary3D){
            .profile_name = resolved_profile,
            .candidate_pairs = 1,
            .contacts = 1,
            .analytic_sphere_plane_contacts = 0,
            .analytic_sphere_sphere_contacts = 1,
            .unsupported_pairs = 0,
            .max_manifold_points = BALL_CONTACT_MAX_POINTS_3D,
            .solver_deferred = 1,
            .random_scene_deferred = 1,
            .sdl_deferred = 1,
            .shared_api_deferred = 1,
            .runtime_2d_unchanged = 1,
            .sphere_sphere_input = {
                .body_a_id = 8601,
                .body_b_id = 8602,
                .shape_a = sphere_a,
                .shape_b = sphere_b,
                .center_a_m = center_a,
                .center_b_m = center_b,
                .center_distance_m = center_distance,
                .combined_radius_m = combined_radius,
                .penetration_depth_m = penetration,
            },
            .sphere_sphere_manifold = manifold,
            .selected_manifold = manifold,
        };
        return true;
    }

    BallCollisionShape3D sphere = ball_collision_shape_3d_sphere(0.500);
    BallCollisionShape3D plane = ball_collision_shape_3d_plane(
        z_up?ball_collision_vec3(0.0,0.0,1.0):ball_collision_vec3(0.0,1.0,0.0),0.0);
    const BallCollisionVec3 center = z_up?ball_collision_vec3(0.0,0.0,0.400):ball_collision_vec3(0.0,0.400,0.0);
    BallContactManifold3D manifold;
    double signed_distance = 0.0;
    double penetration = 0.0;
    BallCollisionVec3 contact_point = {0};

    if (!contact3d_sphere_plane_distance(
            &sphere,
            center,
            &plane,
            &signed_distance,
            &penetration,
            &contact_point) ||
        !ball_contact_sphere_plane_3d(8401, &sphere, center, 8499, &plane, &manifold)) {
        return false;
    }
    (void)contact_point;

    *out_summary = (BallCollisionContactGenerationSummary3D){
        .profile_name = resolved_profile,
        .candidate_pairs = 1,
        .contacts = 1,
        .analytic_sphere_plane_contacts = 1,
        .analytic_sphere_sphere_contacts = 0,
        .unsupported_pairs = 0,
        .max_manifold_points = BALL_CONTACT_MAX_POINTS_3D,
        .solver_deferred = 1,
        .random_scene_deferred = 1,
        .sdl_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .sphere_plane_input = {
            .sphere_body_id = 8401,
            .plane_body_id = 8499,
            .sphere_shape = sphere,
            .plane_shape = plane,
            .sphere_center_m = center,
            .signed_distance_m = signed_distance,
            .penetration_depth_m = penetration,
        },
        .sphere_plane_manifold = manifold,
        .selected_manifold = manifold,
    };
    return true;
}

bool ball_collision_contact_generation_summary_3d_write(
    const BallCollisionContactGenerationSummary3D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    char line[1024];
    char manifold[1024];
    size_t offset = 0;
    buffer[0] = '\0';

    if (!ball_contact_manifold_3d_write_summary(&summary->selected_manifold, manifold, sizeof(manifold))) {
        return false;
    }

    if (summary->analytic_sphere_sphere_contacts > 0) {
        snprintf(
            line,
            sizeof(line),
            "rigid3d_contact_generation profile=%s candidate_pairs=%d contacts=%d analytic_sphere_plane=%d analytic_sphere_sphere=%d unsupported_pairs=%d max_manifold_points=%d\n",
            summary->profile_name != NULL ? summary->profile_name : "(null)",
            summary->candidate_pairs,
            summary->contacts,
            summary->analytic_sphere_plane_contacts,
            summary->analytic_sphere_sphere_contacts,
            summary->unsupported_pairs,
            summary->max_manifold_points);
    } else {
        snprintf(
            line,
            sizeof(line),
            "rigid3d_contact_generation profile=%s candidate_pairs=%d contacts=%d analytic_sphere_plane=%d unsupported_pairs=%d max_manifold_points=%d\n",
            summary->profile_name != NULL ? summary->profile_name : "(null)",
            summary->candidate_pairs,
            summary->contacts,
            summary->analytic_sphere_plane_contacts,
            summary->unsupported_pairs,
            summary->max_manifold_points);
    }
    if (!contact3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    if (summary->analytic_sphere_sphere_contacts > 0) {
        const BallSphereSphereContactInput3D input = summary->sphere_sphere_input;
        snprintf(
            line,
            sizeof(line),
            "rigid3d_contact_input_sphere_sphere body_a=%d body_b=%d center_a=(%.3f,%.3f,%.3f)m center_b=(%.3f,%.3f,%.3f)m radius_a=%.3fm radius_b=%.3fm center_distance=%.3fm combined_radius=%.3fm penetration=%.3fm\n",
            input.body_a_id,
            input.body_b_id,
            input.center_a_m.x,
            input.center_a_m.y,
            input.center_a_m.z,
            input.center_b_m.x,
            input.center_b_m.y,
            input.center_b_m.z,
            input.shape_a.data.sphere.radius_m,
            input.shape_b.data.sphere.radius_m,
            input.center_distance_m,
            input.combined_radius_m,
            input.penetration_depth_m);
    } else {
        const BallSpherePlaneContactInput3D input = summary->sphere_plane_input;
        snprintf(
            line,
            sizeof(line),
            "rigid3d_contact_input sphere_body=%d plane_body=%d sphere_center=(%.3f,%.3f,%.3f)m sphere_radius=%.3fm plane_normal=(%.3f,%.3f,%.3f) plane_offset=%.3fm signed_distance=%.3fm penetration=%.3fm\n",
            input.sphere_body_id,
            input.plane_body_id,
            input.sphere_center_m.x,
            input.sphere_center_m.y,
            input.sphere_center_m.z,
            input.sphere_shape.data.sphere.radius_m,
            input.plane_shape.data.plane.normal.x,
            input.plane_shape.data.plane.normal.y,
            input.plane_shape.data.plane.normal.z,
            input.plane_shape.data.plane.offset_m,
            input.signed_distance_m,
            input.penetration_depth_m);
    }
    if (!contact3d_append(buffer, buffer_size, &offset, line) ||
        !contact3d_append(buffer, buffer_size, &offset, manifold) ||
        !contact3d_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_contact_generation_scope solver=deferred random_scene=deferred sdl=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d\n",
        summary->solver_deferred,
        summary->random_scene_deferred,
        summary->sdl_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return contact3d_append(buffer, buffer_size, &offset, line);
}
