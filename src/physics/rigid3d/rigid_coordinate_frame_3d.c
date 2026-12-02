#include "physics/rigid3d/rigid_coordinate_frame_3d.h"

#include "core_space_frame_3d.h"

#include <math.h>

static CoreSpaceVec3d core_vec(BallCollisionVec3 value) {
    return (CoreSpaceVec3d){value.x, value.y, value.z};
}

static BallCollisionVec3 ball_vec(CoreSpaceVec3d value) {
    return (BallCollisionVec3){value.x, value.y, value.z};
}

static CoreSpaceQuatd core_quat(BallCollisionQuat3D value) {
    return (CoreSpaceQuatd){value.w, value.x, value.y, value.z};
}

static BallCollisionQuat3D ball_quat(CoreSpaceQuatd value) {
    return (BallCollisionQuat3D){value.w, value.x, value.y, value.z};
}

static CoreSpaceMat3d core_mat(BallCollisionMat3D value) {
    CoreSpaceMat3d result;
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            result.m[row][column] = value.m[row][column];
    return result;
}

static BallCollisionMat3D ball_mat(CoreSpaceMat3d value) {
    BallCollisionMat3D result;
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            result.m[row][column] = value.m[row][column];
    return result;
}

static BallCollisionMat3D matrix_transpose(BallCollisionMat3D value) {
    BallCollisionMat3D result = {{{0}}};
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            result.m[row][column] = value.m[column][row];
    return result;
}

static bool principal_frame_valid(
    const BallCollisionPrincipalFrame3D* frame) {
    if (!frame || !(frame->unit_mass_moments_m2.x > 0.0) ||
        !(frame->unit_mass_moments_m2.y > 0.0) ||
        !(frame->unit_mass_moments_m2.z > 0.0))
        return false;
    const BallCollisionMat3D matrix = frame->principal_to_source;
    const double determinant =
        matrix.m[0][0] * (matrix.m[1][1] * matrix.m[2][2] -
                          matrix.m[1][2] * matrix.m[2][1]) -
        matrix.m[0][1] * (matrix.m[1][0] * matrix.m[2][2] -
                          matrix.m[1][2] * matrix.m[2][0]) +
        matrix.m[0][2] * (matrix.m[1][0] * matrix.m[2][1] -
                          matrix.m[1][1] * matrix.m[2][0]);
    if (!isfinite(determinant) || fabs(determinant - 1.0) > 1e-8)
        return false;
    for (size_t column_a = 0; column_a < 3; ++column_a)
        for (size_t column_b = 0; column_b < 3; ++column_b) {
            double dot = 0.0;
            for (size_t row = 0; row < 3; ++row)
                dot += matrix.m[row][column_a] * matrix.m[row][column_b];
            const double expected = column_a == column_b ? 1.0 : 0.0;
            if (!isfinite(dot) || fabs(dot - expected) > 1e-8)
                return false;
        }
    return true;
}

static BallCollisionMat3D matrix_multiply(BallCollisionMat3D a,
                                          BallCollisionMat3D b) {
    BallCollisionMat3D result = {{{0}}};
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            for (size_t inner = 0; inner < 3; ++inner)
                result.m[row][column] +=
                    a.m[row][inner] * b.m[inner][column];
    return result;
}

static BallCollisionMat3D quaternion_matrix(BallCollisionQuat3D value) {
    const double w = value.w, x = value.x, y = value.y, z = value.z;
    return (BallCollisionMat3D){.m = {
        {1.0 - 2.0 * (y*y + z*z), 2.0 * (x*y - z*w),
         2.0 * (x*z + y*w)},
        {2.0 * (x*y + z*w), 1.0 - 2.0 * (x*x + z*z),
         2.0 * (y*z - x*w)},
        {2.0 * (x*z - y*w), 2.0 * (y*z + x*w),
         1.0 - 2.0 * (x*x + y*y)}}};
}

static bool matrix_quaternion(BallCollisionMat3D value,
                              BallCollisionQuat3D* output) {
    if (!output)
        return false;
    BallCollisionQuat3D result;
    const double trace = value.m[0][0] + value.m[1][1] + value.m[2][2];
    if (trace > 0.0) {
        const double scale = 2.0 * sqrt(trace + 1.0);
        result = (BallCollisionQuat3D){
            .w = .25 * scale,
            .x = (value.m[2][1] - value.m[1][2]) / scale,
            .y = (value.m[0][2] - value.m[2][0]) / scale,
            .z = (value.m[1][0] - value.m[0][1]) / scale};
    } else if (value.m[0][0] > value.m[1][1] &&
               value.m[0][0] > value.m[2][2]) {
        const double scale = 2.0 * sqrt(1.0 + value.m[0][0] -
            value.m[1][1] - value.m[2][2]);
        result = (BallCollisionQuat3D){
            .w = (value.m[2][1] - value.m[1][2]) / scale,
            .x = .25 * scale,
            .y = (value.m[0][1] + value.m[1][0]) / scale,
            .z = (value.m[0][2] + value.m[2][0]) / scale};
    } else if (value.m[1][1] > value.m[2][2]) {
        const double scale = 2.0 * sqrt(1.0 + value.m[1][1] -
            value.m[0][0] - value.m[2][2]);
        result = (BallCollisionQuat3D){
            .w = (value.m[0][2] - value.m[2][0]) / scale,
            .x = (value.m[0][1] + value.m[1][0]) / scale,
            .y = .25 * scale,
            .z = (value.m[1][2] + value.m[2][1]) / scale};
    } else {
        const double scale = 2.0 * sqrt(1.0 + value.m[2][2] -
            value.m[0][0] - value.m[1][1]);
        result = (BallCollisionQuat3D){
            .w = (value.m[1][0] - value.m[0][1]) / scale,
            .x = (value.m[0][2] + value.m[2][0]) / scale,
            .y = (value.m[1][2] + value.m[2][1]) / scale,
            .z = .25 * scale};
    }
    const double norm = sqrt(result.w*result.w + result.x*result.x +
        result.y*result.y + result.z*result.z);
    if (!isfinite(norm) || !(norm > 0.0))
        return false;
    result = (BallCollisionQuat3D){
        result.w/norm, result.x/norm, result.y/norm, result.z/norm};
    if (result.w < 0.0)
        result = (BallCollisionQuat3D){
            -result.w, -result.x, -result.y, -result.z};
    *output = result;
    return true;
}

BallCollisionVec3 ball_rigid_coordinate_y_up_to_z_up_vec_3d(
    BallCollisionVec3 value) {
    return (BallCollisionVec3){value.x, -value.z, value.y};
}

BallCollisionVec3 ball_rigid_coordinate_z_up_to_y_up_vec_3d(
    BallCollisionVec3 value) {
    return (BallCollisionVec3){value.x, value.z, -value.y};
}

static bool map_quat(CoreSpaceFrame3D frame, BallCollisionQuat3D value,
                     BallCollisionQuat3D* output) {
    if (!output)
        return false;
    CoreSpaceQuatd mapped;
    if (core_space_frame_3d_map_quat(&frame, core_quat(value), &mapped).code !=
        CORE_OK)
        return false;
    *output = ball_quat(mapped);
    return true;
}

bool ball_rigid_coordinate_y_up_to_z_up_quat_3d(
    BallCollisionQuat3D value, BallCollisionQuat3D* output) {
    return map_quat(core_space_frame_3d_y_up_to_z_up(), value, output);
}

bool ball_rigid_coordinate_y_up_to_z_up_principal_orientation_3d(
    BallCollisionQuat3D value,
    const BallCollisionPrincipalFrame3D* legacy_frame,
    const BallCollisionPrincipalFrame3D* z_up_frame,
    BallCollisionQuat3D* output) {
    if (!legacy_frame || !z_up_frame || !output ||
        !principal_frame_valid(legacy_frame) ||
        !principal_frame_valid(z_up_frame))
        return false;
    const BallCollisionMat3D basis = {.m = {
        {1.0, 0.0, 0.0}, {0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}}};
    BallCollisionMat3D mapped = matrix_multiply(basis,
        quaternion_matrix(value));
    mapped = matrix_multiply(mapped,
        matrix_transpose(legacy_frame->principal_to_source));
    mapped = matrix_multiply(mapped, matrix_transpose(basis));
    mapped = matrix_multiply(mapped, z_up_frame->principal_to_source);
    return matrix_quaternion(mapped, output);
}

bool ball_rigid_coordinate_z_up_to_y_up_quat_3d(
    BallCollisionQuat3D value, BallCollisionQuat3D* output) {
    CoreSpaceFrame3D inverse;
    CoreSpaceFrame3D frame = core_space_frame_3d_y_up_to_z_up();
    return core_space_frame_3d_inverse(&frame, &inverse).code == CORE_OK &&
        map_quat(inverse, value, output);
}

bool ball_rigid_coordinate_y_up_to_z_up_mat3_3d(
    BallCollisionMat3D value, BallCollisionMat3D* output) {
    if (!output)
        return false;
    CoreSpaceMat3d mapped;
    CoreSpaceFrame3D frame = core_space_frame_3d_y_up_to_z_up();
    if (core_space_frame_3d_map_mat3(&frame, core_mat(value), &mapped).code !=
        CORE_OK)
        return false;
    *output = ball_mat(mapped);
    return true;
}

bool ball_rigid_coordinate_y_up_to_z_up_aabb_3d(
    BallCollisionAabb3D value, BallCollisionAabb3D* output) {
    if (!output)
        return false;
    CoreSpaceAabb3d mapped;
    CoreSpaceFrame3D frame = core_space_frame_3d_y_up_to_z_up();
    const CoreSpaceAabb3d input = {core_vec(value.min_m), core_vec(value.max_m)};
    if (core_space_frame_3d_map_aabb(&frame, input, &mapped).code != CORE_OK)
        return false;
    output->min_m = ball_vec(mapped.min);
    output->max_m = ball_vec(mapped.max);
    return true;
}

bool ball_rigid_coordinate_y_up_to_z_up_shape_3d(
    const BallCollisionShape3D* value, BallCollisionShape3D* output) {
    if (!value || !output || !ball_collision_shape_3d_validate(value))
        return false;
    BallCollisionShape3D mapped = *value;
    mapped.offset_m = ball_rigid_coordinate_y_up_to_z_up_vec_3d(
        value->offset_m);
    if (value->kind == BALL_COLLISION_SHAPE_3D_BOX) {
        CoreSpaceVec3d half;
        CoreSpaceFrame3D frame = core_space_frame_3d_y_up_to_z_up();
        if (core_space_frame_3d_map_half_extent(
                &frame, core_vec(value->data.box.half_extents_m), &half).code !=
            CORE_OK)
            return false;
        mapped.data.box.half_extents_m = ball_vec(half);
    } else if (value->kind == BALL_COLLISION_SHAPE_3D_PLANE) {
        mapped.data.plane.normal =
            ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                value->data.plane.normal);
    }
    if (!ball_collision_shape_3d_validate(&mapped))
        return false;
    *output = mapped;
    return true;
}

bool ball_rigid_coordinate_y_up_to_z_up_body_3d(
    const BallRigidBody3D* value, BallRigidBody3D* output) {
    if (!value || !output || !ball_rigid_body_validate_3d(value))
        return false;
    BallRigidBody3D mapped = *value;
    if (!ball_rigid_coordinate_y_up_to_z_up_shape_3d(
            &value->shape, &mapped.shape) ||
        !ball_rigid_coordinate_y_up_to_z_up_quat_3d(
            value->orientation, &mapped.orientation))
        return false;
    mapped.position_m = ball_rigid_coordinate_y_up_to_z_up_vec_3d(
        value->position_m);
    mapped.velocity_mps = ball_rigid_coordinate_y_up_to_z_up_vec_3d(
        value->velocity_mps);
    mapped.angular_velocity_radps = ball_rigid_coordinate_y_up_to_z_up_vec_3d(
        value->angular_velocity_radps);
    mapped.inertia_kg_m2 = (BallCollisionVec3){
        value->inertia_kg_m2.x, value->inertia_kg_m2.z,
        value->inertia_kg_m2.y};
    mapped.inverse_inertia = (BallCollisionVec3){
        value->inverse_inertia.x, value->inverse_inertia.z,
        value->inverse_inertia.y};
    if (!ball_rigid_body_validate_3d(&mapped))
        return false;
    *output = mapped;
    return true;
}

bool ball_rigid_coordinate_y_up_to_z_up_owned_compound_3d_in_place(
    BallCollisionConvexAsset3D* parts, size_t part_count,
    BallCollisionCompoundAsset3D* compound) {
    BallCollisionAabb3D part_aabbs[BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN];
    BallCollisionMat3D part_inertias[BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN];
    BallCollisionAabb3D compound_aabb;
    BallCollisionMat3D compound_inertia;
    BallCollisionQuat3D orientations[BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN];
    if (!parts || !compound || part_count == 0 ||
        part_count > BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN ||
        compound->child_count != part_count ||
        !ball_collision_compound_asset_3d_validate(compound) ||
        !ball_rigid_coordinate_y_up_to_z_up_aabb_3d(
            compound->local_aabb, &compound_aabb) ||
        !ball_rigid_coordinate_y_up_to_z_up_mat3_3d(
            compound->unit_mass_inertia_center_m2, &compound_inertia))
        return false;
    for (size_t part = 0; part < part_count; ++part) {
        if (compound->children[part].asset != &parts[part] ||
            !ball_collision_convex_asset_3d_validate(&parts[part]) ||
            !ball_rigid_coordinate_y_up_to_z_up_aabb_3d(
                parts[part].local_aabb, &part_aabbs[part]) ||
            !ball_rigid_coordinate_y_up_to_z_up_mat3_3d(
                parts[part].unit_mass_inertia_center_m2,
                &part_inertias[part]))
            return false;
        if (!ball_rigid_coordinate_y_up_to_z_up_quat_3d(
                compound->children[part].local_orientation,
                &orientations[part]))
            return false;
    }
    for (size_t part = 0; part < part_count; ++part) {
        for (size_t vertex = 0; vertex < parts[part].vertex_count; ++vertex)
            parts[part].local_vertices[vertex] =
                ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                    parts[part].local_vertices[vertex]);
        for (size_t face = 0; face < parts[part].face_count; ++face)
            parts[part].faces[face].outward_normal =
                ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                    parts[part].faces[face].outward_normal);
        parts[part].local_centroid_m =
            ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                parts[part].local_centroid_m);
        parts[part].local_aabb = part_aabbs[part];
        parts[part].unit_mass_inertia_center_m2 = part_inertias[part];
        compound->children[part].local_position_m =
            ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                compound->children[part].local_position_m);
        compound->children[part].local_orientation = orientations[part];
    }
    compound->local_center_of_mass_m =
        ball_rigid_coordinate_y_up_to_z_up_vec_3d(
            compound->local_center_of_mass_m);
    compound->local_aabb = compound_aabb;
    compound->unit_mass_inertia_center_m2 = compound_inertia;
    return ball_collision_compound_asset_3d_validate(compound);
}

bool ball_rigid_coordinate_y_up_to_z_up_artifact_3d_in_place(
    BallCollisionRepresentationArtifact3D* artifact) {
    if (!artifact || artifact->owned.part_count == 0 ||
        artifact->owned.part_count > BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN ||
        artifact->owned.compound.child_count != artifact->owned.part_count ||
        !ball_collision_polyhedron_mass_3d_validate(
            &artifact->source_unit_mass) ||
        !principal_frame_valid(&artifact->source_frame) ||
        !ball_collision_compound_asset_3d_validate(&artifact->owned.compound))
        return false;

    BallCollisionAabb3D part_aabbs[BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN];
    BallCollisionMat3D part_inertias[BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN];
    BallCollisionQuat3D child_orientations[
        BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN];
    BallCollisionAabb3D compound_aabb;
    BallCollisionMat3D compound_inertia;
    BallCollisionMat3D source_origin_inertia;
    BallCollisionMat3D source_center_inertia;
    BallCollisionMat3D source_principal_basis;
    for (size_t index = 0; index < artifact->owned.part_count; ++index) {
        const BallCollisionConvexAsset3D* part = &artifact->owned.parts[index];
        if (!ball_collision_convex_asset_3d_validate(part) ||
            !ball_rigid_coordinate_y_up_to_z_up_aabb_3d(
                part->local_aabb, &part_aabbs[index]) ||
            !ball_rigid_coordinate_y_up_to_z_up_mat3_3d(
                part->unit_mass_inertia_center_m2, &part_inertias[index]) ||
            !ball_rigid_coordinate_y_up_to_z_up_quat_3d(
                artifact->owned.compound.children[index].local_orientation,
                &child_orientations[index]))
            return false;
    }
    if (!ball_rigid_coordinate_y_up_to_z_up_aabb_3d(
            artifact->owned.compound.local_aabb, &compound_aabb) ||
        !ball_rigid_coordinate_y_up_to_z_up_mat3_3d(
            artifact->owned.compound.unit_mass_inertia_center_m2,
            &compound_inertia) ||
        !ball_rigid_coordinate_y_up_to_z_up_mat3_3d(
            artifact->source_unit_mass.inertia_origin_kg_m2,
            &source_origin_inertia) ||
        !ball_rigid_coordinate_y_up_to_z_up_mat3_3d(
            artifact->source_unit_mass.inertia_center_kg_m2,
            &source_center_inertia) ||
        !ball_rigid_coordinate_y_up_to_z_up_mat3_3d(
            artifact->source_frame.principal_to_source,
            &source_principal_basis))
        return false;

    for (size_t index = 0; index < artifact->owned.part_count; ++index) {
        BallCollisionConvexAsset3D* part = &artifact->owned.parts[index];
        for (size_t vertex = 0; vertex < part->vertex_count; ++vertex)
            part->local_vertices[vertex] =
                ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                    part->local_vertices[vertex]);
        for (size_t face = 0; face < part->face_count; ++face)
            part->faces[face].outward_normal =
                ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                    part->faces[face].outward_normal);
        part->local_centroid_m =
            ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                part->local_centroid_m);
        part->local_aabb = part_aabbs[index];
        part->unit_mass_inertia_center_m2 = part_inertias[index];
        BallCollisionCompoundChild3D* child =
            &artifact->owned.compound.children[index];
        child->local_position_m =
            ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                child->local_position_m);
        child->local_orientation = child_orientations[index];
    }
    artifact->owned.compound.local_center_of_mass_m =
        ball_rigid_coordinate_y_up_to_z_up_vec_3d(
            artifact->owned.compound.local_center_of_mass_m);
    artifact->owned.compound.local_aabb = compound_aabb;
    artifact->owned.compound.unit_mass_inertia_center_m2 = compound_inertia;
    artifact->source_unit_mass.center_of_mass_m =
        ball_rigid_coordinate_y_up_to_z_up_vec_3d(
            artifact->source_unit_mass.center_of_mass_m);
    artifact->source_unit_mass.inertia_origin_kg_m2 = source_origin_inertia;
    artifact->source_unit_mass.inertia_center_kg_m2 = source_center_inertia;
    artifact->source_frame.source_center_m =
        ball_rigid_coordinate_y_up_to_z_up_vec_3d(
            artifact->source_frame.source_center_m);
    artifact->source_frame.principal_to_source = source_principal_basis;
    artifact->source_frame.unit_mass_moments_m2 = ball_collision_vec3(
        artifact->source_frame.unit_mass_moments_m2.x,
        artifact->source_frame.unit_mass_moments_m2.z,
        artifact->source_frame.unit_mass_moments_m2.y);
    artifact->owned.principal_frame = artifact->source_frame;
    artifact->metadata.geometry_hash =
        ball_collision_representation_geometry_hash_3d(
            &artifact->owned.compound);
    artifact->metadata.body_hash =
        ball_collision_representation_body_hash_3d(
            &artifact->source_unit_mass, &artifact->source_frame);
    return ball_collision_polyhedron_mass_3d_validate(
            &artifact->source_unit_mass) &&
        principal_frame_valid(&artifact->source_frame) &&
        ball_collision_compound_asset_3d_validate(&artifact->owned.compound) &&
        artifact->metadata.geometry_hash != 0 && artifact->metadata.body_hash != 0;
}
