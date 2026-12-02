#include "physics/collision3d/collision_representation_set_3d.h"

#include "physics/collision3d/collision_compound_principal_3d.h"
#include "physics/collision3d/collision_convex_hull_build_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static void owned_init(BallCollisionRepresentationOwnedCompound3D* owned) {
    memset(owned, 0, sizeof(*owned));
    ball_collision_compound_asset_3d_init(&owned->compound);
    for (size_t i = 0; i < BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN; ++i)
        ball_collision_convex_asset_3d_init(&owned->parts[i]);
}

static void owned_free(BallCollisionRepresentationOwnedCompound3D* owned) {
    ball_collision_compound_asset_3d_free(&owned->compound);
    for (size_t i = 0; i < owned->part_count; ++i)
        ball_collision_convex_asset_3d_free(&owned->parts[i]);
    owned_init(owned);
}

void ball_collision_representation_set_3d_init(BallCollisionRepresentationSet3D* set) {
    if (set == NULL) return;
    memset(set, 0, sizeof(*set));
    owned_init(&set->reference);
    owned_init(&set->compiler_exact);
    owned_init(&set->control);
    ball_collision_vhacd_asset_3d_init(&set->compiler_vhacd);
}

void ball_collision_representation_set_3d_free(BallCollisionRepresentationSet3D* set) {
    if (set == NULL) return;
    owned_free(&set->reference);
    owned_free(&set->compiler_exact);
    owned_free(&set->control);
    ball_collision_vhacd_asset_3d_free(&set->compiler_vhacd);
    ball_collision_representation_set_3d_init(set);
}

static bool build_prism(const char* id,
                        const BallCollisionRepresentationPoint2D* polygon,
                        size_t count,
                        double thickness,
                        bool z_up,
                        BallCollisionConvexAsset3D* output) {
    BallCollisionVec3 points[40];
    if (count < 3 || count > 20) return false;
    for (size_t i = 0; i < count; ++i) {
        points[i] = z_up
            ? ball_collision_vec3(polygon[i].x, polygon[i].y,
                                  -.5 * thickness)
            : ball_collision_vec3(polygon[i].x, -.5 * thickness,
                                  -polygon[i].y);
        points[count + i] = z_up
            ? ball_collision_vec3(polygon[i].x, polygon[i].y,
                                  .5 * thickness)
            : ball_collision_vec3(polygon[i].x, .5 * thickness,
                                  -polygon[i].y);
    }
    BallCollisionConvexHullBuild3DFailure failure;
    return ball_collision_convex_hull_build_3d_from_points(
        id, points, 2 * count, output, &failure);
}

static bool principalize_owned(const char* asset_id,
                               const char* child_id_prefix,
                               BallCollisionRepresentationOwnedCompound3D* owned,
                               const BallCollisionPolyhedronMass3D* source_mass) {
    BallCollisionCompoundChild3D children[BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN];
    for (size_t i = 0; i < owned->part_count; ++i) {
        children[i] = (BallCollisionCompoundChild3D){
            .asset = &owned->parts[i],
            .local_orientation = ball_collision_quat3d_identity()};
        snprintf(children[i].child_id, sizeof(children[i].child_id),
                 "%s_%02zu", child_id_prefix, i);
    }
    BallCollisionCompoundAsset3D source_compound;
    ball_collision_compound_asset_3d_init(&source_compound);
    BallCollisionCompoundAsset3DFailure failure;
    if (!ball_collision_compound_source_mass_3d_build(
            asset_id, children, owned->part_count, source_mass,
            &source_compound, &failure)) return false;
    const bool ok = ball_collision_compound_asset_principalize_3d(
        &source_compound, asset_id, &owned->compound,
        &owned->principal_frame);
    ball_collision_compound_asset_3d_free(&source_compound);
    if (!ok) return false;
    owned->compound.volumes_non_overlapping = false;
    owned->compound.mass_properties_from_source_solid = true;
    owned->compound.total_volume_m3 = source_mass->volume_m3;
    owned->compound.local_center_of_mass_m = ball_collision_vec3(0, 0, 0);
    owned->compound.unit_mass_inertia_center_m2 = (BallCollisionMat3D){.m = {
        {owned->principal_frame.unit_mass_moments_m2.x, 0, 0},
        {0, owned->principal_frame.unit_mass_moments_m2.y, 0},
        {0, 0, owned->principal_frame.unit_mass_moments_m2.z}}};
    return ball_collision_compound_asset_3d_validate(&owned->compound);
}

static bool build_reference(const BallCollisionRepresentationFixture3D* fixture,
                            const BallCollisionPolyhedronMass3D* source_mass,
                            bool z_up,
                            BallCollisionRepresentationOwnedCompound3D* output) {
    output->part_count = fixture->reference_child_count;
    for (size_t i = 0; i < output->part_count; ++i) {
        BallCollisionRepresentationPoint2D polygon[20];
        size_t count = 0;
        char id[64];
        snprintf(id, sizeof(id), "%s_reference_region_%02zu",
                 fixture->asset_id, i);
        if (!ball_collision_representation_fixture_3d_reference_polygon(
                fixture, i, polygon, 20, &count) ||
            !build_prism(id, polygon, count, fixture->thickness_m, z_up,
                         &output->parts[i])) return false;
    }
    char id[64];
    char child_id_prefix[64];
    snprintf(id, sizeof(id), "%s_authored_reference", fixture->asset_id);
    snprintf(child_id_prefix, sizeof(child_id_prefix), "%s_reference_region",
             fixture->asset_id);
    return principalize_owned(id, child_id_prefix, output, source_mass);
}

static bool build_single_hull(const char* suffix,
                              const char* child_role,
                              const BallCollisionRepresentationFixture3D* fixture,
                              const BallCollisionMeshSource3D* source,
                              const BallCollisionPolyhedronMass3D* source_mass,
                              BallCollisionRepresentationOwnedCompound3D* output) {
    output->part_count = 1;
    BallCollisionConvexHullBuild3DFailure failure;
    if (!ball_collision_convex_hull_build_3d_from_mesh_source(
            source, &output->parts[0], &failure)) return false;
    snprintf(output->parts[0].asset_id, sizeof(output->parts[0].asset_id),
             "%s_%s_part", fixture->asset_id, suffix);
    char id[64];
    char child_id_prefix[64];
    snprintf(id, sizeof(id), "%s_%s", fixture->asset_id, suffix);
    snprintf(child_id_prefix, sizeof(child_id_prefix), "%s_%s",
             fixture->asset_id, child_role);
    return principalize_owned(id, child_id_prefix, output, source_mass);
}

static bool build_vhacd_compiler(
    const BallCollisionRepresentationFixture3D* fixture,
    const BallCollisionMeshSource3D* source,
    const BallCollisionPolyhedronMass3D* source_mass,
    BallCollisionRepresentationOwnedCompound3D* output,
    uint64_t* source_hash,
    uint64_t* settings_hash,
    uint64_t* output_hash) {
    double points[120];
    uint32_t triangles[228];
    if (source->vertex_count > 40 || source->triangle_count > 76) return false;
    for (size_t i = 0; i < source->vertex_count; ++i) {
        points[3*i+0]=source->vertices[i].position.x;
        points[3*i+1]=source->vertices[i].position.y;
        points[3*i+2]=source->vertices[i].position.z;
    }
    for (size_t i = 0; i < source->triangle_count; ++i) {
        triangles[3*i+0]=(uint32_t)source->triangles[i].a;
        triangles[3*i+1]=(uint32_t)source->triangles[i].b;
        triangles[3*i+2]=(uint32_t)source->triangles[i].c;
    }
    BallCollisionVhacdInput3D input={points,source->vertex_count,triangles,source->triangle_count};
    BallCollisionVhacdConfig3D config=ball_collision_vhacd_config_3d(BALL_COLLISION_VHACD_PRESET_3D_BALANCED);
    config.resolution=50000;config.maximum_hulls=12;config.maximum_vertices_per_hull=64;
    BallCollisionVhacdResult3D result;ball_collision_vhacd_result_3d_init(&result);
    BallCollisionVhacdFailure3D failure;
    if(!ball_collision_vhacd_decompose_3d(&input,&config,&result,&failure))return false;
    output->part_count=result.hull_count;
    bool ok=output->part_count>0&&output->part_count<=12;
    for(size_t i=0;ok&&i<output->part_count;++i){BallCollisionVec3 hull_points[256];if(result.hulls[i].point_count>256){ok=false;break;}for(size_t j=0;j<result.hulls[i].point_count;++j)hull_points[j]=ball_collision_vec3(result.hulls[i].points_xyz[3*j],result.hulls[i].points_xyz[3*j+1],result.hulls[i].points_xyz[3*j+2]);char id[64];snprintf(id,sizeof(id),"%s_compiler_child_%02zu",fixture->asset_id,i);BallCollisionConvexHullBuild3DFailure hull_failure;if(!ball_collision_convex_hull_build_3d_from_points(id,hull_points,result.hulls[i].point_count,&output->parts[i],&hull_failure))ok=false;}
    if(ok){char id[64],child_id_prefix[64];snprintf(id,sizeof(id),"%s_compiler_output",fixture->asset_id);snprintf(child_id_prefix,sizeof(child_id_prefix),"%s_compiler_child",fixture->asset_id);ok=principalize_owned(id,child_id_prefix,output,source_mass);}
    if(ok){*source_hash=result.canonical_input_hash;*settings_hash=result.settings_hash;*output_hash=result.canonical_output_hash;}
    ball_collision_vhacd_result_3d_free(&result);return ok;
}

static bool near(double a, double b, double tolerance) {
    return fabs(a - b) <= tolerance * fmax(1.0, fmax(fabs(a), fabs(b)));
}

static bool vec_near(BallCollisionVec3 a, BallCollisionVec3 b, double tolerance) {
    return near(a.x,b.x,tolerance)&&near(a.y,b.y,tolerance)&&near(a.z,b.z,tolerance);
}

static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    for (unsigned i=0;i<8;++i) { hash ^= (unsigned char)(value>>(8*i)); hash*=UINT64_C(1099511628211); }
    return hash;
}

static uint64_t hash_double(uint64_t hash, double value) {
    uint64_t bits=0;memcpy(&bits,&value,sizeof(bits));return hash_u64(hash,bits);
}

static uint64_t compound_geometry_hash(const BallCollisionCompoundAsset3D* compound) {
    uint64_t hash=UINT64_C(1469598103934665603);hash=hash_u64(hash,compound->child_count);
    for(size_t i=0;i<compound->child_count;++i){const BallCollisionCompoundChild3D*c=&compound->children[i];hash=hash_u64(hash,c->asset->vertex_count);for(size_t j=0;j<c->asset->vertex_count;++j){BallCollisionVec3 p=c->asset->local_vertices[j];hash=hash_double(hash,p.x);hash=hash_double(hash,p.y);hash=hash_double(hash,p.z);}hash=hash_double(hash,c->local_position_m.x);hash=hash_double(hash,c->local_position_m.y);hash=hash_double(hash,c->local_position_m.z);hash=hash_double(hash,c->local_orientation.w);hash=hash_double(hash,c->local_orientation.x);hash=hash_double(hash,c->local_orientation.y);hash=hash_double(hash,c->local_orientation.z);}return hash;
}

static void rebase_owned(BallCollisionRepresentationOwnedCompound3D* owned) {
    for (size_t i = 0; i < owned->compound.child_count; ++i)
        owned->compound.children[i].asset = &owned->parts[i];
}

static void rebase_set(BallCollisionRepresentationSet3D* set) {
    set->source_document.document.vertices = set->source_document.vertices;
    set->source_document.document.triangles = set->source_document.triangles;
    set->source.vertices = set->source_document.vertices;
    set->source.triangles = set->source_document.triangles;
    rebase_owned(&set->reference);
    rebase_owned(&set->compiler_exact);
    rebase_owned(&set->control);
    for (size_t i = 0; i < set->compiler_vhacd.compound.child_count; ++i)
        set->compiler_vhacd.compound.children[i].asset =
            &set->compiler_vhacd.parts[i];
    set->views[0].compound = &set->reference.compound;
    set->views[1].compound = set->compiler_uses_vhacd
        ? &set->compiler_vhacd.compound : &set->compiler_exact.compound;
    set->views[2].compound = &set->control.compound;
}

static bool representation_set_build(BallCollisionRepresentationFixtureId3D fixture_id,BallCollisionRepresentationSet3D* output,bool z_up) {
    if (output == NULL) return false;
    BallCollisionRepresentationSet3D built;
    ball_collision_representation_set_3d_init(&built);
    built.fixture = ball_collision_representation_fixture_3d_get(fixture_id);
    BallCollisionMeshSource3DFailure source_failure =
        BALL_COLLISION_MESH_SOURCE_3D_FAILURE_NONE;
    if (built.fixture == NULL ||
        !(z_up
            ? ball_collision_representation_fixture_3d_build_source_document_z_up(
                built.fixture, &built.source_document)
            : ball_collision_representation_fixture_3d_build_source_document(
                built.fixture, &built.source_document)) ||
        !ball_collision_mesh_source_3d_from_runtime_document_for_decomposition(
            &built.source_document.document, &built.source, &source_failure) ||
        !ball_collision_polyhedron_mass_3d_compute(
            &built.source, 1.0, &built.source_unit_mass) ||
        !ball_collision_principal_frame_3d_from_inertia(
            built.source_unit_mass.center_of_mass_m,
            built.source_unit_mass.inertia_center_kg_m2,
            &built.source_principal_frame) ||
        !build_reference(built.fixture, &built.source_unit_mass, z_up,
                         &built.reference) ||
        !build_single_hull("single_hull_control", "single_hull_control_child",
                           built.fixture,
                           &built.source, &built.source_unit_mass,
                           &built.control)) {
        fprintf(stderr, "phase39a set: source/reference/control build failed fixture=%d source_failure=%s\n",
                (int)fixture_id,
                ball_collision_mesh_source_3d_failure_name(source_failure));
        ball_collision_representation_set_3d_free(&built);
        return false;
    }
    if (fixture_id == BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX) {
        if (!build_single_hull("compiler_output", "compiler_child",
                               built.fixture,
                               &built.source, &built.source_unit_mass,
                               &built.compiler_exact)) {
            ball_collision_representation_set_3d_free(&built);
            return false;
        }
        built.compiler_source_hash = compound_geometry_hash(&built.compiler_exact.compound);
        built.compiler_settings_hash = UINT64_C(0xc039a00000000001);
        built.compiler_output_hash = built.compiler_source_hash;
    } else {
        if (!build_vhacd_compiler(built.fixture,&built.source,
                &built.source_unit_mass,&built.compiler_exact,
                &built.compiler_source_hash,&built.compiler_settings_hash,
                &built.compiler_output_hash)) {
            fprintf(stderr, "phase39a set: vhacd compiler failed fixture=%d\n",
                    (int)fixture_id);
            ball_collision_representation_set_3d_free(&built);
            return false;
        }
    }
    const BallCollisionCompoundAsset3D* compiler = built.compiler_uses_vhacd
        ? &built.compiler_vhacd.compound : &built.compiler_exact.compound;
    built.views[0]=(BallCollisionRepresentationView3D){BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE,"authored_reference",&built.reference.compound,built.reference.part_count,compound_geometry_hash(&built.reference.compound)};
    built.views[1]=(BallCollisionRepresentationView3D){BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT,"compiler_output",compiler,compiler->child_count,built.compiler_output_hash};
    built.views[2]=(BallCollisionRepresentationView3D){BALL_COLLISION_REPRESENTATION_ROLE_3D_SINGLE_HULL_CONTROL,"single_hull_control",&built.control.compound,1,compound_geometry_hash(&built.control.compound)};
    ball_collision_representation_set_3d_free(output);
    *output = built;
    rebase_set(output);
    return true;
}

bool ball_collision_representation_set_3d_build(BallCollisionRepresentationFixtureId3D fixture_id,BallCollisionRepresentationSet3D* output) {
    return representation_set_build(fixture_id, output, false);
}

bool ball_collision_representation_set_3d_build_z_up(BallCollisionRepresentationFixtureId3D fixture_id,BallCollisionRepresentationSet3D* output) {
    return representation_set_build(fixture_id, output, true);
}

bool ball_collision_representation_set_3d_validate_common_source_body(const BallCollisionRepresentationSet3D*set,double t){
    if(!set||t<0)return false;for(size_t i=0;i<3;++i){const BallCollisionCompoundAsset3D*c=set->views[i].compound;if(!c||!ball_collision_compound_asset_3d_validate(c)||!c->mass_properties_from_source_solid||!near(c->total_volume_m3,set->source_unit_mass.volume_m3,t)||!vec_near(c->local_center_of_mass_m,(BallCollisionVec3){0,0,0},t))return false;for(int r=0;r<3;++r)for(int col=0;col<3;++col){double expected=r==col?set->source_principal_frame.unit_mass_moments_m2.x:0;if(r==1&&r==col)expected=set->source_principal_frame.unit_mass_moments_m2.y;if(r==2&&r==col)expected=set->source_principal_frame.unit_mass_moments_m2.z;if(!near(c->unit_mass_inertia_center_m2.m[r][col],expected,t))return false;}}return true;
}

const BallCollisionRepresentationView3D* ball_collision_representation_set_3d_view(const BallCollisionRepresentationSet3D*set,BallCollisionRepresentationRole3D role){return set&&role>=0&&role<3?&set->views[role]:NULL;}

static bool backend_hashes(const BallCollisionMeshSource3D*source,uint64_t*input_hash,uint64_t*settings_hash,uint64_t*output_hash){double points[120];uint32_t triangles[228];if(!source||source->vertex_count>40||source->triangle_count>76)return false;for(size_t i=0;i<source->vertex_count;++i){points[3*i]=source->vertices[i].position.x;points[3*i+1]=source->vertices[i].position.y;points[3*i+2]=source->vertices[i].position.z;}for(size_t i=0;i<source->triangle_count;++i){triangles[3*i]=(uint32_t)source->triangles[i].a;triangles[3*i+1]=(uint32_t)source->triangles[i].b;triangles[3*i+2]=(uint32_t)source->triangles[i].c;}BallCollisionVhacdInput3D input={points,source->vertex_count,triangles,source->triangle_count};BallCollisionVhacdConfig3D config=ball_collision_vhacd_config_3d(BALL_COLLISION_VHACD_PRESET_3D_BALANCED);config.resolution=50000;config.maximum_hulls=12;config.maximum_vertices_per_hull=64;BallCollisionVhacdResult3D result;ball_collision_vhacd_result_3d_init(&result);BallCollisionVhacdFailure3D failure;bool ok=ball_collision_vhacd_decompose_3d(&input,&config,&result,&failure);if(ok){*input_hash=result.canonical_input_hash;*settings_hash=result.settings_hash;*output_hash=result.canonical_output_hash;}ball_collision_vhacd_result_3d_free(&result);return ok;}

bool ball_collision_representation_set_3d_verify_permutation(BallCollisionRepresentationFixtureId3D id){const BallCollisionRepresentationFixture3D*f=ball_collision_representation_fixture_3d_get(id);if(!f)return false;if(id==BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX)return true;BallCollisionRepresentationSourceDocument3D original,permuted;if(!ball_collision_representation_fixture_3d_build_source_document(f,&original))return false;memset(&permuted,0,sizeof(permuted));permuted.document=original.document;const size_t vn=original.document.vertex_count,tn=original.document.triangle_count;for(size_t i=0;i<vn;++i)permuted.vertices[i]=original.vertices[vn-1-i];for(size_t i=0;i<tn;++i){CoreMeshAssetRuntimeTriangle t=original.triangles[tn-1-i];t.a=vn-1-t.a;t.b=vn-1-t.b;t.c=vn-1-t.c;permuted.triangles[i]=t;}permuted.document.vertices=permuted.vertices;permuted.document.triangles=permuted.triangles;BallCollisionMeshSource3D a,b;BallCollisionMeshSource3DFailure failure;if(!ball_collision_mesh_source_3d_from_runtime_document_for_decomposition(&original.document,&a,&failure)||!ball_collision_mesh_source_3d_from_runtime_document_for_decomposition(&permuted.document,&b,&failure))return false;uint64_t ai,as,ao,bi,bs,bo;return backend_hashes(&a,&ai,&as,&ao)&&backend_hashes(&b,&bi,&bs,&bo)&&ai==bi&&as==bs&&ao==bo;}
