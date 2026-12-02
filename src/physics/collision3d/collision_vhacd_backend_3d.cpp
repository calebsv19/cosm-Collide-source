#define VHACD_DISABLE_THREADING 1
#define ENABLE_VHACD_IMPLEMENTATION 1
#include "../../../third_party/vhacd/4.1.0/VHACD.h"

#include "physics/collision3d/collision_vhacd_backend_3d.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <numeric>
#include <vector>

namespace {

struct CanonicalMesh {
    std::vector<double> points;
    std::vector<uint32_t> triangles;
};

static uint64_t hash_bytes(uint64_t hash, const void* data, size_t size) {
    const auto* bytes = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < size; ++i) {
        hash ^= static_cast<uint64_t>(bytes[i]);
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

template <typename T>
static uint64_t hash_value(uint64_t hash, const T& value) {
    return hash_bytes(hash, &value, sizeof(value));
}

static double normalized_scalar(double value) {
    return value == 0.0 ? 0.0 : value;
}

static bool point_less(const double* points, size_t a, size_t b) {
    for (size_t axis = 0; axis < 3; ++axis) {
        const double av = normalized_scalar(points[a * 3 + axis]);
        const double bv = normalized_scalar(points[b * 3 + axis]);
        if (av < bv) return true;
        if (av > bv) return false;
    }
    return a < b;
}

static void rotate_triangle_minimum(uint32_t* triangle) {
    if (triangle[1] < triangle[0] && triangle[1] <= triangle[2]) {
        const uint32_t a = triangle[0];
        triangle[0] = triangle[1];
        triangle[1] = triangle[2];
        triangle[2] = a;
    } else if (triangle[2] < triangle[0] && triangle[2] < triangle[1]) {
        const uint32_t a = triangle[0];
        triangle[0] = triangle[2];
        triangle[2] = triangle[1];
        triangle[1] = a;
    }
}

static bool canonicalize_mesh(const BallCollisionVhacdInput3D& input,
                              CanonicalMesh& output) {
    if (!input.points_xyz || !input.triangle_indices || input.point_count < 4 ||
        input.triangle_count < 4 || input.point_count > UINT32_MAX ||
        input.triangle_count > UINT32_MAX) return false;
    std::vector<size_t> order(input.point_count);
    std::iota(order.begin(), order.end(), size_t{0});
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        return point_less(input.points_xyz, a, b);
    });
    output.points.resize(input.point_count * 3);
    std::vector<uint32_t> remap(input.point_count);
    for (size_t next = 0; next < order.size(); ++next) {
        const size_t old = order[next];
        for (size_t axis = 0; axis < 3; ++axis) {
            const double value = normalized_scalar(input.points_xyz[old * 3 + axis]);
            if (!std::isfinite(value)) return false;
            output.points[next * 3 + axis] = value;
        }
        remap[old] = static_cast<uint32_t>(next);
    }
    output.triangles.resize(input.triangle_count * 3);
    for (size_t i = 0; i < input.triangle_count; ++i) {
        uint32_t triangle[3];
        for (size_t j = 0; j < 3; ++j) {
            const uint32_t index = input.triangle_indices[i * 3 + j];
            if (index >= input.point_count) return false;
            triangle[j] = remap[index];
        }
        if (triangle[0] == triangle[1] || triangle[1] == triangle[2] ||
            triangle[2] == triangle[0]) return false;
        rotate_triangle_minimum(triangle);
        std::copy(triangle, triangle + 3, output.triangles.begin() + i * 3);
    }
    std::vector<size_t> triangle_order(input.triangle_count);
    std::iota(triangle_order.begin(), triangle_order.end(), size_t{0});
    std::sort(triangle_order.begin(), triangle_order.end(), [&](size_t a, size_t b) {
        for (size_t j = 0; j < 3; ++j) {
            const uint32_t av = output.triangles[a * 3 + j];
            const uint32_t bv = output.triangles[b * 3 + j];
            if (av != bv) return av < bv;
        }
        return a < b;
    });
    std::vector<uint32_t> sorted(output.triangles.size());
    for (size_t i = 0; i < triangle_order.size(); ++i)
        std::copy_n(output.triangles.begin() + triangle_order[i] * 3, 3,
                    sorted.begin() + i * 3);
    output.triangles.swap(sorted);
    return true;
}

static uint64_t mesh_hash(const CanonicalMesh& mesh) {
    uint64_t hash = UINT64_C(1469598103934665603);
    const uint64_t point_count = mesh.points.size() / 3;
    const uint64_t triangle_count = mesh.triangles.size() / 3;
    hash = hash_value(hash, point_count);
    hash = hash_bytes(hash, mesh.points.data(), mesh.points.size() * sizeof(double));
    hash = hash_value(hash, triangle_count);
    return hash_bytes(hash, mesh.triangles.data(),
                      mesh.triangles.size() * sizeof(uint32_t));
}

static uint64_t settings_hash(const BallCollisionVhacdConfig3D& config) {
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_value(hash, config.resolution);
    hash = hash_value(hash, config.maximum_hulls);
    hash = hash_value(hash, config.maximum_vertices_per_hull);
    hash = hash_value(hash, config.maximum_recursion_depth);
    hash = hash_value(hash, config.minimum_edge_length);
    hash = hash_value(hash, config.minimum_volume_percent_error);
    const uint8_t shrink = config.shrink_wrap ? 1u : 0u;
    hash = hash_value(hash, shrink);
    // Keep historical preset identities unchanged; thin1 has a distinct domain.
    if (config.thin_feature_mode) {
        static const char profile[] = BALL_COLLISION_VHACD_THIN_FEATURE_VERSION;
        hash = hash_bytes(hash, profile, sizeof(profile));
    }
    return hash;
}

static bool valid_config(const BallCollisionVhacdConfig3D& config) {
    return config.resolution >= 10000 && config.resolution <= 10000000 &&
           config.maximum_hulls >= 1 && config.maximum_hulls <= 256 &&
           config.maximum_vertices_per_hull >= 4 &&
           config.maximum_vertices_per_hull <= 256 &&
           config.maximum_recursion_depth >= 1 &&
           config.maximum_recursion_depth <= 15 &&
           config.minimum_edge_length >= 1 && config.minimum_edge_length <= 32 &&
           std::isfinite(config.minimum_volume_percent_error) &&
           config.minimum_volume_percent_error > 0.0 &&
           config.minimum_volume_percent_error <= 10.0;
}

/* The source remains in physical coordinates for hashes and all later gates.
 * This bounded affine map changes only the backend's sampling metric. Convexity
 * is preserved by the inverse map; geometric fidelity still requires the oracle. */
static bool condition_points(const CanonicalMesh& input,
                             std::vector<double>& points,
                             double (&origin)[3], double (&factor)[3]) {
    double high[3] = {-INFINITY, -INFINITY, -INFINITY};
    for (size_t a = 0; a < 3; ++a) origin[a] = INFINITY;
    for (size_t i = 0; i < input.points.size(); ++i) {
        const size_t a = i % 3;
        origin[a] = std::min(origin[a], input.points[i]);
        high[a] = std::max(high[a], input.points[i]);
    }
    double longest = 0.0;
    for (size_t a = 0; a < 3; ++a) {
        const double span = high[a] - origin[a];
        if (!std::isfinite(span) || !(span > 0.0)) return false;
        longest = std::max(longest, span);
    }
    for (size_t a = 0; a < 3; ++a)
        factor[a] = std::min(8.0, longest / (high[a] - origin[a]));
    points.resize(input.points.size());
    for (size_t i = 0; i < points.size(); ++i) {
        points[i] = (input.points[i] - origin[i % 3]) * factor[i % 3];
        if (!std::isfinite(points[i])) return false;
    }
    return true;
}

static bool canonicalize_hull(BallCollisionVhacdHull3D& hull) {
    BallCollisionVhacdInput3D input{hull.points_xyz, hull.point_count,
                                    hull.triangle_indices, hull.triangle_count};
    CanonicalMesh mesh;
    if (!canonicalize_mesh(input, mesh)) return false;
    std::memcpy(hull.points_xyz, mesh.points.data(), mesh.points.size() * sizeof(double));
    std::memcpy(hull.triangle_indices, mesh.triangles.data(),
                mesh.triangles.size() * sizeof(uint32_t));
    hull.upstream_volume = normalized_scalar(hull.upstream_volume);
    return std::isfinite(hull.upstream_volume) && hull.upstream_volume > 0.0;
}

static int compare_hulls(const BallCollisionVhacdHull3D& a,
                         const BallCollisionVhacdHull3D& b) {
    if (a.point_count != b.point_count) return a.point_count < b.point_count ? -1 : 1;
    const int points = std::memcmp(a.points_xyz, b.points_xyz,
                                   a.point_count * 3 * sizeof(double));
    if (points != 0) return points;
    if (a.triangle_count != b.triangle_count)
        return a.triangle_count < b.triangle_count ? -1 : 1;
    return std::memcmp(a.triangle_indices, b.triangle_indices,
                       a.triangle_count * 3 * sizeof(uint32_t));
}

static uint64_t output_hash(const BallCollisionVhacdResult3D& result) {
    uint64_t hash = UINT64_C(1469598103934665603);
    const uint64_t count = result.hull_count;
    hash = hash_value(hash, count);
    for (size_t i = 0; i < result.hull_count; ++i) {
        const auto& hull = result.hulls[i];
        const uint64_t points = hull.point_count, triangles = hull.triangle_count;
        hash = hash_value(hash, points);
        hash = hash_bytes(hash, hull.points_xyz, points * 3 * sizeof(double));
        hash = hash_value(hash, triangles);
        hash = hash_bytes(hash, hull.triangle_indices,
                          triangles * 3 * sizeof(uint32_t));
    }
    return hash;
}

static void set_failure(BallCollisionVhacdFailure3D* output,
                        BallCollisionVhacdFailure3D failure) {
    if (output) *output = failure;
}

} // namespace

extern "C" {

BallCollisionVhacdConfig3D ball_collision_vhacd_config_3d(
    BallCollisionVhacdPreset3D preset) {
    BallCollisionVhacdConfig3D config{};
    config.maximum_hulls = 64;
    config.maximum_vertices_per_hull = 64;
    config.maximum_recursion_depth = 10;
    config.minimum_edge_length = 2;
    config.minimum_volume_percent_error = 1.0;
    config.shrink_wrap = true;
    switch (preset) {
        case BALL_COLLISION_VHACD_PRESET_3D_PREVIEW:
            config.resolution = 50000;
            config.maximum_hulls = 16;
            config.maximum_vertices_per_hull = 32;
            config.maximum_recursion_depth = 8;
            config.minimum_volume_percent_error = 2.5;
            break;
        case BALL_COLLISION_VHACD_PRESET_3D_BALANCED:
            config.resolution = 400000;
            break;
        case BALL_COLLISION_VHACD_PRESET_3D_THIN_FEATURES:
            config.thin_feature_mode = true;
            [[fallthrough]];
        case BALL_COLLISION_VHACD_PRESET_3D_HIGH_FIDELITY:
            config.resolution = 2000000;
            config.maximum_hulls = 64;
            config.maximum_vertices_per_hull = 128;
            config.maximum_recursion_depth = 12;
            config.minimum_edge_length = 1;
            config.minimum_volume_percent_error = 0.25;
            break;
        default:
            break;
    }
    return config;
}

const char* ball_collision_vhacd_backend_3d_version(
    const BallCollisionVhacdConfig3D* config) {
    return config && config->thin_feature_mode ?
        BALL_COLLISION_VHACD_THIN_FEATURE_VERSION : BALL_COLLISION_VHACD_BACKEND_VERSION;
}

void ball_collision_vhacd_result_3d_init(BallCollisionVhacdResult3D* result) {
    if (result) std::memset(result, 0, sizeof(*result));
}

void ball_collision_vhacd_result_3d_free(BallCollisionVhacdResult3D* result) {
    if (!result) return;
    for (size_t i = 0; i < result->hull_count; ++i) {
        std::free(result->hulls[i].points_xyz);
        std::free(result->hulls[i].triangle_indices);
    }
    std::free(result->hulls);
    ball_collision_vhacd_result_3d_init(result);
}

bool ball_collision_vhacd_identity_3d(const BallCollisionVhacdInput3D* input,
    const BallCollisionVhacdConfig3D* config,uint64_t* source_hash,
    uint64_t* profile_hash,BallCollisionVhacdFailure3D* failure) {
    set_failure(failure,BALL_COLLISION_VHACD_FAILURE_3D_NONE);
    if(!input||!config||!source_hash||!profile_hash||source_hash==profile_hash){set_failure(failure,BALL_COLLISION_VHACD_FAILURE_3D_INVALID_INPUT);return false;}
    if(!valid_config(*config)){set_failure(failure,BALL_COLLISION_VHACD_FAILURE_3D_INVALID_CONFIG);return false;}
    try {
        CanonicalMesh canonical;
        if(!canonicalize_mesh(*input,canonical)){set_failure(failure,BALL_COLLISION_VHACD_FAILURE_3D_INVALID_INPUT);return false;}
        const uint64_t source=mesh_hash(canonical),settings=::settings_hash(*config);
        *source_hash=source;*profile_hash=settings;return true;
    } catch(const std::bad_alloc&) {set_failure(failure,BALL_COLLISION_VHACD_FAILURE_3D_ALLOCATION);return false;}
      catch(...) {set_failure(failure,BALL_COLLISION_VHACD_FAILURE_3D_BACKEND);return false;}
}

bool ball_collision_vhacd_decompose_3d(
    const BallCollisionVhacdInput3D* input,
    const BallCollisionVhacdConfig3D* config,
    BallCollisionVhacdResult3D* out_result,
    BallCollisionVhacdFailure3D* out_failure) {
    set_failure(out_failure, BALL_COLLISION_VHACD_FAILURE_3D_NONE);
    if (!input || !config || !out_result) {
        set_failure(out_failure, BALL_COLLISION_VHACD_FAILURE_3D_INVALID_INPUT);
        return false;
    }
    if (!valid_config(*config)) {
        set_failure(out_failure, BALL_COLLISION_VHACD_FAILURE_3D_INVALID_CONFIG);
        return false;
    }
    try {
        CanonicalMesh canonical_input;
        if (!canonicalize_mesh(*input, canonical_input)) {
            set_failure(out_failure, BALL_COLLISION_VHACD_FAILURE_3D_INVALID_INPUT);
            return false;
        }
        std::vector<double> conditioned;
        double origin[3] = {0.0, 0.0, 0.0}, factor[3] = {1.0, 1.0, 1.0};
        if (config->thin_feature_mode &&
            !condition_points(canonical_input, conditioned, origin, factor)) {
            set_failure(out_failure, BALL_COLLISION_VHACD_FAILURE_3D_INVALID_INPUT);
            return false;
        }
        const double* backend_points = config->thin_feature_mode ?
            conditioned.data() : canonical_input.points.data();
        VHACD::IVHACD::Parameters parameters;
        parameters.m_preserveInputMesh = config->thin_feature_mode;
        parameters.m_maxConvexHulls = config->maximum_hulls;
        parameters.m_resolution = config->resolution;
        parameters.m_minimumVolumePercentErrorAllowed =
            config->minimum_volume_percent_error;
        parameters.m_maxRecursionDepth = config->maximum_recursion_depth;
        parameters.m_shrinkWrap = config->shrink_wrap;
        parameters.m_fillMode = VHACD::FillMode::FLOOD_FILL;
        parameters.m_maxNumVerticesPerCH = config->maximum_vertices_per_hull;
        parameters.m_asyncACD = false;
        parameters.m_minEdgeLength = config->minimum_edge_length;
        parameters.m_findBestPlane = false;

        VHACD::IVHACD* backend = VHACD::CreateVHACD();
        if (!backend) {
            set_failure(out_failure, BALL_COLLISION_VHACD_FAILURE_3D_ALLOCATION);
            return false;
        }
        const bool computed = backend->Compute(
            backend_points,
            static_cast<uint32_t>(canonical_input.points.size() / 3),
            canonical_input.triangles.data(),
            static_cast<uint32_t>(canonical_input.triangles.size() / 3), parameters);
        const uint32_t count = computed ? backend->GetNConvexHulls() : 0;
        if (!computed || count == 0) {
            backend->Release();
            set_failure(out_failure, computed ? BALL_COLLISION_VHACD_FAILURE_3D_EMPTY
                                              : BALL_COLLISION_VHACD_FAILURE_3D_BACKEND);
            return false;
        }
        if (count > config->maximum_hulls) {
            backend->Release();
            set_failure(out_failure, BALL_COLLISION_VHACD_FAILURE_3D_OUTPUT_CAPACITY);
            return false;
        }
        BallCollisionVhacdResult3D local{};
        local.hulls = static_cast<BallCollisionVhacdHull3D*>(
            std::calloc(count, sizeof(BallCollisionVhacdHull3D)));
        if (!local.hulls) {
            backend->Release();
            set_failure(out_failure, BALL_COLLISION_VHACD_FAILURE_3D_ALLOCATION);
            return false;
        }
        local.hull_count = count;
        bool valid = true;
        for (uint32_t i = 0; i < count && valid; ++i) {
            VHACD::IVHACD::ConvexHull source_hull;
            valid = backend->GetConvexHull(i, source_hull) &&
                    source_hull.m_points.size() >= 4 &&
                    source_hull.m_points.size() <= config->maximum_vertices_per_hull &&
                    source_hull.m_triangles.size() >= 4;
            if (!valid) break;
            auto& hull = local.hulls[i];
            hull.point_count = source_hull.m_points.size();
            hull.triangle_count = source_hull.m_triangles.size();
            hull.points_xyz = static_cast<double*>(
                std::malloc(hull.point_count * 3 * sizeof(double)));
            hull.triangle_indices = static_cast<uint32_t*>(
                std::malloc(hull.triangle_count * 3 * sizeof(uint32_t)));
            if (!hull.points_xyz || !hull.triangle_indices) {
                valid = false;
                break;
            }
            for (size_t p = 0; p < hull.point_count; ++p) {
                hull.points_xyz[p * 3 + 0] = config->thin_feature_mode ?
                    source_hull.m_points[p].mX / factor[0] + origin[0] :
                    source_hull.m_points[p].mX;
                hull.points_xyz[p * 3 + 1] = config->thin_feature_mode ?
                    source_hull.m_points[p].mY / factor[1] + origin[1] :
                    source_hull.m_points[p].mY;
                hull.points_xyz[p * 3 + 2] = config->thin_feature_mode ?
                    source_hull.m_points[p].mZ / factor[2] + origin[2] :
                    source_hull.m_points[p].mZ;
            }
            for (size_t t = 0; t < hull.triangle_count; ++t) {
                hull.triangle_indices[t * 3 + 0] = source_hull.m_triangles[t].mI0;
                hull.triangle_indices[t * 3 + 1] = source_hull.m_triangles[t].mI1;
                hull.triangle_indices[t * 3 + 2] = source_hull.m_triangles[t].mI2;
            }
            hull.upstream_volume = source_hull.m_volume;
            if (config->thin_feature_mode)
                hull.upstream_volume /= factor[0] * factor[1] * factor[2];
            valid = canonicalize_hull(hull);
        }
        backend->Release();
        if (!valid) {
            ball_collision_vhacd_result_3d_free(&local);
            set_failure(out_failure, BALL_COLLISION_VHACD_FAILURE_3D_INVALID_OUTPUT);
            return false;
        }
        std::sort(local.hulls, local.hulls + local.hull_count,
                  [](const BallCollisionVhacdHull3D& a,
                     const BallCollisionVhacdHull3D& b) {
                      return compare_hulls(a, b) < 0;
                  });
        local.canonical_input_hash = mesh_hash(canonical_input);
        local.settings_hash = ::settings_hash(*config);
        local.canonical_output_hash = output_hash(local);
        *out_result = local;
        return true;
    } catch (const std::bad_alloc&) {
        set_failure(out_failure, BALL_COLLISION_VHACD_FAILURE_3D_ALLOCATION);
        return false;
    } catch (...) {
        set_failure(out_failure, BALL_COLLISION_VHACD_FAILURE_3D_BACKEND);
        return false;
    }
}

void ball_collision_vhacd_hull_3d_free(BallCollisionVhacdHull3D* hull) {
    if (!hull) return;
    std::free(hull->points_xyz);
    std::free(hull->triangle_indices);
    *hull = BallCollisionVhacdHull3D{};
}

bool ball_collision_vhacd_hull_3d_from_points(const double* points, size_t count,
                                             uint32_t maximum_vertices,
                                             BallCollisionVhacdHull3D* out) {
    if (!points || !out || count < 4 || count > 65536 ||
        maximum_vertices < 4 || maximum_vertices > 256) return false;
    BallCollisionVhacdHull3D local{};
    try {
        double low[3] = {INFINITY, INFINITY, INFINITY};
        double high[3] = {-INFINITY, -INFINITY, -INFINITY};
        for (size_t i = 0; i < count; ++i) for (size_t a = 0; a < 3; ++a) {
            const double p = points[3*i+a];
            if (!std::isfinite(p)) return false;
            low[a] = std::min(low[a], p); high[a] = std::max(high[a], p);
        }
        const double scale = std::max({high[0]-low[0],high[1]-low[1],high[2]-low[2]});
        if (!std::isfinite(scale) || !(scale > 0)) return false;
        std::vector<VHACD::Vertex> cloud;
        cloud.reserve(count);
        for (size_t i = 0; i < count; ++i)
            cloud.emplace_back((points[3*i]-low[0])/scale,
                               (points[3*i+1]-low[1])/scale,
                               (points[3*i+2]-low[2])/scale);
        std::sort(cloud.begin(), cloud.end(), [](const auto& a,const auto& b) {
            for (size_t i = 0; i < 3; ++i) if (a[i] != b[i]) return a[i] < b[i];
            return false;
        });
        cloud.erase(std::unique(cloud.begin(),cloud.end(),[](const auto& a,const auto& b) {
            return a[0]==b[0] && a[1]==b[1] && a[2]==b[2];
        }),cloud.end());
        if (cloud.size() < 4) return false;
        // Construction pruning only. The caller checks strict child validity
        // and retained-patch distance; no source or physical gate is changed.
        VHACD::ConvexHull built(cloud,1e-6,static_cast<int>(maximum_vertices));
        const auto& vertices = built.GetVertexPool();
        const auto& faces = built.GetList();
        if (vertices.size()<4 || vertices.size()>maximum_vertices || faces.size()<4 ||
            faces.size()>2*vertices.size()-4) return false;
        local.point_count=vertices.size(); local.triangle_count=faces.size();
        local.points_xyz=static_cast<double*>(std::calloc(3*vertices.size(),sizeof(double)));
        local.triangle_indices=static_cast<uint32_t*>(std::calloc(3*faces.size(),sizeof(uint32_t)));
        if (!local.points_xyz || !local.triangle_indices) {
            ball_collision_vhacd_hull_3d_free(&local); return false;
        }
        for (size_t i=0;i<vertices.size();++i) for (size_t a=0;a<3;++a)
            local.points_xyz[3*i+a]=vertices[i][a]*scale+low[a];
        size_t i=0; double signed_volume=0;
        for (const auto& face:faces) {
            for (size_t a=0;a<3;++a) {
                const uint32_t index=static_cast<uint32_t>(face.m_index[a]);
                if (index>=vertices.size()) {
                    ball_collision_vhacd_hull_3d_free(&local);return false;
                }
                local.triangle_indices[3*i+a]=index;
            }
            const VHACD::Vect3 a=vertices[face.m_index[0]],
                               b=vertices[face.m_index[1]],c=vertices[face.m_index[2]];
            signed_volume+=a.Dot(b.Cross(c))/6.0; ++i;
        }
        local.upstream_volume=std::fabs(signed_volume)*scale*scale*scale;
        if (!canonicalize_hull(local)) {ball_collision_vhacd_hull_3d_free(&local);return false;}
        *out=local;return true;
    } catch (...) {ball_collision_vhacd_hull_3d_free(&local);return false;}
}

const char* ball_collision_vhacd_failure_3d_name(
    BallCollisionVhacdFailure3D failure) {
    switch (failure) {
        case BALL_COLLISION_VHACD_FAILURE_3D_NONE: return "none";
        case BALL_COLLISION_VHACD_FAILURE_3D_INVALID_INPUT: return "invalid_input";
        case BALL_COLLISION_VHACD_FAILURE_3D_INVALID_CONFIG: return "invalid_config";
        case BALL_COLLISION_VHACD_FAILURE_3D_ALLOCATION: return "allocation";
        case BALL_COLLISION_VHACD_FAILURE_3D_BACKEND: return "backend";
        case BALL_COLLISION_VHACD_FAILURE_3D_EMPTY: return "empty";
        case BALL_COLLISION_VHACD_FAILURE_3D_OUTPUT_CAPACITY: return "output_capacity";
        case BALL_COLLISION_VHACD_FAILURE_3D_INVALID_OUTPUT: return "invalid_output";
    }
    return "unknown";
}

} // extern "C"
